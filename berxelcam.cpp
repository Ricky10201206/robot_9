#include "berxelcam.h"
#include "param.h"

BerxelCam::BerxelCam(QObject *parent, CameraConfig &cfg)
    : QThread{parent}, m_cfg(cfg),
    m_close_flag(false)
{
    g_logger->info("[{}] New berxel camera with IP: {}.", cfg.id);
}

BerxelCam::~BerxelCam()
{}

void BerxelCam::run()
{
    m_close_flag = false;
    if(!init())
    {
        emit state(-1, m_cfg.name);
        return;
    }

    while(true)
    {
        {
            QMutexLocker locker(&m_lock);
            if (m_close_flag) break;
        }
        ImageData img_data;
        img_data.width  = m_rgb_width;
        img_data.height = m_rgb_height;
        img_data.name   = m_cfg.name;
        img_data.type   = m_cfg.type;
        berxel::BerxelHawkFrame* p_frame = nullptr;
        m_device->readColorFrame(p_frame, 50);
        if(p_frame != nullptr)
        {
            memcpy(m_rgb.data(), p_frame->getData(), p_frame->getDataSize());
            m_device->releaseFrame(p_frame);
            img_data.img = cv::Mat(m_rgb_height, m_rgb_width, CV_8UC3, m_rgb.data()).clone();
            cv::cvtColor(img_data.img, img_data.img, cv::COLOR_BGR2RGB);
            emit freshImg(img_data, 1);
            QMutexLocker locker(&g_cam_lock);
            g_cam_imgs[img_data.name] = img_data;
            g_cam_imgs[img_data.name].img = img_data.img.clone();
        }
    }
    if(m_device)
    {
        m_device->stopStreams(berxel::BERXEL_HAWK_COLOR_STREAM |
            berxel::BERXEL_HAWK_DEPTH_STREAM | berxel::BERXEL_HAWK_IR_STREAM);
        g_logger->info("[{}] Stopping stream...", m_cfg.name);
    }
    {
        QMutexLocker locker(&g_berxel_lock);
        if(g_berxel_context)
        {
            g_berxel_context->closeDevice(m_device);
            g_logger->info("[{}] Closing device...", m_cfg.name);
        }
    }
    emit state(1);
    g_logger->info("[{}] Camera closed.\n", m_cfg.name);
}

bool BerxelCam::init()
{
    {
        QMutexLocker locker(&g_berxel_lock);
        berxel::BerxelHawkDeviceInfo* p_device_info = nullptr;
        uint32_t device_count = 0;
        g_berxel_context->getDeviceList(&p_device_info, &device_count);
        if(device_count <= 0 || nullptr == p_device_info)
        {
            g_logger->error("[{}] Get no connected berxel device!", m_cfg.name);
            return false;
        }

        uint ind = 0;
        berxel::BerxelHawkDeviceInfo current_device_info;
        for(; ind < device_count; ++ind)
        {
            if(QString::fromLocal8Bit(p_device_info[ind].deviceAddress) == m_cfg.id)
            {
                current_device_info = p_device_info[ind];
                break;
            }
        }
        if(ind == device_count)
        {
            g_logger->error("[{}] Could not find berxel device with IP: {}!",
                m_cfg.name, m_cfg.id);
            return false;
        }

        m_device = g_berxel_context->openDevice(current_device_info);
        if(nullptr == m_device)
        {
            g_logger->error("[{}] Open berxel device failed!", m_cfg.name);
            return false;
        }
    }
    m_device->setSystemClock();
    if(m_device)
        m_device->stopStreams(berxel::BERXEL_HAWK_COLOR_STREAM |
            berxel::BERXEL_HAWK_DEPTH_STREAM | berxel::BERXEL_HAWK_IR_STREAM);
    m_device->setStreamFlagMode(berxel::BERXEL_HAWK_MIX_HD_STREAM_FLAG_MODE);

    berxel::BerxelHawkStreamFrameMode color_mode, depth_mode, ir_mode;
    m_device->getCurrentFrameMode(berxel::BERXEL_HAWK_COLOR_STREAM, &color_mode);
    m_device->getCurrentFrameMode(berxel::BERXEL_HAWK_DEPTH_STREAM, &depth_mode);
    m_device->getCurrentFrameMode(berxel::BERXEL_HAWK_IR_STREAM,    &ir_mode);

    m_rgb_width  = 1280;
    m_rgb_height = 800;
    m_rgb.resize(1280 * 800 * 3);
    color_mode.resolutionX = 1280;
    color_mode.resolutionY = 800;
    color_mode.framerate   = 12;
    depth_mode.resolutionX = 1280;
    depth_mode.resolutionY = 800;
    depth_mode.framerate   = 12;
    g_logger->info("[{}] Set resolution, color: 1280x800, depth: 1280x800.",
        m_cfg.name);
    m_device->setFrameMode(berxel::BERXEL_HAWK_COLOR_STREAM, &color_mode);
    m_device->setFrameMode(berxel::BERXEL_HAWK_DEPTH_STREAM, &depth_mode);

    g_logger->info("[{}] Starting stream...", m_cfg.name);
    if(m_device->startStreams(berxel::BERXEL_HAWK_COLOR_STREAM |
        berxel::BERXEL_HAWK_DEPTH_STREAM) != 0)
    {
        g_logger->error("[{}] Open berxel stream failed!", m_cfg.name);
        return false;
    }
    m_device->setTemperatureCompensationEnable(false);
    m_device->enableColorAutoExposure();
    m_device->setDepthAEStatus(true);
    g_logger->info("[{}] Open stream success.", m_cfg.name);

    if(!m_cfg.use_param_from_file) getParam();
    emit sendOpened(m_cfg.name);
    return true;
}

void BerxelCam::getParam()
{
    QJsonObject jo;
    QJsonObject cam_info;
    cam_info["camera_type"] = "Berxel";
    cam_info["time"] = QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss");
    cam_info["RGB_resolution"] = "1280*800";
    cam_info["TOF_resolution"] = "1280*800";
    cam_info["IR_resolution"]  = "Unsupported";
    jo["Camera_Info"] = cam_info;

    berxel::BerxelHawkDeviceIntrinsicParams intrinsic_params;
    memset(&intrinsic_params, 0x00, sizeof(berxel::BerxelHawkDeviceIntrinsicParams));
    if(m_device->getDeviceIntriscParams(&intrinsic_params) != 0) return;

    berxel::BerxelHawkCameraIntrinsic color_params;
    berxel::BerxelHawkCameraIntrinsic depth_params;
    float rotate_params[9] = { 0x00 };
    float trans_params[3] = { 0x00 };
    memset(&color_params, 0x00, sizeof(berxel::BerxelHawkCameraIntrinsic));
    memset(&depth_params, 0x00, sizeof(berxel::BerxelHawkCameraIntrinsic));
    //彩色相机内参
    memcpy((uint8_t*)&color_params, intrinsic_params.colorIntrinsicParams,
           sizeof(berxel::BerxelHawkCameraIntrinsic));
    //深度相机内参
    memcpy((uint8_t*)&depth_params, intrinsic_params.liteIrIntrinsicParams,
           sizeof(berxel::BerxelHawkCameraIntrinsic));
    //旋转矩阵
    memcpy(rotate_params, intrinsic_params.rotateIntrinsicParams, sizeof(rotate_params));
    //平移矩阵
    memcpy(trans_params, intrinsic_params.translationIntrinsicParams,
           sizeof(trans_params));

    QJsonObject rgb_intrinsic;
    rgb_intrinsic["fx"] = color_params.fxParam;
    rgb_intrinsic["fy"] = color_params.fyParam;
    rgb_intrinsic["cx"] = color_params.cxParam;
    rgb_intrinsic["cy"] = color_params.cyParam;
    jo["RGB_Sensor_Intrinsic"] = rgb_intrinsic;

    // 添加RGB传感器畸变系数
    QJsonObject rgb_distortion;
    rgb_distortion["k1"] = color_params.k1Param;
    rgb_distortion["k2"] = color_params.k2Param;
    rgb_distortion["k3"] = color_params.k3Param;
    rgb_distortion["p1"] = color_params.p1Param;
    rgb_distortion["p2"] = color_params.p2Param;
    jo["RGB_Sensor_Distortion_Coefficient"] = rgb_distortion;

    // 添加TOF传感器内参
    QJsonObject tof_intrinsic;
    tof_intrinsic["fx"] = depth_params.fxParam;
    tof_intrinsic["fy"] = depth_params.fyParam;
    tof_intrinsic["cx"] = depth_params.cxParam;
    tof_intrinsic["cy"] = depth_params.cyParam;
    jo["TOF_Sensor_Intrinsic"] = tof_intrinsic;

    // 添加TOF传感器畸变系数
    QJsonObject tof_distortion;
    tof_distortion["k1"] = depth_params.k1Param;
    tof_distortion["k2"] = depth_params.k2Param;
    tof_distortion["k3"] = depth_params.k3Param;
    tof_distortion["p1"] = depth_params.p1Param;
    tof_distortion["p2"] = depth_params.p2Param;
    jo["TOF_Sensor_Distortion_Coefficient"] = tof_distortion;

    // 添加相机旋转矩阵
    QJsonArray rotation_array;
    for(int i = 0; i < 9; ++i)
        rotation_array.append(rotate_params[i]);
    jo["Camera_Rotation"] = rotation_array;

    // 添加相机平移向量
    QJsonArray translation_array;
    for(int i = 0; i < 3; ++i)
        translation_array.append(trans_params[i]);
    jo["Camera_Translation"] = translation_array;
    g_cam_params[m_cfg.name] = jo;
    g_logger->info("[{}] Get camera parameters online succeed.", m_cfg.name);
}

void BerxelCam::stop()
{
    QMutexLocker locker(&m_lock);
    m_close_flag = true;
}
