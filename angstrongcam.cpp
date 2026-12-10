#include "angstrongcam.h"

AngstrongCam::AngstrongCam(QObject *parent, std::vector<CameraConfig> &cfgs)
    : QObject(parent), configs(cfgs),
      m_close_flag(true)
{
    QString qs;
    for(auto &cfg : cfgs) qs += cfg.id + " ";
    g_logger->info("[{}] New angstrong cameras with ID: {}.", qs);
}

AngstrongCam::~AngstrongCam()
{
    stop();
}

bool AngstrongCam::start()
{
    m_params_flags.clear();
    for(uint i = 0; i < configs.size(); ++i)
        m_params_flags.push_back(false);
    AS_LISTENER_CALLBACK_S listener_callback;
    listener_callback.privateData = this;
    listener_callback.onAttached = onAttachedCallback;
    listener_callback.onDetached = onDetachedCallback;

    if (AS_SDK_StartListener(listener_callback, AS_LISTENNER_TYPE_USB, true) != 0)
    {
        g_logger->error("[Angstrong] Failed to start listener!");
        return false;
    }
    m_close_flag = false;
    g_logger->info("[Angstrong] Start listening ...");
    return true;
}

void AngstrongCam::handleStreamData(AS_CAM_PTR p_camera,
    const AS_SDK_Data_s* pst_data, void* private_data)
{
    intptr_t cam_id = reinterpret_cast<intptr_t>(private_data);
    ImageData img_data;
    img_data.name   = configs[cam_id].name;
    img_data.type   = configs[cam_id].type;
    img_data.width  = 640;
    img_data.height = 480;
    if (pst_data->rgbImg.data != nullptr)
    {
        img_data.img = cv::Mat(pst_data->rgbImg.height, pst_data->rgbImg.width, CV_8UC3,
            pst_data->rgbImg.data);
        if(m_params_flags[cam_id] == false)
        {
            getParams(p_camera, cam_id);
            m_params_flags[cam_id] = true;
        }
        emit freshImg(img_data, 1);
        QMutexLocker locker(&g_cam_lock);
        g_cam_imgs[img_data.name] = img_data;
        g_cam_imgs[img_data.name].img = img_data.img.clone();
    }
}

bool AngstrongCam::getParams(AS_CAM_PTR p_camera, intptr_t cam_id)
{
    QJsonObject jo;
    QJsonObject cam_info;
    cam_info["camera_type"] = "Angstrong";
    cam_info["time"] = QDateTime::currentDateTime().toString("yyyy-MM-dd hh:mm:ss");
    cam_info["RGB_resolution"] = "640*480";
    cam_info["TOF_resolution"] = "640*480";
    cam_info["IR_resolution"]  = "640*480";
    jo["Camera_Info"] = cam_info;

    AS_CAM_Parameter_s pst_param;
    if(AS_SDK_GetCamParameter(p_camera, &pst_param) != 0)
    {
        g_logger->error("[{}] Failed to get parameters!", configs[cam_id].name);
        return false;
    }
    emit sendOpened(configs[cam_id].name);
    if(configs[cam_id].use_param_from_file) return true;

    QJsonObject rgb_intrinsic;
    rgb_intrinsic["fx"] = pst_param.fxrgb;
    rgb_intrinsic["fy"] = pst_param.fyrgb;
    rgb_intrinsic["cx"] = pst_param.cxrgb;
    rgb_intrinsic["cy"] = pst_param.cyrgb;
    jo["RGB_Sensor_Intrinsic"] = rgb_intrinsic;

    QJsonObject rgb_distortion;
    rgb_distortion["k1"] = pst_param.K1rgb;
    rgb_distortion["k2"] = pst_param.K2rgb;
    rgb_distortion["k3"] = pst_param.K3rgb;
    rgb_distortion["p1"] = pst_param.P1rgb;
    rgb_distortion["p2"] = pst_param.P2rgb;
    jo["RGB_Sensor_Distortion_Coefficient"] = rgb_distortion;

    QJsonObject tof_intrinsic;
    tof_intrinsic["fx"] = pst_param.fxir;
    tof_intrinsic["fy"] = pst_param.fyir;
    tof_intrinsic["cx"] = pst_param.cxir;
    tof_intrinsic["cy"] = pst_param.cyir;
    jo["TOF_Sensor_Intrinsic"] = tof_intrinsic;

    QJsonObject tof_distortion;
    tof_distortion["k1"] = pst_param.K1ir;
    tof_distortion["k2"] = pst_param.K2ir;
    tof_distortion["k3"] = pst_param.K3ir;
    tof_distortion["p1"] = pst_param.P1ir;
    tof_distortion["p2"] = pst_param.P2ir;
    jo["TOF_Sensor_Distortion_Coefficient"] = tof_distortion;

    QJsonArray rotation_array;
    rotation_array.append(pst_param.R00);
    rotation_array.append(pst_param.R01);
    rotation_array.append(pst_param.R02);
    rotation_array.append(pst_param.R10);
    rotation_array.append(pst_param.R11);
    rotation_array.append(pst_param.R12);
    rotation_array.append(pst_param.R20);
    rotation_array.append(pst_param.R21);
    rotation_array.append(pst_param.R22);
    jo["Camera_Rotation"] = rotation_array;

    QJsonArray translation_array;
    translation_array.append(pst_param.T1);
    translation_array.append(pst_param.T2);
    translation_array.append(pst_param.T3);
    jo["Camera_Translation"] = translation_array;

    g_cam_params[configs[cam_id].name] = jo;
    g_logger->info("[{}] Get camera parameters online succeed.", configs[cam_id].name);
    return true;
}

void AngstrongCam::stop()
{
    if(m_close_flag == true) return;
    g_logger->info("[Angstrong] Closing cameras ...");
    for (auto& camera : cameras)
    {
        AS_SDK_StopStream(camera);
        AS_SDK_CloseCamera(camera);
        AS_SDK_DestoryCamHandle(camera);
    }
    AS_SDK_StopListener();
    cameras.clear();
    callback_contexts.clear();
    m_close_flag = true;
}


void onAttachedCallback(AS_CAM_ATTR_S* attr, void* private_data)
{
    AngstrongCam* self = reinterpret_cast<AngstrongCam*>(private_data);
    if (!self)
    {
        g_logger->error("[Angstrong] Attached: get camera instance ptr failed!");
        return;
    }
    AS_CAM_PTR camera = nullptr;
    if (AS_SDK_CreateCamHandle(camera, attr) != 0 || camera == nullptr)
    {
        g_logger->error("[Angstrong] Create camera handle failed!");
        return;
    }
    g_logger->info("[Angstrong] Create camera handle succeed.");
    int cam_id = -1;
    QString port_str(attr->attr.usbAttrs.port_numbers);
    for(uint i = 0; i < self->configs.size(); ++i)
    {
        if(port_str == self->configs[i].id)
        {
            cam_id = i;
            break;
        }
    }
    if (cam_id == -1)
    {
        g_logger->error("[Angstrong] Unsupported port number: {}!", port_str);
        return;
    }

    CameraConfig cfg = self->configs[cam_id];
    int ret = AS_SDK_OpenCamera(camera, g_angstrong_config.toStdString().c_str());
    if (ret != 0)
    {
        g_logger->error("[{}] Failed to open camera, code: {}!", cfg.name, ret);
        return;
    }
    g_logger->info("[{}] Open camera successfully.", cfg.name);

//     AS_SDK_SetTimeStampType(camera, AS_TIME_STAMP_TYPE_SYSTEM_CLOCK);
    auto now = std::chrono::system_clock::now();
    auto microseconds = std::chrono::duration_cast<std::chrono::microseconds>(
        now.time_since_epoch()
    ).count();
    ret = AS_SDK_SetModuleTimeStamp(camera, microseconds);
    if (ret != 0)
    {
        g_logger->error("[{}] Failed to set module timestamp, code: {}!", cfg.name, ret);
        AS_SDK_CloseCamera(camera);
        return;
    }

    // 注册流回调
    AS_CAM_Stream_Cb_s callback;
    callback.callback = streamCallbackStatic;
    auto ctx = std::make_shared<AngstrongContext>(AngstrongContext{self, cam_id});
    self->callback_contexts[camera] = ctx;
    callback.privateData = ctx.get();
    ret = AS_SDK_RegisterStreamCallback(camera, &callback);
    if (ret != 0)
    {
        g_logger->error("[{}] Failed to register callback, code: {}", cfg.name, ret);
        AS_SDK_CloseCamera(camera);
        return;
    }

    ret = AS_SDK_StartStream(camera);
    if (ret != 0)
    {
        g_logger->error("[{}] Failed to start stream, code: {}!", cfg.name, ret);
        AS_SDK_CloseCamera(camera);
        return;
    }
    g_logger->info("[{}] Camera streaming started successfully.", cfg.name);
    self->cameras.push_back(camera);
}

void streamCallbackStatic(AS_CAM_PTR p_camera, const AS_SDK_Data_s* pst_data, void* private_data)
{
    AngstrongContext* ctx = reinterpret_cast<AngstrongContext*>(private_data);
    if (ctx && ctx->camera)
        ctx->camera->handleStreamData(p_camera, pst_data, reinterpret_cast<void*>(static_cast<intptr_t>(ctx->cam_id)));
}

void onDetachedCallback(AS_CAM_ATTR_S* attr, void* private_data)
{
    AngstrongCam* self = reinterpret_cast<AngstrongCam*>(private_data);
    if (!self)
    {
        g_logger->error("[Angstrong] Detached: get camera instance ptr failed!");
        return;
    }
    auto it = std::find_if(self->cameras.begin(), self->cameras.end(), [attr](AS_CAM_PTR cam)
    {
        AS_CAM_ATTR_S cam_attr;
        AS_SDK_GetCameraAttrs(cam, cam_attr);
        return memcmp(&cam_attr, attr, sizeof(AS_CAM_ATTR_S)) == 0;
    });
    if (it != self->cameras.end())
    {
        AS_SDK_StopStream(*it);
        AS_SDK_CloseCamera(*it);
        AS_SDK_DestoryCamHandle(*it);
        self->cameras.erase(it);
        self->callback_contexts.erase(*it);
        g_logger->info("[Angstrong] Camera closed and detached successfully.");
    }
}
