#include "param.h"
#include <QDebug>
#include <QStandardPaths>
#include <QTextStream>
#include <QProcess>
#include <QObject>
#include <QTimer>
#include <yaml-cpp/yaml.h>
#include <fstream>

/********** general information **********/
bool g_fold_version(false);
std::atomic<bool> g_stop_flag(false);
QString g_version("2.1.0_260318");
QString g_path = (QStandardPaths::writableLocation(QStandardPaths::HomeLocation)) +
        "/Programs/AGIInterface";

/********** camera  information **********/
// berxel
QMutex  g_berxel_lock;
berxel::BerxelHawkContext* g_berxel_context = nullptr;
// angstrong
QString g_angstrong_config(g_path + "/Config/hp60c.json");
std::map<QString, ImageData> g_cam_imgs;
std::map<QString, QJsonObject> g_cam_params;
QMutex g_cam_lock;

/*********** arm information ************/
std::vector<std::vector<double>> g_arm_l_joints, g_arm_r_joints;
std::string g_arm_ip("192.168.3.190");
std::atomic<int> g_arm_win_choice;
std::atomic<bool> g_arm_drag_done;

/******* calibration information ********/
float g_fold_calf = 0.38f, g_fold_thigh = 0.35f;
CalibrateType g_cal_type;
QString g_cal_tags_map(g_path + "/Config/tags_map.txt");
std::atomic<bool> g_cal_start(false), g_cal_capture(false);
bool g_cal_show_img = false, g_cal_online = false;
// waist and head limits
float g_cal_waist_x_max = 0.15f, g_cal_waist_x_min = -0.15f;
float g_cal_waist_z_max = 0.72f, g_cal_waist_z_min =  0.15f;
float g_cal_waist_p_max = 20.0f, g_cal_waist_p_min =  0.00f;
float g_cal_head_p_max  = 10.0f, g_cal_head_p_min  = -10.0f;
float g_cal_head_y_max  = 10.0f, g_cal_head_y_min  = -10.0f;
Pose3D g_front2base, g_front2body, g_front2arm;
std::vector<Pose3D> g_eye2joints;

/********** redis information ***********/
std::string g_redis_body_addr("127.0.0.1"),  g_redis_body_pw("");
int g_redis_body_port = 6379;

/*********** log  information ***********/
std::shared_ptr<spdlog::logger> g_logger;

void saveBasicYaml()
{
    QString yaml_name = g_path + "/Config/basic_info.yaml";
    YAML::Node config;
    // 尝试加载现有文件
    try {
        config = YAML::LoadFile(yaml_name.toStdString());
    }
    catch (const YAML::BadFile& e)
    {
        // 文件不存在，创建一个新的
        g_logger->error("Creating new YAML file: {}!", yaml_name);
    }

    config["Other"]["calibration_version"] = g_version.toStdString();
    auto processArmData = [](const std::vector<std::vector<double>>& arm_data) -> YAML::Node
    {
        YAML::Node arm_node;
        for (const auto& point : arm_data)
        {
            YAML::Node point_node;
            for (double val : point)
                point_node.push_back(float(val));
            point_node.SetStyle(YAML::EmitterStyle::Flow);  // 关键：设置为流式格式
            arm_node.push_back(point_node);
        }
        arm_node.SetStyle(YAML::EmitterStyle::Block);
        return arm_node;
    };
    if(!g_arm_l_joints.empty() && g_arm_l_joints.size() > 14 && g_arm_l_joints[0].size() == 7)
        config["CalibrationPoints"]["LeftArm"] = processArmData(g_arm_l_joints);
    if(!g_arm_r_joints.empty() && g_arm_r_joints.size() > 14 && g_arm_r_joints[0].size() == 7)
        config["CalibrationPoints"]["RightArm"] = processArmData(g_arm_r_joints);

    std::ofstream fout(yaml_name.toStdString());
    fout << config;
    fout.close();
    g_logger->info("Saved basic info to: {}.", yaml_name);
}

bool saveImgWithQfile(cv::Mat &img, QString &path)
{
    // 将图像编码为 PNG 格式
    std::vector<uchar> buffer;
    cv::imencode(".png", img, buffer);

    // 使用 QFile 保存图像
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly)) return false;

    file.write(reinterpret_cast<const char*>(buffer.data()), buffer.size());
    file.close();
    return true;
}

/******* save calibrate results ********/
void updatePoseNode(YAML::Node& node, std::string name, const Pose3D& pose)
{
    node[name]["translation"]["x"] = pose.translation()[0];
    node[name]["translation"]["y"] = pose.translation()[1];
    node[name]["translation"]["z"] = pose.translation()[2];

    node[name]["quaternion"]["qw"] = pose.quaternion().w();
    node[name]["quaternion"]["qx"] = pose.quaternion().x();
    node[name]["quaternion"]["qy"] = pose.quaternion().y();
    node[name]["quaternion"]["qz"] = pose.quaternion().z();

    node[name]["euler_degree"]["yaw"]   = pose.eulerAngles()[0] * 180 / M_PI;
    node[name]["euler_degree"]["pitch"] = pose.eulerAngles()[1] * 180 / M_PI;
    node[name]["euler_degree"]["roll"]  = pose.eulerAngles()[2] * 180 / M_PI;
}

void saveCalibrateYaml(Pose3D &pose, TransformType tt)
{
    QDateTime now = QDateTime::currentDateTime();
    QString timestamp = now.toString("yyyyMMdd_hhmmss");
    QString type = transformType2String(tt);
    QString yaml_name     = g_path + "/Config/calibration.yaml";
    QString config_temp   = g_path + "/Config/history/";
    QString yaml_name_his = config_temp + type + "_" + timestamp + ".yaml";
    ensureDirExists(config_temp);

    YAML::Node config;
    // 尝试加载现有文件
    try {
        config = YAML::LoadFile(yaml_name.toStdString());
    }
    catch (const YAML::BadFile& e)
    {
        // 文件不存在，创建一个新的
        g_logger->error("Creating new YAML file: {}!", yaml_name);
    }
    updatePoseNode(config, type.toStdString(), pose);
    std::ofstream fout(yaml_name.toStdString());
    fout << config;
    fout.close();

    YAML::Node history_config;
    updatePoseNode(history_config, type.toStdString(), pose);
    fout = std::ofstream(yaml_name_his.toStdString());
    fout << history_config;
    fout.close();
    g_logger->info("Saved {} to: {} and {}.", type, yaml_name, yaml_name_his);
}

bool loadCalibrations(Pose3D &pose, TransformType tt)
{
    QString config_file = g_path + "/Config/calibration.yaml";
    g_logger->info("Loading camera config from '{}'...", config_file);
    if (!QFile::exists(config_file))
    {
        g_logger->error("Config file '{}' not found!", config_file);
        return false;
    }

    try
    {
        YAML::Node data = YAML::LoadFile(config_file.toStdString());
        YAML::Node node = data["RobotBody"];
        g_fold_version = node["fold"].as<bool>();
        g_logger->info("Robot version: {}.", g_fold_version ? "FOLDER" : "UP-RIGHT");
        if (g_fold_version)
        {
            g_fold_calf  = node["calf_length"].as<float>();
            g_fold_thigh = node["thigh_length"].as<float>();
        }

        // 辅助函数：从YAML节点读取位姿数据
        auto readPose = [&](const QString& type) -> Pose3D
        {
            YAML::Node calibration_data = data[type.toStdString()];
            if (!calibration_data)
            {
                g_logger->error("Calibration type '{}' does not exist!", type);
                throw std::runtime_error("");
            }

            return Pose3D(
                calibration_data["translation"]["x"].as<double>(),
                calibration_data["translation"]["y"].as<double>(),
                calibration_data["translation"]["z"].as<double>(),
                calibration_data["euler_degree"]["yaw"].as<double>()   * M_PI / 180.0,
                calibration_data["euler_degree"]["pitch"].as<double>() * M_PI / 180.0,
                calibration_data["euler_degree"]["roll"].as<double>()  * M_PI / 180.0
            );
        };

        pose = readPose(transformType2String(tt));
        g_logger->info("Loaded calibration: '{}' in file '{}'!",
                       transformType2String(tt), config_file);
        return true;
    }
    catch (const YAML::Exception& e)
    {
        g_logger->error("Load file '{}' error: {}!", config_file, e.what());
        return false;
    }
    catch (const std::exception& e)
    {
        g_logger->error("Faild to load file '{}': {}!", config_file, e.what());
        return false;
    }
}

bool saveJson(QJsonObject &jo, QString &path)
{
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) return false;

    file.write(QJsonDocument(jo).toJson(QJsonDocument::Indented));
    file.close();
    return true;
}

bool loadJson(const QString &path, QJsonObject &jo)
{
    QFile file(path);
    if (!QFile::exists(path) || !file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        g_logger->error("Open file failed: {}!", path);
        return false;
    }

    QByteArray jsonData = file.readAll();
    QJsonDocument doc = QJsonDocument::fromJson(jsonData);
    if (doc.isNull())
    {
        g_logger->error("Get json context failed: {}!", path);
        return false;
    }
    jo = doc.object();
    return true;
}

std::vector<std::string> splitString(const std::string& str, const char c)
{
    std::vector<std::string> res;
    size_t start = 0, end = 0;

    while ((end = str.find(c, start)) != std::string::npos)
    {
        if (end != start)   // 跳过连续空格
            res.emplace_back(str.substr(start, end - start));
        start = end + 1;
    }
    if (start < str.length())
        res.emplace_back(str.substr(start));
    return res;
}

QString calibrateType2String(CalibrateType ct)
{
    QString type;
    switch (ct) {
    case CalibrateType::EyeNeckChest:   type = "EyeNeckChest";   break;
    case CalibrateType::EyeChest:       type = "EyeChest";       break;
    case CalibrateType::EyeArmLeft:     type = "EyeArmLeft";     break;
    case CalibrateType::EyeArmRight:    type = "EyeArmRight";    break;
    case CalibrateType::ChestArmLeft:   type = "ChestArmLeft";   break;
    case CalibrateType::ChestArmRight:  type = "ChestArmRight";  break;
    case CalibrateType::ArmLeftGrip:    type = "ArmLeftGrip";    break;
    case CalibrateType::ArmRightGrip:   type = "ArmRightGrip";   break;
    case CalibrateType::ChestWaistBase: type = "ChestWaistBase"; break;
    case CalibrateType::BaseLeftFront:  type = "BaseLeftFront";  break;
    case CalibrateType::BaseRightFront: type = "BaseRightFront"; break;
    case CalibrateType::BaseBackLeft:   type = "BaseBackLeft";   break;
    case CalibrateType::BaseBackRight:  type = "BaseBackRight";  break;
    case CalibrateType::BaseFrontBase:  type = "BaseFrontBase";  break;
    case CalibrateType::EyeBody:        type = "EyeBody";        break;
    case CalibrateType::BaseFrontBody:  type = "BaseFrontBody";  break;
    case CalibrateType::BaseFrontArm:   type = "BaseFrontArm";  break;
    }
    return type;
}

QString transformType2String(TransformType tt)
{
    QString type;
    switch (tt) {
    case TransformType::Eye2Head:            type = "Eye2Head";            break;
    case TransformType::Eye2ArmLeft:         type = "Eye2ArmLeft";         break;
    case TransformType::Eye2ArmRight:        type = "Eye2ArmRight";        break;
    case TransformType::Chest2Neck:          type = "Chest2Neck";          break;
    case TransformType::ArmLeftCamera2Grip:  type = "ArmLeftCamera2Grip";  break;
    case TransformType::ArmRightCamera2Grip: type = "ArmRightCamera2Grip"; break;
    case TransformType::Chest2ArmLeft:       type = "Chest2ArmLeft";       break;
    case TransformType::Chest2ArmRight:      type = "Chest2ArmRight";      break;
    case TransformType::Chest2WaistPitch:    type = "Chest2WaistPitch";    break;
    case TransformType::BaseFront2WaistLift: type = "BaseFront2WaistLift"; break;
    case TransformType::BaseLeft2BaseFront:  type = "BaseLeft2BaseFront";  break;
    case TransformType::BaseRight2BaseFront: type = "BaseRight2BaseFront"; break;
    case TransformType::BaseBack2BaseLeft:   type = "BaseBack2BaseLeft";   break;
    case TransformType::BaseBack2BaseRight:  type = "BaseBack2BaseRight";  break;
    case TransformType::BaseBack2BaseFront:  type = "BaseBack2BaseFront";  break;
    case TransformType::BaseFront2Base:      type = "BaseFront2Base";      break;
    case TransformType::ArmJoint2_2Joint1:   type = "ArmJoint2_2Joint1";   break;
    case TransformType::ArmJoint3_2Joint2:   type = "ArmJoint3_2Joint2";   break;
    case TransformType::Eye2ArmJoint3:       type = "Eye2ArmJoint3";       break;
    case TransformType::BaseFront2Body:      type = "BaseFront2Body";      break;
    case TransformType::BaseFront2Arm:       type = "BaseFront2Arm";       break;
    case TransformType::Body2Arm:            type = "Body2Arm";            break;
    }
    return type;
}

bool ensureDirExists(const QString &path)
{
    QDir dir(path);
    if (dir.exists()) return true;
    return dir.mkpath(".");
}

// 返回当前时间的毫秒时间戳（自 epoch 以来的毫秒数）
uint64_t getCurrentTimeWithMs()
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

QImage matToQImage(const cv::Mat& mat)
{
    // 8-bits unsigned, NO. OF CHANNELS=1
    if(mat.type()==CV_8UC1)
    {
        // Set the color table (used to translate colour indexes to qRgb values)
        QVector<QRgb> colorTable;
        for (int i=0; i<256; i++)
            colorTable.push_back(qRgb(i,i,i));
        // Copy input Mat
        const uchar *qImageBuffer = (const uchar*)mat.data;
        // Create QImage with same dimensions as input Mat
        QImage img(qImageBuffer, mat.cols, mat.rows, mat.step, QImage::Format_Indexed8);
        img.setColorTable(colorTable);
        return img;
    }
    // 8-bits unsigned, NO. OF CHANNELS=3
    else if(mat.type()==CV_8UC3)
    {
        // Copy input Mat
        const uchar *qImageBuffer = (const uchar*)mat.data;
        // Create QImage with same dimensions as input Mat
        QImage img(qImageBuffer, mat.cols, mat.rows, mat.step, QImage::Format_RGB888);
        return img.rgbSwapped();
    }
    else
    {
        qDebug() << "ERROR: Mat could not be converted to QImage.";
        return QImage();
    }
}
