#ifndef PARAM_H
#define PARAM_H
#include <iostream>
#include <random>
#include <QImage>
#include <QString>
#include <QtCore>
#include <QSettings>
#include <opencv2/opencv.hpp>
#include <spdlog/fmt/ostr.h> // format QString
#include <spdlog/fmt/fmt.h>
#include <yaml-cpp/yaml.h>
#include "custom_log.h"
#include "pose3d.h"
#include "rediswrapper.h"
#include "BerxelHawkContext.h"
#include "BerxelHawkDevice.h"
#include "BerxelHawkFrame.h"
#include "BerxelHawkDefines.h"
#include "BerxelCommonFunc.h"

// 实际的标定方式
enum CalibrateType {
    EyeNeckChest   = 0,  // 1.眼颈胸
    EyeChest       = 1,  // 4.眼胸
    EyeArmLeft     = 2,  // 2.1.1眼左臂
    EyeArmRight    = 3,  // 2.1.1眼右臂
    ChestArmLeft   = 4,  // 2.1.2胸左臂
    ChestArmRight  = 5,  // 2.1.2胸右臂
    ArmLeftGrip    = 6,  // 2.2左臂相机
    ArmRightGrip   = 7,  // 2.2右臂相机
    ChestWaistBase = 8,  // 1.胸腰底盘
    BaseLeftFront  = 9,  // 3.底盘左前
    BaseRightFront = 10, // 3.底盘右前
    BaseBackLeft   = 11, // 3.底盘后左
    BaseBackRight  = 12, // 3.底盘后右
    BaseFrontBase  = 13, // 5.底盘前中
    EyeBody        = 14, // 6.复合眼躯干
    BaseFrontBody  = 15, // 7.复合前躯干(基于6.复合眼躯干)
    BaseFrontArm   = 16, // 2.1.3复合前臂(6轴)
    BodyArm        = 17, // 8.复合躯干臂(基于7.复合前躯干和2.1.3复合前臂(6轴))
};

// 存储的标定结果
enum TransformType {
    Eye2Head            = 0,  // 眼部相机到头部
    Chest2Neck          = 1,  // 脖子到胸部相机
    Eye2ArmLeft         = 2,  // 眼部到左臂
    Eye2ArmRight        = 3,  // 眼部到右臂
    Chest2ArmLeft       = 4,  // 胸部相机到左臂
    Chest2ArmRight      = 5,  // 胸部相机到右臂
    ArmLeftCamera2Grip  = 6,  // 左臂相机到手爪
    ArmRightCamera2Grip = 7,  // 右臂相机到手爪
    Chest2WaistPitch    = 8,  // 胸部相机到腰部末端
    BaseFront2WaistLift = 9,  // 底盘前相机到腰部基座
//    Chest2WaistEnd      = 8,  // 胸部相机到腰部末端
//    BaseFront2WaistBase = 9,  // 底盘前相机到腰部基座
    BaseLeft2BaseFront  = 10, // 底盘左相机到底盘前相机
    BaseRight2BaseFront = 11, // 底盘右相机到底盘前相机
    BaseBack2BaseLeft   = 12, // 底盘后相机到底盘左相机
    BaseBack2BaseRight  = 13, // 底盘后相机到底盘右相机
    BaseBack2BaseFront  = 14, // 底盘后相机到底盘前相机
    BaseFront2Base      = 15, // 底盘前相机到底盘
    ArmJoint2_2Joint1   = 16, // 电机2到电机1(复合)
    ArmJoint3_2Joint2   = 17, // 电机3到电机2(复合)
    Eye2ArmJoint3       = 18, // 眼部相机到电机3(复合)
    BaseFront2Body      = 19, // 底盘前相机到躯干
    BaseFront2Arm       = 20, // 底盘前相机到6轴臂
    Body2Arm            = 21, // 躯干到6轴臂
};

// 相机配置结构
struct CameraConfig
{
    QString name, id, type;
    bool use_param_from_file = true;
};

struct ImageData
{
    cv::Mat img;
    QString name, type;
    int width, height;
};

class TagPose {
public:
    int id;
    Pose3D pose;
    Eigen::Vector3d points[4];
    TagPose(){}
    TagPose(int ind, Pose3D p, double size) : id(ind), pose(p)
    {
        double hw = size / 2;
        Eigen::Vector3d p0(-hw, -hw, 0);
        Eigen::Vector3d p1( hw, -hw, 0);
        Eigen::Vector3d p2( hw,  hw, 0);
        Eigen::Vector3d p3(-hw,  hw, 0);
        points[0] = pose.transformPoint(p0);
        points[1] = pose.transformPoint(p1);
        points[2] = pose.transformPoint(p2);
        points[3] = pose.transformPoint(p3);
    }
};

/********** basic  information **********/
extern bool g_fold_version;
extern std::atomic<bool> g_stop_flag;
extern QString g_version, g_path;

/********** camera information **********/
// berxel
extern QMutex  g_berxel_lock;
extern berxel::BerxelHawkContext* g_berxel_context;
// angstrong
extern QString g_angstrong_config;
extern std::map<QString, ImageData> g_cam_imgs;
extern std::map<QString, QJsonObject> g_cam_params;
extern QMutex g_cam_lock;

/*********** arm information ************/
extern std::vector<std::vector<double>> g_arm_l_joints, g_arm_r_joints;
extern std::string g_arm_ip;
extern std::atomic<int> g_arm_win_choice;
extern std::atomic<bool> g_arm_drag_done;

/******** calibrate information *********/
extern float g_fold_calf, g_fold_thigh;
extern CalibrateType g_cal_type;
extern QString g_cal_tags_map;
extern std::atomic<bool> g_cal_start, g_cal_capture;
extern bool g_cal_show_img, g_cal_online;
extern float g_cal_waist_x_max, g_cal_waist_x_min;
extern float g_cal_waist_z_max, g_cal_waist_z_min;
extern float g_cal_waist_p_max, g_cal_waist_p_min;
extern float g_cal_head_p_max,  g_cal_head_p_min;
extern float g_cal_head_y_max,  g_cal_head_y_min;
extern Pose3D g_front2base, g_front2body, g_front2arm;
extern std::vector<Pose3D> g_eye2joints;

/********** redis information ***********/
extern std::string g_redis_body_addr, g_redis_body_pw;
extern int g_redis_body_port;

/*********** log  information ***********/
extern std::shared_ptr<spdlog::logger> g_logger;

void saveBasicYaml();
bool saveImgWithQfile(cv::Mat &img, QString &path);
void saveCalibrateYaml(Pose3D &pose, TransformType tt);
bool loadCalibrations(Pose3D &pose, TransformType tt);
bool saveJson(QJsonObject &obj, QString &path);
bool loadJson(const QString &path, QJsonObject &obj);
std::vector<std::string> splitString(const std::string& str, const char c=' ');
QString calibrateType2String(CalibrateType ct);
QString transformType2String(TransformType tt);
bool ensureDirExists(const QString &path);
uint64_t getCurrentTimeWithMs();
QImage matToQImage(const cv::Mat&);

inline void sleepFun(int msec)
{
    QTime dieTime = QTime::currentTime().addMSecs(msec);
    while(QTime::currentTime() < dieTime)
        QCoreApplication::processEvents(QEventLoop::AllEvents, 100);
}

inline std::ostream& operator<<(std::ostream& os, const QString& qstr)
{
    return os << qstr.toStdString();
}

template<typename T>
T getYamlValue(const YAML::Node& node, const std::string& key, const T& default_value)
{
    if(node[key] && node[key].IsScalar())
    {
        try {
            return node[key].as<T>();
        } catch(...) {
            return default_value;
        }
    }
    return default_value;
}

template<typename _Tp>
Eigen::Matrix<_Tp, Eigen::Dynamic, Eigen::Dynamic> cvMatToEigen(const cv::Mat& mat)
{
    CV_Assert(mat.depth() == cv::DataType<_Tp>::type);

    Eigen::Matrix<_Tp, Eigen::Dynamic, Eigen::Dynamic> eigenMat(mat.rows, mat.cols);
    for (int i = 0; i < mat.rows; ++i) {
        for (int j = 0; j < mat.cols; ++j) {
            eigenMat(i, j) = *mat.ptr<_Tp>(i, j);
        }
    }
    return eigenMat;
}

template<typename _Tp>
cv::Mat eigenToCvMat(const Eigen::Matrix<_Tp, Eigen::Dynamic, Eigen::Dynamic>& eigenMat)
{
    int rows = eigenMat.rows();
    int cols = eigenMat.cols();
    cv::Mat mat(rows, cols, cv::DataType<_Tp>::type);

    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            mat.at<_Tp>(i, j) = eigenMat(i, j);
        }
    }
    return mat;
}
#endif // PARAM_H
