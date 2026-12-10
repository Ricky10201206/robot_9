#ifndef JOINT_DRIVER_COMMON_TYPES_H
#define JOINT_DRIVER_COMMON_TYPES_H

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>
#include <string>
#include <fstream>
#include <iomanip>
#include <chrono>
#include "utils/pose3d.h"

namespace joint_driver
{

// Constants
constexpr double DEG2RAD = M_PI / 180.0;
constexpr double RAD2DEG = 180.0 / M_PI;
constexpr uint MAX_AXES  = 14;

enum class RobotModel : uint8_t
{
    UNKNOWN = 0,
    JOINT   = 1,
    BODY_3  = 2,
    BODY_4  = 3,
    HEAD    = 4,
    ARM_6   = 5,
    ARM_7   = 6,
    ARM_14  = 7,
};
struct ModelEntry
{
    RobotModel model;
    std::string name;
};
inline const std::array<ModelEntry, 7> robot_model_table = {{
    {RobotModel::JOINT, "JOINT"},
    {RobotModel::BODY_3, "BODY_3"},
    {RobotModel::BODY_4, "BODY_4"},
    {RobotModel::HEAD, "HEAD"},
    {RobotModel::ARM_6, "ARM_6"},
    {RobotModel::ARM_7, "ARM_7"},
    {RobotModel::ARM_14, "ARM_14"},
}};
inline bool parseRobotModel(const std::string& s, RobotModel& out)
{
    for (const auto& e : robot_model_table)
        if (s == e.name)
        {
            out = e.model;
            return true;
        }
    return false;
}
inline std::string toString(RobotModel m)
{
    for (const auto& e : robot_model_table)
        if (m == e.model) return e.name;
    return "UNKNOWN";
}

enum class MotionState
{
    IDLE,
    MOVEJ,
    MOVEL,
    SPEEDL,
    SPEEDJ
};
inline std::string toString(MotionState state)
{
    switch (state)
    {
        case MotionState::IDLE:
            return "IDLE";
        case MotionState::MOVEJ:
            return "MOVEJ";
        case MotionState::MOVEL:
            return "MOVEL";
        case MotionState::SPEEDL:
            return "SPEEDL";
        case MotionState::SPEEDJ:
            return "SPEEDJ";
        default:
            return "UNKNOWN";
    }
}

struct JointSnapshot
{
    std::array<int32_t, MAX_AXES> raws;    // 轴编码器值
    std::array<double, MAX_AXES> joints;   // 关节角度(rad)
    std::array<double, MAX_AXES> velocity; // 关节速度(rad/s)
    std::array<bool, MAX_AXES> enabled;    // 是否使能
    std::array<bool, MAX_AXES> moving;     // 各轴运动状态
    uint64_t ts;                           // 纳秒时间戳
    JointSnapshot()
    {
        joints.fill(0.0);
        velocity.fill(0.0);
        enabled.fill(false);
        moving.fill(false);
        ts = 0;
    }
};
// Motor command for bus communation
struct MotorCommand
{
    enum Type
    {
        UNKNOWN,
        POWER_ON,
        POWER_OFF,
        MOVE,
        STOP,
        STOP_ES
    } type;
    std::array<double, MAX_AXES> joints; // 最多MAX_AXES轴
    std::array<bool, MAX_AXES> mask;
};
inline std::string toString(MotorCommand::Type t)
{
    switch (t)
    {
        case MotorCommand::POWER_ON:
            return "POWER_ON";
        case MotorCommand::POWER_OFF:
            return "POWER_OFF";
        case MotorCommand::MOVE:
            return "MOVE";
        case MotorCommand::STOP:
            return "STOP";
        case MotorCommand::STOP_ES:
            return "STOP_ES";
        default:
            return "UNKNOWN";
    }
}

enum class MotorType : uint8_t
{
    UNKNOWN = 0,
    HUAYAN  = 1,
    YIYOU   = 2,
    TAIHU   = 3,
    LVDI    = 4,
};
struct MotorEntry
{
    MotorType type;
    std::string name;
};
inline const std::array<MotorEntry, 4> motor_type_table = {{
    {MotorType::HUAYAN, "HUAYAN"},
    {MotorType::YIYOU, "YIYOU"},
    {MotorType::TAIHU, "TAIHU"},
    {MotorType::LVDI, "LVDI"},
}};
inline bool parseMotorType(const std::string& s, MotorType& out)
{
    for (const auto& e : motor_type_table)
        if (s == e.name)
        {
            out = e.type;
            return true;
        }
    return false;
}
inline std::string toString(MotorType t)
{
    for (const auto& e : motor_type_table)
        if (t == e.type) return e.name;
    return "UNKNOWN";
}

// Basic type aliases
using Vector3d    = Eigen::Vector3d;
using Vector6d    = Eigen::Matrix<double, 6, 1>;
using JointVector = Eigen::VectorXd;
using Matrix3d    = Eigen::Matrix3d;
using Matrix4d    = Eigen::Matrix4d;
using Quaternion  = Eigen::Quaterniond;
using PoseVel     = Eigen::Matrix<double, 6, 1>;

// Helper functions
inline Vector3d rad2deg(const Vector3d& rad) { return rad * RAD2DEG; }
inline Vector3d deg2rad(const Vector3d& deg) { return deg * DEG2RAD; }
inline JointVector rad2deg(const JointVector& rad) { return rad * RAD2DEG; }
inline JointVector deg2rad(const JointVector& deg) { return deg * DEG2RAD; }
inline int64_t nowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
inline std::string tsNsToStr(uint64_t ts_ns)
{
    uint64_t seconds     = ts_ns / 1000000000ULL;
    uint64_t nanoseconds = ts_ns % 1000000000ULL;

    time_t time_seconds = static_cast<time_t>(seconds);
    std::tm tm{};
    localtime_r(&time_seconds, &tm);

    char buffer[50];
    strftime(buffer, sizeof(buffer), "%Y.%m.%d %H:%M:%S", &tm);

    int milliseconds = static_cast<int>(nanoseconds / 1000000);

    std::ostringstream ss;
    ss << buffer << "." << std::setw(3) << std::setfill('0') << milliseconds;
    return ss.str();
}

template <typename T> inline std::string formatVector(const std::vector<T>& v, int idx = -1, int precision = -1)
{
    std::stringstream ss;
    if (idx >= 0) ss << "[" << idx << "] ";
    ss << "[";
    for (size_t i = 0; i < v.size(); ++i)
    {
        if (precision >= 0) ss << std::fixed << std::setprecision(precision) << v[i];
        else ss << v[i];
        ss << (i == v.size() - 1 ? "]" : ", ");
    }
    return ss.str();
}
inline std::string formatJoint(const std::array<double, MAX_AXES>& j, int idx = -1)
{
    std::stringstream ss;
    if (idx >= 0) ss << "[" << idx << "] ";
    ss << "[";
    for (uint i = 0; i < j.size(); ++i)
        ss << std::fixed << std::setprecision(2) << j[i] * RAD2DEG << (i == j.size() - 1 ? "]" : ", ");
    return ss.str();
}
inline std::string formatJoint(const JointVector& j, int idx = -1)
{
    std::stringstream ss;
    if (idx >= 0) ss << "[" << idx << "] ";
    ss << "[";
    for (uint i = 0; i < j.size(); ++i)
        ss << std::fixed << std::setprecision(2) << j(i) * RAD2DEG << (i == j.size() - 1 ? "]" : ", ");
    return ss.str();
}
inline std::string formatPose(const Pose3D& p, int idx = -1)
{
    std::stringstream ss;
    if (idx >= 0) ss << "[" << idx << "] ";
    ss << "[";
    ss << std::fixed << std::setprecision(3) << p.x() << ", " << p.y() << ", " << p.z() << ", ";
    ss << std::fixed << std::setprecision(1) << p.rz() * RAD2DEG << ", " << p.ry() * RAD2DEG << ", " << p.rx() * RAD2DEG
       << "]";
    return ss.str();
}
inline std::string formatPose(const JointVector& p, int idx = -1)
{
    std::stringstream ss;
    if (idx >= 0) ss << "[" << idx << "] ";
    ss << "[";
    ss << std::fixed << std::setprecision(3) << p(0) << ", " << p(1) << ", " << p(2) << ", ";
    ss << std::fixed << std::setprecision(1) << p(3) * RAD2DEG << ", " << p(4) * RAD2DEG << ", " << p(5) * RAD2DEG
       << "]";
    return ss.str();
}

} // namespace joint_driver

#endif // JOINT_DRIVER_COMMON_TYPES_H