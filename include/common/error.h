#ifndef JOINT_DRIVER_COMMON_ERROR_H
#define JOINT_DRIVER_COMMON_ERROR_H

#include <cstdint>

namespace joint_driver
{

// ==================== 错误码构成 ====================
// 32位错误码: [31:24] 模块 | [23:16] 等级 | [15:0] 具体错误码
// ===================================================

// 模块
enum class Module : uint16_t
{
    SUCCESS    = 0,
    COMM       = 1,
    BUS        = 2,
    MOTION     = 3,
    KINEMATICS = 4,
    CONFIG     = 5,
    ROBOT      = 6,
};

// 错误等级
enum class Level : uint8_t
{
    INFO  = 0,
    WARN  = 1,
    ERROR = 2,
    FATAL = 3,
};

// 构造错误码
constexpr uint32_t makeError(Module m, Level l, uint16_t code)
{ return (static_cast<uint32_t>(m) << 24) | (static_cast<uint32_t>(l) << 16) | (code & 0xFFFF); }

// ==================== 成功 ====================
constexpr uint32_t SUCCESS = makeError(Module::SUCCESS, Level::INFO, 0);

// ==================== 通信错误 ====================
constexpr uint32_t ERR_COMM_TIMEOUT          = makeError(Module::COMM, Level::ERROR, 1);
constexpr uint32_t ERR_COMM_CRC              = makeError(Module::COMM, Level::ERROR, 2);
constexpr uint32_t ERR_COMM_DEVICE_NOT_FOUND = makeError(Module::COMM, Level::ERROR, 3);

// ==================== 总线错误 ====================
constexpr uint32_t ERR_BUS_OPEN_FAIL    = makeError(Module::BUS, Level::ERROR, 1);
constexpr uint32_t ERR_BUS_NOT_OPEN     = makeError(Module::BUS, Level::ERROR, 2);
constexpr uint32_t ERR_BUS_INIT_FAIL    = makeError(Module::BUS, Level::ERROR, 3);
constexpr uint32_t ERR_BUS_START_FAIL   = makeError(Module::BUS, Level::ERROR, 4);
constexpr uint32_t ERR_BUS_SEND_FAIL    = makeError(Module::BUS, Level::ERROR, 5);
constexpr uint32_t ERR_BUS_RECEIVE_FAIL = makeError(Module::BUS, Level::ERROR, 6);
constexpr uint32_t ERR_BUS_DATA_ERROR   = makeError(Module::BUS, Level::ERROR, 6);
constexpr uint32_t ERR_BUS_QUEUE_FULL   = makeError(Module::BUS, Level::ERROR, 7);

// ==================== 运动错误 ====================
constexpr uint32_t ERR_MOTION_EMPTY_TRAJ   = makeError(Module::MOTION, Level::ERROR, 1);
constexpr uint32_t ERR_MOTION_DATA_INVALID = makeError(Module::MOTION, Level::ERROR, 2);
constexpr uint32_t ERR_MOTION_TIMEOUT      = makeError(Module::MOTION, Level::ERROR, 3);
constexpr uint32_t ERR_MOTION_JOINT_LIMIT  = makeError(Module::MOTION, Level::ERROR, 4);
constexpr uint32_t ERR_MOTION_QUEUE_FULL   = makeError(Module::MOTION, Level::ERROR, 5);
constexpr uint32_t ERR_MOTION_UNSUPPORT    = makeError(Module::MOTION, Level::ERROR, 6);
constexpr uint32_t ERR_MOTION_BUSY         = makeError(Module::MOTION, Level::ERROR, 7);
constexpr uint32_t ERR_MOTION_NOT_STARTED  = makeError(Module::MOTION, Level::ERROR, 8);
constexpr uint32_t ERR_MOTION_FAILED       = makeError(Module::MOTION, Level::ERROR, 9);

// ==================== 运动学错误 ===================
constexpr uint32_t ERR_KINEMATICS_SINGULARITY   = makeError(Module::KINEMATICS, Level::ERROR, 1);
constexpr uint32_t ERR_KINEMATICS_NO_SOLUTION   = makeError(Module::KINEMATICS, Level::ERROR, 2);
constexpr uint32_t ERR_KINEMATICS_INVALID_INPUT = makeError(Module::KINEMATICS, Level::ERROR, 3);
constexpr uint32_t ERR_KINEMATICS_UNSUPPORT     = makeError(Module::KINEMATICS, Level::ERROR, 4);

// ==================== 配置错误 ====================
constexpr uint32_t ERR_CONFIG_FILE_NOT_FOUND   = makeError(Module::CONFIG, Level::ERROR, 1);
constexpr uint32_t ERR_CONFIG_PARSE_FAILED     = makeError(Module::CONFIG, Level::ERROR, 2);
constexpr uint32_t ERR_CONFIG_INVALID          = makeError(Module::CONFIG, Level::ERROR, 3);
constexpr uint32_t ERR_CONFIG_INVALID_MOTOR_ID = makeError(Module::CONFIG, Level::ERROR, 4);

// ==================== 机器人错误 ===================
constexpr uint32_t ERR_ROBOT_NOT_FOUND = makeError(Module::CONFIG, Level::ERROR, 1);

// ==================== 错误描述 ====================
inline const char* getErrorDesc(uint32_t code)
{
    switch (code)
    {
        case SUCCESS:
            return "Success";
        case ERR_COMM_TIMEOUT:
            return "Communication timeout";
        case ERR_COMM_CRC:
            return "CRC check failed";
        case ERR_COMM_DEVICE_NOT_FOUND:
            return "Device not found";
        case ERR_BUS_OPEN_FAIL:
            return "Bus open failed";
        case ERR_BUS_NOT_OPEN:
            return "Bus not open";
        case ERR_BUS_INIT_FAIL:
            return "Bus init failed";
        case ERR_BUS_START_FAIL:
            return "Bus start failed";
        case ERR_BUS_SEND_FAIL:
            return "Bus send failed";
        case ERR_BUS_RECEIVE_FAIL:
            return "Bus receive failed";
        case ERR_MOTION_EMPTY_TRAJ:
            return "Empty trajectory";
        case ERR_MOTION_DATA_INVALID:
            return "Invalid motion data";
        case ERR_MOTION_TIMEOUT:
            return "Motion timeout";
        case ERR_MOTION_JOINT_LIMIT:
            return "Joint limit violation";
        case ERR_MOTION_QUEUE_FULL:
            return "Trajectory queue full";
        case ERR_KINEMATICS_SINGULARITY:
            return "Singularity detected";
        case ERR_KINEMATICS_NO_SOLUTION:
            return "No IK solution found";
        case ERR_KINEMATICS_INVALID_INPUT:
            return "Invalid kinematics input";
        case ERR_CONFIG_FILE_NOT_FOUND:
            return "Config file not found";
        case ERR_CONFIG_PARSE_FAILED:
            return "Config parse failed";
        case ERR_CONFIG_INVALID:
            return "Invalid config";
        default:
            return "Unknown error";
    }
}

} // namespace joint_driver

#endif // JOINT_DRIVER_COMMON_ERROR_H