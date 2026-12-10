#ifndef JOINT_DRIVER_COMMON_CONFIG_H
#define JOINT_DRIVER_COMMON_CONFIG_H

#include <string>
#include <vector>
#include <map>

#include "common/types.h"
#include "common/error.h"
#include "utils/logger.h"

namespace joint_driver
{

struct DHParams
{
    std::vector<double> a;     // Link length (meters)
    std::vector<double> alpha; // Link twist (radians)
    std::vector<double> d;     // Link offset (meters)
    std::vector<double> theta; // Joint offset (radians)

    bool isValid() const noexcept
    { return a.size() == alpha.size() && a.size() == d.size() && a.size() == theta.size(); }
    std::string buildError() const
    {
        return "  DH parameters sizes mismatch: a=" + std::to_string(a.size()) +
               ", alpha=" + std::to_string(alpha.size()) + ", d=" + std::to_string(d.size()) +
               ", theta=" + std::to_string(theta.size()) + "\n";
    }
    size_t size() const { return a.size(); }
    bool empty() const { return a.empty(); }
};

struct RobotConfig
{
    std::string name;
    RobotModel model;
    uint dof;
    bool use_cartesian;
    DHParams dh;

    // Joint motor indexes
    std::vector<uint> joints_motor;
    // Joint limits
    JointVector min_joints, max_joints;                 // rad
    std::vector<double> max_vels_joint, max_accs_joint; // rad/s, rad/s^2
    // Cartesian limits: x,y,z or rx,ry,rz
    std::vector<double> max_vels_pose, max_accs_pose; // m/s, m/s^2 || rad/s, rad/s^2
    // Home joints
    JointVector home_joints; // rad

    /** Bus interface **/
    // Motor types
    std::vector<MotorType> motors_type;
    // Encoder resolutions, reduction ratios and joint directions
    std::vector<int> encoder_resolutions, reduction_ratios, joints_direction;
    // Joint offsets
    JointVector joints_offset; // rad

    bool isValid() const;
    std::string buildError() const;
};

struct EtherCATConfig
{
    int64_t cycle_time_ns = 4000000; // 4ms = 250Hz
    int64_t shift_time_ns = 0;

    int master_index          = 0;
    int rt_priority           = 90;
    int rt_affinity           = 1;
    int trajectory_queue_size = 4096;
    std::string eni_file;
};

struct CANConfig
{
    int device_index  = 0;
    int can_index     = 0;
    int cycle_time_ns = 2000000;            // 2ms = 500Hz
    std::map<int, uint32_t> joint_to_motor; // joint index -> CAN ID
};

struct SimConfig
{
    uint dof;
    int64_t cycle_time_ns = 4000000; // 4ms = 250Hz
    bool use_cur_joint    = false;
    JointVector cur_joint;
    // Simulation-specific parameters
};

struct CommConfig
{
    enum class Type
    {
        EtherCAT,
        CAN,
        Sim
    } type = Type::EtherCAT;

    EtherCATConfig ethercat;
    CANConfig can;
    SimConfig sim;
};

struct JointConfig
{
    std::vector<RobotConfig> robots;
    uint axis_count = 0, axis_max_ind = 0;

    // Communication
    CommConfig comm;

    // Load configuration from YAML file
    static bool fromYAML(const std::string& path, JointConfig& config);

    bool isValid() const;
    std::string print() const;
};

} // namespace joint_driver

#endif // JOINT_DRIVER_COMMON_CONFIG_H