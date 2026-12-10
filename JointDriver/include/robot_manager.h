#ifndef JOINT_DRIVER_ROBOT_MANAGER_H
#define JOINT_DRIVER_ROBOT_MANAGER_H

#include <unordered_map>

#include "robot.h"
#include "common/config.h"
#include "communication/bus_interface.h"

namespace joint_driver
{

class RobotManager
{
public:
    RobotManager() = default;
    ~RobotManager();

    RobotManager(const RobotManager&)            = delete;
    RobotManager& operator=(const RobotManager&) = delete;
    uint32_t init(const JointConfig& cfg);
    void close();

    // Motion
    uint32_t moveJ(const std::string& name, const JointVector& target, double vel = 0.2);
    uint32_t moveJ(const std::string& name, const Pose3D& target, double vel = 0.1);
    uint32_t moveL(const std::string& name, const Pose3D& target, double vel = 0.1);
    uint32_t stopMotion(const std::string& name);
    uint32_t speedL(const std::string& name, const JointVector& target);
    uint32_t speedJ(const std::string& name, const JointVector& target);

    // Get ablilities
    std::vector<std::string> robotNames() const;
    Robot* findRobot(const std::string& name) const;
    bool hasRobot(const std::string& name) const;
    bool hasCartesian(const std::string& name) const;
    int dof(const std::string& name) const;
    RobotModel model(const std::string& name) const;

    // Get data
    uint32_t getJoints(const std::string& name, JointVector& q, uint64_t* ts = nullptr) const;
    uint32_t getPose(const std::string& name, Pose3D& pose, uint64_t* ts = nullptr) const;
    uint32_t getAllJointsAndPoses(
        std::map<std::string, JointVector>& qs, std::map<std::string, Pose3D>& poses, uint64_t& ts
    ) const;
    // enabled: 0 - off, 1 - on, 2 - processing
    uint32_t getEnable(const std::string& name, int& enable) const;
    uint32_t getAllEnable(std::map<std::string, int>& enables) const;
    uint32_t getMoving(const std::string& name, bool& moving) const;
    uint32_t getAllMoving(std::map<std::string, bool>& movings) const;

    // State control
    uint32_t setPower(const std::string& name, const bool on);
    uint32_t zeroAxes(const std::string& name);

    void fillCommand(MotorCommand& cmd);

private:
    uint32_t pushAsyncCommand(const MotorCommand& cmd);

    JointConfig cfg_;

    // Core components
    std::unique_ptr<BusInterface> bus_;
    std::unordered_map<std::string, std::unique_ptr<Robot>> robots_;

    std::atomic<bool> running_;
    std::mutex async_cmd_mutex_;
};

} // namespace joint_driver

#endif