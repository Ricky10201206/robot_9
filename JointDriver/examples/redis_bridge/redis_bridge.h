#ifndef REDIS_BRIDGE_H
#define REDIS_BRIDGE_H

#include <memory>
#include <atomic>
#include <thread>

#include "joint_driver.h"
#include "rediswrapper.h"
#include "command_parser.h"

struct RobotInfo
{
    std::string name;
    int dof;
    bool has_cartesian, old_redis, is_running;
    std::atomic<bool> enable, moving, ready;
    // std::string key_control, key_estop, key_res, key_status;
    std::string key_base, key_move, key_cancel, key_status;
    std::string cur_key, pending_key;
    std::atomic<bool> preempting;

    Command cmd, pending_cmd;
    ActionType cur_action = ActionType::UNKNOWN;
    joint_driver::JointVector tar_pose_vel, tar_q_vel;
    joint_driver::JointVector cur_q, tar_q;
    joint_driver::Pose3D cur_pose, tar_pose;
    mutable std::mutex tar_q_mtx, tar_p_mtx, cmd_mtx;
};

class RedisBridge
{
public:
    RedisBridge(std::shared_ptr<joint_driver::RobotManager>& mgr, std::shared_ptr<RedisWrapper>& redis);
    ~RedisBridge();

    void run();
    void stop();
    void startSubscription();
    void stopSubscription();

private:
    void processCommand(const std::string& key, const json& msg);
    void dispatch(RobotInfo& robot);
    void publishResult(const std::string name, const int result, const std::string& msg = "");
    void publishResultFor(
        const std::string& name, const std::string& key, const Command& cmd, int result, const std::string& msg = ""
    );
    void publishStatus();

    void handleZeroAxes(RobotInfo& robot);
    void handlePowerOn(RobotInfo& robot);
    void handlePowerOff(RobotInfo& robot);
    void handleClearFault(RobotInfo& robot);
    void handleMoveJ(RobotInfo& robot);
    void handleMoveL(RobotInfo& robot);
    void handleSpeedJ(RobotInfo& robot);
    void handleSpeedL(RobotInfo& robot);
    void handlePTP(RobotInfo& robot);
    void handleStop(RobotInfo& robot);

    bool isMotionDone(const RobotInfo& robot);
    bool key2Name(const std::string& key, std::string& name);

    std::shared_ptr<joint_driver::RobotManager> mgr_;
    std::shared_ptr<RedisWrapper> redis_;

    std::unordered_map<std::string, std::unique_ptr<RobotInfo>> robots_;

    std::atomic<bool> running_{true};
};

#endif // REDIS_BRIDGE_H