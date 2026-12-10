#include "redis_bridge.h"
#include "utils/logger.h"

#include <chrono>
#include <thread>

RedisBridge::RedisBridge(std::shared_ptr<joint_driver::RobotManager>& mgr, std::shared_ptr<RedisWrapper>& redis)
    : mgr_(mgr), redis_(redis)
{
    if (mgr_)
    {
        std::string names;
        auto rob_names = mgr_->robotNames();
        for (uint i = 0; i < rob_names.size(); ++i)
        {
            auto& name          = rob_names[i];
            auto info           = std::make_unique<RobotInfo>();
            info->name          = name;
            info->dof           = mgr_->dof(name);
            info->has_cartesian = mgr_->hasCartesian(name);
            info->key_base      = name + "_base";
            info->key_move      = name + "_move";
            info->key_cancel    = name + "_cancel";
            info->key_status    = name + "_status";

            info->enable.store(false);
            info->moving.store(false);
            info->ready.store(false);

            robots_[name] = std::move(info);
            names += (name + (i == rob_names.size() - 1 ? "" : ", "));
        }

        JOINT_LOG_INFO("[redis] Get robot names: {}", names);
    }
}

RedisBridge::~RedisBridge() { stop(); }

void RedisBridge::run()
{
    JOINT_LOG_INFO("[redis] Starting Redis bridge ...");
    running_.store(true);

    bool first_flag = true;
    // 100Hz
    while (running_.load())
    {
        auto start = std::chrono::steady_clock::now();
        publishStatus();
        for (auto& [name, robot] : robots_)
        {
            if (robot->preempting.load())
            {
                bool moving = false;
                if (mgr_->getMoving(name, moving) == joint_driver::SUCCESS && moving == false)
                {
                    std::lock_guard<std::mutex> lk(robot->cmd_mtx);
                    robot->preempting.store(false);
                    robot->cur_key = robot->pending_key;
                    robot->cmd     = robot->pending_cmd;
                    dispatch(*robot);
                    JOINT_LOG_INFO("[redis] [{}] Preempt deceleration done, start new", name);
                }
            }
            if (robot->cmd.is_running)
            {
                if (robot->cmd.action == ActionType::STOP ||
                    (robot->cmd.action >= ActionType::MOVE_J_ABS && robot->cmd.action <= ActionType::PTP))
                {
                    if (isMotionDone(*robot)) publishResult(name, 0);
                    // bool moving;
                    // if (mgr_->getMoving(name, moving) == joint_driver::SUCCESS && moving == false) publishResult(0);
                }
            }
        }

        auto end  = std::chrono::steady_clock::now();
        auto time = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
        // int64_t sleep_time_us = 50000 - time;
        int64_t sleep_time_us = 10000 - time;
        if (sleep_time_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(sleep_time_us));
        if (mgr_ && first_flag)
        {
            for (auto& [name, _] : robots_) mgr_->setPower(name, true);
            first_flag = false;
        }
    }

    JOINT_LOG_INFO("Redis bridge finished.");
}

void RedisBridge::stop()
{
    if (!running_.load()) return;

    stopSubscription();
    running_.store(false);
}

void RedisBridge::startSubscription()
{
    std::vector<std::string> channels;
    for (auto& [name, robot] : robots_)
    {
        json js;
        js["action"] = 1;
        js["taskID"] = -1;
        js["armID"]  = 3;
        redis_->SetJson(robot->key_base, js);
        JOINT_LOG_INFO("[redis] [{}] Init '{}' channel.", name, robot->key_base);

        js["action"] = -30;
        redis_->SetJson(robot->key_cancel, js);
        JOINT_LOG_INFO("[redis] [{}] Init '{}' channel.", name, robot->key_cancel);

        js["action"] = 20;
        json params, joints = json::array();
        for (size_t i = 0; i < robot->dof; ++i) joints.push_back(0.0);
        params["joint"] = joints;
        params["speed"] = 0.1;
        js["params"]    = params;
        redis_->SetJson(robot->key_move, js);
        JOINT_LOG_INFO("[redis] [{}] Init '{}' channel.", name, robot->key_move);

        channels.push_back(robot->key_base);
        channels.push_back(robot->key_move);
        channels.push_back(robot->key_cancel);
        JOINT_LOG_INFO(
            "[redis] [{}] Subscribe to {}, {} and {}", name, robot->key_base, robot->key_move, robot->key_cancel
        );
    }

    redis_->subscribeKeySpaces(
        channels,
        [this](const std::string& key, const std::string& value)
        {
            try
            {
                json j = json::parse(value);
                processCommand(key, j);
            }
            catch (const std::exception& e)
            {
                JOINT_LOG_WARN("[redis] Parse {} failed: {}", key, e.what());
            }
        }
    );
}

void RedisBridge::stopSubscription()
{
    if (!running_.load()) return;

    redis_->unsubscribe();
    JOINT_LOG_INFO("[redis] Unsubscribed");
}

void RedisBridge::processCommand(const std::string& key, const json& msg)
{
    std::string name;
    if (!key2Name(key, name))
    {
        JOINT_LOG_ERROR("[redis] Unknown key: {}", key);
        return;
    }
    auto it = robots_.find(name);
    if (it == robots_.end())
    {
        JOINT_LOG_ERROR("[redis] Unknown robot: {}", name);
        return;
    }
    auto& robot = it->second;
    // robot->cur_key = key;

    try
    {
        // int ret = parseCommand(msg, robot->cmd);
        // if (ret != 0)
        // {
        //     if (ret == -1) publishResult(name, -3, "Invalid command");
        //     return;
        // }
        // JOINT_LOG_INFO("[redis] [{}] Receive task: {}", name, msg.dump());
        // if (robot->cmd.action >= ActionType::MOVE_J_ABS && robot->cmd.action <= ActionType::SPEED_L)
        // {
        //     if (robot->cmd.is_running && robot->cmd.action >= ActionType::MOVE_J_ABS &&
        //         robot->cmd.action <= ActionType::PTP)
        //     {
        //     }
        //     if (robot->cmd.is_running)
        //     {
        //         JOINT_LOG_WARN(
        //             "[redis] [{}] Received command while another command is running: {}!", name,
        //             toString(robot->cmd.action)
        //         );
        //         publishResult(name, -2, "Another command is running");
        //         return;
        //     }
        //     if (!robot->ready.load())
        //     {
        //         JOINT_LOG_WARN("[redis] [{}] Received command while robot not ready!", name);
        //         publishResult(name, -2, " Not ready");
        //         return;
        //     }
        // }

        Command new_cmd;
        int ret = parseCommand(msg, new_cmd);
        if (ret != 0)
        {
            if (ret == -1) publishResultFor(name, key, new_cmd, -3, "Invalid command");
            return;
        }

        bool new_is_motion = (new_cmd.action >= ActionType::MOVE_J_ABS && new_cmd.action <= ActionType::SPEED_L);
        if (new_is_motion && !robot->ready.load())
        {
            JOINT_LOG_WARN("[redis] [{}] Received command while robot is not ready!", name);
            publishResultFor(name, key, new_cmd, -2, "Robot not ready");
            return;
        }

        std::lock_guard<std::mutex> lk(robot->cmd_mtx);
        bool old_is_running = robot->cmd.is_running;
        bool waiting        = robot->preempting.load();
        if (new_is_motion && (old_is_running || waiting))
        {
            if (old_is_running)
            {
                if (mgr_->stopMotion(name) != joint_driver::SUCCESS)
                    JOINT_LOG_WARN("[redis] [{}] Preempt stopMotion failed", name);
                publishResult(name, -4, "Preempted by new command");
            }
            else JOINT_LOG_INFO("[redis] [{}] Update pending during deceleration", name);

            robot->pending_cmd = new_cmd;
            robot->pending_key = key;
            robot->preempting.store(true);
            JOINT_LOG_INFO("[redis] [{}] Preempt queued, decelerating...", name);
            return;
        }
        if (!new_is_motion && waiting) JOINT_LOG_INFO("[redis] [{}] Non-motion cmd during deceleration", name);

        robot->cmd     = new_cmd;
        robot->cur_key = key;
        dispatch(*robot);

        // robot->cmd.is_running = true;
        // robot->cur_action     = robot->cmd.action;
        // switch (robot->cmd.action)
        // {
        //     case ActionType::ZERO_AXES:
        //         handleZeroAxes(name);
        //         break;
        //     case ActionType::LINK:
        //         JOINT_LOG_WARN("[redis] [{}] Link useless!", name);
        //         break;
        //     case ActionType::POWER_ON:
        //         handlePowerOn(name);
        //         break;
        //     case ActionType::POWER_OFF:
        //     case ActionType::ESTOP:
        //         handlePowerOff(name);
        //         break;
        //     case ActionType::CLEAR_FAULT:
        //         handleClearFault(name);
        //         break;
        //     case ActionType::MOVE_J_ABS:
        //         handleMoveJ(*robot);
        //         break;
        //     case ActionType::MOVE_L_ABS:
        //         handleMoveL(*robot);
        //         break;
        //     case ActionType::PTP:
        //         handlePTP(*robot);
        //         break;
        //     case ActionType::SPEED_J:
        //         handleSpeedJ(*robot);
        //         break;
        //     case ActionType::SPEED_L:
        //         handleSpeedL(*robot);
        //         break;
        //     case ActionType::STOP:
        //         handleStop(*robot);
        //         break;
        //     default:
        //         JOINT_LOG_WARN("[redis] [{}] Unknown action: {}!", name, robot->cmd.action_val);
        //         break;
        // }
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("[redis] [{}] Command parse error: {}!", name, e.what());
        publishResult(name, -1, "Command parse error!");
    }
}

void RedisBridge::dispatch(RobotInfo& robot)
{
    robot.cmd.is_running = true;
    robot.cur_action     = robot.cmd.action;
    switch (robot.cmd.action)
    {
        case ActionType::ZERO_AXES:
            handleZeroAxes(robot);
            break;
        case ActionType::LINK:
            JOINT_LOG_WARN("[redis] [{}] Link useless!", robot.name);
            break;
        case ActionType::POWER_ON:
            handlePowerOn(robot);
            break;
        case ActionType::POWER_OFF:
        case ActionType::ESTOP:
            handlePowerOff(robot);
            break;
        case ActionType::CLEAR_FAULT:
            handleClearFault(robot);
            break;
        case ActionType::MOVE_J_ABS:
            handleMoveJ(robot);
            break;
        case ActionType::MOVE_L_ABS:
            handleMoveL(robot);
            break;
        case ActionType::PTP:
            handlePTP(robot);
            break;
        case ActionType::SPEED_J:
            handleSpeedJ(robot);
            break;
        case ActionType::SPEED_L:
            handleSpeedL(robot);
            break;
        case ActionType::STOP:
            handleStop(robot);
            break;
        default:
            JOINT_LOG_WARN("[redis] [{}] Unknown action: {}!", robot.name, robot.cmd.action_val);
            break;
    }
}

void RedisBridge::publishStatus()
{
    try
    {
        std::map<std::string, joint_driver::JointVector> qs;
        std::map<std::string, joint_driver::Pose3D> poses;
        uint64_t ts  = 0;
        uint32_t ret = mgr_->getAllJointsAndPoses(qs, poses, ts);
        if (ret != joint_driver::SUCCESS) return;

        std::map<std::string, int> enables;
        ret = mgr_->getAllEnable(enables);
        if (ret != joint_driver::SUCCESS) return;

        std::map<std::string, bool> movings;
        ret = mgr_->getAllMoving(movings);
        if (ret != joint_driver::SUCCESS) return;

        for (auto& [name, robot] : robots_)
        {
            json status;
            status["timestamp"] = ts;
            status["enable"]    = enables[name] == 1 ? true : false;
            status["moving"]    = movings[name];

            // Joints in degrees
            json joints_array = json::array();
            for (uint i = 0; i < qs[name].size(); ++i) joints_array.push_back(qs[name](i) * joint_driver::RAD2DEG);
            status["joint"] = joints_array;

            if (robot->has_cartesian)
            {
                status["pose"] = {
                    {"x", poses[name].y()},
                    {"z", poses[name].x()},
                    {"theta", poses[name].rz() * joint_driver::RAD2DEG}
                };
            }

            redis_->SetJson(robot->key_status, status);

            robot->enable.store(enables[name]);
            robot->moving.store(movings[name]);
            robot->cur_q    = qs[name];
            robot->cur_pose = poses[name];

            if (!robot->ready.load() && robot->enable.load())
            {
                JOINT_LOG_INFO(
                    "[redis] Robot {} ready. Current joints: {}, ts: {}", name, joint_driver::formatJoint(qs[name]),
                    joint_driver::tsNsToStr(ts)
                );
                if (robot->has_cartesian)
                    JOINT_LOG_INFO("[redis] Current pose: {}", joint_driver::formatPose(poses[name]));
                robot->ready.store(true);
            }
        }
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("[redis] Failed to publish status: {}", e.what());
    }
}

void RedisBridge::publishResult(const std::string name, const int result, const std::string& msg)
{
    auto it = robots_.find(name);
    if (it == robots_.end())
    {
        JOINT_LOG_ERROR("[redis] Unknown name {} to publish result", name);
        return;
    }
    auto& robot = it->second;

    robot->cmd.is_running = false;
    robot->cur_action     = ActionType::UNKNOWN;
    json response, params;
    response["taskID"] = robot->cmd.task_id;
    response["armID"]  = robot->cmd.arm_id;
    response["action"] = static_cast<int>(robot->cmd.action);

    params["return"]   = result;
    params["msg"]      = msg;
    response["params"] = params;

    redis_->SetJson(robot->cur_key + "_ans", response);
    JOINT_LOG_INFO("[redis] [{}] Published {} answer: {}", name, robot->cur_key, response.dump());
}

void RedisBridge::publishResultFor(
    const std::string& name, const std::string& key, const Command& cmd, int result, const std::string& msg
)
{
    json response, params;
    response["taskID"] = cmd.task_id;
    response["armID"]  = cmd.arm_id;
    response["action"] = static_cast<int>(cmd.action);
    params["return"]   = result;
    params["msg"]      = msg;
    response["params"] = params;
    redis_->SetJson(key + "_ans", response);
    JOINT_LOG_INFO("[redis] [{}] Published {} answer: {}", name, key, response.dump());
}

void RedisBridge::handleZeroAxes(RobotInfo& robot)
{
    JOINT_LOG_INFO("[redis] [{}] Zero Axes", robot.name);
    if (mgr_->zeroAxes(robot.name) == joint_driver::SUCCESS) publishResult(robot.name, 0);
    else publishResult(robot.name, -1, "Zero Axes failed");
}

void RedisBridge::handlePowerOn(RobotInfo& robot)
{
    JOINT_LOG_INFO("[redis] [{}] Power ON", robot.name);
    if (mgr_->setPower(robot.name, true) == joint_driver::SUCCESS) publishResult(robot.name, 0);
    else publishResult(robot.name, -1, "Power ON failed");
}

void RedisBridge::handlePowerOff(RobotInfo& robot)
{
    JOINT_LOG_INFO("[redis] [{}] Power OFF", robot.name);
    if (mgr_->setPower(robot.name, false) == joint_driver::SUCCESS) publishResult(robot.name, 0);
    else publishResult(robot.name, -1, "Power OFF failed");
}

void RedisBridge::handleClearFault(RobotInfo& robot) { JOINT_LOG_INFO("[redis] [{}] Clear fault", robot.name); }

void RedisBridge::handleMoveJ(RobotInfo& robot)
{
    double speed    = robot.cmd.params["speed"];
    auto joints_deg = robot.cmd.params["joint"].get<std::vector<double>>();

    {
        std::lock_guard<std::mutex> lk(robot.tar_q_mtx);
        robot.tar_q = joint_driver::JointVector::Map(joints_deg.data(), joints_deg.size());
        robot.tar_q.array() *= joint_driver::DEG2RAD;
    }

    JOINT_LOG_INFO(
        "[redis] [{}] MoveJ to {} with speed: {:.3f}", robot.name, joint_driver::formatJoint(robot.tar_q), speed
    );
    if (mgr_->moveJ(robot.name, robot.tar_q, 0.2 * speed) != joint_driver::SUCCESS)
        publishResult(robot.name, -1, "MoveJ failed");
}

void RedisBridge::handleMoveL(RobotInfo& robot)
{
    double x     = robot.cmd.params["pose"]["x"];
    double z     = robot.cmd.params["pose"]["z"];
    double theta = robot.cmd.params["pose"]["theta"].get<double>();
    double speed = robot.cmd.params["speed"];

    {
        // Transform orignal -> redis: (90, 0, 90)
        std::lock_guard<std::mutex> lk(robot.tar_p_mtx);
        robot.tar_pose = joint_driver::Pose3D(z, x, 0.0, theta * joint_driver::DEG2RAD, 0.0, 0.0);
    }

    JOINT_LOG_INFO(
        "[redis] [{}] MoveL to {} with speed: {:.3f}", robot.name, joint_driver::formatPose(robot.tar_pose), speed
    );
    if (mgr_->moveJ(robot.name, robot.tar_pose, 0.2 * speed) != joint_driver::SUCCESS)
        publishResult(robot.name, -1, "MoveL failed");
}

void RedisBridge::handleSpeedJ(RobotInfo& robot)
{
    auto joint_speed = robot.cmd.params["joint_speed"].get<std::vector<double>>();
    robot.tar_q_vel  = joint_driver::JointVector::Map(joint_speed.data(), joint_speed.size());
    JOINT_LOG_INFO("[redis] [{}] SpeedJ with speed: {}", robot.name, joint_driver::formatJoint(robot.tar_q_vel));
    if (mgr_->speedJ(robot.name, robot.tar_q_vel) == joint_driver::SUCCESS) publishResult(robot.name, 0);
    else publishResult(robot.name, -1, "SpeedJ failed");
}

void RedisBridge::handleSpeedL(RobotInfo& robot)
{
    double vx     = robot.cmd.params["vx"];
    double vz     = robot.cmd.params["vz"];
    double vtheta = static_cast<double>(robot.cmd.params["vtheta"]) * joint_driver::DEG2RAD;
    robot.tar_pose_vel.resize(6);
    // x y z rx ry rz
    robot.tar_pose_vel << (vz * 0.1), (vx * 0.1), 0.0, 0.0, 0.0, (vtheta * 0.1);
    JOINT_LOG_INFO("[redis] [{}] SpeedL with speed: {}", robot.name, joint_driver::formatPose(robot.tar_pose_vel));
    if (mgr_->speedL(robot.name, robot.tar_pose_vel) == joint_driver::SUCCESS) publishResult(robot.name, 0);
    else publishResult(robot.name, -1, "SpeedL failed");
}

void RedisBridge::handlePTP(RobotInfo& robot)
{
    // Similar to MoveL
    handleMoveL(robot);
}

void RedisBridge::handleStop(RobotInfo& robot)
{
    JOINT_LOG_INFO("[redis] [{}] Stop motion requested!", robot.name);
    if (mgr_->stopMotion(robot.name) != joint_driver::SUCCESS) publishResult(robot.name, -1, "Stop motion failed");
    json js;
    js["action"] = -30;
    redis_->SetJson(robot.key_cancel, js);
    JOINT_LOG_INFO("[redis] [{}] Reset '{}' channel.", robot.name, robot.key_cancel);
}

bool RedisBridge::isMotionDone(const RobotInfo& robot)
{
    if (robot.cur_action == ActionType::STOP) return robot.moving.load() == false;

    if (robot.cur_action == ActionType::MOVE_J_ABS)
    {
        std::lock_guard<std::mutex> lk(robot.tar_q_mtx);
        for (uint i = 0; i < robot.cur_q.size(); ++i)
            if (std::abs(robot.tar_q(i) - robot.cur_q(i)) * joint_driver::RAD2DEG > 0.5) return false;
    }

    if (robot.cur_action == ActionType::MOVE_L_ABS)
    {
        std::lock_guard<std::mutex> lk(robot.tar_p_mtx);
        if (std::abs(robot.tar_pose.x() - robot.cur_pose.x()) > 0.001 ||
            std::abs(robot.tar_pose.y() - robot.cur_pose.y()) > 0.001 ||
            std::abs(robot.tar_pose.z() - robot.cur_pose.z()) > 0.001 ||
            std::abs(robot.tar_pose.rx() - robot.cur_pose.rx()) * joint_driver::RAD2DEG > 0.5 ||
            std::abs(robot.tar_pose.ry() - robot.cur_pose.ry()) * joint_driver::RAD2DEG > 0.5 ||
            std::abs(robot.tar_pose.rz() - robot.cur_pose.rz()) * joint_driver::RAD2DEG > 0.5)
            return false;
    }

    return true;
}

bool RedisBridge::key2Name(const std::string& key, std::string& name)
{
    for (const auto& [n, _] : robots_)
        if (key.rfind(n + "_", 0) == 0)
        {
            name = n;
            return true;
        }

    return false;
}
