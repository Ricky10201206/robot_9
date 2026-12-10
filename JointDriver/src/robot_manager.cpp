#if defined(JOINT_DRIVER_USE_ETHERCAT)
#include "communication/ethercat_adapter.h"
#elif defined(JOINT_DRIVER_USE_CAN)
#include "communication/can_adapter.h"
#elif defined(JOINT_DRIVER_USE_SIM)
#include "communication/sim_adapter.h"
#else
#error "No communication backend defined."
#endif
#include "robot_manager.h"

namespace joint_driver
{

RobotManager::~RobotManager() { close(); }

uint32_t RobotManager::init(const JointConfig& cfg)
{
    cfg_ = cfg;
    JOINT_LOG_INFO("[manager] {}", cfg_.print());
    if (!cfg_.isValid())
    {
        JOINT_LOG_ERROR("[manager] Invalid robot configuration!");
        return ERR_CONFIG_INVALID;
    }

    double dt = 0.004;
    JOINT_LOG_INFO("[manager] Creating bus adapter...");
    if (cfg_.comm.type == joint_driver::CommConfig::Type::EtherCAT)
    {
#if defined(JOINT_DRIVER_USE_ETHERCAT)
        bus_ = std::make_unique<joint_driver::EtherCATAdapter>(cfg_);
#else
        JOINT_LOG_ERROR("[manager] Compliled without EtherCAT support!");
#endif
        dt = cfg_.comm.ethercat.cycle_time_ns / 1e9;
    }
    else if (cfg_.comm.type == joint_driver::CommConfig::Type::CAN)
    {
#if defined(JOINT_DRIVER_USE_CAN)
        bus_ = std::make_unique<joint_driver::CanAdapter>(cfg_.comm.can);
#else
        JOINT_LOG_ERROR("[manager] Compliled without CAN support!");
#endif
        dt = cfg_.comm.can.cycle_time_ns / 1e9;
    }
    else
    {
#if defined(JOINT_DRIVER_USE_SIM)
        bus_ = std::make_unique<joint_driver::SimAdapter>(cfg_.comm.sim);
#else
        JOINT_LOG_ERROR("[manager] Compliled without SIM support!");
#endif
        dt = cfg_.comm.sim.cycle_time_ns / 1e9;
    }
    if (!bus_) return ERR_BUS_NOT_OPEN;
    uint32_t ret = bus_->start();
    if (ret != SUCCESS) return ret;
    bus_->setRobotManager(this);

    JOINT_LOG_INFO("[manager] Initializing robots...");
    for (const auto& rob_cfg : cfg_.robots) robots_[rob_cfg.name] = std::make_unique<Robot>(rob_cfg, dt);

    running_.store(true);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (running_.load())
    {
        if (bus_->isOperational())
        {
            JOINT_LOG_INFO("[manager] Bus is operational.");
            break;
        }
        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_ERROR("[manager] Wait for bus to be operational timeout!");
            return ERR_BUS_QUEUE_FULL;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    JOINT_LOG_INFO("[manager] Initialize succeed.");
    return SUCCESS;
}

void RobotManager::close()
{
    if (!running_.load()) return;

    running_.store(false);
    for (auto& [name, robot] : robots_)
        if (robot)
        {
            robot->close();
            robot->clearTraj();
        }
    // robots_.clear();
}

uint32_t RobotManager::moveJ(const std::string& name, const JointVector& target, double vel)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    int enabled;
    auto ret = getEnable(name, enabled);
    if (ret != SUCCESS || enabled != 1)
    {
        JOINT_LOG_ERROR("[manager] Robot {} need to be enabled before moveJ!", name);
        return ERR_MOTION_FAILED;
    }

    JointVector cur;
    ret = getJoints(name, cur);
    if (ret != SUCCESS) return ret;

    return robot->moveJ(cur, target, vel);
}

uint32_t RobotManager::moveJ(const std::string& name, const Pose3D& target, double vel)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    int enabled;
    auto ret = getEnable(name, enabled);
    if (ret != SUCCESS || enabled != 1)
    {
        JOINT_LOG_ERROR("[manager] Robot {} need to be enabled before moveJ!", name);
        return ERR_MOTION_FAILED;
    }

    JointVector cur;
    ret = getJoints(name, cur);
    if (ret != SUCCESS) return ret;

    return robot->moveJ(cur, target, vel);
}

uint32_t RobotManager::moveL(const std::string& name, const Pose3D& target, double vel)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    int enabled;
    auto ret = getEnable(name, enabled);
    if (ret != SUCCESS || enabled != 1)
    {
        JOINT_LOG_ERROR("[manager] Robot {} need enabled before moveL!", name);
        return ret;
    }

    JointVector cur;
    ret = getJoints(name, cur);
    if (ret != SUCCESS) return ret;

    return robot->moveL(cur, target, vel);
}

uint32_t RobotManager::speedL(const std::string& name, const JointVector& target)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    int enabled;
    auto ret = getEnable(name, enabled);
    if (ret != SUCCESS || enabled != 1)
    {
        JOINT_LOG_ERROR("[manager] Robot {} need enabled for speedL!", name);
        return ERR_MOTION_FAILED;
    }

    MotionState state = robot->motionState();
    if (state == MotionState::SPEEDL) return robot->updateSpeedLTarget(target);
    if (state != MotionState::IDLE)
    {
        JOINT_LOG_ERROR("[manager] Robot {} motion busy ({})!", name, toString(state));
        return ERR_MOTION_BUSY;
    }

    JointVector cur;
    ret = getJoints(name, cur);
    if (ret != SUCCESS) return ret;
    JOINT_LOG_INFO("[manager] Robot {} speedL start at: {}", name, formatJoint(cur));

    return robot->startSpeedL(target, cur);
}

uint32_t RobotManager::speedJ(const std::string& name, const JointVector& target)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    int enabled;
    auto ret = getEnable(name, enabled);
    if (ret != SUCCESS || enabled != 1)
    {
        JOINT_LOG_ERROR("[manager] Robot {} need enabled for speedJ!", name);
        return ERR_MOTION_FAILED;
    }

    MotionState state = robot->motionState();
    if (state == MotionState::SPEEDJ) return robot->updateSpeedJTarget(target);
    if (state != MotionState::IDLE)
    {
        JOINT_LOG_ERROR("[manager] Robot {} motion busy ({})!", name, toString(state));
        return ERR_MOTION_BUSY;
    }

    JointVector cur;
    ret = getJoints(name, cur);
    if (ret != SUCCESS) return ret;
    JOINT_LOG_INFO("[manager] Robot {} speedJ start at: {}", name, formatJoint(cur));

    return robot->startSpeedJ(target, cur);
}

uint32_t RobotManager::stopMotion(const std::string& name)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    robot->clearTraj();
    robot->invalidateLastTarget();

    MotorCommand cmd;
    cmd.type = MotorCommand::STOP;
    cmd.mask.fill(false);

    auto motor_ids = robot->motorIDs();
    for (uint i = 0; i < robot->dof(); ++i) cmd.mask[motor_ids[i]] = true;

    return pushAsyncCommand(cmd);
}

void RobotManager::fillCommand(MotorCommand& cmd)
{
    cmd.type = MotorCommand::MOVE;
    cmd.mask.fill(false);
    cmd.joints.fill(0);

    bool any = false;
    for (auto& [name, robot] : robots_)
        if (robot && robot->writeToCommand(cmd))
        {
            any = true;
            // JOINT_LOG_DEBUG("[manager] Fill command for {}: {}", name, formatJoint(cmd.joints));
        }

    if (!any) cmd.type = MotorCommand::UNKNOWN;
}

// ==================== State control ==================
uint32_t RobotManager::setPower(const std::string& name, const bool on)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    MotorCommand cmd;
    cmd.type = on ? MotorCommand::POWER_ON : MotorCommand::POWER_OFF;
    cmd.mask.fill(false);

    auto motor_ids = robot->motorIDs();
    for (uint i = 0; i < robot->dof(); ++i) cmd.mask[motor_ids[i]] = true;

    return pushAsyncCommand(cmd);
}

uint32_t RobotManager::zeroAxes(const std::string& name)
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    std::array<bool, MAX_AXES> mask;
    mask.fill(false);

    auto motor_ids = robot->motorIDs();
    for (uint i = 0; i < robot->dof(); ++i) mask[motor_ids[i]] = true;

    robot->invalidateLastTarget();

    return bus_->zeroAxes(mask);
}

// ==================== Get ablilities ==================
std::vector<std::string> RobotManager::robotNames() const
{
    std::vector<std::string> names;
    for (auto& [name, robot] : robots_) names.push_back(name);
    return names;
}

Robot* RobotManager::findRobot(const std::string& name) const
{
    auto it = robots_.find(name);
    if (it == robots_.end())
    {
        JOINT_LOG_ERROR("[manager] Robot {} not found.", name);
        return nullptr;
    }
    return it->second.get();
}

bool RobotManager::hasRobot(const std::string& name) const { return robots_.find(name) != robots_.end(); }

bool RobotManager::hasCartesian(const std::string& name) const
{
    Robot* robot = findRobot(name);
    return robot ? robot->hasCartesian() : false;
}

int RobotManager::dof(const std::string& name) const
{
    Robot* robot = findRobot(name);
    return robot ? robot->dof() : 0;
}

RobotModel RobotManager::model(const std::string& name) const
{
    Robot* robot = findRobot(name);
    return robot ? robot->model() : RobotModel::UNKNOWN;
}

// ==================== Get data ====================
uint32_t RobotManager::getJoints(const std::string& name, JointVector& q, uint64_t* ts) const
{
    auto robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    JointVector joints;
    auto ret = bus_->readJoints(joints, ts);
    if (ret != SUCCESS) return ret;

    auto motor_ids = robot->motorIDs();
    q.resize(robot->dof());
    for (uint i = 0; i < robot->dof(); ++i)
    {
        if (motor_ids[i] >= joints.size())
        {
            JOINT_LOG_ERROR(
                "[manager] [{}] Motor ID {} is bigger than joint vector size {}", name, motor_ids[i], joints.size()
            );
            return ERR_CONFIG_INVALID_MOTOR_ID;
        }
        q(i) = joints[motor_ids[i]];
    }

    return SUCCESS;
}

uint32_t RobotManager::getPose(const std::string& name, Pose3D& pose, uint64_t* ts) const
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;
    if (!robot->hasCartesian()) return ERR_KINEMATICS_UNSUPPORT;

    JointVector q;
    uint32_t ret = getJoints(name, q, ts);
    if (ret != SUCCESS) return ret;

    return robot->forwardKinematics(q, pose);
}

uint32_t RobotManager::getAllJointsAndPoses(
    std::map<std::string, JointVector>& qs, std::map<std::string, Pose3D>& poses, uint64_t& ts
) const
{
    JointVector joints;
    auto ret = bus_->readJoints(joints, &ts);
    if (ret != SUCCESS) return ret;

    for (auto& [name, robot] : robots_)
    {
        JointVector q;
        auto motor_ids = robot->motorIDs();
        q.resize(robot->dof());
        for (uint i = 0; i < robot->dof(); ++i)
        {
            if (motor_ids[i] >= joints.size())
            {
                JOINT_LOG_ERROR(
                    "[manager] [{}] Motor ID {} is bigger than joint vector size {}", name, motor_ids[i], joints.size()
                );
                return ERR_CONFIG_INVALID_MOTOR_ID;
            }
            q(i) = joints[motor_ids[i]];
        }
        qs[name] = q;
        if (robot->hasCartesian())
        {
            Pose3D pose;
            ret = robot->forwardKinematics(q, pose);
            if (ret != SUCCESS) return ret;
            poses[name] = pose;
        }
    }
    return SUCCESS;
}

uint32_t RobotManager::getEnable(const std::string& name, int& enable) const
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    std::vector<bool> enables;
    auto ret = bus_->getPower(enables);
    if (ret != SUCCESS) return ret;

    enable         = true;
    auto motor_ids = robot->motorIDs();
    for (auto i = 0; i < robot->dof(); ++i)
    {
        if (motor_ids[i] >= enables.size())
        {
            JOINT_LOG_ERROR(
                "[manager] [{}] Motor ID {} is bigger than enables vector size {}", name, motor_ids[i], enables.size()
            );
            return ERR_CONFIG_INVALID_MOTOR_ID;
        }
        if (!enables[motor_ids[i]]) enable = false;
    }

    return SUCCESS;
}

uint32_t RobotManager::getAllEnable(std::map<std::string, int>& enables) const
{
    std::vector<bool> enables_t;
    auto ret = bus_->getPower(enables_t);
    if (ret != SUCCESS) return ret;

    for (auto& [name, robot] : robots_)
    {
        bool enable    = true;
        auto motor_ids = robot->motorIDs();
        for (uint i = 0; i < robot->dof(); ++i)
        {
            if (motor_ids[i] >= enables_t.size())
            {
                JOINT_LOG_ERROR(
                    "[manager] [{}] Motor ID {} is bigger than enables vector size {}", name, motor_ids[i],
                    enables_t.size()
                );
                return ERR_CONFIG_INVALID_MOTOR_ID;
            }
            if (!enables_t[motor_ids[i]]) enable = false;
        }
        enables[name] = enable;
    }

    return SUCCESS;
}

uint32_t RobotManager::getMoving(const std::string& name, bool& moving) const
{
    Robot* robot = findRobot(name);
    if (!robot) return ERR_ROBOT_NOT_FOUND;

    // moving = (robot->motionState() != MotionState::IDLE);
    // return SUCCESS;

    std::vector<bool> movings;
    auto ret = bus_->isMoving(movings);
    if (ret != SUCCESS) return ret;

    moving         = false;
    auto motor_ids = robot->motorIDs();
    for (uint i = 0; i < robot->dof(); ++i)
    {
        if (motor_ids[i] >= movings.size())
        {
            JOINT_LOG_ERROR(
                "[manager] [{}] Motor ID {} is bigger than movings vector size {}", name, motor_ids[i],
                movings.size()
            );
            return ERR_CONFIG_INVALID_MOTOR_ID;
        }
        if (movings[motor_ids[i]]) moving = true;
    }

    return SUCCESS;
}

uint32_t RobotManager::getAllMoving(std::map<std::string, bool>& movings) const
{
    // for (auto& [name, robot] : robots_) movings[name] = (robot->motionState() != MotionState::IDLE);
    // return SUCCESS;

    std::vector<bool> movings_t;
    auto ret = bus_->isMoving(movings_t);
    if (ret != SUCCESS) return ret;

    for (auto& [name, robot] : robots_)
    {
        bool moving    = false;
        auto motor_ids = robot->motorIDs();
        for (uint i = 0; i < robot->dof(); ++i)
        {
            if (motor_ids[i] >= movings_t.size())
            {
                JOINT_LOG_ERROR(
                    "[manager] [{}] Motor ID {} is bigger than movings vector size {}", name, motor_ids[i],
                    movings_t.size()
                );
                return ERR_CONFIG_INVALID_MOTOR_ID;
            }
            if (movings_t[motor_ids[i]]) moving = true;
        }
        movings[name] = moving;
    }

    return SUCCESS;
}

// ==================== Private methods ====================
uint32_t RobotManager::pushAsyncCommand(const MotorCommand& cmd)
{
    std::lock_guard<std::mutex> lk(async_cmd_mutex_);
    return bus_->pushCommand(cmd);
}

} // namespace joint_driver