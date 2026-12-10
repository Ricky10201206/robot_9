#include "robot.h"

#include <chrono>
#include <cmath>
#include <thread>
#include <sstream>
#include <iomanip>

#include "motion/kinematics.h"
#include "motion/trajectory.h"
#include "utils/logger.h"

namespace joint_driver
{

Robot::Robot(const RobotConfig& cfg, const double dt) : cfg_(cfg), dt_(dt)
{
    running_.store(true);
    // Initialize trajectory planner
    planner_ = std::make_unique<TrajectoryPlanner>(cfg_.max_vels_joint[0], cfg_.max_accs_joint[0], 50.0, dt_);

    if (cfg_.use_cartesian)
    {
        kinematics_ = std::make_unique<Kinematics>(cfg_);
        JOINT_LOG_INFO("[{}] Using cartesian kinematics", cfg_.name);

        cart_axes_enabled_.fill(true);
        // Disable cartesian axes: z, roll, yaw
        if (cfg_.model == RobotModel::BODY_3 || cfg_.model == RobotModel::BODY_4)
        {
            cart_axes_enabled_[2] = false;
            cart_axes_enabled_[3] = false;
            cart_axes_enabled_[4] = false;
            key_joint_            = 1;
        }
    }
    else JOINT_LOG_WARN("[{}] Not using cartesian kinematics", cfg_.name);
}

Robot::~Robot() { close(); }

void Robot::close()
{
    if (!running_.load()) return;
    running_.store(false);
    speed_stop_requested_.store(true);

    if (speed_thread_.joinable()) speed_thread_.join();

    JOINT_LOG_INFO("[{}] Robot closed.", cfg_.name);
}

uint32_t Robot::moveJ(const JointVector& current, const JointVector& target, double vel)
{
    if (target.size() != cfg_.dof)
    {
        JOINT_LOG_ERROR("[{}] moveJ: Target size ({}) != DOF ({})!", cfg_.name, target.size(), cfg_.dof);
        return ERR_MOTION_DATA_INVALID;
    }
    // Check joint limits
    bool valid = true;
    for (uint i = 0; i < cfg_.dof; ++i)
    {
        if (current(i) < cfg_.min_joints(i) || current(i) > cfg_.max_joints(i))
        {
            valid = false;
            JOINT_LOG_ERROR(
                "[{}] moveJ: Current[{}] = {} deg out of limits: [{}, {}] deg!", cfg_.name, i, current(i) * RAD2DEG,
                cfg_.min_joints(i) * RAD2DEG, cfg_.max_joints(i) * RAD2DEG
            );
        }
        if (target(i) < cfg_.min_joints(i) || target(i) > cfg_.max_joints(i))
        {
            valid = false;
            JOINT_LOG_ERROR(
                "[{}] moveJ: Target[{}] = {} deg out of limits: [{}, {}] deg!", cfg_.name, i, target(i) * RAD2DEG,
                cfg_.min_joints(i) * RAD2DEG, cfg_.max_joints(i) * RAD2DEG
            );
        }
    }
    if (!valid) return ERR_MOTION_JOINT_LIMIT;

    MotionState expected = MotionState::IDLE;
    if (!motion_state_.compare_exchange_strong(expected, MotionState::MOVEL))
    {
        JOINT_LOG_ERROR("[{}] moveJ: Motion busy ({})!", cfg_.name, toString(expected));
        return ERR_MOTION_BUSY;
    }

    JointVector start = last_target_valid_.load() ? last_target_ : current;
    JOINT_LOG_INFO("[{}] MoveJ: start {}, target {}", cfg_.name, formatJoint(start), formatJoint(target));

    // Plan trajectory
    planner_->setMaxVel(vel);
    auto points = planner_->planMoveJ(start, target);
    if (points.empty())
    {
        JOINT_LOG_ERROR("[{}] moveJ: Empty trajectory!", cfg_.name);
        return ERR_MOTION_EMPTY_TRAJ;
    }
    JOINT_LOG_INFO("[{}] moveJ: planned {} points", cfg_.name, points.size());

    last_target_ = target;
    last_target_valid_.store(true);
    motion_state_.store(MotionState::MOVEJ);

    // Write all points to queue
    std::lock_guard<std::mutex> lk(move_mutex_);
    for (uint i = 0; i < points.size(); ++i)
    {
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (running_.load() && !traj_queue_.push(points[i]))
        {
            if (std::chrono::steady_clock::now() > deadline)
            {
                JOINT_LOG_ERROR("[{}] moveJ: Timeout when pushing trajectory point to queue!", cfg_.name);
                return ERR_MOTION_QUEUE_FULL;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        JOINT_LOG_DEBUG("[{}] moveJ: Send {}", cfg_.name, formatJoint(points[i], i));
    }
    move_filling_done_.store(true);

    return SUCCESS;
}

uint32_t Robot::moveJ(const JointVector& current, const Pose3D& target, double vel)
{
    if (!kinematics_)
    {
        JOINT_LOG_ERROR("[{}] moveJ: Kinematics is not supported!", cfg_.name);
        return ERR_MOTION_UNSUPPORT;
    }

    auto result = kinematics_->inverse(target, current);
    if (result.error != SUCCESS)
    {
        JOINT_LOG_ERROR("[{}] moveJ: Inverse kinematics failed!", cfg_.name);
        return ERR_KINEMATICS_NO_SOLUTION;
    }

    return moveJ(current, result.q, vel);
}

uint32_t Robot::moveL(const JointVector& current, const Pose3D& target, double vel)
{
    // // ===== 1. 基本检查 =====
    // if (!kinematics_)
    // {
    //     JOINT_LOG_ERROR("[{}] moveL: Kinematics is not supported!", cfg_.name);
    //     return ERR_MOTION_UNSUPPORT;
    // }
    // if (current.size() != static_cast<int>(cfg_.dof))
    // {
    //     JOINT_LOG_ERROR("[{}] moveL: Current size ({}) != DOF ({})!", cfg_.name, current.size(), cfg_.dof);
    //     return ERR_MOTION_DATA_INVALID;
    // }
    // // Check joint limits
    // bool valid = true;
    // for (uint i = 0; i < cfg_.dof; ++i)
    //     if (current(i) < cfg_.min_joints(i) || current(i) > cfg_.max_joints(i))
    //     {
    //         valid = false;
    //         JOINT_LOG_ERROR(
    //             "[{}] moveL: Current[{}] = {} deg out of limits: [{}, {}] deg!", cfg_.name, i, current(i) * RAD2DEG,
    //             cfg_.min_joints(i) * RAD2DEG, cfg_.max_joints(i) * RAD2DEG
    //         );
    //     }
    // if (!valid) return ERR_MOTION_JOINT_LIMIT;

    // // ===== 2. 动作互斥 =====
    // MotionState expected = MotionState::IDLE;
    // if (!motion_state_.compare_exchange_strong(expected, MotionState::MOVEL))
    // {
    //     JOINT_LOG_ERROR("[{}] moveL: Motion busy ({})!", cfg_.name, toString(expected));
    //     return ERR_MOTION_BUSY;
    // }

    // // ===== 4. 计算起点姿态 =====
    // Pose3D start_pose;
    // uint32_t ret = forwardKinematics(current, start_pose);
    // if (ret != SUCCESS)
    // {
    //     motion_state_.store(MotionState::IDLE);
    //     return ret;
    // }

    // // ===== 5. 笛卡尔位移 =====
    // Eigen::Vector3d p_start = start_pose.translation();
    // Eigen::Vector3d p_end   = target.translation();
    // Eigen::Vector3d dp      = p_end - p_start;
    // double dist             = dp.norm();

    // // 姿态：用四元数 slerp
    // Eigen::Quaterniond q_start(start_pose.quaternion());
    // Eigen::Quaterniond q_end(target.quaternion());
    // // 保证走短弧
    // if (q_start.dot(q_end) < 0) q_end.coeffs() *= -1.0;

    // // 姿态变化角（旋转向量长度）
    // Eigen::AngleAxisd aa_start(q_start);
    // Eigen::AngleAxisd aa_end(q_end);
    // double angle_diff = Eigen::AngleAxisd(q_start.inverse() * q_end).angle();

    // // ===== 6. 判断是否需要运动 =====
    // const double eps_dist  = 1e-6;
    // const double eps_angle = 1e-6;
    // if (dist < eps_dist && angle_diff < eps_angle)
    // {
    //     JOINT_LOG_WARN("[{}] moveL: already at target, nothing to do.", cfg_.name);
    //     motion_state_.store(MotionState::IDLE);
    //     return SUCCESS;
    // }

    // // ===== 7. 规划时间（用线速度 / 角速度的大者） =====
    // // 线速度约束
    // double max_lin_vel = cfg_.max_vels_pose[0] * vel;
    // double max_lin_acc = cfg_.max_accs_pose[0] * vel;
    // // 角速度约束（按你的 v_actual_ 顺序，角速度在 index 3~5）
    // double max_ang_vel = cfg_.max_vels_pose[4] * vel; // 取 RY，或者最大值
    // double max_ang_acc = cfg_.max_accs_pose[4] * vel;

    // // 位移/速度对应的时间（S 曲线）
    // TrajectoryPlanner cart_planner(max_lin_vel, max_lin_acc, 50.0, dt_);
    // SCurveTimings tm = cart_planner.solveSingleAxisTimings(dist);

    // // 角位移时间（简单用梯形近似，或者也走 S 曲线）
    // TrajectoryPlanner ang_planner(max_ang_vel, max_ang_acc, 50.0, dt_);
    // SCurveTimings tm_ang = ang_planner.solveSingleAxisTimings(angle_diff);

    // double T_sync = std::max(tm.T, tm_ang.T);
    // if (T_sync <= 0.0)
    // {
    //     JOINT_LOG_ERROR("[{}] moveL: invalid trajectory time.", cfg_.name);
    //     motion_state_.store(MotionState::IDLE);
    //     return ERR_MOTION_EMPTY_TRAJ;
    // }

    // // ===== 8. 采样 + IK =====
    // int num_points = static_cast<int>(std::ceil(T_sync / dt_)) + 1;
    // std::vector<JointVector> joint_points;
    // joint_points.reserve(num_points);

    // JointVector q_prev = current; // IK 初值
    // for (int k = 0; k < num_points; ++k)
    // {
    //     double t = std::min(k * dt_, T_sync);

    //     // 8.1 笛卡尔位置（S 曲线）
    //     double s_pos, ds, dds;
    //     TrajectoryPlanner::sampleSingleAxis(dist, 1, tm, t, s_pos, ds, dds);
    //     double alpha = (dist > eps_dist) ? (s_pos / dist) : 0.0;
    //     alpha        = std::clamp(alpha, 0.0, 1.0);

    //     Eigen::Vector3d p_t = p_start + alpha * dp;

    //     // 8.2 姿态（slerp）
    //     Eigen::Quaterniond q_t = q_start.slerp(alpha, q_end);
    //     q_t.normalize();

    //     // 8.3 构造目标 Pose3D
    //     Eigen::Matrix4d T_k   = Eigen::Matrix4d::Identity();
    //     T_k.block<3, 3>(0, 0) = q_t.toRotationMatrix();
    //     T_k.block<3, 1>(0, 3) = p_t;
    //     Pose3D pose_k         = Pose3D::fromMatrix(T_k);

    //     // 8.4 逆解
    //     IKResult ik = kinematics_->inverse(pose_k, q_prev);
    //     if (ik.error != SUCCESS)
    //     {
    //         JOINT_LOG_ERROR("[{}] moveL: IK failed at step {} (t={:.3f}s)", cfg_.name, k, t);
    //         motion_state_.store(MotionState::IDLE);
    //         return ERR_KINEMATICS_NO_SOLUTION;
    //     }

    //     // 8.5 连续性检查
    //     double dq_norm = (ik.q - q_prev).norm();
    //     if (dq_norm > 0.5) // 相邻点关节变化超过 0.5 rad 认为跳变
    //     {
    //         JOINT_LOG_ERROR(
    //             "[{}] moveL: joint discontinuity at step {} "
    //             "(dq={:.3f} rad)",
    //             cfg_.name, k, dq_norm
    //         );
    //         motion_state_.store(MotionState::IDLE);
    //         return ERR_KINEMATICS_NO_SOLUTION;
    //     }

    //     // 8.6 限位检查
    //     for (uint i = 0; i < cfg_.dof; ++i)
    //     {
    //         if (ik.q(i) < cfg_.min_joints(i) || ik.q(i) > cfg_.max_joints(i))
    //         {
    //             JOINT_LOG_ERROR("[{}] moveL: joint {} out of limits at step {}", cfg_.name, i, k);
    //             motion_state_.store(MotionState::IDLE);
    //             return ERR_MOTION_JOINT_LIMIT;
    //         }
    //     }

    //     joint_points.push_back(ik.q);
    //     q_prev = ik.q;
    // }

    // // ===== 9. 填队列 =====
    // {
    //     std::lock_guard<std::mutex> lk(move_mutex_);
    //     for (uint i = 0; i < joint_points.size(); ++i)
    //     {
    //         auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    //         while (running_.load() && !traj_queue_.push(joint_points[i]))
    //         {
    //             if (std::chrono::steady_clock::now() > deadline)
    //             {
    //                 JOINT_LOG_ERROR("[{}] moveL: timeout pushing point {}", cfg_.name, i);
    //                 motion_state_.store(MotionState::IDLE);
    //                 return ERR_MOTION_QUEUE_FULL;
    //             }
    //             std::this_thread::sleep_for(std::chrono::milliseconds(5));
    //         }
    //     }
    // }
    // move_filling_done_.store(true);

    // // ===== 10. 更新状态 =====
    // last_target_ = joint_points.back(); // moveL 的末端关节角
    // last_target_valid_.store(true);

    // JOINT_LOG_INFO(
    //     "[{}] moveL: planned {} points, T={:.3f}s, dist={:.3f}m, angle={:.3f}rad", cfg_.name, joint_points.size(),
    //     T_sync, dist, angle_diff
    // );
    return SUCCESS;
}

bool Robot::writeToCommand(MotorCommand& cmd)
{
    if (clear_requested_.load())
    {
        JOINT_LOG_INFO("[{}] Clearing trajectory", cfg_.name);
        traj_queue_.clear();
        clear_requested_.store(false);
        last_target_valid_.store(false);
    }

    JointVector q;
    bool popped = traj_queue_.pop(q);

    if (!popped && move_filling_done_.load())
    {
        MotionState cur = motion_state_.load();
        if (cur == MotionState::MOVEJ || cur == MotionState::MOVEL)
        {
            motion_state_.store(MotionState::IDLE);
            move_filling_done_.store(false);
        }
    }

    if (!popped) return false;

    for (uint i = 0; i < cfg_.dof; ++i)
    {
        uint axis        = cfg_.joints_motor[i];
        cmd.joints[axis] = q(i);
        cmd.mask[axis]   = true;
        // JOINT_LOG_DEBUG(
        //     "[{}] axis {} (motor ind {}) joint: {} | {}", cfg_.name, i, axis, q(i) * RAD2DEG, cmd.joints[axis] *
        //     RAD2DEG
        // );
    }
    // JOINT_LOG_DEBUG("[{}] queue size: {}, write command: {}", cfg_.name, traj_queue_.size(),
    // formatJoint(cmd.joints));
    return true;
}

uint32_t Robot::forwardKinematics(const JointVector& q, Pose3D& pose) const
{
    if (!kinematics_)
    {
        JOINT_LOG_ERROR("[{}] Kinematics is not supported!", cfg_.name);
        return ERR_MOTION_UNSUPPORT;
    }
    pose = kinematics_->forward(q);
    return SUCCESS;
}

// speedL
uint32_t Robot::startSpeedL(const JointVector& target, const JointVector& q_init)
{
    if (!kinematics_)
    {
        JOINT_LOG_ERROR("[{}] startSpeedL: cartesian kinematics not supported!", cfg_.name);
        return ERR_MOTION_UNSUPPORT;
    }
    if (q_init.size() != static_cast<int>(cfg_.dof))
    {
        JOINT_LOG_ERROR("[{}] startSpeedL: q_init size ({}) != DOF ({})!", cfg_.name, q_init.size(), cfg_.dof);
        return ERR_MOTION_DATA_INVALID;
    }
    bool q_init_valid = true;
    for (uint i = 0; i < cfg_.dof; ++i)
        if (q_init(i) < cfg_.min_joints(i) || q_init(i) > cfg_.max_joints(i))
        {
            q_init_valid = false;
            JOINT_LOG_ERROR(
                "[{}] startSpeedL: q_init[{}] = {:.4f} deg out of limits: [{:.4f}, {:.4f}] deg!", cfg_.name, i,
                q_init(i) * RAD2DEG, cfg_.min_joints(i) * RAD2DEG, cfg_.max_joints(i) * RAD2DEG
            );
        }
    if (!q_init_valid) return ERR_MOTION_JOINT_LIMIT;

    MotionState expected = MotionState::IDLE;
    if (!motion_state_.compare_exchange_strong(expected, MotionState::SPEEDL))
    {
        JOINT_LOG_ERROR("[{}] startSpeedL: motion busy ({})!", cfg_.name, toString(expected));
        return ERR_MOTION_BUSY;
    }

    if (!traj_queue_.empty())
    {
        motion_state_.store(MotionState::IDLE);
        JOINT_LOG_ERROR("[{}] startSpeedL: traj_queue_ not empty!", cfg_.name);
        return ERR_MOTION_BUSY;
    }

    if (speed_thread_.joinable()) speed_thread_.join();

    q_internal_ = q_init;
    v_actual_.setZero(6);
    {
        std::lock_guard<std::mutex> lk(speed_mutex_);
        speedl_target_ = target;
    }
    last_update_ns_.store(nowNs());
    speed_stop_requested_.store(false);

    for (uint i = 0; i < 5; ++i)
    {
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (running_.load() && !traj_queue_.push(q_init))
        {
            if (std::chrono::steady_clock::now() > deadline)
            {
                JOINT_LOG_ERROR("[{}] startSpeedL: Timeout when pushing init point to queue!", cfg_.name);
                return ERR_MOTION_QUEUE_FULL;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    JOINT_LOG_INFO("[{}] startSpeedL: Pushed 5 init points {} to queue.", cfg_.name, formatJoint(q_init));

    speed_thread_ = std::thread(&Robot::speedlLoop, this);
    JOINT_LOG_INFO("[{}] startSpeedL: Thread started", cfg_.name);

    return SUCCESS;
}

uint32_t Robot::updateSpeedLTarget(const JointVector& target)
{
    if (motion_state_.load() != MotionState::SPEEDL)
    {
        JOINT_LOG_WARN("[{}] updateSpeedLTarget: Not in SPEEDL state!", cfg_.name);
        return ERR_MOTION_NOT_STARTED;
    }
    last_update_ns_.store(nowNs());
    std::lock_guard<std::mutex> lk(speed_mutex_);
    speedl_target_ = target;
    return SUCCESS;
}

uint32_t Robot::stopSpeedL()
{
    if (!speed_running_.load()) return SUCCESS;

    {
        std::lock_guard<std::mutex> lk(speed_mutex_);
        speed_stop_requested_.store(true);
        speedl_target_.setZero();
    }

    if (speed_thread_.joinable()) speed_thread_.join();
    JOINT_LOG_INFO("[{}] speedL: Stopped.", cfg_.name);
    return SUCCESS;
}

uint32_t Robot::stepSpeedLImpl(const JointVector& target, bool want_stop)
{
    // 1. ramp
    for (uint i = 0; i < 6; ++i)
    {
        if (!cart_axes_enabled_[i])
        {
            v_actual_(i) = 0;
            continue;
        }
        double v_target = want_stop ? 0.0 : target(i);
        v_target        = std::clamp(v_target, -cfg_.max_vels_pose[i], cfg_.max_vels_pose[i]);
        v_actual_(i)    = rampAxis(v_actual_(i), v_target, cfg_.max_accs_pose[i], dt_);
    }

    // 2. 已静止 → 不计算、不 push
    if (v_actual_.norm() < 1e-6) return SUCCESS;

    // 3. 雅可比
    Eigen::MatrixXd J;
    try
    {
        J = kinematics_->jacobian(q_internal_);
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("[{}] speedL: Jacobian exception: {}", cfg_.name, e.what());
        return ERR_KINEMATICS_INVALID_INPUT;
    }

    // 4. 阻尼伪逆
    double lambda          = computeLambda(J);
    Eigen::MatrixXd J_pinv = dampedPseudoInverse(J, lambda);

    // 5. qdot
    JointVector qdot = J_pinv * v_actual_;

    // 6. 关节速度限幅
    double max_ratio = 1.0;
    for (uint i = 0; i < cfg_.dof; ++i)
    {
        double ratio = std::abs(qdot(i)) / cfg_.max_vels_joint[i];
        if (ratio > max_ratio) max_ratio = ratio;
    }
    if (max_ratio > 1.0) qdot /= max_ratio;

    // 7. 积分
    double step_scale = 1.0;
    if (cfg_.model == RobotModel::BODY_3 || cfg_.model == RobotModel::BODY_4)
    {
        JointVector q_temp = q_internal_ + qdot * dt_;
        double q1_now      = std::abs(q_internal_(key_joint_) * RAD2DEG); // 当前角度（度）
        double q1_tmp      = std::abs(q_temp(key_joint_) * RAD2DEG);      // 下一位置角度（度）

        // 缩速判断（逻辑：q[1] 在 [3°, 20°] 用 0.05*q1，q[1] <= 3° 用 0.005*q1）
        if ((q1_tmp < 20.0 && q1_tmp > 3.0) || (q1_now < 20.0 && q1_now > 3.0)) step_scale = 0.05 * q1_tmp;
        else if (q1_tmp <= 3.0 || q1_now <= 3.0) step_scale = 0.005 * q1_tmp;
    }
    qdot *= step_scale;
    q_internal_ = q_internal_ + qdot * dt_;

    // 8. 限位
    for (uint i = 0; i < cfg_.dof; ++i)
    {
        if (q_internal_(i) < cfg_.min_joints[i])
        {
            q_internal_(i) = cfg_.min_joints[i];
            v_actual_.setZero(6);
            return SUCCESS;
        }
        if (q_internal_(i) > cfg_.max_joints[i])
        {
            q_internal_(i) = cfg_.max_joints[i];
            v_actual_.setZero(6);
            return SUCCESS;
        }
    }

    // 9. 奇异硬停（同事逻辑：q[1] < 0.1° 就不下发）
    if (cfg_.model == RobotModel::BODY_3 || cfg_.model == RobotModel::BODY_4)
    {
        double q1_final = q_internal_(key_joint_) * RAD2DEG;
        if (std::abs(q1_final) < 0.1)
        {
            JOINT_LOG_INFO("[{}] speedL: Approaching singularity ({}), stopping motion!", cfg_.name, q1_final);
            v_actual_.setZero(6);
            return SUCCESS; // 不下发
        }
    }

    // 10. push
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (running_.load() && speed_running_.load() && !traj_queue_.push(q_internal_))
    {
        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_ERROR("[{}] speedL: Timeout when pushing init point to queue!", cfg_.name);
            return ERR_MOTION_QUEUE_FULL;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    Pose3D pose;
    if (forwardKinematics(q_internal_, pose) == SUCCESS)
        JOINT_LOG_DEBUG(
            "[{}] speedL: Push {} (Pose {}). Cur speedJ {} deg/s, speedL {}, max_ratio {:.3f}, step_scale {:.3f}",
            cfg_.name, formatJoint(q_internal_), formatPose(pose), formatJoint(qdot), formatPose(J * qdot), max_ratio,
            step_scale
        );

    return SUCCESS;
}

void Robot::speedlLoop()
{
    const auto period = std::chrono::duration<double>(dt_ * 0.6);
    auto next         = std::chrono::steady_clock::now() + period;

    speed_running_.store(true);
    JointVector tar, q_cur;
    while (running_.load() && speed_running_.load())
    {
        // ===== 1. 读目标 + 显式 stop =====
        bool explicit_stop;
        {
            std::lock_guard<std::mutex> lk(speed_mutex_);
            tar = speedl_target_;
            // q_cur         = q_cur_;
            explicit_stop = speed_stop_requested_.load();
        }

        // ===== 2. update 超时(500ms)判断 =====
        bool update_timeout = false;
        if (!explicit_stop)
        {
            int64_t elapsed_ns = nowNs() - last_update_ns_.load();
            if (elapsed_ns > static_cast<int64_t>(0.3 * 1e9))
            {
                update_timeout = true;
                // JOINT_LOG_WARN("[{}] speedL: Recving target timeout ({} ms)!", cfg_.name, elapsed_ns / 1e6);
            }
        }

        bool want_stop = explicit_stop || update_timeout;

        // ===== 3. 运动中队列满 → 冻结 =====
        int traj_size = traj_queue_.size();
        if (!want_stop)
        {
            if (traj_size > max_queue_size_)
            {
                std::this_thread::sleep_until(next);
                next += period;
                continue;
            }
        }

        // ===== 4. 算一步（含减速） =====
        bool push_failed = false;
        int max_size     = std::min(5, max_queue_size_ - traj_size);
        // for (int i = 0; i < max_size; ++i)
        if (stepSpeedLImpl(tar, want_stop) != SUCCESS)
        {
            push_failed = true;
            break;
        }
        // if (push_failed) break;

        // ===== 5. 静止判定 =====
        if (want_stop && v_actual_.norm() < 1e-4)
        {
            JOINT_LOG_INFO("[{}] speedL: Stopped ({})", cfg_.name, explicit_stop ? "explicit" : "timeout");
            break;
        }

        // ===== 6. 周期同步 =====
        std::this_thread::sleep_until(next);
        next += period;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (running_.load() && !traj_queue_.empty())
    {
        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_WARN("[{}] speedL exit: Queue drain timeout!", cfg_.name);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // ===== 8. 清状态 =====
    motion_state_.store(MotionState::IDLE);
    speed_running_.store(false);
    JOINT_LOG_INFO("[{}] speedL: Thread exit.", cfg_.name);
}

// speedJ
uint32_t Robot::startSpeedJ(const JointVector& target, const JointVector& q_init)
{
    if (q_init.size() != static_cast<int>(cfg_.dof))
    {
        JOINT_LOG_ERROR("[{}] startSpeedJ: q_init size ({}) != DOF ({})!", cfg_.name, q_init.size(), cfg_.dof);
        return ERR_MOTION_DATA_INVALID;
    }
    bool q_init_valid = true;
    for (uint i = 0; i < cfg_.dof; ++i)
        if (q_init(i) < cfg_.min_joints(i) || q_init(i) > cfg_.max_joints(i))
        {
            q_init_valid = false;
            JOINT_LOG_ERROR(
                "[{}] startSpeedJ: q_init[{}] = {:.4f} deg out of limits: [{:.4f}, {:.4f}] deg!", cfg_.name, i,
                q_init(i) * RAD2DEG, cfg_.min_joints(i) * RAD2DEG, cfg_.max_joints(i) * RAD2DEG
            );
        }
    if (!q_init_valid) return ERR_MOTION_JOINT_LIMIT;
    if (target.size() != cfg_.dof)
    {
        JOINT_LOG_ERROR("[{}] startSpeedJ: Target size ({}) != DOF ({})!", cfg_.name, target.size(), cfg_.dof);
        return ERR_MOTION_DATA_INVALID;
    }

    MotionState expected = MotionState::IDLE;
    if (!motion_state_.compare_exchange_strong(expected, MotionState::SPEEDJ))
    {
        JOINT_LOG_ERROR("[{}] startSpeedJ: motion busy ({})!", cfg_.name, toString(expected));
        return ERR_MOTION_BUSY;
    }

    if (!traj_queue_.empty())
    {
        motion_state_.store(MotionState::IDLE);
        JOINT_LOG_ERROR("[{}] startSpeedJ: traj_queue_ not empty!", cfg_.name);
        return ERR_MOTION_BUSY;
    }

    if (speed_thread_.joinable()) speed_thread_.join();

    q_internal_  = q_init;
    qdot_actual_ = JointVector::Zero(cfg_.dof);
    {
        std::lock_guard<std::mutex> lk(speed_mutex_);
        speedj_target_ = target;
    }
    last_update_ns_.store(nowNs());
    speed_stop_requested_.store(false);

    for (uint i = 0; i < 5; ++i)
    {
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
        while (running_.load() && !traj_queue_.push(q_init))
        {
            if (std::chrono::steady_clock::now() > deadline)
            {
                JOINT_LOG_ERROR("[{}] startSpeedJ: Timeout when pushing init point to queue!", cfg_.name);
                return ERR_MOTION_QUEUE_FULL;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    JOINT_LOG_INFO("[{}] startSpeedJ: Pushed 5 init points to queue.", cfg_.name);

    speed_thread_ = std::thread(&Robot::speedjLoop, this);
    JOINT_LOG_INFO("[{}] startSpeedJ: Thread started.", cfg_.name);
    return SUCCESS;
}

uint32_t Robot::updateSpeedJTarget(const JointVector& target)
{
    if (motion_state_.load() != MotionState::SPEEDJ)
    {
        JOINT_LOG_WARN("[{}] updateSpeedJTarget: Not in SPEEDJ state!", cfg_.name);
        return ERR_MOTION_NOT_STARTED;
    }
    last_update_ns_.store(nowNs());
    std::lock_guard<std::mutex> lk(speed_mutex_);
    speedj_target_ = target;
    return SUCCESS;
}

uint32_t Robot::stopSpeedJ()
{
    if (!speed_running_.load()) return SUCCESS;

    {
        std::lock_guard<std::mutex> lk(speed_mutex_);
        speed_stop_requested_.store(true);
        speedj_target_.setZero();
    }

    if (speed_thread_.joinable()) speed_thread_.join();
    JOINT_LOG_INFO("[{}] speedJ: Stopped.", cfg_.name);
    return SUCCESS;
}

void Robot::speedjLoop()
{
    const auto period = std::chrono::duration<double>(dt_ * 0.6);
    auto next         = std::chrono::steady_clock::now() + period;

    speed_running_.store(true);
    while (running_.load() && speed_running_.load())
    {
        JointVector target;
        bool explicit_stop;
        {
            std::lock_guard<std::mutex> lk(speed_mutex_);
            target        = speedj_target_;
            explicit_stop = speed_stop_requested_.load();
        }

        bool update_timeout = false;
        if (!explicit_stop)
        {
            int64_t elapsed_ns = nowNs() - last_update_ns_.load();
            if (elapsed_ns > static_cast<int64_t>(0.3 * 1e9))
            {
                update_timeout = true;
                // JOINT_LOG_WARN("[{}] speedJ: Recving target timeout ({} ms)!", cfg_.name, elapsed_ns / 1e6);
            }
        }

        bool want_stop = explicit_stop || update_timeout;

        int traj_size = traj_queue_.size();
        if (!want_stop)
        {
            if (traj_size > max_queue_size_)
            {
                std::this_thread::sleep_until(next);
                next += period;
                continue;
            }
        }

        bool push_failed = false;
        int max_size     = std::min(5, max_queue_size_ - traj_size);
        for (int i = 0; i < max_size; ++i)
        {
            // 关节空间 ramp
            for (uint j = 0; j < cfg_.dof; ++j)
            {
                double v_target = want_stop ? 0.0 : target(j);
                v_target        = std::clamp(v_target, -cfg_.max_vels_joint[j], cfg_.max_vels_joint[j]);
                qdot_actual_(j) = rampAxis(qdot_actual_(j), v_target, cfg_.max_accs_joint[j], dt_);
            }

            for (uint j = 0; j < cfg_.dof; ++j)
                if (std::abs(qdot_actual_(j)) > cfg_.max_vels_joint[j])
                    qdot_actual_(j) = std::copysign(cfg_.max_vels_joint[j], qdot_actual_(j));

            // 积分
            q_internal_ = q_internal_ + qdot_actual_ * dt_;

            // 限位
            for (uint j = 0; j < cfg_.dof; ++j)
            {
                if (q_internal_(j) < cfg_.min_joints[j])
                {
                    q_internal_(j) = cfg_.min_joints[j];
                    qdot_actual_.setZero(cfg_.dof);
                }
                if (q_internal_(j) > cfg_.max_joints[j])
                {
                    q_internal_(j) = cfg_.max_joints[j];
                    qdot_actual_.setZero(cfg_.dof);
                }
            }

            // push
            auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
            while (running_.load() && speed_running_.load() && !traj_queue_.push(q_internal_))
            {
                if (std::chrono::steady_clock::now() > deadline)
                {
                    push_failed = true;
                    JOINT_LOG_ERROR("[{}] speedJ: Timeout when pushing init point to queue!", cfg_.name);
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            if (push_failed) break;
            JOINT_LOG_DEBUG(
                "[{}] speedJ: Push {}. Speed cur {} tar {}", cfg_.name, formatJoint(q_internal_),
                formatJoint(qdot_actual_), formatJoint(target)
            );
        }
        if (push_failed) break;

        if (want_stop && qdot_actual_.norm() < 1e-4)
        {
            JOINT_LOG_INFO("[{}] speedJ: Stopped ({})", cfg_.name, explicit_stop ? "explicit" : "timeout");
            break;
        }

        std::this_thread::sleep_until(next);
        next += period;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (running_.load() && !traj_queue_.empty())
    {
        if (std::chrono::steady_clock::now() > deadline)
        {
            JOINT_LOG_WARN("[{}] speedJ exit: Queue drain timeout!", cfg_.name);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    motion_state_.store(MotionState::IDLE);
    speed_running_.store(false);
    JOINT_LOG_INFO("[{}] speedJ: Thread exit.", cfg_.name);
}

} // namespace joint_driver