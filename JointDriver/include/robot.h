#ifndef JOINT_DRIVER_ROBOT_H
#define JOINT_DRIVER_ROBOT_H

#include <memory>
#include <atomic>
#include <thread>
#include <vector>

#include "common/config.h"
#include "communication/bus_interface.h"
#include "utils/simple_queue.h"
#include "motion/trajectory.h"
#include "motion/kinematics.h"

namespace joint_driver
{

class Robot
{
public:
    Robot(const RobotConfig& cfg, const double dt);
    ~Robot();

    // Disable copy
    Robot(const Robot&)            = delete;
    Robot& operator=(const Robot&) = delete;
    // Enable move
    Robot(Robot&&)            = default;
    Robot& operator=(Robot&&) = default;
    void close();

    uint32_t moveJ(const JointVector& current, const JointVector& target, double vel);
    uint32_t moveJ(const JointVector& current, const Pose3D& target, double vel);
    uint32_t moveL(const JointVector& current, const Pose3D& target, double vel);
    bool writeToCommand(MotorCommand& cmd);
    uint32_t forwardKinematics(const JointVector& q, Pose3D& pose) const;
    MotionState motionState() const { return motion_state_.load(); }

    // speedL
    uint32_t startSpeedL(const JointVector& target, const JointVector& q_init);
    uint32_t updateSpeedLTarget(const JointVector& target);
    uint32_t stopSpeedL();

    // speedJ
    uint32_t startSpeedJ(const JointVector& target, const JointVector& q_init);
    uint32_t updateSpeedJTarget(const JointVector& target);
    uint32_t stopSpeedJ();

    uint dof() const { return cfg_.dof; }
    bool hasCartesian() const { return cfg_.use_cartesian; }
    RobotModel model() const { return cfg_.model; }
    std::vector<uint> motorIDs() const { return cfg_.joints_motor; }
    void clearTraj() { clear_requested_.store(true); }
    void invalidateLastTarget() { last_target_valid_.store(false); }

private:
    void speedlLoop();
    uint32_t stepSpeedLImpl(const JointVector& target, bool want_stop);
    void speedjLoop();

    // Core components
    std::unique_ptr<Kinematics> kinematics_;
    std::unique_ptr<TrajectoryPlanner> planner_;

    // Configuration
    RobotConfig cfg_;
    double dt_;
    uint key_joint_; // singularity

    std::atomic<MotionState> motion_state_{MotionState::IDLE};
    std::mutex move_mutex_;
    SimpleQueue<JointVector, 32768> traj_queue_;
    JointVector last_target_;
    std::atomic<bool> last_target_valid_{false};
    std::atomic<bool> clear_requested_{false};
    std::atomic<bool> move_filling_done_{false};

    // Speed
    int max_queue_size_ = 50;
    std::thread speed_thread_;
    std::atomic<bool> speed_running_{false};
    std::atomic<bool> speed_stop_requested_{false};
    std::mutex speed_mutex_;
    JointVector q_internal_;
    std::atomic<int64_t> last_update_ns_{0};
    // SpeedL
    std::array<bool, 6> cart_axes_enabled_;
    JointVector speedl_target_;
    JointVector v_actual_;
    // SpeedJ
    JointVector speedj_target_;
    JointVector qdot_actual_;

    // State
    std::atomic<bool> running_{false};
};

inline double rampAxis(double v_cur, double v_target, double a_max, double dt)
{
    const double dv     = v_target - v_cur;
    const double dv_max = a_max * dt;
    if (std::abs(dv) <= dv_max) return v_target;
    return v_cur + std::copysign(dv_max, dv);
}

inline double computeLambda(const Eigen::MatrixXd& J)
{
    static double speedl_lambda_nominal  = 0.01;
    static double speedl_lambda_max      = 0.5;
    static double speedl_singular_thresh = 0.01;

    double min_sing = 0.0;
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    min_sing = svd.singularValues().minCoeff();

    if (min_sing >= speedl_singular_thresh) return speedl_lambda_nominal;

    double ratio = (speedl_singular_thresh - min_sing) / speedl_singular_thresh;
    ratio        = std::clamp(ratio, 0.0, 1.0);
    return speedl_lambda_nominal + ratio * (speedl_lambda_max - speedl_lambda_nominal);
}
// 阻尼伪逆：(J^T J + λ²I)^{-1} J^T
inline Eigen::MatrixXd dampedPseudoInverse(const Eigen::MatrixXd& J, double lambda)
{
    const int n         = J.cols();
    Eigen::MatrixXd JtJ = J.transpose() * J;
    Eigen::MatrixXd I   = Eigen::MatrixXd::Identity(n, n);
    return (JtJ + lambda * lambda * I).inverse() * J.transpose();
}

} // namespace joint_driver

#endif // JOINT_DRIVER_ROBOT_H