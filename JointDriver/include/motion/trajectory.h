#ifndef JOINT_DRIVER_MOTION_TRAJECTORY_H
#define JOINT_DRIVER_MOTION_TRAJECTORY_H

#include <vector>

#include "common/types.h"

namespace joint_driver
{

struct SCurveTimings
{
    double t1{0}; // Jerk-up duration
    double t2{0}; // Constant acceleration duration
    double t4{0}; // Constant velocity duration
    double A1{0}; // Peak acceleration
    double vp{0}; // Peak velocity
    double T{0};  // Total time
    double J{0};  // Jerk value

    enum Case
    {
        ZERO,
        CRUISE,
        NOCRUISE_A,
        NOCRUISE_V,
        NOCRUISE_J
    } kase{ZERO};
};

class TrajectoryPlanner
{
public:
    TrajectoryPlanner(
        double max_vel = 0.2, double max_accel = 5.0, double max_jerk = 50.0,
        double dt = 0.01
    );
    ~TrajectoryPlanner() = default;

    std::vector<JointVector> planMoveJ(const JointVector& start, const JointVector& goal);

    // std::vector<JointVector> planMoveL(
    //     const Pose& start_pose, const Pose& goal_pose, const Kinematics& kinematics
    // );

    double duration() const { return total_time_; }

    void setMaxJerk(double j) { max_jerk_ = j; }
    void setMaxAccel(double a) { max_accel_ = a; }
    void setMaxVel(double v) { max_vel_ = v; }
    void setDt(double dt) { dt_ = dt; }

private:
    double max_vel_;    // Maximum velocity (rad/s)
    double max_accel_;  // Maximum acceleration (rad/s²)
    double max_jerk_;   // Maximum jerk (rad/s³)
    double dt_;         // Time step (seconds)
    double total_time_; // Total time (seconds)

    SCurveTimings solveSingleAxisTimings(double delta, double eps = 1e-5) const;
    void sampleSingleAxis(
        double delta, int sign, const SCurveTimings& tm, double t, double& q, double& dq,
        double& ddq
    );
};


} // namespace joint_driver

#endif // JOINT_DRIVER_MOTION_TRAJECTORY_H