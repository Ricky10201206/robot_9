/**
 * @file kinematics_dls.cpp
 * @brief Damped Least Squares (DLS) inverse kinematics
 */

#include "motion/kinematics.h"

#include <cmath>
#include <Eigen/LU>

namespace joint_driver
{

static constexpr int MAX_ITERATIONS   = 100;
static constexpr double TOLERANCE_POS = 1e-6;
static constexpr double TOLERANCE_ORI = 1e-6;
static constexpr double LAMBDA        = 0.01; // Damping factor
static constexpr double LEARNING_RATE = 0.5;

/**
 * @brief Convert rotation error to so(3) vector
 */
static Vector3d rotationErrorToVector(const Pose& current, const Pose& target)
{
    Matrix3d R_err = target.orientation.toRotationMatrix() *
                     current.orientation.toRotationMatrix().transpose();
    Eigen::AngleAxisd aa(R_err);
    return aa.axis() * aa.angle();
}

JointVector
Kinematics::inverseDLS(const Pose& target, const JointVector& initial_guess) const
{
    if (dof_ == 0) { return JointVector(); }

    // Initialize
    JointVector q = initial_guess;
    if (q.size() != dof_) { q = JointVector::Zero(dof_); }

    for (int iter = 0; iter < MAX_ITERATIONS; ++iter)
    {
        // Current pose
        Pose current = forward(q);

        // Position error
        Vector3d e_pos = target.position - current.position;

        // Orientation error
        Vector3d e_ori = rotationErrorToVector(current, target);

        // Check convergence
        if (e_pos.norm() < TOLERANCE_POS && e_ori.norm() < TOLERANCE_ORI) { break; }

        // Compute Jacobian numerically
        Eigen::MatrixXd J(6, dof_);
        const double delta = 1e-6;

        for (int j = 0; j < dof_; ++j)
        {
            JointVector q_perturb = q;
            q_perturb(j) += delta;
            Pose perturbed = forward(q_perturb);

            // Position Jacobian
            Vector3d pos_diff   = perturbed.position - current.position;
            J.block<3, 1>(0, j) = pos_diff / delta;

            // Orientation Jacobian
            Matrix3d R_diff = perturbed.orientation.toRotationMatrix() *
                              current.orientation.toRotationMatrix().transpose();
            Eigen::AngleAxisd aa(R_diff);
            J.block<3, 1>(3, j) = aa.axis() * aa.angle() / delta;
        }

        // Error vector
        Vector6d e;
        e.head<3>() = e_pos;
        e.tail<3>() = e_ori;

        // DLS solution: dq = J^T * (J*J^T + λ²I)^{-1} * e
        Eigen::MatrixXd JJt = J * J.transpose();
        Eigen::MatrixXd I6  = Eigen::MatrixXd::Identity(6, 6);
        Eigen::MatrixXd M   = JJt + LAMBDA * LAMBDA * I6; // 6×6矩阵
        Eigen::VectorXd dq  = J.transpose() * M.ldlt().solve(e);

        // Update joint angles
        q += LEARNING_RATE * dq;
    }

    return q;
}

} // namespace joint_driver