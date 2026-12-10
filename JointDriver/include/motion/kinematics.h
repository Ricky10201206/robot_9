#ifndef JOINT_DRIVER_MOTION_KINEMATICS_H
#define JOINT_DRIVER_MOTION_KINEMATICS_H

#include <vector>

#include "common/config.h"
#include "utils/pose3d.h"

namespace joint_driver
{

struct IKResult
{
    JointVector q;
    uint32_t error   = SUCCESS;
    int iterations   = 0;
    double pos_error = 0.0;
    double ori_error = 0.0;
};

// Kinematics solver for serial manipulator
class Kinematics
{
public:
    explicit Kinematics(const RobotConfig& cfg);
    ~Kinematics() = default;
    Pose3D forward(const JointVector& joints) const;
    IKResult inverse(const Pose3D& target, const JointVector& q) const;
    IKResult inverseAnalytic(const Pose3D& target, const JointVector& q) const;
    IKResult inverseDLS(const Pose3D& target, const JointVector& q) const;
#ifdef JOINT_DRIVER_USE_NLOPT
    JointVector inverseSQP(const Pose3D& target, const JointVector& initial_guess) const;
#endif
    // Closed form Jacobian
    Eigen::MatrixXd jacobian(const JointVector& joints) const;
    // Numerical Jacobian
    Eigen::MatrixXd jacobianNumeric(const JointVector& joints, const double delta = 1e-6) const;
    // Check if configuration is near singularity
    bool isNearSingular(const JointVector& joints, double threshold = 0.01) const;

private:
    // Helper: compute individual transform matrix for link i
    Matrix4d linkTransform(uint i, double theta) const;
    // Helper: compute all transforms (for Jacobian)
    std::vector<Matrix4d> computeAllTransforms(const JointVector& joints) const;
    Eigen::Vector3d rotationErrorToVector(const Matrix3d& R_cur, const Matrix3d& R_tar) const;

    RobotConfig cfg_;

    struct DLSParams
    {
        double lambda_nominal = 0.01;
        double lambda_max     = 0.5;
        double s_thresh       = 0.02;
        int max_iter          = 100;
        double tol_pos        = 1e-5;
        double tol_ori        = 1e-5;
        double learning_rate  = 0.5;
    };
    DLSParams dls_params_;
};

} // namespace joint_driver

#endif // JOINT_DRIVER_MOTION_KINEMATICS_H