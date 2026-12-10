#include <Eigen/Geometry>
#include <Eigen/Dense>

#include "common/types.h"

namespace joint_driver
{

// Pose implementation
Pose::Pose(const Vector3d& pos, const Vector3d& euler) : position(pos)
{
    Eigen::AngleAxisd roll(euler.x(), Vector3d::UnitX());
    Eigen::AngleAxisd pitch(euler.y(), Vector3d::UnitY());
    Eigen::AngleAxisd yaw(euler.z(), Vector3d::UnitZ());
    orientation = yaw * pitch * roll;
}

Pose Pose::fromMatrix(const Matrix4d& T)
{
    Pose pose;
    pose.position    = T.block<3, 1>(0, 3);
    pose.orientation = Quaternion(T.block<3, 3>(0, 0));
    return pose;
}

Matrix4d Pose::toMatrix() const
{
    Matrix4d T          = Matrix4d::Identity();
    T.block<3, 3>(0, 0) = orientation.toRotationMatrix();
    T.block<3, 1>(0, 3) = position;
    return T;
}

Vector3d Pose::toEuler() const
{
    Vector3d euler;
    Eigen::Matrix3d R = orientation.toRotationMatrix();

    euler.y() = std::asin(-R(2, 0));
    if (std::cos(euler.y()) > 1e-6)
    {
        euler.x() = std::atan2(R(2, 1), R(2, 2));
        euler.z() = std::atan2(R(1, 0), R(0, 0));
    }
    else
    {
        euler.x() = std::atan2(-R(1, 2), R(1, 1));
        euler.z() = 0;
    }

    return euler;
}

bool Pose::operator==(const Pose& other) const
{ return position.isApprox(other.position, 1e-6) && orientation.coeffs().isApprox(other.orientation.coeffs(), 1e-6); }

} // namespace joint_driver