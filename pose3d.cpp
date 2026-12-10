#include "pose3d.h"
#include <cmath>
#include <iostream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/calib3d/calib3d.hpp>

// 构造函数
// 弧度
Pose3D::Pose3D(double x, double y, double z, double yaw, double pitch, double roll)
{
    translation_ = Eigen::Vector3d(x, y, z);
    setEulerAngles(yaw, pitch, roll);
}

Pose3D::Pose3D() : translation_(Eigen::Vector3d::Zero()), quaterniond_(Eigen::Quaterniond::Identity()) {}

Pose3D::Pose3D(const Eigen::Quaterniond& quaterniond, const Eigen::Vector3d& translation)
    : translation_(translation), quaterniond_(quaterniond.normalized()) {}

Pose3D::Pose3D(const Eigen::Matrix3d& rotation_matrix, const Eigen::Vector3d& translation)
    : translation_(translation), quaterniond_(Eigen::Quaterniond(rotation_matrix)) {}

Pose3D::Pose3D(const Eigen::Matrix4d& transform_matrix)
{
    quaterniond_ = Eigen::Quaterniond(transform_matrix.block<3,3>(0,0)).normalized();
    translation_ = transform_matrix.block<3,1>(0,3);
}

// --------------------- OpenCV构造函数实现 ---------------------
Pose3D::Pose3D(const cv::Mat& rotation_mat, const cv::Mat& translation_mat)
{
    // 验证平移矩阵
    if (translation_mat.type() != CV_64FC1 || translation_mat.rows != 3 || translation_mat.cols != 1)
        throw std::invalid_argument("Translation matrix must be 3x1 CV_64FC1");

    // 验证旋转矩阵
    if (rotation_mat.type() != CV_64FC1 || rotation_mat.rows != 3 || rotation_mat.cols != 3)
        throw std::invalid_argument("Rotation matrix must be 3x3 CV_64FC1");

    // Eigen与OpenCV转换
    cv::cv2eigen(translation_mat, translation_);
    Eigen::Matrix3d eigen_rot;
    cv::cv2eigen(rotation_mat, eigen_rot);
    quaterniond_ = Eigen::Quaterniond(eigen_rot).normalized();
}

Pose3D::Pose3D(const cv::Mat& transform_mat)
{
    // 验证变换矩阵
    if (transform_mat.type() != CV_64FC1 || transform_mat.rows != 4 || transform_mat.cols != 4)
        throw std::invalid_argument("Transform matrix must be 4x4 CV_64FC1");

    // 提取旋转和平移
    Eigen::Matrix4d eigen_mat;
    cv::cv2eigen(transform_mat, eigen_mat);
    quaterniond_ = Eigen::Quaterniond(eigen_mat.block<3,3>(0,0)).normalized();
    translation_ = eigen_mat.block<3,1>(0,3);
}

// 设置函数
void Pose3D::setTranslation(const Eigen::Vector3d& translation)
{
    translation_ = translation;
}

void Pose3D::setQuaterniond(const Eigen::Quaterniond& quaterniond)
{
    quaterniond_ = quaterniond.normalized();
}

void Pose3D::setRotationMatrix(const Eigen::Matrix3d& rotation_matrix)
{
    quaterniond_ = Eigen::Quaterniond(rotation_matrix).normalized();
}

void Pose3D::setEulerAngles(double yaw, double pitch, double roll)
{
    quaterniond_ = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

void Pose3D::setTransformMatrix(const Eigen::Matrix4d& transform_matrix)
{
    quaterniond_ = Eigen::Quaterniond(transform_matrix.block<3,3>(0,0)).normalized();
    translation_ = transform_matrix.block<3,1>(0,3);
}
// --------------------- OpenCV设置函数 ---------------------
void Pose3D::setTranslationMat(const cv::Mat& translation)
{
    if (translation.type() != CV_64FC1 || translation.rows != 3 || translation.cols != 1)
        throw std::invalid_argument("setTranslationMat(): Input must be 3x1 CV_64FC1");
    cv::cv2eigen(translation, translation_);
}

void Pose3D::setRotationMat(const cv::Mat& rotation)
{
    if (rotation.type() != CV_64FC1 || rotation.rows != 3 || rotation.cols != 3)
        throw std::invalid_argument("setRotationMat(): Input must be 3x3 CV_64FC1");
    Eigen::Matrix3d eigen_rot;
    cv::cv2eigen(rotation, eigen_rot);
    quaterniond_ = Eigen::Quaterniond(eigen_rot).normalized();
}

void Pose3D::setTransformMat(const cv::Mat& transform)
{
    if (transform.type() != CV_64FC1 || transform.rows != 4 || transform.cols != 4)
        throw std::invalid_argument("setTransformMat(): Input must be 4x4 CV_64FC1");
    Eigen::Matrix4d eigen_mat;
    cv::cv2eigen(transform, eigen_mat);
    quaterniond_ = Eigen::Quaterniond(eigen_mat.block<3,3>(0,0)).normalized();
    translation_ = eigen_mat.block<3,1>(0,3);
}

void Pose3D::setRodriguesVec(const cv::Mat& rvec)
{
    if (rvec.type() != CV_64FC1 || rvec.total() != 3)
        throw std::invalid_argument("setRodriguesVec(): Input must be 3x1 CV_64FC1");
    cv::Mat rotation_mat;
    cv::Rodrigues(rvec, rotation_mat);
    setRotationMat(rotation_mat);
}

// 获取函数
Eigen::Vector3d Pose3D::translation() const
{
    return translation_;
}

Eigen::Quaterniond Pose3D::quaternion() const
{
    return quaterniond_;
}

Eigen::Matrix3d Pose3D::rotationMatrix() const
{
    return quaterniond_.toRotationMatrix();
}

Eigen::Vector3d Pose3D::eulerAngles() const
{
    return normalizeEulerAngles(); // Z-Y-X顺序
}

Eigen::Matrix4d Pose3D::matrix() const
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3,3>(0,0) = rotationMatrix();
    T.block<3,1>(0,3) = translation_;
    return T;
}

// 位姿操作
Pose3D Pose3D::operator*(const Pose3D& other) const
{
    return Pose3D(
                quaterniond_ * other.quaterniond_,
                quaterniond_ * other.translation_ + translation_
    );
}

Pose3D Pose3D::inverse() const
{
    Eigen::Quaterniond inv_rot = quaterniond_.conjugate(); // 等同于inverse()
    return Pose3D(inv_rot, inv_rot * (-translation_));
//    Eigen::Quaterniond inv_rot = quaterniond_.inverse();
//    return Pose3D(inv_rot, inv_rot * (-translation_));
}

Eigen::Vector3d Pose3D::transformPoint(const Eigen::Vector3d& point) const
{
    return quaterniond_ * point + translation_;
}

Eigen::Vector3d Pose3D::transformVector(const Eigen::Vector3d& vector) const
{
    return quaterniond_ * vector;
}

// 实用函数
Eigen::Vector3d Pose3D::normalizeEulerAngles() const
{
    Eigen::Vector3d euler = quaterniond_.matrix().eulerAngles(2, 1, 0);
    double yaw   = euler[0];
    double pitch = euler[1];
    double roll  = euler[2];
    // 如果 pitch 不在 [-π/2, π/2]，则进行等价变换
    if (pitch > M_PI/2)
    {
        pitch = M_PI - pitch;
        yaw += M_PI;
        roll += M_PI;
    }
    else if (pitch < -M_PI/2)
    {
        pitch = -M_PI - pitch;
        yaw += M_PI;
        roll += M_PI;
    }

    // 对角度做模 2π 处理
    yaw = fmod(yaw + M_PI, 2 * M_PI);
    yaw = (yaw <= 0) ? yaw + M_PI : yaw - M_PI;

    roll = fmod(roll + M_PI, 2 * M_PI);
    roll = (roll <= 0) ? roll + M_PI : roll - M_PI;

    return Eigen::Vector3d(yaw, pitch, roll);
}

bool Pose3D::isApprox(const Pose3D& other, double translation_tol, double rotation_tol) const
{
    return translation_.isApprox(other.translation_, translation_tol) &&
           quaterniond_.isApprox(other.quaterniond_, rotation_tol);
}

void Pose3D::normalizeRotation()
{
    quaterniond_.normalize();
}

std::string Pose3D::print(const std::string& name) const
{
    std::stringstream ss;
    if (!name.empty()) ss << name + ":\n";

    ss << "Translation: " << translation_.transpose() << "\n";

    Eigen::Vector3d euler = eulerAngles();
    ss << "Euler angles (yaw-pitch-roll): "
       << euler.transpose() * 180/M_PI << " deg\n";

    ss << "Quaternion (w,x,y,z): "
       << quaterniond_.w() << ", "
       << quaterniond_.x() << ", "
       << quaterniond_.y() << ", "
       << quaterniond_.z();

//    ss << "Rotation matrix:\n" << rotationMatrix() << "\n";
//    ss << "Transformation matrix:\n" << matrix() << "\n";
    return ss.str();
}

// 静态函数
Pose3D Pose3D::identity()
{
    return Pose3D();
}

Pose3D Pose3D::fromTranslation(const Eigen::Vector3d& translation)
{
    return Pose3D(Eigen::Quaterniond::Identity(), translation);
}

Pose3D Pose3D::fromRotation(const Eigen::Quaterniond& rotation)
{
    return Pose3D(rotation, Eigen::Vector3d::Zero());
}

Pose3D Pose3D::fromEulerAngles(double yaw, double pitch, double roll)
{
    Pose3D pose;
    pose.setEulerAngles(yaw, pitch, roll);
    return pose;
}

// --------------------- Eigen → OpenCV 转换 ---------------------
cv::Mat Pose3D::translationMat() const
{
    cv::Mat cv_translation;
    cv::eigen2cv(translation_, cv_translation);
    return cv_translation;  // 返回3x1 CV_64F
}

cv::Mat Pose3D::rotationMat() const
{
    cv::Mat cv_rotation;
    cv::eigen2cv(rotationMatrix(), cv_rotation);
    return cv_rotation;  // 返回3x3 CV_64F
}

cv::Mat Pose3D::quaternionMat() const
{
    cv::Mat cv_quat(4, 1, CV_64F);
    cv_quat.at<double>(0) = quaterniond_.w();
    cv_quat.at<double>(1) = quaterniond_.x();
    cv_quat.at<double>(2) = quaterniond_.y();
    cv_quat.at<double>(3) = quaterniond_.z();
    return cv_quat;  // 返回4x1 CV_64F [w,x,y,z]
}

cv::Mat Pose3D::transformMat() const
{
    cv::Mat cv_transform;
    cv::eigen2cv(matrix(), cv_transform);
    return cv_transform;  // 返回4x4 CV_64F
}

cv::Mat Pose3D::eulerAnglesMat() const
{
    cv::Mat cv_euler;
    cv::eigen2cv(eulerAngles(), cv_euler);
    return cv_euler;  // 返回3x1 CV_64F (Z-Y-X顺序)
}

// --------------------- OpenCV → Eigen 转换 ---------------------
Pose3D Pose3D::fromTranslationMat(const cv::Mat& translation)
{
    Eigen::Vector3d eigen_trans;
    cv::cv2eigen(translation, eigen_trans);
    return Pose3D(Eigen::Quaterniond::Identity(), eigen_trans);
}

Pose3D Pose3D::fromRotationMat(const cv::Mat& rotation)
{
    Eigen::Matrix3d eigen_rot;
    cv::cv2eigen(rotation, eigen_rot);
    return Pose3D(Eigen::Quaterniond(eigen_rot), Eigen::Vector3d::Zero());
}

Pose3D Pose3D::fromTransformMat(const cv::Mat& transform)
{
    Eigen::Matrix4d eigen_transform;
    cv::cv2eigen(transform, eigen_transform);
    return Pose3D(eigen_transform);
}

Pose3D Pose3D::fromQuaternionMat(const cv::Mat& quat)
{
    Eigen::Quaterniond eigen_quat(
        quat.at<double>(0),  // w
        quat.at<double>(1),  // x
        quat.at<double>(2),  // y
        quat.at<double>(3)   // z
    );
    return Pose3D(eigen_quat.normalized(), Eigen::Vector3d::Zero());
}

bool Pose3D::isZero()
{
    if(std::abs(translation_.x()) < 0.01 && std::abs(translation_.y()) < 0.01
            && std::abs(translation_.z()) < 0.01)
        return true;
    return false;
}
