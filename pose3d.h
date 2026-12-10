#ifndef POSE3D_H
#define POSE3D_H

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <string>

class Pose3D {
public:
    // 构造函数
    Pose3D();
    Pose3D(double x, double y, double z, double yaw, double pitch, double roll);
    Pose3D(const Eigen::Quaterniond& quaterniond, const Eigen::Vector3d& translation);
    Pose3D(const Eigen::Matrix3d& rotation_matrix, const Eigen::Vector3d& translation);
    explicit Pose3D(const Eigen::Matrix4d& transform_matrix);
    // OpenCV构造函数（需显式指定矩阵类型）
    explicit Pose3D(const cv::Mat& rotation_mat, const cv::Mat& translation_mat);
    explicit Pose3D(const cv::Mat& transform_mat);

    // 设置函数
    void setTranslation(const Eigen::Vector3d& translation);
    void setQuaterniond(const Eigen::Quaterniond& quaterniond);
    void setRotationMatrix(const Eigen::Matrix3d& rotation_matrix);
    void setEulerAngles(double yaw, double pitch, double roll);
    void setTransformMatrix(const Eigen::Matrix4d& transform_matrix);
    // OpenCV设置函数
    void setTranslationMat(const cv::Mat& translation);
    void setRotationMat(const cv::Mat& rotation);
    void setTransformMat(const cv::Mat& transform);
    void setRodriguesVec(const cv::Mat& rvec);  // 新增旋转向量支持

    // 获取函数
    Eigen::Vector3d translation() const;
    Eigen::Quaterniond quaternion() const;
    Eigen::Matrix3d rotationMatrix() const;
    Eigen::Vector3d eulerAngles() const; // Z-Y-X顺序 (yaw-pitch-roll)
    Eigen::Matrix4d matrix() const;

    // 位姿操作
    Pose3D operator*(const Pose3D& other) const;
    Pose3D inverse() const;
    Eigen::Vector3d transformPoint(const Eigen::Vector3d& point) const;
    Eigen::Vector3d transformVector(const Eigen::Vector3d& vector) const;

    // 实用函数
    Eigen::Vector3d normalizeEulerAngles() const;
    bool isApprox(const Pose3D& other, double translation_tol = 1e-6, double rotation_tol = 1e-6) const;
    void normalizeRotation();
    std::string print(const std::string& name = "") const;

    // 静态函数
    static Pose3D identity();
    static Pose3D fromTranslation(const Eigen::Vector3d& translation);
    static Pose3D fromRotation(const Eigen::Quaterniond& rotation);
    static Pose3D fromEulerAngles(double yaw, double pitch, double roll);

    // OpenCV 转换接口
    cv::Mat translationMat() const; // Eigen::Vector3d → cv::Mat (3x1)
    cv::Mat rotationMat() const;    // Eigen::Matrix3d → cv::Mat (3x3)
    cv::Mat quaternionMat() const;  // Eigen::Quaterniond → cv::Mat (4x1)
    cv::Mat transformMat() const;   // Eigen::Matrix4d → cv::Mat (4x4)
    cv::Mat eulerAnglesMat() const; // Eigen::Vector3d → cv::Mat (3x1)

    // 静态构造函数（从OpenCV数据创建）
    static Pose3D fromTranslationMat(const cv::Mat& translation);
    static Pose3D fromRotationMat(const cv::Mat& rotation);
    static Pose3D fromTransformMat(const cv::Mat& transform);
    static Pose3D fromQuaternionMat(const cv::Mat& quat);

    bool isZero();

private:
    Eigen::Vector3d translation_;
    Eigen::Quaterniond quaterniond_;
};

#endif // POSE3D_H
