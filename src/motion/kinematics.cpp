#include "motion/kinematics.h"

#include <cmath>
#include <Eigen/Geometry>

namespace joint_driver
{

Kinematics::Kinematics(const RobotConfig& cfg) : cfg_(cfg) {}

Matrix4d Kinematics::linkTransform(uint i, double theta) const
{
    double a     = cfg_.dh.a[i];
    double alpha = cfg_.dh.alpha[i];
    double d     = cfg_.dh.d[i];
    double th    = theta + cfg_.dh.theta[i];

    double ct = std::cos(th);
    double st = std::sin(th);
    double ca = std::cos(alpha);
    double sa = std::sin(alpha);

    // Modified DH parameters
    Matrix4d T;
    T << ct, -st, 0, a, st * ca, ct * ca, -sa, -d * sa, st * sa, ct * sa, ca, d * ca, 0, 0, 0, 1;

    return T;
}

std::vector<Matrix4d> Kinematics::computeAllTransforms(const JointVector& joints) const
{
    std::vector<Matrix4d> transforms;
    transforms.reserve(cfg_.dof + 1);

    Matrix4d T = Matrix4d::Identity();
    transforms.push_back(T);

    for (uint i = 0; i < cfg_.dof; ++i)
    {
        T = T * linkTransform(i, joints(i));
        transforms.push_back(T);
    }

    return transforms;
}

Pose3D Kinematics::forward(const JointVector& joints) const
{
    auto transforms = computeAllTransforms(joints);
    return Pose3D::fromMatrix(transforms.back());
}

IKResult Kinematics::inverse(const Pose3D& target, const JointVector& q0) const
{
    if (cfg_.dof == 3)
    {
        IKResult r = inverseAnalytic(target, q0);
        if (r.error == SUCCESS) return r;
        // 解析失败，降级 DLS
    }
    return inverseDLS(target, q0);
}

IKResult Kinematics::inverseAnalytic(const Pose3D& target, const JointVector& q0) const
{
    IKResult result;
    result.iterations = 0;

    // ---------- 1. 提取目标 ----------
    const double x = target.x();
    const double y = target.y();

    // 平面内姿态：绕 Z 轴的角度
    // 从四元数提取 yaw
    Eigen::Matrix3d R = target.rotationMatrix();
    const double phi  = std::atan2(R(1, 0), R(0, 0));
    JOINT_LOG_DEBUG("inverseAnalytic: target phi={}, yaw={}", phi * RAD2DEG, target.rz() * RAD2DEG);

    // ---------- 2. 连杆长度 ----------
    // 改进 DH 下，a[i] 是连杆 i 的长度
    const double L1 = cfg_.dh.a[1]; // 注意：改进 DH 的索引
    const double L2 = cfg_.dh.a[2];
    double L3       = (cfg_.dof == 3 ? 0.0 : cfg_.dh.a[3]);

    if (L1 <= 0 || L2 <= 0 || (cfg_.dof != 3 && L3 <= 0))
    {
        result.error = ERR_KINEMATICS_INVALID_INPUT;
        JOINT_LOG_ERROR("[inverseAnalytic] Invalid DH params: L1({}), L2({}) must be positive.", L1, L2);
        return result;
    }

    // ---------- 3. 腕点 ----------
    const double xw = x - L3 * std::cos(phi);
    const double yw = y - L3 * std::sin(phi);
    const double r2 = xw * xw + yw * yw;
    const double r  = std::sqrt(r2);

    // ---------- 4. 可达性检查 ----------
    const double cos_q2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
    if (cos_q2 > 1.0 + 1e-9 || cos_q2 < -1.0 - 1e-9)
    {
        result.error = ERR_KINEMATICS_NO_SOLUTION;
        JOINT_LOG_ERROR("[inverseAnalytic] Cosin(q2) out of range: {}", cos_q2);
        return result;
    }
    // clamp 到 [-1, 1]，防止浮点误差
    const double c2 = std::clamp(cos_q2, -1.0, 1.0);

    // ---------- 5. 两组解：肘上 / 肘下 ----------
    const double q2 = std::acos(c2);
    const double s2 = std::sin(q2);
    const double q1 = std::atan2(yw, xw) - std::atan2(L2 * s2, L1 + L2 * c2);
    const double q3 = phi - q1 - q2;
    JointVector sol = (Vector3d() << q1, q2, q3).finished();

    // ---------- 6. 角度归一化到 [-π, π] ----------
    for (int i = 0; i < 3; ++i) sol(i) = std::atan2(std::sin(sol(i)), std::cos(sol(i)));

    // ---------- 7. 验证 ----------
    Pose3D check     = forward(sol);
    result.pos_error = (target.translation() - check.translation()).norm();

    Eigen::Matrix3d R_check = check.rotationMatrix();
    double phi_check        = std::atan2(R_check(1, 0), R_check(0, 0));
    double dphi             = phi - phi_check;
    dphi                    = std::atan2(std::sin(dphi), std::cos(dphi)); // 归一化
    result.ori_error        = std::abs(dphi);
    JOINT_LOG_DEBUG("inverseAnalytic: check phi={}, yaw={}", phi_check * RAD2DEG, check.rz() * RAD2DEG);

    result.q = sol;
    if (result.pos_error < 1e-6 && result.ori_error < 1e-6) result.error = SUCCESS;
    else result.error = ERR_KINEMATICS_NO_SOLUTION;

    return result;
}

IKResult Kinematics::inverseDLS(const Pose3D& target, const JointVector& q0) const
{
    IKResult result;
    if (cfg_.dof == 0)
    {
        result.error = ERR_KINEMATICS_INVALID_INPUT;
        return result;
    }

    JointVector q = (q0.size() == (int)cfg_.dof) ? q0 : JointVector::Zero(cfg_.dof);

    // 初值先 clamp 到限位内
    for (uint i = 0; i < cfg_.dof; ++i) q(i) = std::clamp(q(i), cfg_.min_joints(i), cfg_.max_joints(i));

    for (int iter = 0; iter < dls_params_.max_iter; ++iter)
    {
        Pose3D current        = forward(q);
        Eigen::Vector3d e_pos = target.translation() - current.translation();
        Eigen::Vector3d e_ori = rotationErrorToVector(current.rotationMatrix(), target.rotationMatrix());

        result.pos_error  = e_pos.norm();
        result.ori_error  = e_ori.norm();
        result.iterations = iter;

        if (result.pos_error < dls_params_.tol_pos && result.ori_error < dls_params_.tol_ori)
        {
            result.q     = q;
            result.error = SUCCESS;
            return result;
        }

        Eigen::MatrixXd J = jacobian(q);

        Eigen::Matrix<double, 6, 1> e;
        e.head<3>() = e_pos;
        e.tail<3>() = e_ori;

        Eigen::MatrixXd JJt = J * J.transpose();
        Eigen::MatrixXd I6  = Eigen::MatrixXd::Identity(6, 6);
        double lam2         = dls_params_.lambda_nominal * dls_params_.lambda_nominal;
        Eigen::VectorXd dq  = J.transpose() * (JJt + lam2 * I6).ldlt().solve(e);

        // 软限位：接近限位时限制 dq 的符号
        for (uint i = 0; i < cfg_.dof; ++i)
        {
            const double margin = 0.1; // rad
            double dist_lo      = q(i) - cfg_.min_joints(i);
            double dist_hi      = cfg_.max_joints(i) - q(i);
            if (dist_lo < margin && dq(i) < 0) dq(i) *= std::max(0.0, dist_lo / margin);
            if (dist_hi < margin && dq(i) > 0) dq(i) *= std::max(0.0, dist_hi / margin);
        }

        q += dls_params_.learning_rate * dq;

        // 硬限位 clamp
        for (uint i = 0; i < cfg_.dof; ++i) q(i) = std::clamp(q(i), cfg_.min_joints(i), cfg_.max_joints(i));
    }

    // 跑满迭代，检查最终误差
    result.q          = q;
    Pose3D final_pose = forward(q);
    result.pos_error  = (target.translation() - final_pose.translation()).norm();
    result.ori_error  = rotationErrorToVector(final_pose.rotationMatrix(), target.rotationMatrix()).norm();

    if (result.pos_error < dls_params_.tol_pos * 10 && result.ori_error < dls_params_.tol_ori * 10)
        result.error = SUCCESS; // 放宽阈值，认为"够接近"
    else result.error = ERR_KINEMATICS_NO_SOLUTION;

    return result;
}

Eigen::MatrixXd Kinematics::jacobian(const JointVector& joints) const
{
    auto transforms = computeAllTransforms(joints);

    Eigen::MatrixXd J(6, cfg_.dof);
    Vector3d p_end = transforms.back().block<3, 1>(0, 3);

    for (int i = 0; i < cfg_.dof; ++i)
    {
        Vector3d z_prev = transforms[i + 1].block<3, 1>(0, 2);
        Vector3d p_prev = transforms[i + 1].block<3, 1>(0, 3);

        // Linear velocity part
        J.block<3, 1>(0, i) = z_prev.cross(p_end - p_prev);
        // Angular velocity part
        J.block<3, 1>(3, i) = z_prev;
    }

    return J;
}

Eigen::MatrixXd Kinematics::jacobianNumeric(const JointVector& q, const double delta) const
{
    Eigen::MatrixXd J(6, cfg_.dof);
    auto current = forward(q);
    const auto R = current.rotationMatrix();

    for (uint i = 0; i < cfg_.dof; ++i)
    {
        JointVector qp = q, qm = q;
        qp(i) += delta;
        qm(i) -= delta;
        auto pp = forward(qp);
        auto pm = forward(qm);

        J.block<3, 1>(0, i) = (pp.translation() - pm.translation()) / (2.0 * delta);

        Eigen::Matrix3d Rp = pp.rotationMatrix();
        Eigen::Matrix3d Rm = pm.rotationMatrix();
        Eigen::Matrix3d dR = Rp * Rm.transpose();
        Eigen::AngleAxisd aa(dR);
        J.block<3, 1>(3, i) = aa.axis() * aa.angle() / (2.0 * delta);
    }
    return J;
}

bool Kinematics::isNearSingular(const JointVector& joints, double threshold) const
{
    Eigen::MatrixXd J = jacobian(joints);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    double min_singular = svd.singularValues().minCoeff();
    return min_singular < threshold;
}

Eigen::Vector3d Kinematics::rotationErrorToVector(const Matrix3d& R_cur, const Matrix3d& R_tar) const
{
    Eigen::Matrix3d R_err = R_tar * R_cur.transpose();
    Eigen::AngleAxisd aa(R_err);
    return aa.axis() * aa.angle();
}

} // namespace joint_driver