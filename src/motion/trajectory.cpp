#include "motion/trajectory.h"
#include "utils/logger.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace joint_driver
{

// ========== TrajectoryPlanner Implementation ==========
TrajectoryPlanner::TrajectoryPlanner(double max_vel, double max_accel, double max_jerk, double dt)
    : max_vel_(max_vel), max_accel_(max_accel), max_jerk_(max_jerk), dt_(dt)
{
}

SCurveTimings TrajectoryPlanner::solveSingleAxisTimings(double delta, double eps) const
{
    SCurveTimings out;

    // 位移为0，无需运动
    if (delta < eps)
    {
        out.kase = SCurveTimings::ZERO;
        out.T    = 0.0;
        return out;
    }

    double j = max_jerk_;
    double a = max_accel_;
    double v = max_vel_;

    // 计算速度极限对应的加速度时间
    double v_lim_by_j = a * a / j; // 加速度能否达到 a 的临界速度
    double t1_c, t2_c, t4_c, a1_c, vp_c;

    auto make = [&](double t1, double t2, double t4, double A1, double vp, SCurveTimings::Case kase)
    {
        SCurveTimings t;
        t.t1   = t1;
        t.t2   = t2;
        t.t4   = t4;
        t.A1   = A1;
        t.vp   = vp;
        t.T    = 4 * t1 + 2 * t2 + t4;
        t.kase = kase;
        t.J    = j;
        return t;
    };

    // ========== Case 1: 存在匀速段 ==========
    if (v >= v_lim_by_j) // 能达到最大加速度
    {
        t1_c = a / j;
        t2_c = std::max(0.0, v / a - t1_c);
        a1_c = a;
        vp_c = a1_c * (t1_c + t2_c);
    }
    else // 达不到最大加速度，速度受限
    {
        t1_c = std::sqrt(v / j);
        t2_c = 0.0;
        a1_c = j * t1_c;
        vp_c = v;
    }
    // 加速段位移
    double s_acc = a1_c * (t1_c * t1_c + 1.5 * t1_c * t2_c + 0.5 * t2_c * t2_c);
    // 需要匀速段的位移
    double s_const_needed = delta - 2.0 * s_acc;
    if (s_const_needed >= -eps)
    {
        t4_c = s_const_needed / std::max(vp_c, eps);
        if (t4_c >= 0) return make(t1_c, t2_c, t4_c, a1_c, vp_c, SCurveTimings::CRUISE);
    }

    // ========== Case 2: 无匀速段，加速度达到极限 ==========
    // 解方程: s = 2*a*t1² + 3*a*t1*t2 + a*t2²
    if (v >= v_lim_by_j)
    {
        t1_c        = a / j;
        double disc = t1_c * t1_c + 4.0 * delta / a;
        if (disc >= -eps)
        {
            t2_c = (-3.0 * t1_c + std::sqrt(disc)) / 2.0;
            if (t2_c >= -eps)
            {
                a1_c = a;
                vp_c = a1_c * (t1_c + t2_c);
                if (vp_c <= v + eps) return make(t1_c, t2_c, 0.0, a1_c, vp_c, SCurveTimings::NOCRUISE_A);
            }
        }
    }

    // ========== Case 3: 无匀速段，速度达到极限 ==========
    // 解方程: vp = v, 求 t1, t2
    if (v >= v_lim_by_j)
    {
        t1_c = a / j;
        t2_c = v / a - t1_c;
        a1_c = a;
        if (t2_c >= -eps)
        {
            t2_c          = std::max(0.0, t2_c);
            double s_calc = a1_c * t1_c * t1_c + 3 * t1_c * t2_c + t2_c * t2_c;
            if (std::abs(delta - s_calc) <= eps) return make(t1_c, t2_c, 0.0, a1_c, v, SCurveTimings::NOCRUISE_V);
        }
    }
    else
    {
        t1_c          = std::sqrt(v / j);
        a1_c          = j * t1_c;
        double s_calc = 2.0 * j * t1_c * t1_c * t1_c;
        if (std::abs(delta - s_calc) <= eps) return make(t1_c, 0.0, 0.0, a1_c, v, SCurveTimings::NOCRUISE_V);
    }

    // ========== Case 4: 无匀速段，短距离运动 ==========
    // 从三种方案中选择总时间最短的
    struct Candidate
    {
        double t1; // 加加速/减减速时间
        double A1; // 峰值加速度
        double vp; // 峰值速度
        double T;  // 总时间
        bool valid;
    };

    std::vector<Candidate> candidates;
    // (i) jerk active: 由 jerk 限制决定
    {
        double t1 = std::cbrt(delta / (2.0 * j));
        double A1 = j * t1;
        double vp = j * t1 * t1;
        if (A1 <= a + eps && vp <= v + eps) candidates.push_back({t1, A1, vp, 4.0 * t1});
    }
    // (ii) acceleration active: 由加速度限制决定
    // s = 2 * a * t1²
    {
        double t1    = std::sqrt(delta / (2.0 * a));
        double A1    = a;
        double vp    = A1 * t1;
        double j_eff = A1 / t1;
        if (vp <= v + eps && j_eff <= j + eps) candidates.push_back({t1, A1, vp, 4.0 * t1});
    }
    // (iii) velocity active: 由速度限制决定
    // s = 2 * v * t1
    {
        double t1    = delta / (2.0 * v);
        double vp    = v;
        double A1    = vp / t1;
        double j_eff = A1 / t1;
        if (A1 <= a + eps && j_eff <= j + eps) candidates.push_back({t1, A1, vp, 4.0 * t1});
    }

    // 选择总时间最短的有效方案
    if (!candidates.empty())
    {
        auto best = *std::min_element(
            candidates.begin(), candidates.end(), [](const Candidate& x, const Candidate& y) { return x.T < y.T; }
        );
        return make(best.t1, 0.0, 0.0, best.A1, best.vp, SCurveTimings::NOCRUISE_J);
    }

    return make(0.0, 0.0, 0.0, 0.0, 0.0, SCurveTimings::ZERO);
}

void TrajectoryPlanner::sampleSingleAxis(
    double delta, int sign, const SCurveTimings& tm, double t, double& q, double& dq, double& ddq
)
{
    const double j  = tm.J;
    const double t1 = tm.t1, t2 = tm.t2, t4 = tm.t4;
    const double A1 = tm.A1, vp = tm.vp;
    const double sgn = (sign >= 0) ? 1.0 : -1.0;

    // Time segment boundaries
    const double T1 = t1;
    const double T2 = T1 + t2;
    const double T3 = T2 + t1;
    const double T4 = T3 + t4;
    const double T5 = T4 + t1;
    const double T6 = T5 + t2;
    const double T7 = T6 + t1;

    t = std::max(0.0, std::min(t, T7));

    // Accelerating side constants
    const double v1     = 0.5 * j * t1 * t1;
    const double s1     = (1.0 / 6.0) * j * t1 * t1 * t1;
    const double v2     = v1 + A1 * t2;
    const double s2     = s1 + v1 * t2 + 0.5 * A1 * t2 * t2;
    const double v3     = v2 + A1 * t1 - 0.5 * j * t1 * t1;
    const double s3     = s2 + v2 * t1 + 0.5 * A1 * t1 * t1 - (1.0 / 6.0) * j * t1 * t1 * t1;
    const double s4_end = s3 + v3 * t4;

    if (t < T1)
    {
        double u = t;
        ddq      = j * u;
        dq       = 0.5 * j * u * u;
        q        = (1.0 / 6.0) * j * u * u * u;
    }
    else if (t < T2)
    {
        double u = t - T1;
        ddq      = A1;
        dq       = v1 + A1 * u;
        q        = s1 + v1 * u + 0.5 * A1 * u * u;
    }
    else if (t < T3)
    {
        double u = t - T2;
        ddq      = A1 - j * u;
        dq       = v2 + A1 * u - 0.5 * j * u * u;
        q        = s2 + v2 * u + 0.5 * A1 * u * u - (1.0 / 6.0) * j * u * u * u;
    }
    else if (t < T4)
    {
        double u = t - T3;
        ddq      = 0;
        dq       = v3;
        q        = s3 + v3 * u;
    }
    else if (t < T5)
    {
        double u = t - T4;
        ddq      = -j * u;
        dq       = v3 - 0.5 * j * u * u;
        q        = s4_end + v3 * u - (1.0 / 6.0) * j * u * u * u;
    }
    else if (t < T6)
    {
        double u  = t - T5;
        ddq       = -A1;
        double v5 = v3 - 0.5 * j * t1 * t1;
        double s5 = s4_end + v3 * t1 - (1.0 / 6.0) * j * t1 * t1 * t1;
        dq        = v5 - A1 * u;
        q         = s5 + v5 * u - 0.5 * A1 * u * u;
    }
    else
    {
        double u  = t - T6;
        ddq       = -A1 + j * u;
        double v5 = v3 - 0.5 * j * t1 * t1;
        double s5 = s4_end + v3 * t1 - (1.0 / 6.0) * j * t1 * t1 * t1;
        double v6 = v5 - A1 * t2;
        double s6 = s5 + v5 * t2 - 0.5 * A1 * t2 * t2;
        dq        = v6 - A1 * u + 0.5 * j * u * u;
        q         = s6 + v6 * u - 0.5 * A1 * u * u + (1.0 / 6.0) * j * u * u * u;
    }

    q *= sgn;
    dq *= sgn;
    ddq *= sgn;
}

std::vector<JointVector> TrajectoryPlanner::planMoveJ(const JointVector& start, const JointVector& goal)
{
    std::vector<JointVector> points;
    int n = static_cast<int>(start.size());
    if (goal.size() != n)
    {
        JOINT_LOG_ERROR("[planMoveJ] Goal vector size does not match start vector size!");
        return points;
    }

    // Compute displacement for each joint
    std::vector<double> delta(n);
    std::vector<double> sgn(n, 1.0);
    for (int i = 0; i < n; ++i)
    {
        double diff = goal(i) - start(i);
        delta[i]    = std::abs(diff);
        sgn[i]      = (diff >= 0) ? 1.0 : -1.0;
    }

    // Compute timings for each joint
    std::vector<SCurveTimings> timings(n);
    double T_sync = 0.0;
    for (int i = 0; i < n; ++i)
    {
        timings[i] = solveSingleAxisTimings(delta[i]);
        T_sync     = std::max(T_sync, timings[i].T);
    }

    // Scale timings to synchronize
    for (int i = 0; i < n; ++i)
    {
        if (timings[i].T > 0)
        {
            double ratio = T_sync / timings[i].T;
            timings[i].t1 *= ratio;
            timings[i].t2 *= ratio;
            timings[i].t4 *= ratio;
            timings[i].A1 /= (ratio * ratio);
            timings[i].vp /= ratio;
            timings[i].J /= (ratio * ratio * ratio);
            timings[i].T = T_sync;
        }
        else
        {
            timings[i].T = T_sync;
        }
    }
    total_time_ = T_sync;

    // Generate points
    int num_points = static_cast<int>(std::ceil(T_sync / dt_)) + 1;
    points.reserve(num_points);

    for (uint k = 0; k < num_points; ++k)
    {
        double t = std::min(k * dt_, T_sync);
        JointVector q(n);

        for (uint i = 0; i < n; ++i)
        {
            double q_i, dq_i, ddq_i;
            sampleSingleAxis(delta[i], static_cast<int>(sgn[i]), timings[i], t, q_i, dq_i, ddq_i);
            q(i) = start(i) + q_i;
        }

        points.push_back(q);
    }

    return points;
}

} // namespace joint_driver