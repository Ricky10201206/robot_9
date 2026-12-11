#pragma once
#include <algorithm>
#include <iostream>
#include <cmath>
#include <atomic>
#include <mutex>
#include <chrono>
#include <utility>

// 箱子状态: 位置和角度
struct BoxState 
{
    double x = 0.0;       // 当前位置(沿箱子x方向偏移, mm)
    double theta = 0.0;   // 当前角度(绕箱子y轴旋转, rad)
};

// =================  单变量PID控制器  =================
class PIDController 
{
  private:
    double kp, ki, kd, output_limit;
    double integral, prev_error;

  public:
    PIDController(double kp = 0.0, double ki = 0.0, double kd = 0.0, double limit = 0.0)
        : kp(kp), ki(ki), kd(kd), output_limit(limit),
          integral(0.0), prev_error(0.0) {}

    void reset() 
    {
      integral = 0.0;
      prev_error = 0.0;
    }

    // 输入目标值和当前值, 输出控制量(偏置)
    double compute(double target, double current, double dt) 
    {
      double error = target - current;

      // 比例项
      double p_term = kp * error;

      // 积分项(含抗积分饱和)
      integral += error * dt;
      integral = std::max(std::min(integral, 1.0), -1.0);
      double i_term = ki * integral;

      // 微分项
      double derivative = (dt > 1e-9) ? (error - prev_error) / dt : 0.0;
      double d_term = kd * derivative;

      double output = p_term + i_term + d_term;
      // 限幅
      if (output_limit > 0.0) 
      {
        output = std::max(std::min(output, output_limit), -output_limit);
      }

      prev_error = error;
      return output;
    }

    void setParams(double p, double i, double d, double limit) 
    {
      kp = p; ki = i; kd = d; output_limit = limit;
    }
};

// =================  推箱子双通道PID控制器  =================
// 控制变量:
// 1. 手绕箱子y轴的旋转(纠正箱子偏航)
// 2. 手沿箱子x方向的平移(纠正箱子侧移)
// 箱子坐标系: x=右, y=下, z=前
// 手与箱子相对位置: 手贴着箱子x轴, 左手在x负方向, 右手在x正方向
class PushBoxPIDController 
{
  private:
    PIDController rot_pid_;     // 绕y轴旋转PID
    PIDController trans_pid_;   // 沿x/z方向平移PID
    std::mutex pid_mutex_;

  public:
    PushBoxPIDController(double rot_kp = 5.0, double rot_ki = 0.0, double rot_kd = 1.0, double rot_limit = 0.1,
                         double trans_kp = 5.0, double trans_ki = 0.0, double trans_kd = 1.0, double trans_limit = 10.0)
        : rot_pid_(rot_kp, rot_ki, rot_kd, rot_limit),
          trans_pid_(trans_kp, trans_ki, trans_kd, trans_limit) {}

    ~PushBoxPIDController() = default;

    void reset() 
    {
      std::lock_guard<std::mutex> lock(pid_mutex_);
      rot_pid_.reset();
      trans_pid_.reset();
    }

    // 设置PID参数
    void setRotParams(double kp, double ki, double kd, double limit) 
    {
      std::lock_guard<std::mutex> lock(pid_mutex_);
      rot_pid_.setParams(kp, ki, kd, limit);
    }

    void setTransParams(double kp, double ki, double kd, double limit) 
    {
      std::lock_guard<std::mutex> lock(pid_mutex_);
      trans_pid_.setParams(kp, ki, kd, limit);
    }

    // 计算PID修正量
    // 输入: 目标角度偏差(0), 当前角度偏差(theta_error, rad), 目标位置偏差(0), 当前位置偏差(x_error, mm), 时间步长dt(s)
    // 输出: pair<绕y轴旋转修正量(rad), 沿x方向平移修正量(mm)>
    std::pair<double, double> compute(double theta_error, double x_error, double dt) 
    {
      std::lock_guard<std::mutex> lock(pid_mutex_);
      // 目标是消除偏差, 即target=0, current=error
      double rot_correction = rot_pid_.compute(0.0, theta_error, dt);
      double trans_correction = trans_pid_.compute(0.0, x_error, dt);
      return {rot_correction, trans_correction};
    }
};
