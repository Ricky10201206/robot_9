#pragma once

#include <deque>
#include <array>
#include <vector>
#include <JAKAZuRobot.h>
#include <jktypes.h>

#include "../common_code/auxiliary_tools.h"

class JakaRobot{
  private:
    JAKAZuRobot robot_;

    RobotStatus robotStatus_;

    errno_t ret_;

    errno_t ArmErr;

    BoxInfo current_box_info_;

    int grasp_box_id_ = 0;
  
  public:
    JakaRobot();

    ~JakaRobot();

    void init();

    void set_gravity(double rpy[3]);

    void init_ftsensor();

    void action_clear_error();

    void action_enter_drag_mode();

    int action_single_moveJ(std::vector<std::vector<double>> &target_pos, 
                            double velocity_input[2], double acceleration_input[2]);
    
    int action_pushstack();

    int action_unstack(std::array<double, 3> BoxSize, double velocity_input[2], 
                       std::vector<int> &box_id);
    
    int action_stack(std::vector<std::vector<double>> &relative_pos, double velocity_input[2], 
                     double acceleration_input[2], double Waist_pitch_deg);
    
    int action_grasp(std::pair<std::array<double, 6>, std::array<double, 6>> target_pos, 
                     std::array<double, 3> BoxSize, double force_ratio_input, 
                     double velocity_input[2], double acceleration_input[2]);
    
    int action_shovel(std::pair<std::array<double, 6>, std::array<double, 6>> target_pos, 
                      std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                      double force_ratio_input, double velocity_input[2], 
                      double acceleration_input[2]);
    
    int action_adjust(std::vector<std::vector<double>> &current_boxpose2Camera, 
                      std::vector<std::vector<double>> &target_boxpose2Camera, 
                      std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                      double velocity_input[2], double acceleration_input[2]);

    int action_place(std::pair<std::array<double, 6>, std::array<double, 6>> target_pos, 
                     double velocity_input[2], double acceleration_input[2], 
                     std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize);
    
    void action_home_pose();

    void action_safe_pose();
    
    ArmPose get_jaka_arm_pose(JAKAZuRobot &robot, int arm_id);

    bool check_jointsEqual(const ArmPose &targetJoints, const ArmPose &actJoints,
                       int MoveMode, double threshold = 1e-3);
    
    int check_inpos_chc(JAKAZuRobot &robot, ArmPose arm_pose[2], int MoveMode);
};

class TorqueMonitor {
  private:
    // 传感器数据结构
    struct SensorData {
      std::array<double, 6> ft_org;  // 原始数据
      std::array<double, 6> ft_act;  // 实际数据
      int status;
      int errcode;
    };

    // 力矩数据历史记录(滑动窗口)
    std::deque<double> torque_history_;
    const size_t window_size_ = 10;  // 滑动窗口大小
    mutable std::mutex data_mutex_;  // 保护共享数据

    // 传感器状态
    SensorData left_sensor_;
    SensorData right_sensor_;
    // 线程控制
    std::atomic<bool> running_{false};
    std::thread monitor_thread_;

    // 机器人接口
    JAKAZuRobot &robot_;

    // 监控参数
    double threshold_multiplier_ = 2.0;  // 阈值倍数

    void monitoringLoop();

    void processTorqueData(double current_torque);

    void onTorqueExceedThreshold(double current_torque, double average);

  public:
    TorqueMonitor(JAKAZuRobot &robot, double threshold_multiplier = 2.0)
        : robot_(robot), threshold_multiplier_(threshold_multiplier){};

    ~TorqueMonitor() { stop(); }

    void start();

    void stop();

    // 获取当前统计信息(线程安全)
    struct TorqueStats {
      double current_value;
      double average;
      size_t data_points;
    };

    TorqueStats getTorqueStats() const;

    // 设置新的阈值倍数
    void setThresholdMultiplier(double multiplier);
};
