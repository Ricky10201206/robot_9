#pragma once
#include <JAKAZuRobot.h>

#include <Eigen/Geometry>
#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <iostream>
#include <mutex>
#include <thread>

#include "HCRobot.h"
#include "jktypes.h"
#include "tianji_robot.h"
#include "timespec.h"
#include "global_config/global_config.h"
#include "../common_code/auxiliary_tools.h"

struct shovelPose 
{
  CartesianPose pos0[2];
  CartesianPose pos1[2];
  CartesianPose pos2[2];
  CartesianPose pos3[2];
  CartesianPose pos4[2];
  CartesianPose pos5[2];
  CartesianPose pos6[2];
  CartesianPose pos7[2];
  CartesianPose pos8[2];
};

struct adjustPose 
{
  CartesianPose pos11[2];
  CartesianPose pos12[2];
  CartesianPose pos13[2];
};

struct sweepPose 
{
  CartesianPose pos1[2];  // 拨箱起始点(左右手)
  CartesianPose pos2[2];  // 拨箱目标点(左右手)
  CartesianPose pos3[2];  // 安全回退点(左右手)
  CartesianPose pos4[2];  // 推出箱子起始点1(左右手)
  CartesianPose pos5[2];  // 推出箱子起始点2(左右手)
  CartesianPose pos6[2];  // 推出箱子起始点3(左右手)
  CartesianPose pos7[2];  // 推出箱子目标点(左右手)
  CartesianPose pos8[2]; 
  CartesianPose pos9[2];
};

/// 箱子当前位姿与目标位姿的偏差(箱子坐标系: x=右, y=下, z=前)
struct BoxDeviation 
{
  double theta_error = 0.0;  // 绕y轴旋转偏差(rad)
  double x_error = 0.0;      // 沿x方向(右)平移偏差(mm)
  double z_error = 0.0;      // 沿z方向(前)平移偏差(mm)
};

std::pair<std::array<double, 6>, std::array<double, 6>> calc_eyes2ArmBase_pose(std::vector<std::vector<double>> &pos);

shovelPose calc_clamp_pose(std::vector<std::vector<double>>& target_boxpose2Camera, 
                           std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize);

shovelPose calc_shovel_pose(std::vector<std::vector<double>>& target_boxpose2Camera, 
                            std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize);

adjustPose calc_adjust_pose(std::vector<std::vector<double>>& target_boxpose2Camera,
                            std::array<double, 3> BoxSize, 
                            std::array<double, 3> teachBoxSize);

adjustPose calc_adjust_clamp_pose(std::vector<std::vector<double>> &target_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize);

adjustPose calc_movedown_adjust_pose(std::vector<std::vector<double>>& target_boxpose2Camera,
                                     std::array<double, 3> BoxSize, 
                                     std::array<double, 3> teachBoxSize, 
                                     int arm_config);

adjustPose calc_relative_adjust_pose(std::vector<std::vector<double>> &current_boxpose2Camera,
                                     std::vector<std::vector<double>> &target_boxpose2Camera, 
                                     DUL_CartesianPos cur_pos);

adjustPose calc_place_pose(DUL_CartesianPos cur_pos);

sweepPose calc_tiny_adjust_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                std::vector<std::vector<double>> &target_boxpose2Camera,
                                std::array<double, 3> BoxSize, 
                                std::array<double, 3> teachBoxSize);

adjustPose calc_moveup_push_pose(std::vector<std::vector<double>> & current_boxpose2Camera, 
                                 std::array<double, 3> BoxSize, 
                                 std::array<double, 3> teachBoxSize, 
                                 int arm_config);

adjustPose calc_push_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                          std::vector<std::vector<double>> &target_boxpose2Camera,
                          std::array<double, 3> BoxSize, 
                          std::array<double, 3> teachBoxSize);

sweepPose calc_sweep_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                          std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                          double sweep_theta, int left_or_right);

sweepPose calc_sweep_push_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                               std::array<double, 3> BoxSize, 
                               std::array<double, 3> teachBoxSize, 
                               std::vector<double> sweep_dis);

sweepPose calc_sweep_push_bottom_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                      std::array<double, 3> BoxSize, 
                                      std::array<double, 3> teachBoxSize, 
                                      std::vector<double> sweep_dis);

shovelPose calc_sweep_shovel_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize, 
                                  int &layer);
shovelPose calc_hug_tightly_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize, 
                                  int &layer);
adjustPose calc_unstack_holdup_pose(std::vector<std::vector<double>> &current_boxpose2Camera,
                                    DUL_CartesianPos cur_pos, int left_or_right, 
                                    std::vector<double> sweep_dis);

sweepPose calc_convey_shovel_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize, 
                                  std::vector<double> sweep_dis);	

void offset_target_pos(std::vector<std::vector<double>> &current_boxpose2Camera, 
                       std::vector<std::vector<double>> &target_boxpose2Camera);

Eigen::Matrix4d calc_relative_box(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::vector<std::vector<double>> &target_boxpose2Camera, 
                                  int process);

BoxDeviation calc_box_deviation(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                std::vector<std::vector<double>> &target_boxpose2Camera);
