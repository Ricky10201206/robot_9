#include "chc_common.h"
#include "pose_primitives.h"

#include <Eigen/Geometry>
#include <iomanip>
#include <string>
#include <thread>

#include "../../SignalHandler.h"
#include "global_config/global_config.h"
#include "tianji_robot.h"
#include "timespec.h"
#include "calc_poses.inl"
#include "../common_code/math_utils.h"

// 目标rt to 目标笛卡尔坐标
std::pair<std::array<double, 6>, std::array<double, 6>> calc_eyes2ArmBase_pose(std::vector<std::vector<double>> &pos)
{
  Eigen::Matrix4d eigen_mat_pos = rtVector2Tr(pos);

  std::vector<double> rpy_box = {-90 * M_PI / 180, 
                                 0 * M_PI / 180, 
                                 -90 * M_PI / 180};
  eigen_mat_pos.block<3, 3>(0, 0) =
      eigen_mat_pos.block<3, 3>(0, 0) *
      Eigen::AngleAxisd(rpy_box[0], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(rpy_box[1], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(rpy_box[2], Eigen::Vector3d::UnitX());

  std::vector<double> left_arm_eye_Calibration_result =
      GlobalConfig::config.left_arm_eye_Calibration_result;
  std::vector<double> t_left_eyes = {left_arm_eye_Calibration_result[0],
                                     left_arm_eye_Calibration_result[1],
                                     left_arm_eye_Calibration_result[2]};
  std::vector<double> rpy_left_eyes = {left_arm_eye_Calibration_result[3],
                                       left_arm_eye_Calibration_result[4],
                                       left_arm_eye_Calibration_result[5]};

  // 1. 构造旋转矩阵（ZYX顺序：yaw-pitch-roll）
  Eigen::Matrix3d R_left_eyes;
  R_left_eyes = Eigen::AngleAxisd(rpy_left_eyes[0], Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(rpy_left_eyes[1], Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(rpy_left_eyes[2], Eigen::Vector3d::UnitX());

  // 2. 构造4x4齐次变换矩阵
  Eigen::Matrix4d T_left_eyes = Eigen::Matrix4d::Identity();
  T_left_eyes.block<3, 3>(0, 0) = R_left_eyes;
  T_left_eyes.block<3, 1>(0, 3) = Eigen::Vector3d(t_left_eyes[0], 
                                                  t_left_eyes[1], 
                                                  t_left_eyes[2]);
  std::vector<double> right_arm_eye_Calibration_result =
      GlobalConfig::config.right_arm_eye_Calibration_result;
  std::vector<double> t_right_eyes = {right_arm_eye_Calibration_result[0],
                                      right_arm_eye_Calibration_result[1],
                                      right_arm_eye_Calibration_result[2]};
  std::vector<double> rpy_right_eyes = {right_arm_eye_Calibration_result[3],
                                        right_arm_eye_Calibration_result[4],
                                        right_arm_eye_Calibration_result[5]};

  // 1. 构造旋转矩阵（ZYX顺序：yaw-pitch-roll）
  Eigen::Matrix3d R_right_eyes;
  R_right_eyes =
      Eigen::AngleAxisd(rpy_right_eyes[0], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(rpy_right_eyes[1], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(rpy_right_eyes[2], Eigen::Vector3d::UnitX());

  // 2. 构造4x4齐次变换矩阵
  Eigen::Matrix4d T_right_eyes = Eigen::Matrix4d::Identity();
  T_right_eyes.block<3, 3>(0, 0) = R_right_eyes;
  T_right_eyes.block<3, 1>(0, 3) = Eigen::Vector3d(t_right_eyes[0], 
                                                   t_right_eyes[1], 
                                                   t_right_eyes[2]);

  Eigen::Matrix4d result_left = T_left_eyes * eigen_mat_pos;
  Eigen::Matrix4d result_right = T_right_eyes * eigen_mat_pos;

  Eigen::Vector3d position_left = result_left.block<3, 1>(0, 3);
  Eigen::Vector3d position_right = result_right.block<3, 1>(0, 3);

  Eigen::Matrix3d rotation_left = result_left.block<3, 3>(0, 0);
  Eigen::Matrix3d rotation_right = result_right.block<3, 3>(0, 0);

  // ZYX顺序: euler_result = [yaw(Z), pitch(Y), roll(X)], rad
  double euler_left[3];
  double euler_right[3];
  rotmatToEuler(rotation_left, euler_left);
  rotmatToEuler(rotation_right, euler_right);

  std::array<double, 6> left_pose = {position_left(0) * 1000, 
                                     position_left(1) * 1000, 
                                     position_left(2) * 1000, 
                                     euler_left[2], 
                                     euler_left[1], 
                                     euler_left[0]};
  std::array<double, 6> right_pose = {position_right(0) * 1000, 
                                     position_right(1) * 1000, 
                                     position_right(2) * 1000, 
                                     euler_right[2], 
                                     euler_right[1], 
                                     euler_right[0]};
  LOG_INFO("左眼标定结果 - 位置: [{},{},{}], 欧拉角(度): [{}, {}, {}]",
           position_left[0] * 1000, position_left[1] * 1000,
           position_left[2] * 1000, euler_left[2] * r2d,
           euler_left[1] * r2d, euler_left[0] * r2d);
  LOG_INFO("右眼标定结果 - 位置: [{},{},{}], 欧拉角(度): [{}, {}, {}]",
           position_right[0] * 1000, position_right[1] * 1000,
           position_right[2] * 1000, euler_right[2] * r2d,
           euler_right[1] * r2d, euler_right[0] * r2d);
  return {left_pose, right_pose};
}

// 计算夹抱箱子位姿
shovelPose calc_clamp_pose(std::vector<std::vector<double>>& target_boxpose2Camera, 
                           std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize)
{
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_TargetBox2Arm);

  // 加载铲抱示教数据
  Eigen::Matrix4d TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr;
  Eigen::Matrix4d TR_pose_visionl;
  Eigen::Matrix4d TR_pose_visionr;
  loadClampPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);

  Eigen::Matrix4d TR_teachPosl12 = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr12 = TR_pose_visionr.inverse() * TR_teachPosr;
  Eigen::Matrix4d T_12L = TR_teachPosl12;
  Eigen::Matrix4d T_12R = TR_teachPosr12;
  CompensateClampPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);

  shovelPose sPose;
  Eigen::Matrix4d T_02L = T_12L;
  Eigen::Matrix4d T_02R = T_12R;
  sPose.pos2[0] = Tr2Pos(T_boxl * T_02L); // 抱箱点
  sPose.pos2[1] = Tr2Pos(T_boxr * T_02R);

  Eigen::Matrix4d T_01L = T_12L;
  Eigen::Matrix4d T_01R = T_12R;
  T_01L(0, 3) -= 80; 
  T_01R(0, 3) += 80;
  sPose.pos1[0] = Tr2Pos(T_boxl * T_01L); // 抱箱准备点
  sPose.pos1[1] = Tr2Pos(T_boxr * T_01R);

  Eigen::Matrix4d T_03L = T_12L;
  Eigen::Matrix4d T_03R = T_12R;
  T_03L(1, 3) -= 50; 
  T_03R(1, 3) -= 50;
  sPose.pos3[0] = Tr2Pos(T_boxl * T_03L); // 抱起点
  sPose.pos3[1] = Tr2Pos(T_boxr * T_03R);
  return sPose;
}

// 计算铲箱子位姿
shovelPose calc_shovel_pose(std::vector<std::vector<double>> &target_boxpose2Camera, 
                            std::array<double, 3> BoxSize, 
                            std::array<double, 3> teachBoxSize)
{
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_TargetBox2Arm);

  // 加载铲抱示教数据
  Eigen::Matrix4d TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr;
  Eigen::Matrix4d TR_pose_visionl;
  Eigen::Matrix4d TR_pose_visionr;
  loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);

  Eigen::Matrix4d TR_teachPosl12 = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr12 = TR_pose_visionr.inverse() * TR_teachPosr;
  Eigen::Matrix4d T_12L = TR_teachPosl12;
  Eigen::Matrix4d T_12R = TR_teachPosr12;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
  
  // 示教出来的铲箱子位置
  Eigen::Matrix4d T_06L;
  Eigen::Matrix4d T_06R;
  T_06L = T_boxl * T_12L;
  T_06R = T_boxr * T_12R;
  CartesianPose pos6[2] = {Tr2Pos(T_06L), Tr2Pos(T_06R)};

  // 铲箱子位置向外一定距离
  auto modify_angle_dis = GlobalConfig::config.modify_arm_angle_dis;
  Eigen::Matrix4d T_15L = T_12L;
  Eigen::Matrix4d T_15R = T_12R;
  T_15L(0, 3) -= modify_angle_dis;
  T_15R(0, 3) += modify_angle_dis;
  Eigen::Matrix4d T_05L = T_boxl * T_15L;
  Eigen::Matrix4d T_05R = T_boxr * T_15R;
  CartesianPose pos5[2] = {Tr2Pos(T_05L), Tr2Pos(T_05R)};

  // 铲箱子位置向外一定距离且铲尖向下斜
  auto modify_angle = GlobalConfig::config.modify_arm_angle;
  auto modify_arm_angle_rolls = GlobalConfig::config.modify_arm_angle_roll;
  modify_angle *= d2r;
  modify_arm_angle_rolls[0] *= d2r;
  modify_arm_angle_rolls[1] *= d2r;
  Eigen::Matrix4d T_54L = eulerToMatrix4d(0, 0, 0, modify_angle, 0, -modify_arm_angle_rolls[0]);
  Eigen::Matrix4d T_54R = eulerToMatrix4d(0, 0, 0, -modify_angle, 0, modify_arm_angle_rolls[1]);
  Eigen::Matrix4d T_14L = T_15L * T_54L;
  Eigen::Matrix4d T_14R = T_15R * T_54R;
  Eigen::Matrix4d T_04L = T_boxl * T_14L;
  Eigen::Matrix4d T_04R = T_boxr * T_14R;
  CartesianPose pos4[2] = {Tr2Pos(T_04L), Tr2Pos(T_04R)};

  // 第一个铲到桌子上的点
  auto L1 = GlobalConfig::config.L1;
  Eigen::Matrix4d T_13L = T_12L * T_54L;
  Eigen::Matrix4d T_13R = T_12R * T_54R;
  T_13L(0, 3) -= L1;
  T_13R(0, 3) += L1;
  Eigen::Matrix4d T_03L = T_boxl * T_13L;
  Eigen::Matrix4d T_03R = T_boxr * T_13R;
  CartesianPose pos3[2] = {Tr2Pos(T_03L), Tr2Pos(T_03R)};
  
  // 预铲位向前至箱子中心位置
  auto up_ratio = GlobalConfig::config.up_ratio;
  Eigen::Matrix4d T_boxYL = Eigen::Matrix4d::Identity();
  T_boxYL.block<3, 1>(0, 3) = Eigen::Vector3d(0, -abs(T_12L(1, 3)) * up_ratio, 0);
  Eigen::Matrix4d T_boxYR = Eigen::Matrix4d::Identity();
  T_boxYR.block<3, 1>(0, 3) = Eigen::Vector3d(0, -abs(T_12R(1, 3)) * up_ratio, 0);
  Eigen::Matrix4d T_02L = T_boxl * T_boxYL * T_13L;
  Eigen::Matrix4d T_02R = T_boxr * T_boxYR * T_13R;
  CartesianPose pos2[2] = {Tr2Pos(T_02L), Tr2Pos(T_02R)};

  // 预铲位
  auto L2 = GlobalConfig::config.L2;
  Eigen::Matrix4d T_11L = T_13L;
  Eigen::Matrix4d T_11R = T_13R;
  T_11R(2, 3) = T_13R(2, 3) - L2;
  T_11L(2, 3) = T_13L(2, 3) - L2;
  T_11L(0, 3) -= L1 * 0.2;
  T_11L(0, 3) += L1 * 0.2;
  Eigen::Matrix4d T_01L;
  Eigen::Matrix4d T_01R;
  T_01L = T_boxl * T_boxYL * T_14L;
  T_01R = T_boxr * T_boxYR * T_14R;
  CartesianPose pos1[2] = {Tr2Pos(T_01L), Tr2Pos(T_01R)};

  // 铲完箱子抬起来
  auto L3 = GlobalConfig::config.L3;
  Eigen::Matrix4d T_17L = T_12L;
  Eigen::Matrix4d T_17R = T_12R;
  T_17L(1, 3) = T_12L(1, 3) - L3;
  T_17R(1, 3) = T_12R(1, 3) - L3;
  Eigen::Matrix4d T_07L = T_boxl * T_17L;
  Eigen::Matrix4d T_07R = T_boxr * T_17R;
  CartesianPose pos7[2] = {Tr2Pos(T_07L), Tr2Pos(T_07R)};

  LOG_INFO("第1个点---pos1[0] - Left Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos1[0].tran.x, pos1[0].tran.y, pos1[0].tran.z, pos1[0].rpy.rx * r2d,
           pos1[0].rpy.ry * r2d, pos1[0].rpy.rz * r2d);
  LOG_INFO("第1个点---pos1[1] - Right Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos1[1].tran.x, pos1[1].tran.y, pos1[1].tran.z, pos1[1].rpy.rx * r2d,
           pos1[1].rpy.ry * r2d, pos1[1].rpy.rz * r2d);

  LOG_INFO("第2个点---pos2[0] - Left Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos2[0].tran.x, pos2[0].tran.y, pos2[0].tran.z, pos2[0].rpy.rx * r2d,
           pos2[0].rpy.ry * r2d, pos2[0].rpy.rz * r2d);
  LOG_INFO("第2个点---pos2[1] - Right Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos2[1].tran.x, pos2[1].tran.y, pos2[1].tran.z, pos2[1].rpy.rx * r2d,
           pos2[1].rpy.ry * r2d, pos2[1].rpy.rz * r2d);

  LOG_INFO("第3个点---pos3[0] - Left Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos3[0].tran.x, pos3[0].tran.y, pos3[0].tran.z, pos3[0].rpy.rx * r2d,
           pos3[0].rpy.ry * r2d, pos3[0].rpy.rz * r2d);
  LOG_INFO("第3个点---pos3[1] - Right Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos3[1].tran.x, pos3[1].tran.y, pos3[1].tran.z, pos3[1].rpy.rx * r2d,
           pos3[1].rpy.ry * r2d, pos3[1].rpy.rz * r2d);

  LOG_INFO("第4个点---pos4[0] - Left Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos4[0].tran.x, pos4[0].tran.y, pos4[0].tran.z, pos4[0].rpy.rx * r2d,
           pos4[0].rpy.ry * r2d, pos4[0].rpy.rz * r2d);
  LOG_INFO("第4个点---pos4[1] - Right Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos4[1].tran.x, pos4[1].tran.y, pos4[1].tran.z, pos4[1].rpy.rx * r2d,
           pos4[1].rpy.ry * r2d, pos4[1].rpy.rz * r2d);
  
  LOG_INFO("第5个点---pos5[0] - Left Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos5[0].tran.x, pos5[0].tran.y, pos5[0].tran.z, pos5[0].rpy.rx * r2d,
           pos5[0].rpy.ry * r2d, pos5[0].rpy.rz * r2d);
  LOG_INFO("第5个点---pos5[1] - Right Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos5[1].tran.x, pos5[1].tran.y, pos5[1].tran.z, pos5[1].rpy.rx * r2d,
           pos5[1].rpy.ry * r2d, pos5[1].rpy.rz * r2d);

  LOG_INFO("第6个点---pos6[0] - Left Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos6[0].tran.x, pos6[0].tran.y, pos6[0].tran.z, pos6[0].rpy.rx * r2d,
           pos6[0].rpy.ry * r2d, pos6[0].rpy.rz * r2d);
  LOG_INFO("第6个点---pos6[1] - Right Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos6[1].tran.x, pos6[1].tran.y, pos6[1].tran.z, pos6[1].rpy.rx * r2d,
           pos6[1].rpy.ry * r2d, pos6[1].rpy.rz * r2d);

  LOG_INFO("第7个点---pos7[0] - Left Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos7[0].tran.x, pos7[0].tran.y, pos7[0].tran.z, pos7[0].rpy.rx * r2d,
           pos7[0].rpy.ry * r2d, pos7[0].rpy.rz * r2d);
  LOG_INFO("第7个点---pos7[1] - Right Pose:  Position (X,Y,Z): [{}, {}, {}]\n  "
           "Orientation (R,P,Y): [{}, {}, {}] 单位：度",
           pos7[1].tran.x, pos7[1].tran.y, pos7[1].tran.z, pos7[1].rpy.rx * r2d,
           pos7[1].rpy.ry * r2d, pos7[1].rpy.rz * r2d);

  shovelPose sPose;
  sPose.pos1[0] = pos1[0]; sPose.pos1[1] = pos1[1];
  sPose.pos2[0] = pos2[0]; sPose.pos2[1] = pos2[1];
  sPose.pos3[0] = pos3[0]; sPose.pos3[1] = pos3[1];
  sPose.pos4[0] = pos4[0]; sPose.pos4[1] = pos4[1];
  sPose.pos5[0] = pos5[0]; sPose.pos5[1] = pos5[1];
  sPose.pos6[0] = pos6[0]; sPose.pos6[1] = pos6[1];
  sPose.pos7[0] = pos7[0]; sPose.pos7[1] = pos7[1];
  return sPose;
}

// 计算铲抱绝对调整位姿
adjustPose calc_adjust_pose(std::vector<std::vector<double>> &target_boxpose2Camera, 
                            std::array<double, 3> BoxSize, 
                            std::array<double, 3> teachBoxSize)
{
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_TargetBox2Arm);

  // 加载铲抱示教数据
  Eigen::Matrix4d TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr;
  Eigen::Matrix4d TR_pose_visionl;
  Eigen::Matrix4d TR_pose_visionr;
  loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);

  Eigen::Matrix4d TR_teachPosl12 = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr12 = TR_pose_visionr.inverse() * TR_teachPosr;
  Eigen::Matrix4d T_12L = TR_teachPosl12;
  Eigen::Matrix4d T_12R = TR_teachPosr12;
  
  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);

  Eigen::Matrix4d T_03L = T_boxl * T_12L;
  Eigen::Matrix4d T_03R = T_boxr * T_12R;
  CartesianPose pos11[2] = {Tr2Pos(T_03L), Tr2Pos(T_03R)};

  adjustPose aPose;
  aPose.pos11[0] = pos11[0];
  aPose.pos11[1] = pos11[1];
  return aPose;
}

// 计算夹抱绝对调整位姿
adjustPose calc_adjust_clamp_pose(std::vector<std::vector<double>> &target_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize)
{
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_TargetBox2Arm);

  // 加载铲抱示教数据
  Eigen::Matrix4d TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr;
  Eigen::Matrix4d TR_pose_visionl;
  Eigen::Matrix4d TR_pose_visionr;
  loadClampPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);

  Eigen::Matrix4d TR_teachPosl12 = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr12 = TR_pose_visionr.inverse() * TR_teachPosr;
  Eigen::Matrix4d T_12L = TR_teachPosl12;
  Eigen::Matrix4d T_12R = TR_teachPosr12;
  
  // 箱子尺寸比例补偿
  CompensateClampPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);

  Eigen::Matrix4d T_01L = T_boxl * T_12L;
  Eigen::Matrix4d T_01R = T_boxr * T_12R;
  CartesianPose pos11[2] = {Tr2Pos(T_01L), Tr2Pos(T_01R)};

  adjustPose aPose;
  aPose.pos11[0] = pos11[0];
  aPose.pos11[1] = pos11[1];
  return aPose;
}

// 粗调下移这一步分为两段moveL，防止撞前方箱子
adjustPose calc_movedown_adjust_pose(std::vector<std::vector<double>> &target_boxpose2Camera, 
                                     std::array<double, 3> BoxSize, 
                                     std::array<double, 3> teachBoxSize, 
                                     int arm_config)
{
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_TargetBox2Arm);

  // 加载铲抱示教数据
  Eigen::Matrix4d TR_teachPosl;
  Eigen::Matrix4d TR_teachPosr;
  Eigen::Matrix4d TR_pose_visionl;
  Eigen::Matrix4d TR_pose_visionr;
  loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);

  Eigen::Matrix4d T_12L = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d T_12R = TR_pose_visionr.inverse() * TR_teachPosr;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);

  // 目标位姿pos11
  Eigen::Matrix4d T_03L = T_boxl * T_12L;
  Eigen::Matrix4d T_03R = T_boxr * T_12R;
  CartesianPose pos11[2] = {Tr2Pos(T_03L), Tr2Pos(T_03R)};

  // pos12：箱子正上方一定距离的位姿
  double up_offset = GlobalConfig::config.up_offset; 
  Eigen::Matrix4d T_02L = T_12L;
  Eigen::Matrix4d T_02R = T_12R;
  T_02L(1, 3) -= (BoxSize[2] + 0.0);
  T_02R(1, 3) -= (BoxSize[2] + 0.0);
  T_03L = T_boxl * T_02L;
  T_03R = T_boxr * T_02R;
  CartesianPose pos12[2] = {Tr2Pos(T_03L), Tr2Pos(T_03R)};

  // pos13：箱子斜上方
  Eigen::Matrix4d T_13L = T_12L;
  Eigen::Matrix4d T_13R = T_12R;
  T_13L(1, 3) -= (BoxSize[2] + 50.0);
  T_13R(1, 3) -= (BoxSize[2] + 50.0);
  T_13L(2, 3) += 200.0;
  T_13R(2, 3) += 200.0;

  T_03L = T_boxl * T_13L;
  T_03R = T_boxr * T_13R;
  CartesianPose pos13[2] = {Tr2Pos(T_03L), Tr2Pos(T_03R)};

  adjustPose aPose;
  aPose.pos11[0] = pos11[0]; aPose.pos11[1] = pos11[1];
  aPose.pos12[0] = pos12[0]; aPose.pos12[1] = pos12[1];
  aPose.pos13[0] = pos13[0]; aPose.pos13[1] = pos13[1];
  return aPose;
}

// 计算相对调整位姿
adjustPose calc_relative_adjust_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                     std::vector<std::vector<double>> &target_boxpose2Camera, 
                                     DUL_CartesianPos cur_pos)
{
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);

  Eigen::Matrix4d T_left_current = pose6DtoMatrix(left_CurrentBox2Arm);
  Eigen::Matrix4d T_right_current = pose6DtoMatrix(right_CurrentBox2Arm);

  Eigen::Matrix4d T_left_target = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_right_target = pose6DtoMatrix(right_TargetBox2Arm);

  Eigen::Matrix4d T_cur_left_arm = CartesianPosToMatrix(cur_pos.left);
  Eigen::Matrix4d T_cur_right_arm = CartesianPosToMatrix(cur_pos.right);

  Eigen::Matrix4d T_left_arm2box = T_left_current.inverse() * T_cur_left_arm;
  Eigen::Matrix4d T_right_arm2box = T_right_current.inverse() * T_cur_right_arm;

  Eigen::Matrix4d T_left_targetArmPos = T_left_target * T_left_arm2box;
  Eigen::Matrix4d T_right_targetArmPos = T_right_target * T_right_arm2box;

  adjustPose aPose;
  aPose.pos11[0] = Tr2Pos(T_left_targetArmPos);
  aPose.pos11[1] = Tr2Pos(T_right_targetArmPos);
  return aPose;
}

// tianji计算放箱位姿
adjustPose calc_place_pose(DUL_CartesianPos cur_pos)
{
  Eigen::Matrix4d T_curL = CartesianPosToMatrix(cur_pos.left);
  Eigen::Matrix4d T_curR = CartesianPosToMatrix(cur_pos.right);

  double place_open_dis = GlobalConfig::config.place_open_dis;
  std::vector<double> adjust_OffsetL = {0, 0, place_open_dis, 0 * d2r, 0, 0};
  std::vector<double> adjust_OffsetR = {0, 0, place_open_dis, 0 * d2r, 0, 0};
  Eigen::Matrix4d TR_adjust_OffsetL = PosVector2Tr(adjust_OffsetL);
  Eigen::Matrix4d TR_adjust_OffsetR = PosVector2Tr(adjust_OffsetR);

  adjustPose aPose;
  aPose.pos11[0] = Tr2Pos(TR_adjust_OffsetL * T_curL);
  aPose.pos11[1] = Tr2Pos(TR_adjust_OffsetR * T_curR);
  return aPose;
}

sweepPose calc_tiny_adjust_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                std::vector<std::vector<double>> &target_boxpose2Camera,
                                std::array<double, 3> BoxSize, 
                                std::array<double, 3> teachBoxSize)
{
  auto [left_currentBox2Arm, right_currentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
  Eigen::Matrix4d T_left_current = pose6DtoMatrix(left_currentBox2Arm);
  Eigen::Matrix4d T_right_current = pose6DtoMatrix(right_currentBox2Arm);
  sweepPose sPose;

  // 根据铲抱示教数据计算推箱点与抽手途经点
  Eigen::Matrix4d TR_teachGraspL;
  Eigen::Matrix4d TR_teachGraspR;
  Eigen::Matrix4d TR_pose_vision_graspl;
  Eigen::Matrix4d TR_pose_vision_graspr;
  loadGraspPoseParams(TR_teachGraspL, TR_teachGraspR, TR_pose_vision_graspl, TR_pose_vision_graspr);

  Eigen::Matrix4d TR_teachPosl12 = TR_pose_vision_graspl.inverse() * TR_teachGraspL;
  Eigen::Matrix4d TR_teachPosr12 = TR_pose_vision_graspr.inverse() * TR_teachGraspR;
  Eigen::Matrix4d T_12L = TR_teachPosl12;
  Eigen::Matrix4d T_12R = TR_teachPosr12;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
  T_12L(0, 3) += 20;
  T_12R(0, 3) -= 20;
  T_12L(1, 3) -= GlobalConfig::config.up_dist;
  T_12R(1, 3) -= GlobalConfig::config.up_dist;

  Eigen::Matrix4d T_02L = T_12L;
  Eigen::Matrix4d T_02R = T_12R;
  sPose.pos2[0] = Tr2Pos(T_left_current * T_02L); // 推箱点
  sPose.pos2[1] = Tr2Pos(T_right_current * T_02R);

  Eigen::Matrix4d T_01L = T_02L;
  Eigen::Matrix4d T_01R = T_02R;
  T_01L(0, 3) -= 60;
  T_01R(0, 3) += 60;
  sPose.pos1[0] = Tr2Pos(T_left_current * T_01L); // 推箱准备点
  sPose.pos1[1] = Tr2Pos(T_right_current * T_01R);

  calc_relative_box(current_boxpose2Camera, target_boxpose2Camera, 0); // 仅打印相对关系
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera); 
  Eigen::Matrix4d T_left_target = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_right_target = pose6DtoMatrix(right_TargetBox2Arm);
  Eigen::Matrix4d T_03L = T_12L;
  Eigen::Matrix4d T_03R = T_12R;
  sPose.pos3[0] = Tr2Pos(T_left_target * T_03L); // 目标推箱点
  sPose.pos3[1] = Tr2Pos(T_right_target * T_03R);
  
  Eigen::Matrix4d T_04L = T_03L;
  Eigen::Matrix4d T_04R = T_03R;
  T_04L(0, 3) -= 80;
  T_04R(0, 3) += 80;
  sPose.pos4[0] = Tr2Pos(T_left_target * T_04L); // 结束张开点
  sPose.pos4[1] = Tr2Pos(T_right_target * T_04R);
  return sPose;
}

// 推箱子前抬手
adjustPose calc_moveup_push_pose(std::vector<std::vector<double>> & current_boxpose2Camera, 
                                 std::array<double, 3> BoxSize, 
                                 std::array<double, 3> teachBoxSize, 
                                 int arm_config)
{
  auto [left_currentBox2Arm, right_currentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
  Eigen::Matrix4d T_left_current = pose6DtoMatrix(left_currentBox2Arm);
  Eigen::Matrix4d T_right_current = pose6DtoMatrix(right_currentBox2Arm);

  // 根据铲抱示教数据计算推箱点与抽手途经点
  Eigen::Matrix4d TR_teachGraspL;
  Eigen::Matrix4d TR_teachGraspR;
  Eigen::Matrix4d TR_pose_visionl;
  Eigen::Matrix4d TR_pose_visionr;
  loadGraspPoseParams(TR_teachGraspL, TR_teachGraspR, TR_pose_visionl, TR_pose_visionr);

  Eigen::Matrix4d TR_teachPosl12 = TR_pose_visionl.inverse() * TR_teachGraspL;
  Eigen::Matrix4d TR_teachPosr12 = TR_pose_visionr.inverse() * TR_teachGraspR;
  Eigen::Matrix4d T_12L = TR_teachPosl12;
  Eigen::Matrix4d T_12R = TR_teachPosr12;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
  if (arm_config == 0 || arm_config == 1)
  {
    double box_ratio = GlobalConfig::config.box_ratio;
    double place_open_dis = GlobalConfig::config.place_open_dis;
    double up_dist = GlobalConfig::config.up_dist;
    T_12L(0, 3) -= (place_open_dis + box_ratio);
    T_12R(0, 3) += (place_open_dis + box_ratio);
    T_12L(1, 3) -= (BoxSize[2] + up_dist);
    T_12R(1, 3) -= (BoxSize[2] + up_dist);
  }
  else
  {
    double place_open_dis = GlobalConfig::config.place_open_dis;
    double up_dist = GlobalConfig::config.up_dist;
    double back_box_ratio = GlobalConfig::config.back_box_ratio;
    T_12L(0, 3) -= place_open_dis;
    T_12R(0, 3) += place_open_dis;
    T_12L(1, 3) -= up_dist;
    T_12R(1, 3) -= up_dist;
    T_12L(2, 3) -= BoxSize[1] * back_box_ratio;
    T_12R(2, 3) -= BoxSize[1] * back_box_ratio;
  }
  Eigen::Matrix4d T_01L = T_left_current * T_12L;
  Eigen::Matrix4d T_01R = T_right_current * T_12R;
  CartesianPose pos11[2] = {Tr2Pos(T_01L), Tr2Pos(T_01R)};

  if (arm_config == 0 || arm_config == 1)
  {
    double open_dis = GlobalConfig::config.open_dis;
    T_12L(0, 3) -= open_dis;
    T_12R(0, 3) += open_dis;
  }
  Eigen::Matrix4d T_02L = T_left_current * T_12L;
  Eigen::Matrix4d T_02R = T_right_current * T_12R;
  CartesianPose pos12[2] = {Tr2Pos(T_02L), Tr2Pos(T_02R)};
  
  adjustPose aPose;
  aPose.pos11[0] = pos11[0]; aPose.pos11[1] = pos11[1];
  aPose.pos12[0] = pos12[0]; aPose.pos12[1] = pos12[1];
  return aPose;
}

// 计算推箱子位姿
adjustPose calc_push_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                          std::vector<std::vector<double>> &target_boxpose2Camera,
                          std::array<double, 3> BoxSize, 
                          std::array<double, 3> teachBoxSize)
{
  auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera); 
  Eigen::Matrix4d T_left_current = pose6DtoMatrix(left_CurrentBox2Arm);
  Eigen::Matrix4d T_right_current = pose6DtoMatrix(right_CurrentBox2Arm);

  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  Eigen::Matrix4d T_left_target = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_right_target = pose6DtoMatrix(right_TargetBox2Arm);

  // 根据铲抱示教数据计算推箱点与抽手途经点
  Eigen::Matrix4d TR_teachGraspL;
  Eigen::Matrix4d TR_teachGraspR;
  Eigen::Matrix4d TR_pose_visionl;
  Eigen::Matrix4d TR_pose_visionr;
  loadGraspPoseParams(TR_teachGraspL, TR_teachGraspR, TR_pose_visionl, TR_pose_visionr);

  Eigen::Matrix4d TR_teachPosl12 = TR_pose_visionl.inverse() * TR_teachGraspL;
  Eigen::Matrix4d TR_teachPosr12 = TR_pose_visionr.inverse() * TR_teachGraspR;
  Eigen::Matrix4d T_12L = TR_teachPosl12;
  Eigen::Matrix4d T_12R = TR_teachPosr12;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);

  const double offset_y_dis = -BoxSize[2] * 0.4;
  T_12L(1, 3) += offset_y_dis;
  T_12R(1, 3) += offset_y_dis;
  T_12L(2, 3) -= 30;
  T_12R(2, 3) -= 30;

  // ====== pos1后退点: 在T_12基础上沿接近轴远离箱子4cm, 防止直接去pos1碰歪箱子 ======
  const double approach_back_dis = 40.0; // mm
  Eigen::Matrix4d T_12L_back = T_12L;
  Eigen::Matrix4d T_12R_back = T_12R;
  T_12L_back(0, 3) -= approach_back_dis;
  T_12R_back(0, 3) += approach_back_dis;
  adjustPose aPose;

  // pos1: 推箱起始点, 在贴箱位基础上后退3cm(手在机械臂基坐标系下的绝对位姿)
  aPose.pos11[0] = Tr2Pos(T_left_current * T_12L_back);
  aPose.pos11[1] = Tr2Pos(T_right_current * T_12R_back);

  // pos4抽手: 推完成后基于手臂基座标系抬升90mm退出
  std::vector<double> retract_Offset = {0, 0, 90, 0, 0, 0};
  Eigen::Matrix4d TR_retract = PosVector2Tr(retract_Offset);

  // pos4: 原pos3抽手点顺延(推完后抬升退出, 退出时释放pitch回到原手-箱相对姿态)
  aPose.pos12[0] = Tr2Pos(TR_retract * T_left_target * T_12L);
  aPose.pos12[1] = Tr2Pos(TR_retract * T_right_target * T_12R);
  return aPose;
}

sweepPose calc_sweep_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                          std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                          double sweep_theta, int left_or_right)
{
    auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera); 
    Eigen::Matrix4d T_left_current = pose6DtoMatrix(left_CurrentBox2Arm);
    Eigen::Matrix4d T_right_current = pose6DtoMatrix(right_CurrentBox2Arm);

    Eigen::Matrix4d TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr;
    loadPushPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);
    Eigen::Matrix4d TR_teachPosl12 = TR_pose_visionl.inverse() * TR_teachPosl;
    Eigen::Matrix4d TR_teachPosr12 = TR_pose_visionr.inverse() * TR_teachPosr;
    Eigen::Matrix4d T_12L = TR_teachPosl12;
    Eigen::Matrix4d T_12R = TR_teachPosr12;

    // 箱子尺寸比例补偿
    CompensatePushPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
    std::cout << "BoxSize: " << BoxSize[0] << ", " << BoxSize[1] << ", " << BoxSize[2] << std::endl;
    std::cout << "teachBoxSize: " << teachBoxSize[0] << ", " << teachBoxSize[1] << ", " << teachBoxSize[2] << std::endl;

    sweepPose sPose;
    Eigen::Matrix4d T_15L = T_12L;
    Eigen::Matrix4d T_15R = T_12R;
    T_15L(2, 3) -= 70; 
    T_15R(2, 3) -= 70;
    sPose.pos1[0] = Tr2Pos(T_left_current * T_15L); // 旋转前的点位
    sPose.pos1[1] = Tr2Pos(T_right_current * T_15R);

    Eigen::Matrix4d T_16L = T_12L; // 避免回退撞箱子
    Eigen::Matrix4d T_16R = T_12R;
    T_16L(1, 3) -= 70; 
    T_16R(1, 3) -= 70;
    T_16L(2, 3) -= 70; 
    T_16R(2, 3) -= 70;
    sPose.pos3[0] = Tr2Pos(T_left_current * T_16L); 
    sPose.pos3[1] = Tr2Pos(T_right_current * T_16R);

    // ------------------- 绕箱子角 绕Y轴旋转 -------------------

    const double theta =  (-left_or_right) * sweep_theta;  
    std::cout << "theta:" << theta << std::endl;
    // 根据左右手来计算绕旋转中心的位置，旋转中心位于箱子左前角或右前角
    const Eigen::Vector3d rotate_pivot( -(left_or_right) * BoxSize[0] / 2.0,  0.0, 0.0);
    Eigen::Matrix4d rotate_transform = Eigen::Matrix4d::Identity();
    rotate_transform = (Eigen::Translation3d(rotate_pivot)
                    * Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitY())
                    * Eigen::Translation3d(-rotate_pivot)).matrix();
    std::cout << "旋转变换矩阵:" << std::endl;
    std::cout << rotate_transform << std::endl;

    T_12L = rotate_transform * T_12L;
    T_12R = rotate_transform * T_12R;
    Eigen::Matrix4d rot = eulerToMatrix4d(0, 0, 0, 0, -30 * d2r, 0);
    sPose.pos2[0] = Tr2Pos(rotateWithFixedMatrix(rot,(T_left_current * T_12L))); // 旋转后的点位
    sPose.pos2[1] = Tr2Pos(rotateWithFixedMatrix(rot,(T_right_current * T_12R)));
    return sPose;
}   

sweepPose calc_sweep_push_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                               std::array<double, 3> BoxSize, 
                               std::array<double, 3> teachBoxSize, 
                               std::vector<double> sweep_dis)
{
    auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
    Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_CurrentBox2Arm);
    Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_CurrentBox2Arm);

    Eigen::Matrix4d TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr;
    loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);
    Eigen::Matrix4d T_12L = TR_pose_visionl.inverse() * TR_teachPosl;
    Eigen::Matrix4d T_12R = TR_pose_visionr.inverse() * TR_teachPosr;

    // 箱子尺寸比例补偿
    CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
    std::cout << "BoxSize: " << BoxSize[0] << ", " << BoxSize[1] << ", " << BoxSize[2] << std::endl;
    std::cout << "teachBoxSize: " << teachBoxSize[0] << ", " << teachBoxSize[1] << ", " << teachBoxSize[2] << std::endl;
    
    CartesianPose pos2[2], pos3[2], pos4[2], pos5[2], pos6[2],pos7[2], pos8[2] ,pos9[2], pos10[2];

    calcPosition44(T_boxl, T_boxr, T_12L, T_12R, pos2); // 手臂接的点位
    calcPosition33(T_boxl, T_boxr, T_12L, T_12R, pos3);
    calcPosition22(T_boxl, T_boxr, T_12L, T_12R, pos4);

    calcSweepPosition1(T_boxl, T_boxr, T_12L, T_12R, pos5, BoxSize); // 手臂推的点位
    calcSweepPosition2(T_boxl, T_boxr, T_12L, T_12R, pos6, BoxSize);
    calcSweepPosition3(T_boxl, T_boxr, T_12L, T_12R, pos7, BoxSize);

    calcPreparation(T_boxl, T_boxr, T_12L, T_12R, pos9, BoxSize); // 准备位点位,防止打箱子
    calcPreparation2(T_boxl, T_boxr, T_12L, T_12R, pos10, BoxSize); // 准备位点位,防止打箱子

    if (sweep_dis[0] < 0)
    {
      Eigen::Matrix4d T_13L = T_boxl.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos4[0]) );
      Eigen::Matrix4d T_13R = T_boxr.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos7[1]));
      calcSweepPosition4(sweep_dis,T_boxl, T_boxr,T_13L, T_13R,pos8);
    }
    else if (sweep_dis[0] > 0)
    {
       Eigen::Matrix4d T_13L = T_boxl.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos7[0]));
       Eigen::Matrix4d T_13R = T_boxr.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos4[1]));
       calcSweepPosition4(sweep_dis,T_boxl, T_boxr,T_13L, T_13R,pos8);
    }
    
    sweepPose sPose;
    sPose.pos1[0] = pos2[0]; sPose.pos1[1] = pos2[1];
    sPose.pos2[0] = pos3[0]; sPose.pos2[1] = pos3[1];
    sPose.pos3[0] = pos4[0]; sPose.pos3[1] = pos4[1];
    sPose.pos4[0] = pos5[0]; sPose.pos4[1] = pos5[1];
    sPose.pos5[0] = pos6[0]; sPose.pos5[1] = pos6[1];
    sPose.pos6[0] = pos7[0]; sPose.pos6[1] = pos7[1];
    sPose.pos7[0] = pos8[0]; sPose.pos7[1] = pos8[1];
    sPose.pos8[0] = pos9[0]; sPose.pos8[1] = pos9[1];
    sPose.pos9[0] = pos10[0]; sPose.pos9[1] = pos10[1];
    return sPose;
}

sweepPose calc_sweep_push_bottom_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                      std::array<double, 3> BoxSize, 
                                      std::array<double, 3> teachBoxSize, 
                                      std::vector<double> sweep_dis)
{
    auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
    Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_CurrentBox2Arm);
    Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_CurrentBox2Arm);

    Eigen::Matrix4d TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr;
    loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);
    Eigen::Matrix4d T_12L = TR_pose_visionl.inverse() * TR_teachPosl;
    Eigen::Matrix4d T_12R = TR_pose_visionr.inverse() * TR_teachPosr;

    // 箱子尺寸比例补偿
    CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
    std::cout << "BoxSize: " << BoxSize[0] << ", " << BoxSize[1] << ", " << BoxSize[2] << std::endl;
    std::cout << "teachBoxSize: " << teachBoxSize[0] << ", " << teachBoxSize[1] << ", " << teachBoxSize[2] << std::endl;

    CartesianPose pos5[2], pos6[2], pos7[2], pos8[2] ,pos9[2],posopen[2];
    calcSweepPosition1(T_boxl, T_boxr, T_12L, T_12R, pos5, BoxSize); // 手臂推的点位
    calcSweepPosition2(T_boxl, T_boxr, T_12L, T_12R, pos6, BoxSize);
    calcSweepPosition3(T_boxl, T_boxr, T_12L, T_12R, pos7, BoxSize);
    calcPreparation(T_boxl, T_boxr, T_12L, T_12R, pos9, BoxSize); // 准备位点位,防止打箱子

    Eigen::Matrix4d T_13L = T_boxl.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos7[0]));
    Eigen::Matrix4d T_13R = T_boxr.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos7[1]));
    calcSweepPosition4(sweep_dis, T_boxl, T_boxr, T_13L, T_13R, pos8);

    Eigen::Matrix4d T_14L = T_boxl.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos8[0]));
    Eigen::Matrix4d T_14R = T_boxr.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos8[1]));
    calcPositionHugOpen(T_boxl, T_boxr, T_14L, T_14R, posopen,BoxSize);
    
    sweepPose sPose;
    sPose.pos4[0] = pos5[0]; sPose.pos4[1] = pos5[1];
    sPose.pos5[0] = pos6[0]; sPose.pos5[1] = pos6[1];
    sPose.pos6[0] = pos7[0]; sPose.pos6[1] = pos7[1];
    sPose.pos7[0] = pos8[0]; sPose.pos7[1] = pos8[1];
    sPose.pos8[0] = pos9[0]; sPose.pos8[1] = pos9[1];
    sPose.pos9[0] = posopen[0]; sPose.pos9[1] = posopen[1];
    return sPose;
}

// 计算拆垛推出后铲箱位姿
shovelPose calc_sweep_shovel_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize, 
                                  int &layer)
{
  std::cout << __func__ << ", box size = " << BoxSize[0] << "," << BoxSize[1] << "," << BoxSize[2] << std::endl;
  auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
  std::pair<std::array<double, 6>, std::array<double, 6>> target_pos = {left_CurrentBox2Arm, right_CurrentBox2Arm};
  
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(target_pos.first);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(target_pos.second);

  Eigen::Matrix4d TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr;
  loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);
  Eigen::Matrix4d T_12L = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d T_12R = TR_pose_visionr.inverse() * TR_teachPosr;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
  CartesianPose pos0[2], pos2[2], pos3[2], pos4[2], pos5[2], 
                pos7[2], pos8[2], pos9[2] ,pos10[2];

  calcSweepPosition11(T_boxl, T_boxr, T_12L, T_12R, pos10, BoxSize); // 手臂推的点位

  calcPosition2(T_boxl, T_boxr, T_12L, T_12R, pos2);
  calcPosition9(T_boxl, T_boxr, T_12L, T_12R, pos9);
  calcPosition8(T_boxl, T_boxr, T_12L, T_12R, pos8);
  calcPosition3(T_boxl, T_boxr, T_12L, T_12R, pos3, layer);   
  calcPosition7(T_boxl, T_boxr, T_12L, T_12R, pos7, BoxSize, layer);
  calcPosition4(T_boxl, T_boxr, T_12L, T_12R, pos4, BoxSize);
  calcPosition5(T_boxl, T_boxr, T_12L, T_12R, pos5);
  calcPosition0(T_boxl, T_boxr, T_12L, T_12R, pos0, BoxSize);

  shovelPose sPose;
  sPose.pos0[0] = pos0[0]; sPose.pos0[1] = pos0[1];
  sPose.pos1[0] = pos4[0]; sPose.pos1[1] = pos4[1];
  sPose.pos2[0] = pos7[0]; sPose.pos2[1] = pos7[1];
  sPose.pos3[0] = pos3[0]; sPose.pos3[1] = pos3[1];
  sPose.pos4[0] = pos8[0]; sPose.pos4[1] = pos8[1];
  sPose.pos5[0] = pos9[0]; sPose.pos5[1] = pos9[1];
  sPose.pos6[0] = pos2[0]; sPose.pos6[1] = pos2[1];
  sPose.pos7[0] = pos5[0]; sPose.pos7[1] = pos5[1];
  sPose.pos8[0] = pos10[0]; sPose.pos8[1] = pos10[1];
  return sPose;
}

// 计算夹抱箱位姿
shovelPose calc_hug_tightly_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize, 
                                  int &layer)
{
  std::cout << __func__ << ", box size = " << BoxSize[0] << "," << BoxSize[1] << "," << BoxSize[2] << std::endl;
  auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
  std::pair<std::array<double, 6>, std::array<double, 6>> target_pos = {left_CurrentBox2Arm, right_CurrentBox2Arm};
  
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(target_pos.first);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(target_pos.second);

  Eigen::Matrix4d TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr;
  //loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);
  TR_teachPosl = PosVector2Tr(GlobalConfig::config.left_hug_pose_teach);
  TR_teachPosr = PosVector2Tr(GlobalConfig::config.right_hug_pose_teach);
  TR_pose_visionl = PosVector2Tr(GlobalConfig::config.left_hug_pose_vision);
  TR_pose_visionr = PosVector2Tr(GlobalConfig::config.right_hug_pose_vision);

  Eigen::Matrix4d T_12L = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d T_12R = TR_pose_visionr.inverse() * TR_teachPosr;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
  CartesianPose pos0[2],pos1[2],pos2[2];

  calcPositionHugOpen(T_boxl, T_boxr, T_12L, T_12R, pos0, BoxSize);
  calcPositionHug(T_boxl, T_boxr, T_12L, T_12R, pos1, BoxSize);
  calcPositionHugUp(T_boxl, T_boxr, T_12L, T_12R, pos2, BoxSize);

  shovelPose sPose;
  sPose.pos0[0] = pos0[0]; sPose.pos0[1] = pos0[1];
  sPose.pos1[0] = pos1[0]; sPose.pos1[1] = pos1[1];
  sPose.pos2[0] = pos2[0]; sPose.pos2[1] = pos2[1];
  return sPose;
}

adjustPose calc_unstack_holdup_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                    DUL_CartesianPos cur_pos, int left_or_right, 
                                    std::vector<double> sweep_dis)
{
  auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
  Eigen::Matrix4d T_left_current = pose6DtoMatrix(left_CurrentBox2Arm);
  Eigen::Matrix4d T_right_current = pose6DtoMatrix(right_CurrentBox2Arm);
  Eigen::Matrix4d T_cur_left_arm = CartesianPosToMatrix(cur_pos.left);
  Eigen::Matrix4d T_cur_right_arm = CartesianPosToMatrix(cur_pos.right);

  adjustPose aPose;
  if (left_or_right == -1) // 左手托箱子，右手推箱子的情况
  {
    T_cur_left_arm(0, 3) = T_cur_right_arm(0, 3);
    T_cur_left_arm(1, 3) = - T_cur_right_arm(1, 3); // 保持左右臂y轴对称
    T_cur_left_arm(2, 3) += GlobalConfig::config.Hold_dis / 1.5; 
    aPose.pos11[0] = Tr2Pos(T_cur_left_arm);
    aPose.pos11[1] = Tr2Pos(T_cur_right_arm);
    T_cur_left_arm(2, 3) -= (GlobalConfig::config.Hold_dis / 1.5 + GlobalConfig::config.box_ratio);
  }
  else if (left_or_right == 1) // 右手托箱子，左手推箱子的情况
  {
    T_cur_right_arm(0, 3) = T_cur_left_arm(0, 3);
    T_cur_right_arm(1, 3) = - T_cur_left_arm(1, 3); // 保持左右臂y轴对称
    T_cur_right_arm(2, 3) += GlobalConfig::config.Hold_dis / 1.5; 
    aPose.pos11[0] = Tr2Pos(T_cur_left_arm);
    aPose.pos11[1] = Tr2Pos(T_cur_right_arm);
    T_cur_right_arm(2, 3) -= (GlobalConfig::config.Hold_dis / 1.5 + GlobalConfig::config.box_ratio);
  }
  
  Eigen::Matrix4d T_left_arm2box = T_left_current.inverse() * T_cur_left_arm;
  Eigen::Matrix4d T_right_arm2box = T_right_current.inverse() * T_cur_right_arm;
  CartesianPose pos[2];
  calcSweepPosition4(sweep_dis, T_left_current, T_right_current, T_left_arm2box, T_right_arm2box, pos);
  aPose.pos12[0] = pos[0]; 
  aPose.pos12[1] = pos[1];
  return aPose;
}

sweepPose calc_convey_shovel_pose(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::array<double, 3> BoxSize, 
                                  std::array<double, 3> teachBoxSize, 
                                  std::vector<double> sweep_dis)
{
  auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
  Eigen::Matrix4d T_boxl = pose6DtoMatrix(left_CurrentBox2Arm);
  Eigen::Matrix4d T_boxr = pose6DtoMatrix(right_CurrentBox2Arm);

  Eigen::Matrix4d TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr;
  loadGraspPoseParams(TR_teachPosl, TR_teachPosr, TR_pose_visionl, TR_pose_visionr);
  Eigen::Matrix4d T_12L = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d T_12R = TR_pose_visionr.inverse() * TR_teachPosr;

  // 箱子尺寸比例补偿
  CompensateShovelPoseBoxSize(T_12L, T_12R, BoxSize, teachBoxSize);
  std::cout << "BoxSize: " << BoxSize[0] << ", " << BoxSize[1] << ", " << BoxSize[2] << std::endl;
  std::cout << "teachBoxSize: " << teachBoxSize[0] << ", " << teachBoxSize[1] << ", " << teachBoxSize[2] << std::endl;

  CartesianPose pos1[2] ,pos2[2], pos3[2], pos4[2];
  calcSweepPosition1(T_boxl, T_boxr, T_12L, T_12R, pos1, BoxSize); // 手臂推的点位
  calcSweepPosition2(T_boxl, T_boxr, T_12L, T_12R, pos2, BoxSize);
  calcSweepPosition3(T_boxl, T_boxr, T_12L, T_12R, pos3, BoxSize);

  Eigen::Matrix4d T_13L = T_boxl.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos3[0]));
  Eigen::Matrix4d T_13R = T_boxr.inverse() * pose6DtoMatrix(CartesianPose2ArrayPos(pos3[1]));
  calcSweepPosition4(sweep_dis,T_boxl, T_boxr,T_13L, T_13R,pos4);
  
  sweepPose sPose;
  sPose.pos1[0] = pos1[0]; sPose.pos1[1] = pos1[1];
  sPose.pos2[0] = pos2[0]; sPose.pos2[1] = pos2[1];
  sPose.pos3[0] = pos3[0]; sPose.pos3[1] = pos3[1];
  sPose.pos4[0] = pos4[0]; sPose.pos4[1] = pos4[1];
  return sPose;
}

// 细微调整对目标rt进行补偿
void offset_target_pos(std::vector<std::vector<double>> &current_boxpose2Camera, 
                       std::vector<std::vector<double>> &target_boxpose2Camera)
{
  // 计算相对位姿矩阵
  Eigen::Matrix4d T_rel = calc_relative_box(current_boxpose2Camera, target_boxpose2Camera, 2);

  // 左右补偿
  if (T_rel(1, 3) > 0.01f) T_rel(1, 3) += 0.01f;
  else if (T_rel(1, 3) < -0.01f) T_rel(1, 3) -= 0.01f;

  // 上下固定抬高一点
  T_rel(2, 3) = 0.0075f;

  // 旋转角度rz补偿
  Eigen::Matrix3d R_rel = T_rel.block<3, 3>(0, 0);
  double theta = atan2(R_rel(1, 0), R_rel(0, 0)); // 范围 [-pi, pi]
  if (theta * r2d < -1.5f) theta -= 1.5f * d2r;
  else if (theta * r2d > 1.5f) theta += 1.5f * d2r;
  Eigen::Matrix3d R_new = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_rel.block<3, 3>(0, 0) = R_new;

  Eigen::Matrix4d T_cur = rtVector2Tr(current_boxpose2Camera);
  Eigen::Matrix4d T_tar_new = T_cur * T_rel;
  target_boxpose2Camera = Tr2rtVector(T_tar_new);
}

Eigen::Matrix4d calc_relative_box(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                  std::vector<std::vector<double>> &target_boxpose2Camera, 
                                  int process)
{
  // 计算箱子坐标系下的相对变换
  Eigen::Matrix4d T_cur = rtVector2Tr(current_boxpose2Camera);
  Eigen::Matrix4d T_tar = rtVector2Tr(target_boxpose2Camera);
  Eigen::Matrix4d T_rel = T_cur.inverse() * T_tar; // 目标坐标系下的起点

  // 因为箱子平放，绕 Z 轴(竖直向上方向)旋转。
  // 标准绕 Z 轴的旋转矩阵形式为：
  // [ cosθ, -sinθ, 0 ]
  // [ sinθ,  cosθ, 0 ]
  // [  0  ,   0  , 1 ]
  Eigen::Matrix3d R_rel = T_rel.block<3, 3>(0, 0);
  double theta = atan2(R_rel(1, 0), R_rel(0, 0)); // 范围 [-pi, pi]
  const double eps = 1e-6;
  switch (process)
  {
    case -1: // 任务开始前
    {
      if (theta > eps) LOG_INFO("检测结果(任务执行前): 起点移动[x, y, z]: [{}, {}, {}], 逆时针旋转 {} 度得到终点", T_rel(0, 3), T_rel(1, 3), T_rel(2, 3), theta * r2d);
      else LOG_INFO("检测结果(任务执行前): 起点移动[x, y, z]: [{}, {}, {}], 顺时针旋转 {} 度得到终点", T_rel(0, 3), T_rel(1, 3), T_rel(2, 3), fabs(theta * r2d));
      break;
    }

    case 0: // 任务执行中
    {
      if (theta > eps) LOG_INFO("起点移动[x, y, z]: [{}, {}, {}], 逆时针旋转 {} 度得到终点", T_rel(0, 3), T_rel(1, 3), T_rel(2, 3), theta * r2d);
      else LOG_INFO("起点移动[x, y, z]: [{}, {}, {}], 顺时针旋转 {} 度得到终点", T_rel(0, 3), T_rel(1, 3), T_rel(2, 3), fabs(theta * r2d));
      break;
    }

    case 1: // 任务结束后
    {
      if (theta > eps) LOG_INFO("检测结果(任务执行后): 起点移动[x, y, z]: [{}, {}, {}], 逆时针旋转 {} 度得到终点", T_rel(0, 3), T_rel(1, 3), T_rel(2, 3), theta * r2d);
      else LOG_INFO("检测结果(任务执行后): 起点移动[x, y, z]: [{}, {}, {}], 顺时针旋转 {} 度得到终点", T_rel(0, 3), T_rel(1, 3), T_rel(2, 3), fabs(theta * r2d));
      break;
    }

    default: // 默认无打印
    {
      break;
    }
  }
  return T_rel;
}

BoxDeviation calc_box_deviation(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                std::vector<std::vector<double>> &target_boxpose2Camera)
{
  Eigen::Matrix4d T_cur = rtVector2Tr(current_boxpose2Camera);
  Eigen::Matrix4d T_tar = rtVector2Tr(target_boxpose2Camera);

  // 感知原始箱子坐标系并非"x=右,y=下,z=前", 必须与 calc_eyes2ArmBase_pose_ 施加同样的旋转补偿,
  // 否则偏差轴会整体旋转约90°, 导致PID沿错误轴修正(如把竖直残差当x误差)
  Eigen::Matrix3d R_box_corr =
      (Eigen::AngleAxisd(-90 * M_PI / 180, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(-90 * M_PI / 180, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  T_cur.block<3, 3>(0, 0) = T_cur.block<3, 3>(0, 0) * R_box_corr;
  T_tar.block<3, 3>(0, 0) = T_tar.block<3, 3>(0, 0) * R_box_corr;

  // 偏差: 当前箱子在目标箱子坐标系下的位姿 T_delta = T_tar^(-1) * T_cur
  Eigen::Matrix4d T_delta = T_tar.inverse() * T_cur;
  Eigen::Matrix3d R_delta = T_delta.block<3, 3>(0, 0);

  // 箱子坐标系 x=右, y=下, z=前; 绕y轴旋转矩阵:
  // [ cosθ, 0 , sinθ]
  // [  0 ,  1 ,  0  ]
  // [-sinθ, 0 , cosθ]
  // θ = atan2(R(0,2), R(0,0))
  double theta_error = atan2(R_delta(0, 2), R_delta(0, 0));

  // 沿x方向(右)的平移偏差, 单位m, 转mm
  double x_error = T_delta(0, 3) * 1000.0;

  // 沿z方向(前)的平移偏差, 单位m, 转mm
  double z_error = T_delta(2, 3) * 1000.0;

  LOG_INFO("箱子偏差: theta_y={:.4f}rad({:.2f}deg), x_offset={:.2f}mm, y_offset={:.2f}mm, z_offset={:.2f}mm",
           theta_error, theta_error * r2d, x_error, T_delta(1, 3) * 1000.0, z_error);
  return {theta_error, x_error, z_error};
}
