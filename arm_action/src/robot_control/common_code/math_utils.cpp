#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <iostream>
#include <string>
#include <cstring>
#include <vector>

#include "math_utils.h"
#include "auxiliary_tools.h"

// =============================== 格式转换工具 ===============================
// 欧拉角 to 四元数
Eigen::Quaterniond eulerToQuaternion(double roll, double pitch, double yaw)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
}

// 欧拉角 to 旋转矩阵
Eigen::Matrix3d eulerToMatrix(double roll, double pitch, double yaw)
{ // 输入 rad
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix(); // ZYX顺序
}

// 欧拉角 to 4x4齐次变换矩阵
Eigen::Matrix4d eulerToMatrix4d(double x, double y, double z,
                                double yaw, double pitch, double roll)
{ // 输入 rad
  Eigen::Matrix4d TrMat = Eigen::Matrix4d::Identity();
  TrMat(0, 3) = x;
  TrMat(1, 3) = y;
  TrMat(2, 3) = z;
  Eigen::Matrix3d R = eulerToMatrix(roll, pitch, yaw);
  TrMat.block<3, 3>(0, 0) = R;
  return TrMat;
}

// 旋转矩阵 to 欧拉角
Eigen::Vector3d rotationMatrixToRPY(const Eigen::Matrix3d &R)
{ //输出 rad
  Eigen::Vector3d rpy;
  // pitch（绕Y轴旋转）
  rpy[1] = atan2(-R(2, 0), sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0)));
  // roll（绕X轴旋转）
  rpy[0] = atan2(R(2, 1), R(2, 2));
  // yaw（绕Z轴旋转）
  rpy[2] = atan2(R(1, 0), R(0, 0));
  return rpy;
} //  ZYX顺序

// 旋转矩阵 to 欧拉角 (yaw(-PI, PI] pitch[-PI/2, PI/2] roll(-PI, PI])
void rotmatToEuler(const Eigen::Matrix3d &R, double euler_result[3])
{
  double euler[3];
  double cp = std::sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0));
  if (std::fabs(cp) < 0.02)
  {
    euler[0] = 0;
    if (R(2, 0) >= 0) euler[1] = -PI / 2;
    else euler[1] = PI / 2;
    if (R(1, 1) != 0)
    {
      if (euler[1] > 0) euler[2] = std::atan(R(0, 1) / R(1, 1));
      else euler[2] = -std::atan(R(0, 1) / R(1, 1));
      if (R(1, 1) < 0 && euler[2] <= 0) euler[2] += PI;
      else if (R(1, 1) < 0 && euler[2] > 0) euler[2] -= PI;
    }
    else
    {
      if (R(0, 1) >= 0) euler[2] = euler[1];
      else euler[2] = -euler[1];
    }
  }
  else
  {
    euler[1] = std::atan(-R(2, 0) / cp);
    if (R(0, 0) != 0)
    {
      euler[0] = std::atan(R(1, 0) / R(0, 0));
      if (R(0, 0) < 0 && R(1, 0) >= 0) euler[0] += PI;
      if (R(0, 0) < 0 && R(1, 0) < 0) euler[0] -= PI;
    }
    else
    {
      if (R(1, 0) >= 0) euler[0] = PI / 2;
      else euler[0] = -PI / 2;
    }
    if (R(2, 2) != 0)
    {
      euler[2] = std::atan(R(2, 1) / R(2, 2));
      if (R(2, 2) < 0 && R(2, 1) >= 0) euler[2] += PI;
      if (R(2, 2) < 0 && R(2, 1) < 0) euler[2] -= PI;
    }
    else
    {
      if (R(2, 1) >= 0) euler[2] = PI / 2;
      else euler[2] = -PI / 2;
    }
  }
  euler_result[0] = euler[0];
  euler_result[1] = euler[1];
  euler_result[2] = euler[2];
}

// 6D位姿array to 4x4齐次变换矩阵
Eigen::Matrix4d pose6DtoMatrix(const std::array<double, 6> &pose)
{ // 输入 mm， rad
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = eulerToMatrix(pose[3], pose[4], pose[5]);
  T.block<3, 1>(0, 3) = Eigen::Vector3d(pose[0], pose[1], pose[2]);
  return T;
}

// jakaArmPose to 4x4齐次变换矩阵
Eigen::Matrix4d jakaArmPoseToMatrix(const ArmPose &arm)
{ // 输入 mm, deg
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  // 提取Rpy: rx=roll, ry=pitch, rz=yaw
  Eigen::Matrix3d R = eulerToMatrix(arm.cartesian.rpy.rx * d2r, 
                                    arm.cartesian.rpy.ry * d2r, 
                                    arm.cartesian.rpy.rz * d2r);
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) = Eigen::Vector3d(arm.cartesian.tran.x, 
                                        arm.cartesian.tran.y, 
                                        arm.cartesian.tran.z);
  return T;
}

// tianjiCartesianPos to 4x4齐次变换矩阵
Eigen::Matrix4d CartesianPosToMatrix(const CartesianPos &cp)
{ // 输入 mm, deg
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  Eigen::Matrix3d R = eulerToMatrix(cp.rx * d2r, cp.ry * d2r, cp.rz * d2r);
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) = Eigen::Vector3d(cp.x, cp.y, cp.z);
  return T;
}

// 4x4齐次变换矩阵 to 笛卡尔位姿
CartesianPose Tr2Pos(Eigen::Matrix4d TrMat)
{ //输出 rad
  Eigen::Vector3d rpy = rotationMatrixToRPY(TrMat.topLeftCorner(3, 3));
  CartesianPose pos1 = {TrMat(0, 3), TrMat(1, 3), TrMat(2, 3),
                        rpy[0], rpy[1], rpy[2]};
  return pos1;
};

// 笛卡尔位姿 to 4x4齐次变换矩阵
Eigen::Matrix4d Pos2Tr(CartesianPose &pos)
{ // 输入 rad
  Eigen::Matrix4d TrMat = Eigen::Matrix4d::Identity();
  TrMat(0, 3) = pos.tran.x;
  TrMat(1, 3) = pos.tran.y;
  TrMat(2, 3) = pos.tran.z;
  Eigen::Matrix3d R = eulerToMatrix(pos.rpy.rx, pos.rpy.ry, pos.rpy.rz);
  TrMat.block<3, 3>(0, 0) = R;
  return TrMat;
}

// 6D位姿 to 4x4齐次变换矩阵
Eigen::Matrix4d PosVector2Tr(const std::vector<double> &pos)
{ // 输入 rad
  Eigen::Matrix4d TrMat = Eigen::Matrix4d::Identity();
  TrMat(0, 3) = pos[0];
  TrMat(1, 3) = pos[1];
  TrMat(2, 3) = pos[2];
  Eigen::Matrix3d R = eulerToMatrix(pos[3], pos[4], pos[5]);
  TrMat.block<3, 3>(0, 0) = R;
  return TrMat;
}

// 4x4齐次变换矩阵 to 6D位姿
std::vector<double> Tr2PosVector(const Eigen::Matrix4d &TrMat)
{ //输出 rad
  Eigen::Matrix3d R = TrMat.block<3, 3>(0, 0);
  Eigen::Vector3d rpy = rotationMatrixToRPY(R);
  std::vector<double> result = {TrMat(0, 3), TrMat(1, 3), TrMat(2, 3),
                                rpy[0], rpy[1], rpy[2]};
  return result;
}

// 笛卡尔位姿 to 6D位姿
const std::array<double, 6> CartesianPose2ArrayPos(const CartesianPose &pos)
{
  return {pos.tran.x, pos.tran.y, pos.tran.z, pos.rpy.rx, pos.rpy.ry, pos.rpy.rz};
}

// 二维数组rt to 4x4齐次变换矩阵
Eigen::Matrix4d rtVector2Tr(std::vector<std::vector<double>> &pos) 
{
  Eigen::Matrix4d eigen_mat_pos = Eigen::Matrix4d::Identity();
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j)
      eigen_mat_pos(i, j) = pos[i][j];
  return eigen_mat_pos;
}

// 4x4齐次变换矩阵 to 二维数组rt
std::vector<std::vector<double>> Tr2rtVector(const Eigen::Matrix4d& T)
{
  std::vector<std::vector<double>> result(4, std::vector<double>(4));
  for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j)
          result[i][j] = T(i, j);
  return result;
}

// 十六进制字符串 to 字节数组 (用于转化夹爪指令)
int hexstring2bytes(const char *hex_str, unsigned char *bytes, int max_bytes) 
{
  int count = 0;
  char byte_str[3] = {0};
  const char *pos = hex_str;

  while (*pos && count < max_bytes) 
  {
    // 跳过空格
    while (*pos == ' ') pos++;
    if (!*pos) break;

    // 提取两个字符作为一个字节
    byte_str[0] = *pos++;
    if (!*pos) break; // 确保有第二个字符
    byte_str[1] = *pos++;

    // 转换为字节
    bytes[count++] = static_cast<unsigned char>(strtol(byte_str, nullptr, 16));
  }
  return count;
}

// jaka_pose to tianji_pose
DUL_CartesianPos jakapos2tianjipos(const CartesianPose jakapos[2])
{
  DUL_CartesianPos tianjipos;
  tianjipos.left.x = jakapos[0].tran.x;
  tianjipos.left.y = jakapos[0].tran.y;
  tianjipos.left.z = jakapos[0].tran.z;
  tianjipos.left.rx = jakapos[0].rpy.rx * r2d;
  tianjipos.left.ry = jakapos[0].rpy.ry * r2d;
  tianjipos.left.rz = jakapos[0].rpy.rz * r2d;

  tianjipos.right.x = jakapos[1].tran.x;
  tianjipos.right.y = jakapos[1].tran.y;
  tianjipos.right.z = jakapos[1].tran.z;
  tianjipos.right.rx = jakapos[1].rpy.rx * r2d;
  tianjipos.right.ry = jakapos[1].rpy.ry * r2d;
  tianjipos.right.rz = jakapos[1].rpy.rz * r2d;
  return tianjipos;
}

// ================================== 数学工具 ==================================
// 近似矩阵叠加
Eigen::Matrix4d rotateWithFixedMatrix(const Eigen::Matrix4d &T1, const Eigen::Matrix4d &T2)
{
  // 1. 提取旋转部分 (左上角 3x3)
  // .block<行, 列>(起始行, 起始列) 是 Eigen 中提取块的标准方法
  Eigen::Matrix3d R1 = T1.block<3, 3>(0, 0);
  Eigen::Matrix3d R2 = T2.block<3, 3>(0, 0);

  // 2. 计算合成旋转 (矩阵乘法)
  Eigen::Matrix3d R_combined = R1 * R2;

  // 3. 提取平移部分 (前3行, 第4列)
  // 注意：这里假设你的 PosVector2Tr 构造的是标准变换矩阵，平移在最后一列
  Eigen::Vector3d t1 = T1.block<3, 1>(0, 3);
  Eigen::Vector3d t2 = T2.block<3, 1>(0, 3);

  // 4. 计算合成平移
  // 纯旋转叠加时，平移向量直接相加
  Eigen::Vector3d t_combined = t1 + t2;

  Eigen::Matrix4d T_result = Eigen::Matrix4d::Identity();
  T_result.block<3, 3>(0, 0) = R_combined;
  T_result.block<3, 1>(0, 3) = t_combined;
  return T_result;
}
