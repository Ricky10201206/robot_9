#pragma once

#include <JAKAZuRobot.h>
#include <Eigen/Geometry>
#include <array>
#include <iostream>
#include <string>
#include <vector>

#include "HCRobot.h"
#include "jktypes.h"
#include "auxiliary_tools.h"

// ==============================================
// 通用辅助工具集合
// 收纳：格式/坐标转换、数学工具、打印工具、时间工具
// ==============================================

// 角度/弧度转换常量
#define PI (3.141592653589793)
#define d2r (PI / 180.0)
#define r2d (180.0 / PI)

// ==================== 格式转换工具 ====================
Eigen::Quaterniond eulerToQuaternion(double roll, double pitch, double yaw);

Eigen::Matrix3d eulerToMatrix(double roll, double pitch, double yaw);

Eigen::Matrix4d eulerToMatrix4d(double x, double y, double z, 
                                double yaw, double pitch, double roll);

Eigen::Vector3d rotationMatrixToRPY(const Eigen::Matrix3d &R);

void rotmatToEuler(const Eigen::Matrix3d &R, double euler_result[3]);

Eigen::Matrix4d pose6DtoMatrix(const std::array<double, 6> &pose);

Eigen::Matrix4d jakaArmPoseToMatrix(const ArmPose &arm);

Eigen::Matrix4d CartesianPosToMatrix(const CartesianPos &cp);

CartesianPose Tr2Pos(Eigen::Matrix4d TrMat);

Eigen::Matrix4d Pos2Tr(CartesianPose &pos);

Eigen::Matrix4d PosVector2Tr(const std::vector<double> &pos);

std::vector<double> Tr2PosVector(const Eigen::Matrix4d &TrMat);

const std::array<double, 6> CartesianPose2ArrayPos(const CartesianPose &pos);

Eigen::Matrix4d rtVector2Tr(std::vector<std::vector<double>> &pos);

std::vector<std::vector<double>> Tr2rtVector(const Eigen::Matrix4d& T);

int hexstring2bytes(const char *hex_str, unsigned char *bytes, int max_bytes);

DUL_CartesianPos jakapos2tianjipos(const CartesianPose jakapos[2]);

// ========================= 数学工具 =========================
Eigen::Matrix4d rotateWithFixedMatrix(const Eigen::Matrix4d &T1, const Eigen::Matrix4d &T2);

