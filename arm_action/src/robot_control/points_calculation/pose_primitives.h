#pragma once

#include <Eigen/Geometry>
#include <array>
#include "jktypes.h"

struct flangeOffset {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;       //rad
    double pitch = 0.0;     //rad
    double roll = 0.0;      //rad
};

struct DualFlangeOffset {
    flangeOffset left;
    flangeOffset right;
};

void calcDualArmPos(
    const Eigen::Matrix4d& T_boxl,
    const Eigen::Matrix4d& T_boxr,
    const Eigen::Matrix4d& T12L,
    const Eigen::Matrix4d& T12R,
    const DualFlangeOffset& params,
    CartesianPose pos[2]);

CartesianPose calcSingleArmPos(
    const Eigen::Matrix4d& T_box,
    const Eigen::Matrix4d& T12,
    const flangeOffset& params);
