#pragma once

#include <JAKAZuRobot.h>
#include <nlohmann/json.hpp>
#include <Eigen/Geometry>
#include <array>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "HCRobot.h"
#include "jktypes.h"
#include "../../global_config/global_config.h"

// jaka机械臂位姿数据（关节 + 笛卡尔）
struct ArmPose 
{
  JointValue joints;
  CartesianPose cartesian;
};

// tianji机械臂位姿数据（关节 + 笛卡尔）
struct tianjiArmPose 
{
  DUL_JointPos jpoints;
  DUL_CartesianPos cpoints;
};

// 视觉redis解析
struct BoxInfo 
{
  int box_id = -1;
  int category = 1;
  std::vector<std::vector<double>> RT_box_to_camera;
  std::vector<double> boxsize = {GlobalConfig::config.teach_box_size[0], 
                                 GlobalConfig::config.teach_box_size[1], 
                                 GlobalConfig::config.teach_box_size[2]}; // 单位mm
};

// 相机数据
struct PerceptionData 
{
  std::vector<BoxInfo> boxInfos;
};

class PerceptionJsonParser 
{
  public:
    static bool parse(const nlohmann::json &jsonStr, PerceptionData &outData);
    static std::optional<BoxInfo> findBoxByGlobalIdx(const PerceptionData &data, int global_idx);
    static std::vector<std::vector<double>> getTargetPoseByBoxId(int boxId);
  private:
    static bool parseBoxInfo(const nlohmann::json &obj, BoxInfo &boxInfo);
};

// ========================= 辅助工具 =========================
std::string get_current_time_with_ms();

void loadClampPoseParams(Eigen::Matrix4d& teach_l, Eigen::Matrix4d& teach_r, 
                         Eigen::Matrix4d& vision_l, Eigen::Matrix4d& vision_r);

void loadGraspPoseParams(Eigen::Matrix4d& teach_l, Eigen::Matrix4d& teach_r, 
                         Eigen::Matrix4d& vision_l, Eigen::Matrix4d& vision_r);

void loadPushPoseParams(Eigen::Matrix4d& teach_l, Eigen::Matrix4d& teach_r, 
                        Eigen::Matrix4d& vision_l, Eigen::Matrix4d& vision_r);

// ========================= 打印工具 =========================
void print_vector(const std::vector<double> &vec);

void log_hex_frame(const char *tag, const unsigned char *data_ptr, long size_int);

inline std::ostream &operator<<(std::ostream &os, const CartesianTran &tran) 
{
  os << "CartesianTran(x=" << tran.x << ", y=" << tran.y << ", z=" << tran.z << ")";
  return os;
}

inline std::ostream &operator<<(std::ostream &os, const Rpy &rpy) 
{
  os << "Rpy(rx=" << rpy.rx << ", ry=" << rpy.ry << ", rz=" << rpy.rz << ")";
  return os;
}

inline std::ostream &operator<<(std::ostream &os, const CartesianPose &pose) 
{
  os << "{ " << pose.tran << ", " << pose.rpy << " }";
  return os;
}
