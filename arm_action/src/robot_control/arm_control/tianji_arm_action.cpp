#include <Eigen/Geometry>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <vector>
#include "MarvinSDK.h"
#include "tianji_arm_action.h"
#include "redis/RedisClient.h"
#include "../pid_control/RelPushBox.h"
#include "../common_code/math_utils.h"
#include "../common_code/auxiliary_tools.h"
#include "../points_calculation/chc_common.h"
#include "../../global_config/global_config.h"
#include "arm_plugin/robot_arm_factory.h"

#ifdef ENABLE_SHOVEL_GRIP_ROS2
#include <atomic>
#include <cstdint>
#include <memory>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#endif

#ifdef ENABLE_SHOVEL_GRIP_ROS2

namespace {

const char* sim_grip_button_name(int button) {
  switch (button) {
  case 0: return "down";
  case 1: return "home";
  default: return "invalid";
  }
}

int sim_grip_arm_code(ArmType arm_type) {
  switch (arm_type) {
  case ArmType::LEFT: return 0;
  case ArmType::RIGHT: return 1;
  case ArmType::DUL: return 2;
  default: return -1;
  }
}

const char* sim_grip_arm_name(ArmType arm_type) {
  switch (arm_type) {
  case ArmType::LEFT: return "left";
  case ArmType::RIGHT: return "right";
  case ArmType::DUL: return "dul";
  default: return "invalid";
  }
}

// 仿真铲子 ROS2 发布器：协议与 arm_action 已验证的 ros2_shovel_grip_transport 一致
class SimGripRos2Publisher {
public:
  static SimGripRos2Publisher& instance() {
    static SimGripRos2Publisher client;
    return client;
  }

  bool publish(int button, ArmType arm_type) {
    if (!ensure_started()) return false;
    const std::uint64_t command_id = g_command_id.fetch_add(1);
    nlohmann::json j;
    j["command_id"] = command_id;
    j["button"] = button;
    j["button_name"] = sim_grip_button_name(button);
    j["arm"] = sim_grip_arm_code(arm_type);
    j["arm_name"] = sim_grip_arm_name(arm_type);
    std_msgs::msg::String msg;
    msg.data = j.dump();
    publisher_->publish(msg);
    rclcpp::spin_some(node_);
    LOG_INFO("仿真铲子指令发布 topic={} data={}",
             GlobalConfig::config.sim_shovel_cmd_topic, msg.data);
    return true;
  }

private:
  bool ensure_started() {
    if (started_) return true;
    try {
      if (!rclcpp::ok()) {
        int argc = 0;
        char** argv = nullptr;
        rclcpp::init(argc, argv);
        owns_rclcpp_ = true;
      }
      node_ = std::make_shared<rclcpp::Node>("shovel_grip_ros2_publisher");
      publisher_ = node_->create_publisher<std_msgs::msg::String>(
          GlobalConfig::config.sim_shovel_cmd_topic, 10);
      started_ = true;
      LOG_INFO("仿真铲子 ROS2 发布器启动: topic={}",
               GlobalConfig::config.sim_shovel_cmd_topic);
      return true;
    } catch (const std::exception& e) {
      LOG_ERROR("仿真铲子 ROS2 发布器启动失败: {}", e.what());
      return false;
    }
  }

  bool owns_rclcpp_{false};
  bool started_{false};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  static std::atomic<std::uint64_t> g_command_id;
};

std::atomic<std::uint64_t> SimGripRos2Publisher::g_command_id{1};

} // namespace
#endif // ENABLE_SHOVEL_GRIP_ROS2

// 仿真铲子入口：backend=="ros2" 时走 ROS2 发布；无 ROS2 编译时为 stub
bool publish_shovel_grip_ros2(int button, ArmType arm_type) {
#ifdef ENABLE_SHOVEL_GRIP_ROS2
  return SimGripRos2Publisher::instance().publish(button, arm_type);
#else
  (void)button; (void)arm_type;
  LOG_ERROR("仿真铲子需要 ENABLE_SHOVEL_GRIP_ROS2 编译宏，但当前未启用");
  return false;
#endif
}

TianjiRobot::TianjiRobot() 
{
  // 按 arm_backend（tianji_real / tianji_sim）选插件，避免写死真机工厂后拒环回 IP
  robot_tianji_ = RobotArmFactory::create();
  if (!robot_tianji_)
  {
    throw std::runtime_error("Create robot failed!");
  }
  LOG_INFO("开始连接tianji机器人 backend={}", GlobalConfig::config.arm_backend);
}

TianjiRobot::~TianjiRobot() {}

void TianjiRobot::init() 
{
  LOG_INFO("手眼标定结果:");
  print_vector(GlobalConfig::config.left_arm_eye_Calibration_result);
  print_vector(GlobalConfig::config.right_arm_eye_Calibration_result);

  auto tianji_IP = GlobalConfig::config.robot_ip;
  if (!robot_tianji_->connect(tianji_IP))
  {
    LOG_INFO("连接机器人ip:{}失败 ", tianji_IP);
  }
  else
  {
    LOG_INFO("连接机器人ip:{}成功 ", tianji_IP);
    {
      DUL_ToolParam tool;
      tool.left.tool = {0, 0, 0, 0, 0, 0};
      tool.right.tool = {0, 0, 0, 0, 0, 0};

      double K[2][7];
      double D[2][7];
      auto cfgK = GlobalConfig::config.tianji_K;
      auto cfgD = GlobalConfig::config.tianji_D;
      for (int row = 0; row < 2; ++row) 
      {
        for (int col = 0; col < 7; ++col) 
        {
          K[row][col] = cfgK[row][col];
          D[row][col] = cfgD[row][col];
        }
      }

      auto default_val_left = GlobalConfig::config.tool_dynPara_left;
      auto default_val_right = GlobalConfig::config.tool_dynPara_right;
      for (int i = 0; i < 10; ++i)
      {
        tool.left.dynPara[i] = default_val_left[i];
        tool.right.dynPara[i] = default_val_right[i];
      }

      if (robot_tianji_->set_motion_mode(2, K, D, 0, tool))
      {
        LOG_INFO("set_CartForce_mode success");
      }
      else
      {
        LOG_INFO("set_CartForce_mode fail");
      }
    }
    sleep(0.5);
    action_shovel_grip(0, 1); // 打开铲子
    sleep(2.8);
    action_shovel_grip(0, 0); // 收起铲子
  }
}

std::array<int, 2> TianjiRobot::get_arm_state() 
{
  std::array<int, 2> leftStatus; // 第一位为状态码, 第二位为错误码
  std::array<int, 2> rightStatus;
  bool ret = robot_tianji_->getArmStatusDUL(leftStatus, rightStatus);
  if (!ret)
  {
    LOG_INFO("获取机械臂状态失败, 暂停任务");
    return {-1, -1};
  }
  return {leftStatus[1], rightStatus[1]};
}

// 检查手臂状态
bool TianjiRobot::check_arm_state() 
{
  std::array<int, 2> leftStatus; // 第一位为状态码, 第二位为错误码
  std::array<int, 2> rightStatus;
  bool ret = robot_tianji_->getArmStatusDUL(leftStatus, rightStatus);
  if (!ret)
  {
    LOG_INFO("获取机械臂状态失败, 暂停任务");
    return false;
  }

  if ((leftStatus[0] != 1 && leftStatus[0] != 2 && leftStatus[0] != 3) || 
      (rightStatus[0] != 1 && rightStatus[0] != 2 && rightStatus[0] != 3) || 
      leftStatus[1] != 0 || rightStatus[1] != 0) 
  {
    LOG_INFO("手臂下伺服或手臂报错！！！！");
    LOG_INFO("左臂状态: {}, 左臂错误码: {}, 右臂状态: {}, 右臂错误码: {}", 
             leftStatus[0], leftStatus[1], rightStatus[0], rightStatus[1]);
    return false;
  }
  return true;
}

// 取消任务
bool TianjiRobot::action_cancel()
{
  robot_tianji_->cancel_task();
  LOG_INFO("取消机械臂任务");
  return true;
}

// 获取关节位姿
DUL_JointPos TianjiRobot::action_get_current_joint(bool log) 
{
  OptParams opt;
  DUL_JointPos current_pos;
  robot_tianji_->getActJointDUL(current_pos, opt);
  if (log)
  {
    LOG_INFO("cur_joint_pose_left: {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}", 
             current_pos.left.q[0], current_pos.left.q[1], current_pos.left.q[2], 
             current_pos.left.q[3], current_pos.left.q[4], current_pos.left.q[5], 
             current_pos.left.q[6]);
    LOG_INFO("cur_joint_pose_right: {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}", 
             current_pos.right.q[0], current_pos.right.q[1], current_pos.right.q[2], 
             current_pos.right.q[3], current_pos.right.q[4], current_pos.right.q[5], 
             current_pos.right.q[6]);
  }
  return current_pos;
}

// 获取笛卡尔位姿
DUL_CartesianPos TianjiRobot::action_get_current_pose(bool log) 
{
  OptParams opt;
  DUL_CartesianPos current_cart_pos;
  DUL_ToolParam tool;
  tool.left.tool = {0, 0, 0, 0, 0, 0};
  tool.right.tool = {0, 0, 0, 0, 0, 0};
  robot_tianji_->getActPosDUL(current_cart_pos, tool, opt);
  if (log)
  {
    LOG_INFO("cur_flange_pose_left: {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}",
             current_cart_pos.left.x, current_cart_pos.left.y,
             current_cart_pos.left.z, current_cart_pos.left.rx,
             current_cart_pos.left.ry, current_cart_pos.left.rz);
    LOG_INFO("cur_flange_pose_right: {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}",
             current_cart_pos.right.x, current_cart_pos.right.y,
             current_cart_pos.right.z, current_cart_pos.right.rx,
             current_cart_pos.right.ry, current_cart_pos.right.rz);
  }
  return current_cart_pos;
}

// 回零位
bool TianjiRobot::action_zero_pose() 
{
  std::vector<double> left_arm_zero_joint = GlobalConfig::config.left_arm_zero_joint;
  std::vector<double> right_arm_zero_joint = GlobalConfig::config.right_arm_zero_joint;
  double jointV = GlobalConfig::config.jointV;
  DUL_JointPos jp;
  jp.left.q = left_arm_zero_joint;
  jp.right.q = right_arm_zero_joint;

  OptParams opt;
  bool ret = MoveJ(ArmType::DUL, jp, jointV, opt, "零位");
  if (!ret) return false;

  LOG_INFO("回零位任务结束");
  return true;
}

// 回收窄位
bool TianjiRobot::action_close_pose(int left_or_right)
{
  std::vector<double> left_arm_close_joint = GlobalConfig::config.left_arm_close_joint;
  std::vector<double> right_arm_close_joint = GlobalConfig::config.right_arm_close_joint;
  double jointV = GlobalConfig::config.jointV;
  DUL_JointPos jp;
  jp.left.q = left_arm_close_joint;
  jp.right.q = right_arm_close_joint;

  OptParams opt;
  if (left_or_right == 0) // 0双手回
  {
    bool ret = MoveJ(ArmType::DUL, jp, jointV, opt, "收窄位");
    if (!ret) return false;
  }
  else if (left_or_right == 1) // 1 左手先回
  {
    bool ret = MoveJ(ArmType::LEFT, jp, jointV, opt, "左手收窄位");
    if (!ret) return false;

    ret = MoveJ(ArmType::RIGHT, jp, jointV, opt, "右手收窄位");
    if (!ret) return false;
  }
  else if (left_or_right == -1) // -1 右手先回
  {
    bool ret = MoveJ(ArmType::RIGHT, jp, jointV, opt, "右手收窄位");
    if (!ret) return false;

    ret = MoveJ(ArmType::LEFT, jp, jointV, opt, "左手收窄位");
    if (!ret) return false;
  }
  LOG_INFO("回收窄位任务结束");
  return true;
}

// 回安全位
bool TianjiRobot::action_safe_pose(int left_or_right, int arm_config) 
{
  std::vector<double> left_arm_safe_joint = GlobalConfig::config.left_arm_safe_joint;
  std::vector<double> right_arm_safe_joint = GlobalConfig::config.right_arm_safe_joint;
  double jointV = GlobalConfig::config.jointV;
  DUL_JointPos jp;
  jp.left.q = left_arm_safe_joint;
  jp.right.q = right_arm_safe_joint;

  OptParams opt;
  if (left_or_right == 0) // 双手回
  {
    action_shovel_grip(0, 0); // 收起铲子
    bool ret = MoveJ(ArmType::DUL, jp, jointV, opt, "安全位");
    if (!ret) return false;
  } 
  else if (left_or_right == 1) // 左手先回
  {
    if (arm_config == 3) // 最高层解 4关节先不变
    {
      jp.left.q[3] += 30;
    }
    bool ret = MoveJ(ArmType::LEFT, jp, jointV, opt, "左手安全位");
    if (!ret) return false;

    jp.left.q[3] = left_arm_safe_joint[3];
    action_shovel_grip(0, 0); // 收起铲子
    ret = MoveJ(ArmType::DUL, jp, jointV, opt, "安全位");
    if (!ret) return false;
  } 
  else if (left_or_right == -1) // 右手先回
  {
    if (arm_config == 3) // 最高层解 4关节先不变
    {
      jp.right.q[3] += 30;
    }
    bool ret = MoveJ(ArmType::RIGHT, jp, jointV, opt, "右手安全位");
    if (!ret) return false;

    jp.right.q[3] = right_arm_safe_joint[3];
    action_shovel_grip(0, 0); // 收起铲子
    ret = MoveJ(ArmType::DUL, jp, jointV, opt, "安全位");
    if (!ret) return false;
  }
  LOG_INFO("回安全位任务结束");
  return true;
}

// 夹抱
int TianjiRobot::action_clamp(std::vector<std::vector<double>> &target_boxpose2Camera, 
                              std::array<double, 3> BoxSize, 
                              std::array<double, 3> teachBoxSize, 
                              double velocity_input[2], 
                              double acceleration_input[2])
{
  LOG_INFO("{}, BoxSize: {} {} {}", __func__, BoxSize[0], BoxSize[1], BoxSize[2]);
  shovelPose Shovel_pose = calc_clamp_pose(target_boxpose2Camera, BoxSize, teachBoxSize);
  DUL_CartesianPos pos1, pos2, pos3;
  pos1 = jakapos2tianjipos(Shovel_pose.pos1);
  pos2 = jakapos2tianjipos(Shovel_pose.pos2);
  pos3 = jakapos2tianjipos(Shovel_pose.pos3);

  action_shovel_grip(0, 1); // 打开铲子
  usleep(1000000);

  OptParams opt;
  // 准备位
  bool ret = MoveL(ArmType::DUL, pos1, velocity_input[1], opt, "夹抱动作pos1");
  if (!ret) return -1;

  // 夹紧
  ret = MoveL(ArmType::DUL, pos2, velocity_input[1] * 0.4, opt, "夹抱动作pos2");
  if (!ret) return -1;
  usleep(5000000);

  // 抱起
  ret = MoveL(ArmType::DUL, pos3, velocity_input[1] * 0.4, opt, "夹抱动作pos3");
  if (!ret) return -1;

  LOG_INFO("夹抱任务结束");
  return 0;
}

// 切换模式
int TianjiRobot::action_switch_mode(int mode, int type) 
{
  double K[2][7];
  double D[2][7];
  auto cfgK = GlobalConfig::config.tianji_K;
  auto cfgD = GlobalConfig::config.tianji_D;
  for (int row = 0; row < 2; ++row) 
  {
    for (int col = 0; col < 7; ++col) 
    {
      K[row][col] = cfgK[row][col];
      D[row][col] = cfgD[row][col];
    }
  }

  DUL_ToolParam tool;
  tool.left.tool = {0, 0, 0, 0, 0, 0};
  tool.right.tool = {0, 0, 0, 0, 0, 0};

  auto default_val_left = GlobalConfig::config.tool_dynPara_left;
  auto default_val_right = GlobalConfig::config.tool_dynPara_right;
  for (int i = 0; i < 10; ++i) 
  {
    tool.left.dynPara[i] = default_val_left[i];
    tool.right.dynPara[i] = default_val_right[i];
  }

  // mode 0:位置模式 1:关节阻抗 2:笛卡尔阻抗 3:下使能
  // type 0:普通关节阻抗 1:拖动 2:笛卡尔空间x方向拖动 3:y拖动 4:z拖动
  if (robot_tianji_->set_motion_mode(mode, K, D, type, tool))
  {
    LOG_INFO("set_mode success");
    return 0;
  }
  else 
  {
    LOG_INFO("set_mode fail");
    return -1;
  }
}

// 示教
ExecuteDetail TianjiRobot::action_teach(std::vector<std::vector<double>> &current_boxpose2Camera)
{
  auto target_pos = calc_eyes2ArmBase_pose(current_boxpose2Camera);

  ExecuteDetail result;
  result.cur_left_vision_pose = std::vector<double>(target_pos.first.begin(), 
                                                    target_pos.first.end());
  result.cur_left_vision_pose[3] *= r2d;
  result.cur_left_vision_pose[4] *= r2d;
  result.cur_left_vision_pose[5] *= r2d;

  result.cur_right_vision_pose = std::vector<double>(target_pos.second.begin(), 
                                                     target_pos.second.end());
  result.cur_right_vision_pose[3] *= r2d;
  result.cur_right_vision_pose[4] *= r2d;
  result.cur_right_vision_pose[5] *= r2d;

  DUL_CartesianPos pos = action_get_current_pose(true);
  result.cur_left_flange_pose = {pos.left.x, pos.left.y, pos.left.z, 
                                 pos.left.rx, pos.left.ry, pos.left.rz};
  result.cur_right_flange_pose = {pos.right.x, pos.right.y, pos.right.z, 
                                  pos.right.rx, pos.right.ry, pos.right.rz};
  return result;
}

// 预铲
bool TianjiRobot::action_preshovel(int arm_config) 
{
  DUL_JointPos jp;
  OptParams opt;
  double jointV = GlobalConfig::config.jointV;

  std::vector<double> left_pre_shovel, right_pre_shovel;
  if (arm_config == 0)  // 低层预铲
  {
    left_pre_shovel = GlobalConfig::config.preshovel_left_joint_low;
    right_pre_shovel = GlobalConfig::config.preshovel_right_joint_low;
  } 
  else if (arm_config == 1) // 中层预铲
  {
    left_pre_shovel = GlobalConfig::config.preshovel_left_joint_mid;
    right_pre_shovel = GlobalConfig::config.preshovel_right_joint_mid;
  } 
  else if (arm_config == 2) // 高层预铲
  {
    left_pre_shovel = GlobalConfig::config.preshovel_left_joint_high;
    right_pre_shovel = GlobalConfig::config.preshovel_right_joint_high;
  }
  jp.left.q = left_pre_shovel;
  jp.right.q = right_pre_shovel;
  bool ret = MoveJ(ArmType::DUL, jp, jointV, opt, "预铲位");
  if (!ret) return false;

  LOG_INFO("预铲位任务结束");
  return true;
}

// 夹爪开闭
int TianjiRobot::action_shovel_grip(int left_or_right, int mode) 
{
  ArmType armtype;
  if (left_or_right == 0) armtype = ArmType::DUL;
  else if (left_or_right == -1) armtype = ArmType::LEFT;
  else if (left_or_right == 1) armtype = ArmType::RIGHT;

  // 仿真模式：直接经 ROS2 发布铲子指令，不依赖底层 shovel_execute_cmd 实现
  // 注意：arm_action 协议 button=0=电缸伸出(down)/1=电缸收回(home)，与本地 mode(0=收起/1=打开) 相反，故取 1-mode
  if (GlobalConfig::config.shovel_grip_backend == "ros2")
  {
    if (!publish_shovel_grip_ros2(1 - mode, armtype))
    {
      LOG_INFO("仿真铲子指令发送失败");
      return -1;
    }
    LOG_INFO("仿真铲子指令发送成功");
    return 0;
  }

  const char *hex_str1 = GlobalConfig::config.grip_open_hex.c_str();
  const char *hex_str2 = GlobalConfig::config.grip_close_hex.c_str();
  const char *hex_str3 = GlobalConfig::config.grip_clear_err_hex.c_str();

  unsigned char data_ptr[256] = {0};
  long size_int = hexstring2bytes(hex_str3, data_ptr, 256); // 下发正式指令前先清错
  bool ret = robot_tianji_->shovel_execute_cmd(armtype, data_ptr, size_int);
  if (!ret) 
  {
    LOG_INFO("末端发送清错指令失败");
    return -1;
  }

  if (mode == 0) size_int = hexstring2bytes(hex_str1, data_ptr, 256); // 铲子收起
  else if (mode == 1) size_int = hexstring2bytes(hex_str2, data_ptr, 256); // 铲子打开
  ret = robot_tianji_->shovel_execute_cmd(armtype, data_ptr, size_int);
  if (!ret) 
  {
    LOG_INFO("末端发送开/关指令失败");
    return -1;
  }
  LOG_INFO("末端夹爪指令发送成功");
  return 0;
}

// 铲箱
int TianjiRobot::action_shovel(std::vector<std::vector<double>> &target_boxpose2Camera,  
                               std::array<double, 3> BoxSize, 
                               std::array<double, 3> teachBoxSize, 
                               double velocity_input[2], 
                               double acceleration_input[2])
{
  LOG_INFO("{}, BoxSize: {} {} {}", __func__, BoxSize[0], BoxSize[1], BoxSize[2]);
  shovelPose Shovel_pose = calc_shovel_pose(target_boxpose2Camera, BoxSize, teachBoxSize);
  DUL_CartesianPos pos1, pos2, pos3, pos4, pos5, pos6, pos7;
  pos1 = jakapos2tianjipos(Shovel_pose.pos1);
  pos2 = jakapos2tianjipos(Shovel_pose.pos2);
  pos3 = jakapos2tianjipos(Shovel_pose.pos3);
  pos4 = jakapos2tianjipos(Shovel_pose.pos4);
  pos5 = jakapos2tianjipos(Shovel_pose.pos5);
  pos6 = jakapos2tianjipos(Shovel_pose.pos6);
  pos7 = jakapos2tianjipos(Shovel_pose.pos7);

  OptParams opt;
  // 往前伸到箱子中心 且悬在半空
  bool ret = MoveL(ArmType::DUL, pos2, velocity_input[1], opt, "铲取动作pos2");
  if (!ret) return -1;

  // 往下压
  ret = MoveL(ArmType::DUL, pos3, velocity_input[1], opt, "铲取动作pos3");
  if (!ret) return -1;

  // 往里铲一点
  ret = MoveL(ArmType::DUL, pos4, velocity_input[1] * 0.4, opt, "铲取动作pos4");
  if (!ret) return -1;

  // 铲子转水平
  ret = MoveL(ArmType::DUL, pos5, velocity_input[1] * 0.4, opt, "铲取动作pos5");
  if (!ret) return -1;

  // 铲入
  ret = MoveL(ArmType::DUL, pos6, velocity_input[1] * 0.4, opt, "铲取动作pos6");
  if (!ret) return -1;

  // 举起
  ret= MoveL(ArmType::DUL, pos7, velocity_input[1], opt, "铲取动作pos7");
  if (!ret) return -1;

  LOG_INFO("铲箱任务结束");
  return 0;
}

// 调整
int TianjiRobot::action_adjust(std::vector<std::vector<double>> &current_boxpose2Camera, 
                               std::vector<std::vector<double>> &target_boxpose2Camera, 
                               std::array<double, 3> BoxSize, 
                               std::array<double, 3> teachBoxSize, 
                               double velocity_input[2], double acceleration_input[2], 
                               int adjust_mode, int arm_config)
{
  LOG_INFO("{}, BoxSize: {} {} {}", __func__, BoxSize[0], BoxSize[1], BoxSize[2]);
  adjustPose adjust_pose;
  OptParams opt;
  if (adjust_mode == 0) // 粗调
  {
    //adjust_pose = calc_adjust_clamp_pose(target_boxpose2Camera, BoxSize, teachBoxSize);
    adjust_pose =calc_adjust_pose(target_boxpose2Camera, BoxSize, teachBoxSize);
  }
  else if (adjust_mode == 1) // 精调
  {
    DUL_CartesianPos cur_pos = action_get_current_pose(false);
    adjust_pose = calc_relative_adjust_pose(current_boxpose2Camera, target_boxpose2Camera, cur_pos);
  }
  else if (adjust_mode == 2) // 粗调下放
  {
	  adjust_pose = calc_movedown_adjust_pose(target_boxpose2Camera, BoxSize, teachBoxSize, arm_config);
  }
  else if (adjust_mode == 3) // 夹抱粗调
  {
    adjust_pose = calc_adjust_clamp_pose(target_boxpose2Camera, BoxSize, teachBoxSize);
  }
	
  if(adjust_mode == 1) {// 精调无需参考角，粗调根据arm_config切换参考角
    opt.config = " ";
  } else if(arm_config == 2 || arm_config == 3) {
    opt.config = GlobalConfig::config.adjust_high_moveL_opt; 
  } else {
    opt.config = GlobalConfig::config.adjust_low_moveL_opt;
  }
	
  if (adjust_mode == 0 || adjust_mode == 1 || adjust_mode == 3) // 粗调上举、粗调摆正、精调、夹抱粗调
  {
    DUL_CartesianPos pos11 = jakapos2tianjipos(adjust_pose.pos11);
    LOG_INFO("pos11[0]:{} {} {} {} {} {}", pos11.left.x, pos11.left.y, pos11.left.z, pos11.left.rx, pos11.left.ry, pos11.left.rz);
    LOG_INFO("pos11[1]:{} {} {} {} {} {}", pos11.right.x, pos11.right.y, pos11.right.z, pos11.right.rx, pos11.right.ry, pos11.right.rz);

    bool ret = MoveL(ArmType::DUL, pos11, velocity_input[1], opt, "调整动作pos11");
    if (!ret) return -1;
  } 
  else // 粗调下放
  {
    DUL_CartesianPos pos11 = jakapos2tianjipos(adjust_pose.pos11);
    DUL_CartesianPos pos12 = jakapos2tianjipos(adjust_pose.pos12);
    DUL_CartesianPos pos13 = jakapos2tianjipos(adjust_pose.pos13);
    LOG_INFO("pos11[0]:{} {} {} {} {} {}", pos11.left.x, pos11.left.y, pos11.left.z, pos11.left.rx, pos11.left.ry, pos11.left.rz);
    LOG_INFO("pos11[1]:{} {} {} {} {} {}", pos11.right.x, pos11.right.y, pos11.right.z, pos11.right.rx, pos11.right.ry, pos11.right.rz);
    LOG_INFO("pos12[0]:{} {} {} {} {} {}", pos12.left.x, pos12.left.y, pos12.left.z, pos12.left.rx, pos12.left.ry, pos12.left.rz);
    LOG_INFO("pos12[1]:{} {} {} {} {} {}", pos12.right.x, pos12.right.y, pos12.right.z, pos12.right.rx, pos12.right.ry, pos12.right.rz);
    LOG_INFO("pos13[0]:{} {} {} {} {} {}", pos13.left.x, pos13.left.y, pos13.left.z, pos13.left.rx, pos13.left.ry, pos13.left.rz);
    LOG_INFO("pos13[1]:{} {} {} {} {} {}", pos13.right.x, pos13.right.y, pos13.right.z, pos13.right.rx, pos13.right.ry, pos13.right.rz);

    bool ret = MoveL(ArmType::DUL, pos13, velocity_input[1], opt, "调整动作pos13");
    if (!ret) return -1;

    ret = MoveL(ArmType::DUL, pos12, velocity_input[1], opt, "调整动作pos12");
    if (!ret) return -1;
  
    ret = MoveL(ArmType::DUL, pos11, velocity_input[1], opt, "调整动作pos11");
    if (!ret) return -1;
  }
  LOG_INFO("调整任务结束");
  return 0;
}

// 放箱
int TianjiRobot::action_place(double velocity_input[2], double acceleration_input[2], 
                              int place_mode)
{
  OptParams opt;
  DUL_CartesianPos cur_pos = action_get_current_pose(false);
  if (place_mode == 1)
  {
    adjustPose adjust_pose = calc_place_pose(cur_pos);
    DUL_CartesianPos pos11;
    pos11 = jakapos2tianjipos(adjust_pose.pos11);
    LOG_INFO("pos11[0]:{} {} {} {} {} {}", pos11.left.x, pos11.left.y, pos11.left.z, pos11.left.rx, pos11.left.ry, pos11.left.rz);
    LOG_INFO("pos11[1]:{} {} {} {} {} {}", pos11.right.x, pos11.right.y, pos11.right.z, pos11.right.rx, pos11.right.ry, pos11.right.rz);
    action_shovel_grip(0, 1); // 铲子打开

    bool ret = MoveL(ArmType::DUL, pos11, velocity_input[1], opt, "放置动作pos11");
    if (!ret) return -1;
  } 
  usleep(1000000);
  LOG_INFO("放置任务结束");
  return 0;
}

// 放箱后双手进行细微调整
int TianjiRobot::action_tiny_adjust(std::vector<std::vector<double>> &current_boxpose2Camera,
                                    std::vector<std::vector<double>> &target_boxpose2Camera, 
                                    std::array<double, 3> BoxSize, 
                                    std::array<double, 3> teachBoxSize, 
                                    double velocity_input[2], 
                                    double acceleration_input[2])
{
  LOG_INFO("{}, BoxSize: {} {} {}", __func__, BoxSize[0], BoxSize[1], BoxSize[2]);
  offset_target_pos(current_boxpose2Camera, target_boxpose2Camera);
  sweepPose spose = calc_tiny_adjust_pose(current_boxpose2Camera, target_boxpose2Camera, BoxSize, teachBoxSize);
  DUL_CartesianPos pos1, pos2, pos3, pos4;
  pos1 = jakapos2tianjipos(spose.pos1);
  pos2 = jakapos2tianjipos(spose.pos2);
  pos3 = jakapos2tianjipos(spose.pos3);
  pos4 = jakapos2tianjipos(spose.pos4);
  LOG_INFO("pos1[0]:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("pos1[1]:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("pos2[0]:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("pos2[1]:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);
  LOG_INFO("pos3[0]:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("pos3[1]:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry, pos3.right.rz);
  LOG_INFO("pos4[0]:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("pos4[1]:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);

  OptParams opt;
  bool ret = MoveL(ArmType::DUL, pos1, velocity_input[1] * 0.5, opt, "推箱准备点pos1");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos2, velocity_input[1] * 0.4, opt, "推箱夹紧点pos2");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos3, velocity_input[1] * 0.4, opt, "推箱目标点pos3");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos4, velocity_input[1], opt, "目标松开点pos4");
  if (!ret) return -1;

  LOG_INFO("细微调整任务结束");
  return 0;
}

// 推箱
int TianjiRobot::action_push(std::vector<std::vector<double>> & current_boxpose2Camera, 
                             std::vector<std::vector<double>> & target_boxpose2Camera, 
                             std::array<double, 3> BoxSize, 
                             std::array<double, 3> teachBoxSize, 
                             double velocity_input[2], double acceleration_input[2], 
                             int usehand, int arm_config)
{
  // ===== 帧龄校验(与rt_current同key下发的timeStamp) =====
  // 感知帧timeStamp由上层与rt_current同key一起刷新; 帧时间戳落后系统当前时间超过
  // FRAME_STALE_MS视为陈旧帧(排队旧帧, 偏差失真), 读取侧丢弃等待新帧
  const long long FRAME_STALE_MS = 200;
  // 系统当前毫秒时间戳
  auto nowMs = []() -> long long {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch()).count();
  };
  // 从JSON中解析timeStamp(兼容字符串/数值格式), 缺失/格式异常返回false
  auto parseParamsTimeStamp = [](const nlohmann::json &pj, long long &ts_out) -> bool {
    if (!pj.contains("timeStamp")) return false;
    try {
      if (pj["timeStamp"].is_string()) {
        ts_out = std::stoll(pj["timeStamp"].get<std::string>());
      } else {
        ts_out = pj["timeStamp"].get<long long>();
      }
      return true;
    } catch (const std::exception &) {
      return false;
    }
  };
  // 帧是否陈旧: timeStamp缺失/无法解析, 或落后系统当前时间超过FRAME_STALE_MS;
  // frameTs_out带回帧时间戳(缺失为0)供日志输出
  auto isStaleFrame = [&](const nlohmann::json &pj, long long &frameTs_out) -> bool {
    frameTs_out = 0;
    if (!parseParamsTimeStamp(pj, frameTs_out)) return true;
    return (nowMs() - frameTs_out) > FRAME_STALE_MS;
  };

  // ===== 从Redis key push_stack_params重新获取推箱参数(覆盖传入值) =====
  // 字段: rt_current/rt_target(4x4矩阵,相机坐标系,单位m), size(double[3],单位m),
  //       left_or_right(int: -1左手/1右手/0双手), arm_config(int: 构型解id)
  // 读取失败/缺字段时保留传入参数继续执行, 不中断动作
  {
    const std::string PUSH_PARAMS_KEY = "push_stack_params";
    bool refetch_ok = false;
    try {
      std::string data = RedisClient::getInstance().get(PUSH_PARAMS_KEY);
      if (data.empty()) {
        LOG_WARN("push_stack_params重取参数: key为空, 使用传入参数");
      } else {
        auto pj = nlohmann::json::parse(data);
        // 帧龄校验: key中为陈旧帧(timeStamp缺失或落后系统时间超FRAME_STALE_MS)时
        // 不得覆盖传入参数, 保留robot_control读取并通过新鲜度校验的参数
        long long refetchTs = 0;
        if (isStaleFrame(pj, refetchTs)) {
          LOG_WARN("push_stack_params重取参数: key中为陈旧帧(帧timeStamp={}, 系统时间={}, 阈值{}ms), 保留传入参数",
                   refetchTs, nowMs(), FRAME_STALE_MS);
        } else if (pj.contains("rt_current") && pj.contains("rt_target") &&
            pj.contains("size") && pj.contains("left_or_right") &&
            pj.contains("arm_config")) {
          auto size_v = pj["size"].get<std::vector<double>>();
          if (size_v.size() >= 3) {
            current_boxpose2Camera = pj["rt_current"].get<std::vector<std::vector<double>>>();
            target_boxpose2Camera = pj["rt_target"].get<std::vector<std::vector<double>>>();
            // size单位m→mm, 与调用方(robot_control.cpp)的换算保持一致
            BoxSize = {size_v[0] * 1000, size_v[1] * 1000, size_v[2] * 1000};
            usehand = pj["left_or_right"].get<int>();
            arm_config = pj["arm_config"].get<int>();
            refetch_ok = true;
          } else {
            LOG_ERROR("push_stack_params重取参数: size字段元素不足3个, 使用传入参数");
          }
        } else {
          LOG_ERROR("push_stack_params重取参数: 缺少必需字段(需rt_current/rt_target/size/left_or_right/arm_config), 使用传入参数");
        }
      }
    } catch (const std::exception &e) {
      LOG_WARN("push_stack_params重取参数异常: {}, 使用传入参数", e.what());
    }
    LOG_INFO("action_PushStack_参数重取结果: ok={}, usehand={}, arm_config={}, BoxSize=[{:.1f},{:.1f},{:.1f}]mm",
              refetch_ok, usehand, arm_config, BoxSize[0], BoxSize[1], BoxSize[2]);
    LOG_INFO("action_PushStack_ rt_current: {}", nlohmann::json(current_boxpose2Camera).dump());
    LOG_INFO("action_PushStack_ rt_target: {}", nlohmann::json(target_boxpose2Camera).dump());
  }

  // 抬手步骤
  adjustPose moveup_pose = calc_moveup_push_pose(current_boxpose2Camera, BoxSize, teachBoxSize, arm_config);
  DUL_CartesianPos pos11;
  pos11 = jakapos2tianjipos(moveup_pose.pos11);
  LOG_INFO("pos1[0]:{} {} {} {} {} {}", pos11.left.x, pos11.left.y, pos11.left.z, pos11.left.rx, pos11.left.ry, pos11.left.rz);
  LOG_INFO("pos1[1]:{} {} {} {} {} {}", pos11.right.x, pos11.right.y, pos11.right.z, pos11.right.rx, pos11.right.ry, pos11.right.rz);
  
  OptParams opt;
  if (usehand == -1) // 右手抬
  {
    bool ret = MoveL(ArmType::RIGHT, pos11, velocity_input[1], opt, "右臂收手pos1");
    if (!ret) return -1;
  } 
  else if (usehand == 1) // 左手抬
  {
    bool ret = MoveL(ArmType::LEFT, pos11, velocity_input[1], opt, "左臂收手pos1");
    if (!ret) return -1;
  }

  if (arm_config == 2 || arm_config == 3) 
  {
    DUL_JointPos current_jp = action_get_current_joint(false);
    double up_highest_deg = GlobalConfig::config.up_highest_deg;
    if (usehand == -1) // 右手抬
    {
      current_jp.right.q[0] += up_highest_deg;
    } 
    else if (usehand == 1) // 左手抬
    {
      current_jp.left.q[0] -= up_highest_deg;
    }
    std::vector<DUL_JointPos> movej = robot_tianji_->MoveJDUL(current_jp, velocity_input[0], opt);
    LOG_INFO("高层解抬手moveJ成功");
  }
  
  // 推箱步骤
  adjustPose push_pos = calc_push_pose(current_boxpose2Camera, target_boxpose2Camera, BoxSize, teachBoxSize);
  DUL_CartesianPos pos12;
  pos12 = jakapos2tianjipos(push_pos.pos12);
  LOG_INFO("pos12[0]:{} {} {} {} {} {}", pos12.left.x, pos12.left.y, pos12.left.z, pos12.left.rx, pos12.left.ry, pos12.left.rz);
  LOG_INFO("pos12[1]:{} {} {} {} {} {}", pos12.right.x, pos12.right.y, pos12.right.z, pos12.right.rx, pos12.right.ry, pos12.right.rz);
  
  // ================= 分段PID推箱控制 =================
  // 箱子坐标系: x=右, y=下, z=前; 手贴箱子x轴, 左手-x右手+x
  // PID控制(双通道):
  //   通道1: 绕y轴旋转(纠正偏航)
  //   通道2: xz平面合成平移(将x和z偏差合成一个向量, PID控制修正量大小, 再按偏差方向分解回x和z)
  // 将初始位置到目标位置分成N段路径(梯形权重: 前两段升, 第3段起等比递减), 先贴箱pos1,
  // 后续N段贴着箱子保持相对不动, 根据传入的current_boxpose2Camera用PID修正逐步推到目标
  const int    N_SEGMENTS      = 5;               // 路径分段数(可任意调整, 权重按下方规则自动生成)
  const double SEG_RATIO       = 1.3;             // 前两段升(1→SEG_RATIO), 第3段起以1/SEG_RATIO等比递减
  // 分段权重 w=[1, R, R, 1, 1/R, 1/R^2, ...]: 首段起步小(手离箱尚有~40mm接近间隙, 首段过大会冲击箱子/过冲),
  // 第2/3段峰值(贴箱稳推、感知跟踪最可靠), 之后等比递减(末段精细定位防过冲); 归一化累积得每段比例seg_alpha
  // 例: R=1.2, 总行程140mm → N=5: 26.75/32.10/32.10/26.75/22.29mm; N=6: 23.62/28.34/28.34/23.62/19.68/16.40mm
  std::vector<double> seg_alpha(N_SEGMENTS + 1, 0.0);
  {
    double wsum = 0.0, acc = 0.0;
    std::vector<double> seg_weight;
    seg_weight.reserve(N_SEGMENTS);
    for (int k = 0; k < N_SEGMENTS; ++k) {
      double w = (k == 0) ? 1.0
               : (k == 1) ? SEG_RATIO
               : SEG_RATIO * std::pow(1.0 / SEG_RATIO, k - 2);  // 第3段起从峰值R按1/R等比递减
      seg_weight.push_back(w);
      wsum += w;
    }
    for (int k = 1; k <= N_SEGMENTS; ++k) {
      acc += seg_weight[k - 1];
      seg_alpha[k] = acc / wsum;
    }
    seg_alpha[N_SEGMENTS] = 1.0;  // 消除浮点累积误差, 保证末段精确到位
  }
  const double PID_DT          = 0.25;              // 感知周期(s)
  // PID参数(可调)
  // KP: 比例增益, 越大响应越快但越容易超调; LIMIT: 每段最大修正量
  // KD必须为0: 每段误差的下降是上一段手臂主动推动的结果, D项会把该跳变误判为
  // "快速收敛需反向阻尼"——上一段推动量大时D项远超P项, 修正方向直接反转
  // (实测: 误差降73mm时D项=0.5*73/0.25=147mm > P项120mm, 第3段corr=+16mm反向,
  // 手回撤产生手箱间隙, 后续段被迫先补间隙, 推箱节奏紊乱并加剧末段超调)
  const double ROT_KP = 2.5,  ROT_KI = 0.0,  ROT_KD = 0.05,  ROT_LIMIT = 0.2;   //大箱子0.35 小箱子0.2 rad(≈1.7°/段)
  const double TRANS_KP = 2, TRANS_KI = 0.0, TRANS_KD = 0.1, TRANS_LIMIT = 16.0; // mm(xz合成方向)
  // 动态PID(旋转通道): 取两套插值的最小值
  //   1) 按分段序号线性递减: 段1用MAX(首段大幅快推), 段N用MIN(末段小幅精调)
  //   2) 按误差幅值: 误差大→KP大, 误差小→KP小(误差已小时不再猛修)
  //   取min: 前几段误差已小则自动降压防过冲, 末段即使误差大也被段序号压住
  const double ROT_ERR_HIGH = 0.25;                        // rad(≈5.7°), 旋转误差达到最大增益的阈值
  const double ROT_KP_MIN = 0.75,  ROT_KP_MAX = ROT_KP;   // 旋转KP范围
  const double ROT_LIMIT_MIN = 0.07, ROT_LIMIT_MAX = ROT_LIMIT; // rad  小箱子0.07 大箱子0.1
  const double TRANS_ERR_HIGH = 30.0;                      // mm, 平移通道达到最大增益的偏差
  const double TRANS_KP_MIN = 1.0,  TRANS_KP_MAX = TRANS_KP;    // 平移KP范围
  const double TRANS_LIMIT_MIN = 3.0, TRANS_LIMIT_MAX = TRANS_LIMIT; // mm
  // 识别偶发失败时的重试策略: 原地等待重试, 识别到箱子再继续推箱; 连续重试超限才终止
  const int RECOGNITION_RETRY_MAX = 10;          // 最大重试次数
  const int RECOGNITION_RETRY_INTERVAL_MS = 100; // 重试间隔(ms)11
  // 推箱结束后的终检修正阈值: x偏差或偏航角超限则补一次修正运动把箱子推到目标
  const double FINAL_X_LIMIT = 30.0;             // mm (0.02m)
  const double FINAL_THETA_LIMIT = 3;          // deg
  // 终检补偿限幅: 终检是全量补偿, 若识别错箱偏差会很大, 钳位防止大幅危险运动
  const double FINAL_CORR_X_MAX = 10.0;          // mm (x/z补偿上限)
  const double FINAL_CORR_ROT_MAX = 3.0 * d2r;   // rad (绕y补偿上限, 3°)
  // 选箱条件2: 实测手箱相对位姿TC_12与示教T_12比较, 绕y转角或x位移超限则废弃该箱子
  const double TC12_ANGLE_LIMIT = 20.0;          // deg
  const double TC12_X_LIMIT = 100.0; 

  // 1. 计算箱子初始和目标位姿在手臂基坐标系下的表示
  auto [left_CurrentBox2Arm, right_CurrentBox2Arm] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
  auto [left_TargetBox2Arm, right_TargetBox2Arm] = calc_eyes2ArmBase_pose(target_boxpose2Camera);
  Eigen::Matrix4d T_left_initial = pose6DtoMatrix(left_CurrentBox2Arm);
  Eigen::Matrix4d T_right_initial = pose6DtoMatrix(right_CurrentBox2Arm);
  Eigen::Matrix4d T_left_target = pose6DtoMatrix(left_TargetBox2Arm);
  Eigen::Matrix4d T_right_target = pose6DtoMatrix(right_TargetBox2Arm);

  // 插值方向诊断: 用初始偏差判断箱子应移动方向, 检查插值(target-initial)方向是否一致
  // 若方向分量为负(与预期相反), 说明 calc_eyes2ArmBase_pose_ 输出的初始/目标位姿方向有误
  {
    const auto dev_init = calc_box_deviation(current_boxpose2Camera, target_boxpose2Camera);
    Eigen::Vector3d dL = T_left_target.block<3, 1>(0, 3) - T_left_initial.block<3, 1>(0, 3);
    Eigen::Vector3d dR = T_right_target.block<3, 1>(0, 3) - T_right_initial.block<3, 1>(0, 3);
    LOG_INFO("插值方向诊断: 初始偏差(x={:.1f}mm,z={:.1f}mm,theta={:.2f}deg), 左手插值增量=[{:.1f},{:.1f},{:.1f}]mm, 右手插值增量=[{:.1f},{:.1f},{:.1f}]mm",
              dev_init.x_error, dev_init.z_error, dev_init.theta_error * r2d,
              dL.x(), dL.y(), dL.z(), dR.x(), dR.y(), dR.z());
  }

  // 2. 计算手与箱子的相对位姿 T_12 (不补偿pitch)
  auto TR_teachPosl = PosVector2Tr(GlobalConfig::config.left_grasp_pose_teach);
  auto TR_teachPosr = PosVector2Tr(GlobalConfig::config.right_grasp_pose_teach);
  auto TR_pose_visionl = PosVector2Tr(GlobalConfig::config.left_grasp_pose_vision);
  auto TR_pose_visionr = PosVector2Tr(GlobalConfig::config.right_grasp_pose_vision);
  Eigen::Matrix4d T_12L = TR_pose_visionl.inverse() * TR_teachPosl;
  Eigen::Matrix4d T_12R = TR_pose_visionr.inverse() * TR_teachPosr;
  //applyBoxSizeCompensation(T_12L, T_12R, BoxSize, teachBoxSize);
  const double size_x = 0.5 * (teachBoxSize[0] - BoxSize[0]);
  const double size_z = BoxSize[2] - teachBoxSize[2];
  T_12L(0,3) = T_12L(0,3) + size_x + GlobalConfig::config.box_ratio;
  T_12R(0,3) = T_12R(0,3) - size_x - GlobalConfig::config.box_ratio;
  T_12L(1,3) = T_12L(1,3) + size_z + GlobalConfig::config.up_L;
  T_12R(1,3) = T_12R(1,3) + size_z + GlobalConfig::config.up_L;
  T_12L(2,3) = T_12L(2,3) + GlobalConfig::config.forward_L;
  T_12R(2,3) = T_12R(2,3) + GlobalConfig::config.forward_L;
  
  double offset_y_dis = std::max(BoxSize[2] * 0.3, 100.0);;
  T_12L(1, 3) -= offset_y_dis;
  T_12R(1, 3) -= offset_y_dis;
  T_12L(2, 3) += GlobalConfig::config.hand_placement;
  T_12R(2, 3) += GlobalConfig::config.hand_placement;

  // pos11(贴箱点)与插值轨迹统一手箱偏移:
  // 原pos1来自calc_ABSpush_pose(不含此处对T_12的后续调整), 插值轨迹用的是这套T_12L/R,
  // 两套偏移不一致会使第1段在贴箱状态下沿箱面产生切向滑动, 摩擦拖动箱子前后方向偏移(z残差).
  // 现改为用同一套T_12生成pos1, 仅保留沿接近轴(箱子x轴)的40mm后退防碰撞.
  {
    Eigen::Matrix4d T_12L_app = T_12L;
    Eigen::Matrix4d T_12R_app = T_12R;
    T_12L_app(0, 3) -= 30.0;  // 左手在箱子-x侧, 沿-x后退
    T_12R_app(0, 3) += 30.0;  // 右手在箱子+x侧, 沿+x后退
    CartesianPose p1_arr[2] = {Tr2Pos(T_left_initial * T_12L_app),
                                Tr2Pos(T_right_initial * T_12R_app)};
    pos11 = jakapos2tianjipos(p1_arr);
    LOG_INFO("pos11与轨迹偏移统一: 左手=[{:.1f},{:.1f},{:.1f}], 右手=[{:.1f},{:.1f},{:.1f}]",
              pos11.left.x, pos11.left.y, pos11.left.z,
              pos11.right.x, pos11.right.y, pos11.right.z);
  }
  DUL_CartesianPos pos_offset;
  CartesianPose poffset_arr[2] = {Tr2Pos(T_left_initial * T_12L),
                                  Tr2Pos(T_right_initial * T_12R)};
  pos_offset = jakapos2tianjipos(poffset_arr);

  // 记录初始距离: 推箱前 current_boxpose2Camera 到 target_boxpose2Camera 的距离(相机坐标系, 单位m)
  // 后续筛选时, 若识别到的箱子距目标超过此距离的1.4倍则丢弃
  double initial_dist_to_target = 0.0;
  {
    std::vector<std::vector<double>> cur_copy = current_boxpose2Camera;
    std::vector<std::vector<double>> tar_copy_init = target_boxpose2Camera;
    Eigen::Vector3d p_cur_init = rtVector2Tr(cur_copy).block<3, 1>(0, 3);
    Eigen::Vector3d p_tar_init = rtVector2Tr(tar_copy_init).block<3, 1>(0, 3);
    initial_dist_to_target = (p_cur_init - p_tar_init).norm();
  }
  LOG_INFO("推箱初始距离: initial_dist_to_target={:.3f}m, 筛选阈值={:.3f}m",
            initial_dist_to_target, initial_dist_to_target * 1.5);

  // 3. 从Redis key push_stack_params获取当前箱子位姿的lambda(独立参数通道)
  //    上层在推箱过程中持续刷新该key的rt_current字段(连同timeStamp一起刷新);
  //    返回rt_current(相机坐标系4x4矩阵, m), key为空/解析失败/缺字段/陈旧帧
  //    (帧timeStamp落后系统当前时间超FRAME_STALE_MS)时返回空(调用方据此等待新帧).
  //    注意: 该key推箱期间不得被清空.
  auto getParamsBoxPose = [&]() -> std::vector<std::vector<double>> {
    try {
      std::string data = RedisClient::getInstance().get("push_stack_params");
      if (data.empty()) {
        LOG_WARN("getParamsBoxPose: push_stack_params为空");
        return {};
      }
      auto pj = nlohmann::json::parse(data);
      if (!pj.contains("rt_current")) {
        LOG_WARN("getParamsBoxPose: push_stack_params缺少rt_current字段");
        return {};
      }
      // 帧龄校验: 帧timeStamp落后系统当前时间超过FRAME_STALE_MS(或缺失)视为陈旧帧,
      // 丢弃等待新帧; 原有校验(key非空/含rt_current/调用方的新帧≠上一帧)保持不变
      long long frameTs = 0;
      if (isStaleFrame(pj, frameTs)) {
        LOG_WARN("getParamsBoxPose: 感知帧陈旧(帧timeStamp={}, 系统时间={}, 阈值{}ms), 等待新帧",
                 frameTs, nowMs(), FRAME_STALE_MS);
        return {};
      }
      return pj["rt_current"].get<std::vector<std::vector<double>>>();
    } catch (const std::exception &e) {
      LOG_WARN("getParamsBoxPose异常: {}", e.what());
      return {};
    }
  };

  // 3. 从Redis thread_safe_queue获取最新感知箱子位姿的lambda
  //    用PerceptionJsonParser解析嵌套JSON, 获取所有箱子ID和位姿
  //    筛选: 条件1排除距目标超过初始距离1.5倍的箱子;
  //    条件2用实测手箱相对位姿TC_12与示教T_12比较, 选最接近的箱子, 超阈值(绕y>20°或x位移>100mm)废弃
  auto getUpdatedBoxPose = [&]() -> std::vector<std::vector<double>> 
  {
    try 
    {
      std::string data = RedisClient::getInstance_vision().lrange("thread_safe_queue", 0, 0);
      if (data.empty()) 
      {
        LOG_WARN("getUpdatedBoxPose: thread_safe_queue为空");
        return {};
      }
      auto j_data = nlohmann::json::parse(data);

      // 用PerceptionJsonParser解析嵌套JSON结构 {"1": {"id": {global_idx, RT_box_to_camera, ...}}}
      PerceptionJsonParser perJsPara;
      PerceptionData vison_data;
      if (!perJsPara.parse(j_data, vison_data)) 
      {
        LOG_WARN("getUpdatedBoxPose: JSON解析失败");
        return {};
      }

      LOG_INFO("getUpdatedBoxPose: 共解析到{}个箱子", vison_data.boxInfos.size());

      // 目标位姿的平移(相机坐标系)
      std::vector<std::vector<double>> tar_copy = target_boxpose2Camera;
      Eigen::Vector3d p_targ = rtVector2Tr(tar_copy).block<3, 1>(0, 3);

      // 获取当前手(夹爪)完整位姿: getActPosDUL返回的rx/ry/rz是度, pose6DtoMatrix需弧度, 必须d2r转换
      DUL_CartesianPos current_cart_pos;
      DUL_ToolParam tool_get;
      tool_get.left.tool = {0, 0, 0, 0, 0, 0};
      tool_get.right.tool = {0, 0, 0, 0, 0, 0};
      robot_tianji_->getActPosDUL(current_cart_pos, tool_get, opt);
      Eigen::Matrix4d T_hand;
      if (usehand == -1) // 左手推
      {
        T_hand = pose6DtoMatrix({current_cart_pos.left.x, current_cart_pos.left.y, current_cart_pos.left.z,
                                 current_cart_pos.left.rx * d2r, current_cart_pos.left.ry * d2r, current_cart_pos.left.rz * d2r});
      } 
      else // 右手推
      {
        T_hand = pose6DtoMatrix({current_cart_pos.right.x, current_cart_pos.right.y, current_cart_pos.right.z,
                                  current_cart_pos.right.rx * d2r, current_cart_pos.right.ry * d2r, current_cart_pos.right.rz * d2r});
      }

      // 参考手箱相对位姿: 直接用推箱轨迹同款的T_12L/T_12R.
      // 注意: 配置加载器(global_config.h)已对grasp_pose角度做过d2r, 这里不能再转
      const Eigen::Matrix4d &T_12_ref = (usehand == -1) ? T_12L : T_12R;

      LOG_INFO("getUpdatedBoxPose: p_targ=[{:.3f},{:.3f},{:.3f}], p_hand=[{:.1f},{:.1f},{:.1f}]",
                p_targ.x(), p_targ.y(), p_targ.z(),
                T_hand(0, 3), T_hand(1, 3), T_hand(2, 3));

      // 遍历所有箱子: 条件1排除距目标过远的, 条件2按实测TC_12与示教T_12的相似度选最佳
      std::vector<std::vector<double>> best_pose;
      int best_id = -1;
      double best_score = 1e9;

      for (const auto &box : vison_data.boxInfos) 
      {
        if (box.RT_box_to_camera.empty()) continue;

        // 箱子位姿(相机坐标系)
        std::vector<std::vector<double>> bp = box.RT_box_to_camera;
        Eigen::Vector3d p_cand = rtVector2Tr(bp).block<3, 1>(0, 3);
        double dist_to_target = (p_cand - p_targ).norm();

        LOG_INFO("  箱子[{}]: pos=[{:.3f},{:.3f},{:.3f}], d2target={:.3f}m",
                  box.box_id, p_cand.x(), p_cand.y(), p_cand.z(), dist_to_target);

        // 条件1: 排除距目标超过初始距离1.2倍的箱子
        if (dist_to_target > initial_dist_to_target * 1.5) 
        {
          LOG_INFO("    排除: 距目标{:.3f}m > 阈值{:.3f}m(初始{:.3f}×1.5)",
                    dist_to_target, initial_dist_to_target * 1.5, initial_dist_to_target);
          continue;
        }

        // 条件2: 实测手箱相对位姿TC_12与示教T_12_ref比较
        // TC_12 = T_box2arm^(-1) * T_hand (箱子坐标系下夹爪位姿), 与T_12_ref同为手箱相对位姿,
        // 绕y旋转差或x轴位移差超限则废弃该箱子, 否则选综合差异最小的为最佳箱子.
        // 注意: calc_eyes2ArmBase_pose_输出角度实为弧度(rotmat_to_euler_new_old用atan2输出rad, 源码注释误导),
        // pose6DtoMatrix也收弧度, 无需转换
        auto [left_box2arm, right_box2arm] = calc_eyes2ArmBase_pose(bp);
        Eigen::Matrix4d T_box2arm =
            pose6DtoMatrix((usehand == -1) ? left_box2arm : right_box2arm);
        Eigen::Matrix4d TC_12 = T_box2arm.inverse() * T_hand;

        // 与示教T_12的差异: 绕箱子y轴转角(rad) + x轴方向位移差
        // 注意: TC_12与T_12_ref的平移单位都已是mm(箱子位姿×1000, 手位姿/示教配置均为mm), 不能再乘1000
        Eigen::Matrix3d R_diff = (T_12_ref.inverse() * TC_12).block<3, 3>(0, 0);
        double theta_diff = std::atan2(R_diff(0, 2), R_diff(0, 0));
        double x_diff = TC_12(0, 3) - T_12_ref(0, 3);

        LOG_INFO("    TC_12与示教T_12差异: theta_y={:.2f}deg, dx={:.1f}mm",
                  theta_diff * r2d, x_diff);
        if (std::abs(theta_diff) * r2d > TC12_ANGLE_LIMIT || std::abs(x_diff) > TC12_X_LIMIT) 
        {
          LOG_INFO("    排除: 与示教T_12差异超限(|绕y|>{:.0f}deg或|x|>{:.0f}mm)",
                    TC12_ANGLE_LIMIT, TC12_X_LIMIT);
          continue;
        }

        // 综合差异评分: 选TC_12与示教T_12最接近的箱子为最佳
        double score = std::abs(theta_diff) * r2d + std::abs(x_diff) / 10.0;
        if (score < best_score) 
        {
          best_score = score;
          best_pose = box.RT_box_to_camera;
          best_id = box.box_id;
        }
      }

      if (best_pose.empty()) 
      {
        LOG_WARN("getUpdatedBoxPose: 无匹配箱子(距目标阈值={:.3f}m且TC_12需与示教T_12相近), 共{}个箱子被排除",
                  initial_dist_to_target * 1.5, vison_data.boxInfos.size());
      } 
      else 
      {
        LOG_INFO("getUpdatedBoxPose: 选中最佳箱子[id={}], TC_12与示教T_12综合差异={:.2f}", best_id, best_score);
      }
      return best_pose;
    } 
    catch (const std::exception &e) 
    {
      LOG_WARN("getUpdatedBoxPose异常: {}", e.what());
      return {};
    }
  };

  // 4. 位姿插值辅助(手臂基坐标系下, 平移lerp + 旋转slerp)
  // 梯形权重插值: alpha为归一化累积比例(由seg_alpha预计算, 见N_SEGMENTS处), 首段起步小/中段峰值/末段细
  // 例: R=1.2 总长140mm分5段 → 各段26.75/32.10/32.10/26.75/22.29mm
  // 旋转用同一alpha做slerp, 与平移节奏一致逐段平滑无突变; 四元数点积为负时翻转取最短弧
  auto interpPose = [](const Eigen::Matrix4d &T1, const Eigen::Matrix4d &T2,
                        double alpha) -> Eigen::Matrix4d
  {
    Eigen::Vector3d p = (1.0 - alpha) * T1.block<3, 1>(0, 3) + alpha * T2.block<3, 1>(0, 3);
    Eigen::Quaterniond q1(T1.block<3, 3>(0, 0));
    Eigen::Quaterniond q2(T2.block<3, 3>(0, 0));
    q1.normalize();
    q2.normalize();
    if (q1.dot(q2) < 0.0) // 取最短弧, 避免角度绕远路突变
    {
      q2.coeffs() = -q2.coeffs();
    }
    Eigen::Quaterniond q_slerp = q1.slerp(alpha, q2);
    Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
    result.block<3, 3>(0, 0) = q_slerp.toRotationMatrix();
    result.block<3, 1>(0, 3) = p;
    return result;
  };

  // PID控制器(双通道: 旋转 + 平移)
  PushBoxPIDController pid(ROT_KP, ROT_KI, ROT_KD, ROT_LIMIT,
                           TRANS_KP, TRANS_KI, TRANS_KD, TRANS_LIMIT);

  // 5. 推箱: 第一段去pos1贴箱, 后续N-1段每段更新current_boxpose2Camera并用PID修正
  if (usehand == -1) // 左手推
  {
    if (arm_config == 0 || arm_config == 1) 
    {
      DUL_CartesianPos pos1 = jakapos2tianjipos(moveup_pose.pos12);
      pos11.right = pos1.right;
      // 第一段: 贴箱pos11
      bool ret = MoveL(ArmType::DUL, pos11, velocity_input[1], opt, "左手贴箱 右手挪开pos11");
      if (!ret) return -1;
    }
    else
    {
      bool ret = MoveL(ArmType::LEFT, pos11, velocity_input[1], opt, "仅左手贴箱pos11");
      if (!ret) return -1;
    }

    // 手-箱偏移量(手臂基系, mm): 第1段贴箱后实测, 用于延迟补偿
    // 原理: 手贴箱时 offset = hand_pos - box_pos, 后续段 box = hand - offset
    // 不依赖 T_12L(T_12L 含视觉抓取偏移, 不等于物理手-箱偏移)
    Eigen::Vector3d hand_box_offset(0, 0, 0);
    Eigen::Vector3d hand_prior_pos(0, 0, 0);
    bool has_hand_prior = false;
    double initial_x_sign = 0; // 初始x偏差符号, 用于检测推过头

    // 第1段贴箱后: 读取手实际位姿+感知箱位姿, 计算真实手-箱偏移
    {
      // DUL_CartesianPos cp;
      // DUL_ToolParam tp; tp.left.tool = {0,0,0,0,0,0}; tp.right.tool = {0,0,0,0,0,0};
      // robot_tianji_->getActPosDUL(cp, tp, opt);
      auto [left_box, right_box] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
      Eigen::Matrix4d T_box_arm = pose6DtoMatrix(left_box);
      //hand_box_offset = Eigen::Vector3d(cp.left.x, cp.left.y, cp.left.z) - T_box_arm.block<3,1>(0,3);
      hand_box_offset = Eigen::Vector3d(pos_offset.left.x, pos_offset.left.y, pos_offset.left.z) - T_box_arm.block<3,1>(0,3);
      LOG_INFO("左手手-箱偏移(offset): x={:.1f}, y={:.1f}, z={:.1f}mm",
                hand_box_offset.x(), hand_box_offset.y(), hand_box_offset.z());
    }

    // 后续N段: 按梯形权重推进(seg_alpha), 每段从Redis获取更新的current_boxpose2Camera, 重新计算PID修正后推箱
    for (int i = 1; i <= N_SEGMENTS; ++i)
    {
      // 分段累积比例(梯形权重, 预计算于seg_alpha)
      double alpha = seg_alpha[i];

      // 从Redis获取最新感知数据更新current_boxpose2Camera
      // 必须等到感知真正更新(新帧≠上一帧)才执行该段手臂运动: 陈旧感知下偏差失真, 盲推会推过头.
      // 每RECOGNITION_RETRY_INTERVAL_MS重试一次, 连续超限仍无新帧则终止推箱(抽手), 宁停勿盲推
      std::vector<std::vector<double>> updated_pose;
      bool got_fresh = false;
      for (int retry = 0; retry < RECOGNITION_RETRY_MAX; ++retry) 
      {
        updated_pose = getParamsBoxPose();
        if (!updated_pose.empty() && updated_pose != current_boxpose2Camera) 
        {
          got_fresh = true;
          break;
        }
        LOG_WARN("左手分段{}: 感知未更新({}), {}ms后重试({}/{})",
                  i, updated_pose.empty() ? "识别失败/陈旧帧" : "与上一段同一帧",
                  RECOGNITION_RETRY_INTERVAL_MS, retry + 1, RECOGNITION_RETRY_MAX);
        std::this_thread::sleep_for(std::chrono::milliseconds(RECOGNITION_RETRY_INTERVAL_MS));
      }
      if (!got_fresh) 
      {
        LOG_ERROR("左手分段{}: 连续{}次未获取到更新的感知位姿, 按不加PID的方式把箱子移到目标位姿后终止", i, RECOGNITION_RETRY_MAX);
        // 无PID盲推: 手目标 = 目标箱位姿 * 手箱变换, 一次推到位后break抽手
        CartesianPose target = Tr2Pos(T_left_target * T_12L);
        CartesianPose push_target_arr[2] = {target, target};
        DUL_CartesianPos target_pos = jakapos2tianjipos(push_target_arr);
        auto r = robot_tianji_->MoveL(ArmType::LEFT, target_pos.left, velocity_input[1], opt);
        if (!r.empty()) {
          LOG_INFO("左手分段{}无PID盲推到目标位姿完成", i);
        } else {
          LOG_ERROR("左手分段{}无PID盲推失败", i);
        }
        r.clear();
        break;
      }
      current_boxpose2Camera = updated_pose;

      // PID: 计算偏差, xz合成方向修正
      auto dev = calc_box_deviation(current_boxpose2Camera, target_boxpose2Camera);
      // 记录初始x偏差符号(仅第一段), 用于后续推过头检测
      if (initial_x_sign == 0 && dev.x_error != 0) initial_x_sign = (dev.x_error > 0) ? 1.0 : -1.0;
      if (has_hand_prior) {
        Eigen::Vector3d box_prior = hand_prior_pos - hand_box_offset;
        Eigen::Vector3d box_target = T_left_target.block<3, 1>(0, 3);
        Eigen::Vector3d delta = box_prior - box_target;
        // 投影到箱子坐标系: 用目标箱的手臂基系旋转
        Eigen::Matrix3d R_target_box = T_left_target.block<3, 3>(0, 0);
        Eigen::Vector3d delta_box = R_target_box.transpose() * delta;
        double old_x = dev.x_error, old_z = dev.z_error;
        dev.x_error = delta_box(0);
        dev.z_error = delta_box(2);
        LOG_INFO("  左手延迟补偿(i={}): 感知偏差(x={:.1f},z={:.1f})→手推断偏差(x={:.1f},z={:.1f})mm",
                  i, old_x, old_z, dev.x_error, dev.z_error);
        // 推过头检测: x偏差符号翻转(负→正)说明箱子已推过目标, 停止推箱
        if (old_x>-9||(initial_x_sign < 0 && dev.x_error > 6)) {
          LOG_INFO("  左手推过头检测(i={}): x偏差从负翻转为正({:.1f}mm), 箱子已过目标, 停止推箱", i, dev.x_error);
          break;
        }
      }
      // 合成xz偏差: 将x和z偏差合成为一个xz平面内的向量
      double xz_error = std::sqrt(dev.x_error * dev.x_error + dev.z_error * dev.z_error);
      double xz_angle = std::atan2(dev.z_error, dev.x_error);  // 偏差方向角(箱子xz平面)
      // PID两通道: 旋转 + xz合成平移
      // 旋转通道: 取段序号插值与误差插值的最小值
      double seg_scale = static_cast<double>(N_SEGMENTS - i) / (N_SEGMENTS - 1);
      double err_scale = std::min(std::abs(dev.theta_error) / ROT_ERR_HIGH, 1.0);
      double rot_scale = std::min(seg_scale, err_scale);
      double rot_kp_dyn = ROT_KP_MIN + rot_scale * (ROT_KP_MAX - ROT_KP_MIN);
      double rot_lim_dyn = ROT_LIMIT_MIN + rot_scale * (ROT_LIMIT_MAX - ROT_LIMIT_MIN);
      // 平移通道: 按当前偏差幅值线性插值(偏差大用大增益快速收敛)
      double trans_scale = std::min(xz_error / TRANS_ERR_HIGH, 1.0);
      double trans_kp_dyn = TRANS_KP_MIN + trans_scale * (TRANS_KP_MAX - TRANS_KP_MIN);
      double trans_lim_dyn = TRANS_LIMIT_MIN + trans_scale * (TRANS_LIMIT_MAX - TRANS_LIMIT_MIN);
      pid.setRotParams(rot_kp_dyn, ROT_KI, ROT_KD, rot_lim_dyn);
      pid.setTransParams(trans_kp_dyn, TRANS_KI, TRANS_KD, trans_lim_dyn);
      auto [rot_corr, trans_corr] = pid.compute(dev.theta_error, xz_error, PID_DT);
      // 末段(alpha=1.0)的插值位姿就是目标位姿, 再叠加任何PID修正都会把箱子推/转过目标
      // (实测末段corr=-16mm把箱子压过目标约16mm), 末段修正一律归零, 残差由终检兜底
      if (i == N_SEGMENTS && (trans_corr != 0.0 || rot_corr != 0.0))
      {
        LOG_INFO("左手末段钳位({}/{}): 忽略PID修正 corr={:.1f}mm, rot_corr={:.2f}deg, 按插值目标位姿收尾",
                 i, N_SEGMENTS, trans_corr, rot_corr * r2d);
        trans_corr = 0.0;
        rot_corr = 0.0;
      }
      // 将PID修正量按偏差方向分解回x和z分量
      double x_corr = trans_corr * std::cos(xz_angle);
      double z_corr = trans_corr * std::sin(xz_angle);
      Eigen::Matrix4d T_correction = Eigen::Matrix4d::Identity();
      T_correction.block<3, 3>(0, 0) =
          Eigen::AngleAxisd(rot_corr, Eigen::Vector3d::UnitY()).toRotationMatrix();
      T_correction(0, 3) = x_corr;  // x轴修正
      T_correction(2, 3) = z_corr;  // z轴修正

      // 插值箱子位姿(手臂基坐标系)
      Eigen::Matrix4d T_box_interp = interpPose(T_left_initial, T_left_target, seg_alpha[i]);
      // 手目标 = 插值箱子位姿 * PID修正 * 手箱变换
      CartesianPose target = Tr2Pos(T_box_interp * T_correction * T_12L);
      CartesianPose push_target_arr[2] = {target, target};
      DUL_CartesianPos target_pos = jakapos2tianjipos(push_target_arr);
      auto r = robot_tianji_->MoveL(ArmType::LEFT, target_pos.left, velocity_input[1], opt);
      if (!r.empty()) 
      {
        // 手实际位姿诊断: 验证MoveJ后手是否到达目标位姿
        // 若dz大: T_correction的旋转可能让手偏离箱子表面; 若drx/dry/drz大: 姿态未到达(关节限制)
        {
          DUL_CartesianPos act_cp;
          DUL_ToolParam tool_diag;
          tool_diag.left.tool = {0, 0, 0, 0, 0, 0};
          tool_diag.right.tool = {0, 0, 0, 0, 0, 0};
          robot_tianji_->getActPosDUL(act_cp, tool_diag, opt);
          LOG_INFO("  左手实际: x={:.1f} y={:.1f} z={:.1f} rx={:.2f} ry={:.2f} rz={:.2f}",
                    act_cp.left.x, act_cp.left.y, act_cp.left.z,
                    act_cp.left.rx, act_cp.left.ry, act_cp.left.rz);
          LOG_INFO("  左手目标: x={:.1f} y={:.1f} z={:.1f} rx={:.2f} ry={:.2f} rz={:.2f}",
                    target_pos.left.x, target_pos.left.y, target_pos.left.z,
                    target_pos.left.rx, target_pos.left.ry, target_pos.left.rz);
          LOG_INFO("  左手偏差: dx={:.1f} dy={:.1f} dz={:.1f}mm, drx={:.2f} dry={:.2f} drz={:.2f}deg",
                    act_cp.left.x - target_pos.left.x,
                    act_cp.left.y - target_pos.left.y,
                    act_cp.left.z - target_pos.left.z,
                    act_cp.left.rx - target_pos.left.rx,
                    act_cp.left.ry - target_pos.left.ry,
                    act_cp.left.rz - target_pos.left.rz);
          // 保存手实际位姿供下一段延迟补偿
          hand_prior_pos = Eigen::Vector3d(act_cp.left.x, act_cp.left.y, act_cp.left.z);
          has_hand_prior = true;
        }
        LOG_INFO("左手分段推箱 {}/{}: alpha={:.2f}, theta_err={:.2f}deg, xz_err={:.1f}mm(x={:.1f},z={:.1f}), rot_corr={:.2f}deg, corr={:.1f}mm(x={:.1f},z={:.1f}), 动态参数[rot_kp={:.2f}/lim={:.3f}rad, trans_kp={:.1f}/lim={:.1f}mm]",
                  i, N_SEGMENTS, alpha, dev.theta_error * r2d, xz_error, dev.x_error, dev.z_error,
                  rot_corr * r2d, trans_corr, x_corr, z_corr,
                  rot_kp_dyn, rot_lim_dyn, trans_kp_dyn, trans_lim_dyn);
      } 
      else 
      {
        LOG_ERROR("左手分段推箱 {}/{} 失败", i, N_SEGMENTS);
      }
      r.clear();
      //std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    // 推箱结束后终检: 等待感知新帧计算残差, 若x偏差>FINAL_X_LIMIT或偏航角>FINAL_THETA_LIMIT,
    // 再补一次修正运动把箱子推到目标(全量偏差补偿: 平移-x/-z, 旋转-theta); 达标或无感知更新则直接抽手
    {
      std::vector<std::vector<double>> final_pose;
      bool got_final = false;
      for (int retry = 0; retry < RECOGNITION_RETRY_MAX; ++retry) 
      {
        final_pose = getParamsBoxPose();
        if (!final_pose.empty() && final_pose != current_boxpose2Camera) 
        {
          got_final = true;
          break;
        }
        LOG_WARN("左手终检: 感知未更新({}), {}ms后重试({}/{})",
                  final_pose.empty() ? "识别失败/陈旧帧" : "与上一段同一帧",
                  RECOGNITION_RETRY_INTERVAL_MS, retry + 1, RECOGNITION_RETRY_MAX);
        std::this_thread::sleep_for(std::chrono::milliseconds(RECOGNITION_RETRY_INTERVAL_MS));
      }

      if (!got_final) 
      {
        LOG_WARN("左手终检: 未获取到更新的感知位姿, 跳过修正直接抽手");
      } 
      else 
      {
        current_boxpose2Camera = final_pose;
        auto dev_final = calc_box_deviation(current_boxpose2Camera, target_boxpose2Camera);
        LOG_INFO("左手推箱结束后最终偏差x_y_theta_mm_deg, {:.1f}, {:.1f}, {:.2f}",
                  dev_final.x_error, dev_final.z_error, dev_final.theta_error * r2d,
                  FINAL_X_LIMIT, FINAL_THETA_LIMIT);
        if ((std::abs(dev_final.x_error) > FINAL_X_LIMIT &&std::abs(dev_final.x_error) < 50)||
            std::abs(dev_final.theta_error) * r2d > FINAL_THETA_LIMIT) 
        {
          // 修正运动: 手目标 = 目标箱位姿 * 限幅偏差补偿 * 手箱变换, 一次推向目标
          // 补偿量钳位到±FINAL_CORR_X_MAX/±FINAL_CORR_ROT_MAX: 若识别错箱, 全量补偿会造成大幅危险运动
          double x_corr_final = std::max(std::min(-dev_final.x_error, FINAL_CORR_X_MAX), -FINAL_CORR_X_MAX);
          double z_corr_final = std::max(std::min(-dev_final.z_error, FINAL_CORR_X_MAX), -FINAL_CORR_X_MAX);
          double rot_corr_final = std::max(std::min(-dev_final.theta_error, FINAL_CORR_ROT_MAX), -FINAL_CORR_ROT_MAX);
          if (x_corr_final != -dev_final.x_error || z_corr_final != -dev_final.z_error ||
              rot_corr_final != -dev_final.theta_error) 
          {
            LOG_WARN("左手终检偏差超限疑似识别错误, 按限幅值补偿: x={:.1f}→{:.1f}mm, z={:.1f}→{:.1f}mm, theta={:.2f}→{:.2f}deg",
                      -dev_final.x_error, x_corr_final, -dev_final.z_error, z_corr_final,
                      -dev_final.theta_error * r2d, rot_corr_final * r2d);
          }
          Eigen::Matrix4d T_correction_final = Eigen::Matrix4d::Identity();
          T_correction_final.block<3, 3>(0, 0) =
              Eigen::AngleAxisd(rot_corr_final, Eigen::Vector3d::UnitY()).toRotationMatrix();
          T_correction_final(0, 3) = x_corr_final;  // x限幅补偿
          T_correction_final(2, 3) = z_corr_final;  // z限幅补偿
          CartesianPose target = Tr2Pos(T_left_target * T_correction_final * T_12L);
          CartesianPose final_target_arr[2] = {target, target};
          DUL_CartesianPos target_pos = jakapos2tianjipos(final_target_arr);
          auto rf = robot_tianji_->MoveL(ArmType::LEFT, target_pos.left, velocity_input[1], opt);
          if (!rf.empty()) 
          {
            LOG_INFO("左手终检修正运动已执行: x_corr={:.1f}mm, z_corr={:.1f}mm, rot_corr={:.2f}deg",
                      x_corr_final, z_corr_final, rot_corr_final * r2d);
          } 
          else 
          {
            LOG_ERROR("左手终检修正运动失败");
          }
          rf.clear();
        } 
        else 
        {
          LOG_INFO("左手推箱结束后箱子已达标(x≤{:.0f}mm且角度≤{:.0f}deg), 无需修正", FINAL_X_LIMIT, FINAL_THETA_LIMIT);
        }
      }
    }

    // 抽手pos12
    bool ret = MoveL(ArmType::LEFT, pos12, velocity_input[1], opt, "左手推箱子pos12抽手");
    if (!ret) return -1;
  } 
  else if (usehand == 1) // 右手推
  {
    if (arm_config == 0 || arm_config == 1) 
    {
      DUL_CartesianPos pos1 = jakapos2tianjipos(moveup_pose.pos12);
      pos11.left = pos1.left;
      // 第一段: 贴箱pos11
      bool ret = MoveL(ArmType::DUL, pos11, velocity_input[1], opt, "右手贴箱 左手挪开pos11");
      if (!ret) return -1;
    } 
    else 
    {
      bool ret = MoveL(ArmType::RIGHT, pos11, velocity_input[1], opt, "仅右手贴箱pos11");
      if (!ret) return -1;
    }

    // 手-箱偏移量(手臂基系, mm): 第1段贴箱后实测, 用于延迟补偿
    Eigen::Vector3d hand_box_offset(0, 0, 0);
    Eigen::Vector3d hand_prior_pos(0, 0, 0);
    bool has_hand_prior = false;
    double initial_x_sign = 0; // 初始x偏差符号, 用于检测推过头

    // 第1段贴箱后: 读取手实际位姿+感知箱位姿, 计算真实手-箱偏移
    {
      // DUL_CartesianPos cp;
      // DUL_ToolParam tp; tp.left.tool = {0,0,0,0,0,0}; tp.right.tool = {0,0,0,0,0,0};
      // robot_tianji_->getActPosDUL(cp, tp, opt);
      auto [left_box, right_box] = calc_eyes2ArmBase_pose(current_boxpose2Camera);
      Eigen::Matrix4d T_box_arm = pose6DtoMatrix(right_box);
      hand_box_offset = Eigen::Vector3d(pos_offset.right.x, pos_offset.right.y, pos_offset.right.z) - T_box_arm.block<3,1>(0,3);
      LOG_INFO("右手手-箱偏移(offset): x={:.1f}, y={:.1f}, z={:.1f}mm",
                hand_box_offset.x(), hand_box_offset.y(), hand_box_offset.z());
    }

    // 后续N段: 按梯形权重推进(seg_alpha), 每段从Redis获取更新的current_boxpose2Camera, 重新计算PID修正后推箱
    for (int i = 1; i <= N_SEGMENTS; ++i) 
    {
      // 分段累积比例(梯形权重, 预计算于seg_alpha)
      double alpha = seg_alpha[i];

      // 从Redis获取最新感知数据更新current_boxpose2Camera
      // 必须等到感知真正更新(新帧≠上一帧)才执行该段手臂运动: 陈旧感知下偏差失真, 盲推会推过头.
      // 每RECOGNITION_RETRY_INTERVAL_MS重试一次, 连续超限仍无新帧则终止推箱(抽手), 宁停勿盲推
      std::vector<std::vector<double>> updated_pose;
      bool got_fresh = false;
      for (int retry = 0; retry < RECOGNITION_RETRY_MAX; ++retry) 
      {
        updated_pose = getParamsBoxPose();
        if (!updated_pose.empty() && updated_pose != current_boxpose2Camera) 
        {
          got_fresh = true;
          break;
        }
        LOG_WARN("右手分段{}: 感知未更新({}), {}ms后重试({}/{})",
                  i, updated_pose.empty() ? "识别失败/陈旧帧" : "与上一段同一帧",
                  RECOGNITION_RETRY_INTERVAL_MS, retry + 1, RECOGNITION_RETRY_MAX);
        std::this_thread::sleep_for(std::chrono::milliseconds(RECOGNITION_RETRY_INTERVAL_MS));
      }
      if (!got_fresh) 
      {
        LOG_ERROR("右手分段{}: 连续{}次未获取到更新的感知位姿, 按不加PID的方式把箱子移到目标位姿后终止", i, RECOGNITION_RETRY_MAX);
        // 无PID盲推: 手目标 = 目标箱位姿 * 手箱变换, 一次推到位后break抽手
        CartesianPose target = Tr2Pos(T_right_target * T_12R);
        CartesianPose push_target_arr[2] = {target, target};
        DUL_CartesianPos target_pos = jakapos2tianjipos(push_target_arr);
        auto r = robot_tianji_->MoveL(ArmType::RIGHT, target_pos.right, velocity_input[1], opt);
        if (!r.empty()) 
        {
          LOG_INFO("右手分段{}无PID盲推到目标位姿完成", i);
        } 
        else 
        {
          LOG_ERROR("右手分段{}无PID盲推失败", i);
        }
        r.clear();
        break;
      }
      current_boxpose2Camera = updated_pose;

      // PID: 计算偏差, xz合成方向修正
      auto dev = calc_box_deviation(current_boxpose2Camera, target_boxpose2Camera);
      // 记录初始x偏差符号(仅第一段), 用于后续推过头检测
      if (initial_x_sign == 0 && dev.x_error != 0) initial_x_sign = (dev.x_error > 0) ? 1.0 : -1.0;

      // 延迟补偿: 用上一段手实际位姿 + 实测偏移推断箱子实时位置, 替换感知延迟的x/z偏差
      if (has_hand_prior) {
        Eigen::Vector3d box_prior = hand_prior_pos - hand_box_offset;
        Eigen::Vector3d box_target = T_right_target.block<3, 1>(0, 3);
        Eigen::Vector3d delta = box_prior - box_target;
        // 投影到箱子坐标系: 用目标箱的手臂基系旋转
        Eigen::Matrix3d R_target_box = T_right_target.block<3, 3>(0, 0);
        Eigen::Vector3d delta_box = R_target_box.transpose() * delta;
        double old_x = dev.x_error, old_z = dev.z_error;
        dev.x_error = delta_box(0);
        dev.z_error = delta_box(2);
        LOG_INFO("  右手延迟补偿(i={}): 感知偏差(x={:.1f},z={:.1f})→手推断偏差(x={:.1f},z={:.1f})mm",
                  i, old_x, old_z, dev.x_error, dev.z_error);
        // 推过头检测: x偏差符号翻转(正→负)说明箱子已推过目标, 停止推箱
        if (old_x<9||(initial_x_sign > 0 && dev.x_error < -6)) {
          LOG_INFO("  右手推过头检测(i={}): x偏差从正翻转为负({:.1f}mm), 箱子已过目标, 停止推箱", i, dev.x_error);
          break;
        }
      }
      // 合成xz偏差: 将x和z偏差合成为一个xz平面内的向量
      double xz_error = std::sqrt(dev.x_error * dev.x_error + dev.z_error * dev.z_error);
      double xz_angle = std::atan2(dev.z_error, dev.x_error);  // 偏差方向角(箱子xz平面)
      // PID两通道: 旋转 + xz合成平移
      // 旋转通道: 取段序号插值与误差插值的最小值
      double seg_scale = static_cast<double>(N_SEGMENTS - i) / (N_SEGMENTS - 1);
      double err_scale = std::min(std::abs(dev.theta_error) / ROT_ERR_HIGH, 1.0);
      double rot_scale = std::min(seg_scale, err_scale);
      double rot_kp_dyn = ROT_KP_MIN + rot_scale * (ROT_KP_MAX - ROT_KP_MIN);
      double rot_lim_dyn = ROT_LIMIT_MIN + rot_scale * (ROT_LIMIT_MAX - ROT_LIMIT_MIN);
      // 平移通道: 按当前偏差幅值线性插值(偏差大用大增益快速收敛)
      double trans_scale = std::min(xz_error / TRANS_ERR_HIGH, 1.0);
      double trans_kp_dyn = TRANS_KP_MIN + trans_scale * (TRANS_KP_MAX - TRANS_KP_MIN);
      double trans_lim_dyn = TRANS_LIMIT_MIN + trans_scale * (TRANS_LIMIT_MAX - TRANS_LIMIT_MIN);
      pid.setRotParams(rot_kp_dyn, ROT_KI, ROT_KD, rot_lim_dyn);
      pid.setTransParams(trans_kp_dyn, TRANS_KI, TRANS_KD, trans_lim_dyn);
      auto [rot_corr, trans_corr] = pid.compute(dev.theta_error, xz_error, PID_DT);
      // 末段(alpha=1.0)的插值位姿就是目标位姿, 再叠加任何PID修正都会把箱子推/转过目标
      // (实测末段corr=-16mm把箱子压过目标约16mm), 末段修正一律归零, 残差由终检兜底
      if (i == N_SEGMENTS && (trans_corr != 0.0 || rot_corr != 0.0))
      {
        LOG_INFO("右手末段钳位({}/{}): 忽略PID修正 corr={:.1f}mm, rot_corr={:.2f}deg, 按插值目标位姿收尾",
                 i, N_SEGMENTS, trans_corr, rot_corr * r2d);
        trans_corr = 0.0;
        rot_corr = 0.0;
      }
      // 将PID修正量按偏差方向分解回x和z分量
      double x_corr = trans_corr * std::cos(xz_angle);
      double z_corr = trans_corr * std::sin(xz_angle);
      Eigen::Matrix4d T_correction = Eigen::Matrix4d::Identity();
      T_correction.block<3, 3>(0, 0) =
          Eigen::AngleAxisd(rot_corr, Eigen::Vector3d::UnitY()).toRotationMatrix();
      T_correction(0, 3) = x_corr;  // x轴修正
      T_correction(2, 3) = z_corr;  // z轴修正

      // 插值箱子位姿(手臂基坐标系)
      Eigen::Matrix4d T_box_interp = interpPose(T_right_initial, T_right_target, seg_alpha[i]);
      // 手目标 = 插值箱子位姿 * PID修正 * 手箱变换
      CartesianPose target = Tr2Pos(T_box_interp * T_correction * T_12R);
      CartesianPose push_target_arr[2] = {target, target};
      DUL_CartesianPos target_pos = jakapos2tianjipos(push_target_arr);
      auto r = robot_tianji_->MoveL(ArmType::RIGHT, target_pos.right, velocity_input[1], opt);
      if (!r.empty()) 
      {
        // 手实际位姿诊断: 验证MoveJ后手是否到达目标位姿
        // 若dz大: T_correction的旋转可能让手偏离箱子表面; 若drx/dry/drz大: 姿态未到达(关节限制)
        {
          DUL_CartesianPos act_cp;
          DUL_ToolParam tool_diag;
          tool_diag.left.tool = {0, 0, 0, 0, 0, 0};
          tool_diag.right.tool = {0, 0, 0, 0, 0, 0};
          robot_tianji_->getActPosDUL(act_cp, tool_diag, opt);
          LOG_INFO("  右手实际: x={:.1f} y={:.1f} z={:.1f} rx={:.2f} ry={:.2f} rz={:.2f}",
                    act_cp.right.x, act_cp.right.y, act_cp.right.z,
                    act_cp.right.rx, act_cp.right.ry, act_cp.right.rz);
          LOG_INFO("  右手目标: x={:.1f} y={:.1f} z={:.1f} rx={:.2f} ry={:.2f} rz={:.2f}",
                    target_pos.right.x, target_pos.right.y, target_pos.right.z,
                    target_pos.right.rx, target_pos.right.ry, target_pos.right.rz);
          LOG_INFO("  右手偏差: dx={:.1f} dy={:.1f} dz={:.1f}mm, drx={:.2f} dry={:.2f} drz={:.2f}deg",
                    act_cp.right.x - target_pos.right.x,
                    act_cp.right.y - target_pos.right.y,
                    act_cp.right.z - target_pos.right.z,
                    act_cp.right.rx - target_pos.right.rx,
                    act_cp.right.ry - target_pos.right.ry,
                    act_cp.right.rz - target_pos.right.rz);
          // 保存手实际位姿供下一段延迟补偿
          hand_prior_pos = Eigen::Vector3d(act_cp.right.x, act_cp.right.y, act_cp.right.z);
          has_hand_prior = true;
        }
        LOG_INFO("右手分段推箱 {}/{}: alpha={:.2f}, theta_err={:.2f}deg, xz_err={:.1f}mm(x={:.1f},z={:.1f}), rot_corr={:.2f}deg, corr={:.1f}mm(x={:.1f},z={:.1f}), 动态参数[rot_kp={:.2f}/lim={:.3f}rad, trans_kp={:.1f}/lim={:.1f}mm]",
                  i, N_SEGMENTS, alpha, dev.theta_error * r2d, xz_error, dev.x_error, dev.z_error,
                  rot_corr * r2d, trans_corr, x_corr, z_corr,
                  rot_kp_dyn, rot_lim_dyn, trans_kp_dyn, trans_lim_dyn);
      } 
      else 
      {
        LOG_ERROR("右手分段推箱 {}/{} 失败", i, N_SEGMENTS);
      }
      r.clear();
      //std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // 推箱结束后终检: 等待感知新帧计算残差, 若x偏差>FINAL_X_LIMIT或偏航角>FINAL_THETA_LIMIT,
    // 再补一次修正运动把箱子推到目标(全量偏差补偿: 平移-x/-z, 旋转-theta); 达标或无感知更新则直接抽手
    {
      std::vector<std::vector<double>> final_pose;
      bool got_final = false;
      for (int retry = 0; retry < RECOGNITION_RETRY_MAX; ++retry) 
      {
        final_pose = getParamsBoxPose();
        if (!final_pose.empty() && final_pose != current_boxpose2Camera) 
        {
          got_final = true;
          break;
        }
        LOG_WARN("右手终检: 感知未更新({}), {}ms后重试({}/{})",
                  final_pose.empty() ? "识别失败/陈旧帧" : "与上一段同一帧",
                  RECOGNITION_RETRY_INTERVAL_MS, retry + 1, RECOGNITION_RETRY_MAX);
        std::this_thread::sleep_for(std::chrono::milliseconds(RECOGNITION_RETRY_INTERVAL_MS));
      }
      if (!got_final) 
      {
        LOG_WARN("右手终检: 未获取到更新的感知位姿, 跳过修正直接抽手");
      } 
      else 
      {
        current_boxpose2Camera = final_pose;
        auto dev_final = calc_box_deviation(current_boxpose2Camera, target_boxpose2Camera);
        LOG_INFO("右手推箱结束后最终偏差x_y_theta_mm_deg, {:.1f}, {:.1f}, {:.2f}",
                  dev_final.x_error, dev_final.z_error, dev_final.theta_error * r2d,
                  FINAL_X_LIMIT, FINAL_THETA_LIMIT);
        if ((std::abs(dev_final.x_error) > FINAL_X_LIMIT &&(std::abs(dev_final.x_error) < 50)) ||
            std::abs(dev_final.theta_error) * r2d > FINAL_THETA_LIMIT) 
        {
          // 修正运动: 手目标 = 目标箱位姿 * 限幅偏差补偿 * 手箱变换, 一次推向目标
          // 补偿量钳位到±FINAL_CORR_X_MAX/±FINAL_CORR_ROT_MAX: 若识别错箱, 全量补偿会造成大幅危险运动
          double x_corr_final = std::max(std::min(-dev_final.x_error, FINAL_CORR_X_MAX), -FINAL_CORR_X_MAX);
          double z_corr_final = std::max(std::min(-dev_final.z_error, FINAL_CORR_X_MAX), -FINAL_CORR_X_MAX);
          double rot_corr_final = std::max(std::min(-dev_final.theta_error, FINAL_CORR_ROT_MAX), -FINAL_CORR_ROT_MAX);
          if (x_corr_final != -dev_final.x_error || z_corr_final != -dev_final.z_error ||
              rot_corr_final != -dev_final.theta_error) 
          {
            LOG_WARN("右手终检偏差超限疑似识别错误, 按限幅值补偿: x={:.1f}→{:.1f}mm, z={:.1f}→{:.1f}mm, theta={:.2f}→{:.2f}deg",
                      -dev_final.x_error, x_corr_final, -dev_final.z_error, z_corr_final,
                      -dev_final.theta_error * r2d, rot_corr_final * r2d);
          }
          Eigen::Matrix4d T_correction_final = Eigen::Matrix4d::Identity();
          T_correction_final.block<3, 3>(0, 0) =
              Eigen::AngleAxisd(rot_corr_final, Eigen::Vector3d::UnitY()).toRotationMatrix();
          T_correction_final(0, 3) = x_corr_final;  // x限幅补偿
          T_correction_final(2, 3) = z_corr_final;  // z限幅补偿
          CartesianPose target = Tr2Pos(T_right_target * T_correction_final * T_12R);
          CartesianPose final_target_arr[2] = {target, target};
          DUL_CartesianPos target_pos = jakapos2tianjipos(final_target_arr);
          auto rf = robot_tianji_->MoveL(ArmType::RIGHT, target_pos.right, velocity_input[1], opt);
          if (!rf.empty()) 
          {
            LOG_INFO("右手终检修正运动已执行: x_corr={:.1f}mm, z_corr={:.1f}mm, rot_corr={:.2f}deg",
                      x_corr_final, z_corr_final, rot_corr_final * r2d);
          } 
          else 
          {
            LOG_ERROR("右手终检修正运动失败");
          }
          rf.clear();
        } 
        else 
        {
          LOG_INFO("右手推箱结束后箱子已达标(x≤{:.0f}mm且角度≤{:.0f}deg), 无需修正", FINAL_X_LIMIT, FINAL_THETA_LIMIT);
        }
      }
    }

    // 抽手pos12
    bool ret = MoveL(ArmType::RIGHT, pos12, velocity_input[1], opt, "右手推箱子pos12抽手");
    if (!ret) return -1;
  }

  LOG_INFO("推箱任务结束");
  return 1;
}

// 预拨
bool TianjiRobot::action_presweep()
{
  auto left_pre_shovel = GlobalConfig::config.preunstack_left_joint;
  auto right_pre_shovel = GlobalConfig::config.preunstack_right_joint;
  double jointV = GlobalConfig::config.jointV;
  DUL_JointPos jp;
  jp.left.q = left_pre_shovel;
  jp.right.q = right_pre_shovel;

  OptParams opt;
  bool ret = MoveJ(ArmType::DUL, jp, jointV * 0.5, opt, "预拨位");
  if (!ret) return false;
  
  LOG_INFO("预拨位任务结束");
  return true;
}

// 拨箱
int TianjiRobot::action_sweep(std::vector<std::vector<double>> &current_boxpose2Camera, 
                              std::vector<std::vector<double>> &current_flangepose2Base, 
                              std::array<double, 3> BoxSize, 
                              std::array<double, 3> teachBoxSize, 
                              double velocity_input[2], double acceleration_input[2], 
                              int usehand, int arm_config, int model)
{
  LOG_INFO(__func__, " model: {} usehand: {} BoxSize: {} {} {}", model, usehand, BoxSize[0], BoxSize[1], BoxSize[2]);

  if (model == 1)
  {
    // ===== 帧龄校验工具(与rt_current同key下发的timeStamp) =====
    const long long FRAME_STALE_MS = 200;
    auto nowMs = []() -> long long {
      return std::chrono::duration_cast<std::chrono::milliseconds>(
                 std::chrono::system_clock::now().time_since_epoch()).count();
    };
    auto parseParamsTimeStamp = [](const nlohmann::json &pj, long long &ts_out) -> bool {
      if (!pj.contains("timeStamp")) return false;
      try {
        if (pj["timeStamp"].is_string()) {
          ts_out = std::stoll(pj["timeStamp"].get<std::string>());
        } else {
          ts_out = pj["timeStamp"].get<long long>();
        }
        return true;
      } catch (const std::exception &) {
        return false;
      }
    };
    auto isStaleFrame = [&](const nlohmann::json &pj, long long &frameTs_out) -> bool {
      frameTs_out = 0;
      if (!parseParamsTimeStamp(pj, frameTs_out)) return true;
      return (nowMs() - frameTs_out) > FRAME_STALE_MS;
    };

    // ===== 从Redis key sweep_unstack_params重新获取扫拨参数(覆盖传入值) =====
    // 字段: rt_current(箱子位姿), rt_current_flange(法兰位姿)
    // 读取失败/缺字段时保留传入参数继续执行, 不中断动作
    {
      const std::string SWEEP_PARAMS_KEY = "sweep_unstack_params";
      bool refetch_ok = false;
      try {
        std::string data = RedisClient::getInstance().get(SWEEP_PARAMS_KEY);
        if (data.empty()) {
          LOG_WARN("sweep_unstack_params重取参数: key为空, 使用传入参数");
        } else {
          auto pj = nlohmann::json::parse(data);
          // 帧龄校验
          long long refetchTs = 0;
          if (isStaleFrame(pj, refetchTs)) {
            LOG_WARN("sweep_unstack_params重取参数: key中为陈旧帧(帧timeStamp={}, 系统时间={}, 阈值{}ms), 保留传入参数",
                     refetchTs, nowMs(), FRAME_STALE_MS);
          } else if (pj.contains("rt_current") && pj.contains("rt_current_flange")) {
            current_boxpose2Camera = pj["rt_current"].get<std::vector<std::vector<double>>>();
            current_flangepose2Base = pj["rt_current_flange"].get<std::vector<std::vector<double>>>();
            refetch_ok = true;
          } else {
            LOG_ERROR("sweep_unstack_params重取参数: 缺少必需字段(需rt_current/rt_current_flange), 使用传入参数");
          }
        }
      } catch (const std::exception &e) {
        LOG_WARN("sweep_unstack_params重取参数异常: {}, 使用传入参数", e.what());
      }
      LOG_INFO("action_sweep model=1 参数重取结果: ok={}", refetch_ok);
      LOG_INFO("action_sweep rt_current: {}", nlohmann::json(current_boxpose2Camera).dump());
      LOG_INFO("action_sweep rt_current_flange: {}", nlohmann::json(current_flangepose2Base).dump());
    }

    // ===== 循环跟踪模式：持续从Redis获取数据并驱动手臂运动 =====
    // 终止条件: current_boxpose2Camera绕Y轴旋转超过8度 或 任务持续超过5秒
    const double YAW_THRESHOLD_DEG = 8.0;
    const long long TIMEOUT_MS = 5000;
    auto loop_start_ms = nowMs();
    std::vector<std::vector<double>> initial_boxpose;
    bool first_iter = true;

    // 1. 构造左/右末端法兰目标位姿的lambda(手臂基坐标系, 平移单位mm)
    auto buildFlangeTarget = [](const std::vector<double> &flange_abs) -> CartesianPose {
      Eigen::Quaterniond q_target(flange_abs[3], flange_abs[4],
                                   flange_abs[5], flange_abs[6]); // w, qx, qy, qz
      q_target.normalize();
      Eigen::Matrix4d T_target_base = Eigen::Matrix4d::Identity();
      T_target_base.block<3, 3>(0, 0) = q_target.toRotationMatrix();
      T_target_base(0, 3) = flange_abs[0]*1000;
      T_target_base(1, 3) = flange_abs[1]*1000;
      T_target_base(2, 3) = flange_abs[2]*1000;
      return Tr2Pos(T_target_base); // mm, rad
    };

    while (true)
    {
      int loop_iter = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::system_clock::now().time_since_epoch() - std::chrono::milliseconds(loop_start_ms)).count());
      LOG_INFO("action_sweep model=1 循环迭代, 已运行{}ms", loop_iter);

      // --- 从Redis重新获取最新数据 ---
      {
        const std::string SWEEP_PARAMS_KEY = "sweep_unstack_params";
        try {
          std::string data = RedisClient::getInstance().get(SWEEP_PARAMS_KEY);
          if (data.empty()) {
            LOG_WARN("sweep_unstack_params: key为空, 等待新数据");
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            continue;
          }
          auto pj = nlohmann::json::parse(data);
          long long refetchTs = 0;
          if (isStaleFrame(pj, refetchTs)) {
            LOG_WARN("sweep_unstack_params: 陈旧帧(ts={}, now={}, threshold={}ms), 等待新帧",
                     refetchTs, nowMs(), FRAME_STALE_MS);
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            continue;
          }
          if (!pj.contains("rt_current") || !pj.contains("rt_current_flange")) {
            LOG_WARN("sweep_unstack_params: 缺少rt_current或rt_current_flange, 等待新数据");
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            continue;
          }
          current_boxpose2Camera = pj["rt_current"].get<std::vector<std::vector<double>>>();
          current_flangepose2Base = pj["rt_current_flange"].get<std::vector<std::vector<double>>>();
        } catch (const std::exception &e) {
          LOG_WARN("sweep_unstack_params读取异常: {}, 等待重试", e.what());
          std::this_thread::sleep_for(std::chrono::milliseconds(30));
          continue;
        }
      }

      // --- 记录第一次的箱子位姿矩阵 ---
      if (first_iter) {
        initial_boxpose = current_boxpose2Camera;
        first_iter = false;
        LOG_INFO("action_sweep model=1 记录初始箱子位姿 rt_current: {}", nlohmann::json(initial_boxpose).dump());
      }

      // --- 校验法兰数据 ---
      if (static_cast<int>(current_flangepose2Base.size()) < 2 ||
          current_flangepose2Base[0].size() < 8 ||
          current_flangepose2Base[1].size() < 8)
      {
        LOG_ERROR("action_sweep_pose model=1 current_flangepose2Base数据无效");
        return -1;
      }

      // --- 构造左右臂目标位姿并运动 ---
      const std::vector<double> &flange_left = current_flangepose2Base[0];
      const std::vector<double> &flange_right = current_flangepose2Base[1];
      LOG_INFO("左法兰绝对位姿 x,y,z,w,qx,qy,qz,shovel: {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}",
               flange_left[0], flange_left[1], flange_left[2], flange_left[3],
               flange_left[4], flange_left[5], flange_left[6], flange_left[7]);
      LOG_INFO("右法兰绝对位姿 x,y,z,w,qx,qy,qz,shovel: {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}",
               flange_right[0], flange_right[1], flange_right[2], flange_right[3],
               flange_right[4], flange_right[5], flange_right[6], flange_right[7]);

      CartesianPose target_pose_lr[2] = {buildFlangeTarget(flange_left),
                                        buildFlangeTarget(flange_right)};
      LOG_INFO("model=1 左手目标位姿(基坐标系): {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}",
              target_pose_lr[0].tran.x, target_pose_lr[0].tran.y, target_pose_lr[0].tran.z,
              target_pose_lr[0].rpy.rx * r2d, target_pose_lr[0].rpy.ry * r2d, target_pose_lr[0].rpy.rz * r2d);
      LOG_INFO("model=1 右手目标位姿(基坐标系): {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}, {:.6g}",
              target_pose_lr[1].tran.x, target_pose_lr[1].tran.y, target_pose_lr[1].tran.z,
              target_pose_lr[1].rpy.rx * r2d, target_pose_lr[1].rpy.ry * r2d, target_pose_lr[1].rpy.rz * r2d);
      DUL_CartesianPos target = jakapos2tianjipos(target_pose_lr); // mm, deg

      // 逆解后经适配层单点 Servo 下发
      OptParams opt;
      DUL_JointPos q0_seed, q1_target_j;
      DUL_ToolParam tool;
      tool.left.tool = {0, 0, 0, 0, 0, 0};
      tool.right.tool = {0, 0, 0, 0, 0, 0};
      robot_tianji_->getActJointDUL(q0_seed, opt);
      if (!robot_tianji_->InverseKineDUL(target, q0_seed, tool, q1_target_j, opt))
      {
        LOG_ERROR("model=1 逆解失败, 目标位姿不可达");
        return -1;
      }
      LOG_INFO("model=1 左臂目标关节角: {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}",
              q1_target_j.left.q[0], q1_target_j.left.q[1], q1_target_j.left.q[2], q1_target_j.left.q[3],
              q1_target_j.left.q[4], q1_target_j.left.q[5], q1_target_j.left.q[6]);
      LOG_INFO("model=1 右臂目标关节角: {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}",
              q1_target_j.right.q[0], q1_target_j.right.q[1], q1_target_j.right.q[2], q1_target_j.right.q[3],
              q1_target_j.right.q[4], q1_target_j.right.q[5], q1_target_j.right.q[6]);
      std::vector<DUL_JointPos> servo_path{q1_target_j};
      if (!robot_tianji_->Servo_MoveJDUL(servo_path, velocity_input[0], opt))
      {
        LOG_ERROR("model=1 关节指令下发失败");
        return -1;
      }
      LOG_INFO("model=1 关节指令下发成功");

      // ===== 检查循环终止条件 =====
      // 1. 计算当前箱子位姿相对初始位姿绕Y轴的旋转角度
      auto box_cur_copy = current_boxpose2Camera;
      auto box_init_copy = initial_boxpose;
      Eigen::Matrix4d T_cur = rtVector2Tr(box_cur_copy);
      Eigen::Matrix4d T_init = rtVector2Tr(box_init_copy);
      Eigen::Matrix3d R_rel = T_init.block<3, 3>(0, 0).transpose() * T_cur.block<3, 3>(0, 0);
      // 从相对旋转矩阵提取Y轴欧拉角: ry = atan2(-R(2,0), sqrt(R(2,1)^2 + R(2,2)^2))
      double ry_rad = std::atan2(-R_rel(2, 0), std::sqrt(R_rel(2, 1) * R_rel(2, 1) + R_rel(2, 2) * R_rel(2, 2)));
      double ry_deg = ry_rad * r2d;
      LOG_INFO("action_sweep model=1 箱子Y轴旋转: {:.2f}度 (阈值{:.1f}度)", ry_deg, YAW_THRESHOLD_DEG);

      if (std::fabs(ry_deg) > YAW_THRESHOLD_DEG)
      {
        LOG_INFO("action_sweep model=1 箱子Y轴旋转{:.2f}度超过阈值{:.1f}度, 结束扫拨", ry_deg, YAW_THRESHOLD_DEG);
        break;
      }

      // 2. 超时检查(5秒)
      long long elapsed_ms = nowMs() - loop_start_ms;
      if (elapsed_ms > TIMEOUT_MS)
      {
        LOG_INFO("action_sweep model=1 任务持续{}ms超过{}ms, 结束扫拨", elapsed_ms, TIMEOUT_MS);
        break;
      }

      // 等待一小段时间再进入下一次迭代
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } // end while

    LOG_INFO("action_sweep model=1 循环跟踪结束");
    return 0;
  }

  // model=0：原有算法（基于箱子位姿计算扫拨点位）
  double sweep_theta = GlobalConfig::config.theta; 

  sweepPose ms_pose = calc_sweep_pose(current_boxpose2Camera, BoxSize, teachBoxSize, sweep_theta, usehand);
  DUL_CartesianPos pos1, pos2, pos3;
  pos1 = jakapos2tianjipos(ms_pose.pos1);
  pos2 = jakapos2tianjipos(ms_pose.pos2);
  pos3 = jakapos2tianjipos(ms_pose.pos3);
  LOG_INFO("pos1[0]:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("pos1[1]:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("pos2[0]:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("pos2[1]:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);
  LOG_INFO("pos3[0]:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("pos3[1]:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry, pos3.right.rz);

  OptParams opt;
  if (usehand == -1) // 左手拨缝
  {
    ToolParam single_tool;
    JointPos current_joint;
    OptParams opt_getjoint;
    robot_tianji_->getActJoint(ArmType::LEFT, current_joint, opt_getjoint);
    JointPos ik_joint;
    OptParams opt_ik;
    opt_ik.config = "[left][zsp][0]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::LEFT, pos1.left, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "拨缝pos1逆运动学成功，结果: ";
      for (double q : ik_joint.q) 
      {
        LOG_INFO("拨缝pos1逆运动学q:{} ", q);
      }
    } 
    else 
    {
      LOG_INFO("拨缝pos1逆运动学失败q:{} ");
      return -1;
    }
    DUL_JointPos jp;
    jp.left = ik_joint;
    bool ret = MoveJ(ArmType::LEFT, jp, 60, opt, "拨缝目标点前movej");
    if (!ret) return -1;

    ret = MoveL(ArmType::LEFT, pos2, velocity_input[1] * 0.5, opt, "拨缝目标点");
    if (!ret) return -1;

    DUL_JointPos ik_joint3;
    ik_joint3.left = ik_joint;
    ret  = MoveJ(ArmType::LEFT, ik_joint3, 60, opt, "拨缝目标点前movej");
    if (!ret) return -1;
    ik_joint.q.clear();
    usleep(100000);
  }
  else if (usehand == 1) // 右手拨缝
  {
    ToolParam single_tool;
    JointPos current_joint;
    OptParams opt_getjoint;
    robot_tianji_->getActJoint(ArmType::RIGHT, current_joint, opt_getjoint);
    JointPos ik_joint;
    OptParams opt_ik;
    opt_ik.config = "[right][zsp][0]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::RIGHT, pos1.right, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "拨缝pos1逆运动学成功，结果: ";
      for (double q : ik_joint.q) 
      {
        LOG_INFO("拨缝pos1逆运动学q:{} ", q);
      }
      std::cout << std::endl;
    } 
    else 
    {
      LOG_INFO("拨缝pos1逆运动学失败q:{} ");
      return -1;
    }
    DUL_JointPos jp;
    jp.right = ik_joint;
    bool ret = MoveJ(ArmType::RIGHT, jp, 60, opt, "拨缝目标点前movej");
    if (!ret) return -1;

    ret = MoveL(ArmType::RIGHT, pos2, velocity_input[1] * 0.5, opt, "拨缝目标点");
    if (!ret) return -1;

    DUL_JointPos ik_joint3;
    ik_joint3.right = ik_joint;
    ret  = MoveJ(ArmType::RIGHT, ik_joint3, 60, opt, "拨缝目标点前movej");
    if (!ret) return -1;
    ik_joint.q.clear();
  }
  return 0;
}

// 拨箱后移出
int TianjiRobot::action_sweep_push(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                   std::array<double, 3> BoxSize, 
                                   std::array<double, 3> teachBoxSize, 
                                   double velocity_input[2], double acceleration_input[2], 
                                   std::vector<double> sweep_dis, int arm_config)
{
  LOG_INFO(__func__, " BoxSize: {} {} {} arm_config: {}", BoxSize[0], BoxSize[1], BoxSize[2], arm_config);
  sweepPose sweep_pose = calc_sweep_push_pose(current_boxpose2Camera, BoxSize, teachBoxSize, sweep_dis);
  DUL_CartesianPos pos1, pos2, pos3, pos4, pos5, pos6, pos7, pos8, pos9, pos10, pos11, pos12;
  pos1 = jakapos2tianjipos(sweep_pose.pos1); // 拨箱起始点
  pos2 = jakapos2tianjipos(sweep_pose.pos2); // 拨箱目标点
  pos3 = jakapos2tianjipos(sweep_pose.pos3); // 安全回退点
  pos4 = jakapos2tianjipos(sweep_pose.pos4); // 推出箱子起始点1
  pos5 = jakapos2tianjipos(sweep_pose.pos5); // 推出箱子起始点2
  pos6 = jakapos2tianjipos(sweep_pose.pos6); // 推出箱子起始点3
  pos10 = jakapos2tianjipos(sweep_pose.pos7); // 推出箱子目标点
  pos11 = jakapos2tianjipos(sweep_pose.pos8); // 准备位点位
  pos12 = jakapos2tianjipos(sweep_pose.pos9); // 准备位点位2

  LOG_INFO("action_sweep_push - 扫推箱子点位计算完成");
  LOG_INFO("接箱子点1 - 左:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("接箱子点1 - 右:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("接箱子点2 - 左:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("接箱子点2 - 右:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);
  LOG_INFO("接箱子点3 - 左:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("接箱子点3 - 右:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry, pos3.right.rz);
  
  LOG_INFO("推出箱子1 - 左:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("推出箱子1 - 右:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);
  LOG_INFO("推出箱子2 - 左:{} {} {} {} {} {}", pos5.left.x, pos5.left.y, pos5.left.z, pos5.left.rx, pos5.left.ry, pos5.left.rz);
  LOG_INFO("推出箱子2 - 右:{} {} {} {} {} {}", pos5.right.x, pos5.right.y, pos5.right.z, pos5.right.rx, pos5.right.ry, pos5.right.rz);  
  LOG_INFO("推出箱子3 - 左:{} {} {} {} {} {}", pos6.left.x, pos6.left.y, pos6.left.z, pos6.left.rx, pos6.left.ry, pos6.left.rz);
  LOG_INFO("推出箱子3 - 右:{} {} {} {} {} {}", pos6.right.x, pos6.right.y, pos6.right.z, pos6.right.rx, pos6.right.ry, pos6.right.rz);
  LOG_INFO("推出箱子目标点 - 左:{} {} {} {} {} {}", pos10.left.x, pos10.left.y, pos10.left.z, pos10.left.rx, pos10.left.ry, pos10.left.rz);
  LOG_INFO("推出箱子目标点 - 右:{} {} {} {} {} {}", pos10.right.x, pos10.right.y, pos10.right.z, pos10.right.rx, pos10.right.ry, pos10.right.rz);
  LOG_INFO("准备位点11 - 左:{} {} {} {} {} {}", pos11.left.x, pos11.left.y, pos11.left.z, pos11.left.rx, pos11.left.ry, pos11.left.rz);
  LOG_INFO("准备位点11 - 右:{} {} {} {} {} {}", pos11.right.x, pos11.right.y, pos11.right.z, pos11.right.rx, pos11.right.ry, pos11.right.rz);

  OptParams opt;
  CartesianPos Prepos;
  CartesianPos Prepos2;
  std::string parm;
  OptParams opt_ik;
  JointPos Prepos_joint;
  int left_or_right;
  if (sweep_dis[0] < 0) // 往左边推箱子
  {
    left_or_right = -1;
    pos7.left = pos1.left; // 推出箱子点1
    pos7.right = pos4.right;
    pos8.left = pos2.left; // 推出箱子点2
    pos8.right = pos5.right;
    pos9.left = pos3.left; // 推出箱子点3
    pos9.right = pos6.right;
    Prepos = pos4.right;
    Prepos2 = pos12.right;
    if (arm_config == 3)
    {
      Prepos_joint = JointPos{{-53, 24, 71, -125, 28, -23, -9}};
      opt_ik.config = "[right][zsp][-10]"; // [right][zsp][-15]
    }
    else
    {
      Prepos_joint = JointPos{{-74,-55,91,-101,-61,7,-6}};
      opt_ik.config = ""; // [left][zsp][-15]
    }
    parm = "[dul][Refjoint][[51, -35, -46, -102, 34, 32, 26],[-104, -67, 109, -112, -63, -12, -21]]";
    
  }
  else if (sweep_dis[0] > 0) //往右边推箱子
  {
    left_or_right = 1;
    pos7.left = pos4.left; // 推出箱子点1
    pos7.right = pos1.right;
    pos8.left = pos5.left; // 推出箱子点2
    pos8.right = pos2.right;
    pos9.left = pos6.left; // 推出箱子点3
    pos9.right = pos3.right;
    Prepos = pos4.left;
    Prepos2 = pos12.left;
    if(arm_config == 3){
      Prepos_joint = JointPos{{53, 24, -71, -125, -28, 23, 9}};
      opt_ik.config = "[left][zsp][-5]"; // [left][zsp][-15]
    }
    else{
      Prepos_joint = JointPos{{74.4, -52.3, -85.6, -106.9, 59.7, 12.8, 8.85}}; 
      opt_ik.config = ""; // [left][zsp][-15] 
    }   
    parm = "[dul][Refjoint][[95, -52, -94, -119, 60.1, 8.5, 8.5],[-47, -81, 68, -60, -75, 14, -24]]";
  }
  action_shovel_grip(0, 1);  // 铲子打开，准备推箱子

  // 移动到推箱起始点1
  DUL_JointPos q0, q1;
  DUL_ToolParam tool;
  tool.left.tool = {0, 0, 0, 0, 0, 0};
  tool.right.tool = {0, 0, 0, 0, 0, 0};
  if (robot_tianji_->getActJointDUL(q0, opt)) 
  {
    LOG_INFO("Current joint position: {}, {}, {}, {}, {}, {}, {}", 
             q0.left.q[0], q0.left.q[1], q0.left.q[2], 
             q0.left.q[3], q0.left.q[4], q0.left.q[5], q0.left.q[6]);
    LOG_INFO("Current joint position: {}, {}, {}, {}, {}, {}, {}", 
             q0.right.q[0], q0.right.q[1], q0.right.q[2],
             q0.right.q[3], q0.right.q[4], q0.right.q[5], q0.right.q[6]);
  }
  opt.config = "[dul][zsp][[30],[30]]";
  LOG_INFO("接箱子点3 - 左:{} {} {} {} {} {}", pos7.left.x, pos7.left.y, pos7.left.z, pos7.left.rx, pos7.left.ry, pos7.left.rz);
  LOG_INFO("接箱子点3 - 右:{} {} {} {} {} {}", pos7.right.x, pos7.right.y, pos7.right.z, pos7.right.rx, pos7.right.ry, pos7.right.rz);
  if (!robot_tianji_->InverseKineDUL(pos7, q0, tool, q1, opt))
  {
    LOG_INFO("InverseKine Failed");
    return -1;
  }
  auto resultPosj = robot_tianji_->MoveJDUL(q1, velocity_input[0], opt);
  LOG_INFO("推箱子预备点11运行成功");

  bool ret = MoveL(ArmType::DUL, pos8, velocity_input[1] * 0.5, opt, "推箱子准备点2");
  if (!ret) return -1;

  opt.config = "";
  if (sweep_dis[0] < 0) // 往左边推箱子
  {
    bool ret = MoveL(ArmType::DUL, pos9, velocity_input[1], opt, "推箱准备点left 3");
    if (!ret) return -1;
  }
  else if (sweep_dis[0] > 0)
  {
    bool ret = MoveL(ArmType::DUL, pos9, velocity_input[1], opt, "推箱准备点right 3");
    if (!ret) return -1;
  }
  LOG_INFO("推箱子准备动作完成");
  usleep(300000);

  ret = MoveL(ArmType::DUL, pos10, velocity_input[1], opt, "推箱pos10");
  if (!ret) return -1;
  
  action_shovel_grip(left_or_right, 0); // 收起铲子
  LOG_INFO("移出任务完成");
  return 0;
}

// 底层拨箱后移出
int TianjiRobot::action_sweep_push_bottom(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                          std::array<double, 3> BoxSize, 
                                          std::array<double, 3> teachBoxSize, 
                                          double velocity_input[2], 
                                          double acceleration_input[2], 
                                          std::vector<double> sweep_dis, int arm_config)
{
  LOG_INFO("BoxSize: {} {} {}", BoxSize[0], BoxSize[1], BoxSize[2]);
  sweep_dis[0] = sweep_dis[0] * 0.7; 
  sweep_dis[1] = sweep_dis[1] * 0.7; 
  sweep_dis[2] = sweep_dis[2] * 0.7; 
  if (arm_config == 0) 
  {
    sweep_dis[0] = sweep_dis[0] * 0.4; 
    sweep_dis[1] = sweep_dis[1] * 0.4; 
    sweep_dis[2] = sweep_dis[2] * 0.4; 
  }
  sweepPose sweep_pose = calc_sweep_push_bottom_pose(current_boxpose2Camera, BoxSize, teachBoxSize, sweep_dis);
  DUL_CartesianPos pos4, pos5, pos6, pos7, pos10, pos11,posopen;
  pos4 = jakapos2tianjipos(sweep_pose.pos4); // 推出箱子起始点1
  pos5 = jakapos2tianjipos(sweep_pose.pos5); // 推出箱子起始点2
  pos6 = jakapos2tianjipos(sweep_pose.pos6); // 推出箱子起始点3
  pos10 = jakapos2tianjipos(sweep_pose.pos7); // 推出箱子目标点
  pos11 = jakapos2tianjipos(sweep_pose.pos8); // 准备位点位
  posopen=jakapos2tianjipos(sweep_pose.pos9);//夹紧移动到目标位置后打开手臂
  LOG_INFO("action_sweep_push_bottom - 扫推箱子点位计算完成");
  LOG_INFO("推出箱子1 - 左:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("推出箱子1 - 右:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);
  LOG_INFO("推出箱子2 - 左:{} {} {} {} {} {}", pos5.left.x, pos5.left.y, pos5.left.z, pos5.left.rx, pos5.left.ry, pos5.left.rz);
  LOG_INFO("推出箱子2 - 右:{} {} {} {} {} {}", pos5.right.x, pos5.right.y, pos5.right.z, pos5.right.rx, pos5.right.ry, pos5.right.rz);  
  LOG_INFO("推出箱子3 - 左:{} {} {} {} {} {}", pos6.left.x, pos6.left.y, pos6.left.z, pos6.left.rx, pos6.left.ry, pos6.left.rz);
  LOG_INFO("推出箱子3 - 右:{} {} {} {} {} {}", pos6.right.x, pos6.right.y, pos6.right.z, pos6.right.rx, pos6.right.ry, pos6.right.rz);
  LOG_INFO("推出箱子目标点 - 左:{} {} {} {} {} {}", pos10.left.x, pos10.left.y, pos10.left.z, pos10.left.rx, pos10.left.ry, pos10.left.rz);
  LOG_INFO("推出箱子目标点 - 右:{} {} {} {} {} {}", pos10.right.x, pos10.right.y, pos10.right.z, pos10.right.rx, pos10.right.ry, pos10.right.rz);
  LOG_INFO("准备位点11 - 左:{} {} {} {} {} {}", pos11.left.x, pos11.left.y, pos11.left.z, pos11.left.rx, pos11.left.ry, pos11.left.rz);
  LOG_INFO("准备位点11 - 右:{} {} {} {} {} {}", pos11.right.x, pos11.right.y, pos11.right.z, pos11.right.rx, pos11.right.ry, pos11.right.rz);

  OptParams opt;
  CartesianPos Prepos;
  std::string parm;
  OptParams opt_ik;
  if (sweep_dis[0] < 0) // 往左边推箱子
  {
    pos7.left = pos4.left; // 推出箱子点1
    pos7.right = pos4.right;
    Prepos = pos4.right;
    parm = "[dul][Refjoint][[51, -35, -46, -102, 34, 32, 26],[-104, -67, 109, -112, -63, -12, -21]]";
    opt_ik.config = "[right][zsp][-15]";
  }
  else if (sweep_dis[0] > 0) // 往右边推箱子
  {
    pos7.left = pos4.left; // 推出箱子点1
    pos7.right = pos4.right;
    Prepos = pos4.left;
    parm = "[dul][Refjoint][[95, -52, -94, -119, 60.1, 8.5, 8.5],[-47, -81, 68, -60, -75, 14, -24]]";
    opt_ik.config = ""; // [left][zsp][-15]
  }
  action_shovel_grip(0, 1); // 铲子打开，准备推箱子

  // 移动到推箱起始点1
  DUL_JointPos q0, q1;
  DUL_ToolParam tool;
  tool.left.tool = {0, 0, 0, 0, 0, 0};
  tool.right.tool = {0, 0, 0, 0, 0, 0};
  if (robot_tianji_->getActJointDUL(q0, opt)) 
  {
    std::cout << "Current joint position: " << q0.left.q[0] << ", "
              << q0.left.q[1] << ", " << q0.left.q[2] << ", "
              << q0.left.q[3] << ", " << q0.left.q[4] << ", "
              << q0.left.q[5] << ", " << q0.left.q[6] << std::endl;
    std::cout << "Current joint position: " << q0.right.q[0] << ", "
              << q0.right.q[1] << ", " << q0.right.q[2] << ", " 
              << q0.right.q[3] << ", " << q0.right.q[4] << ", " 
              << q0.right.q[5] << ", " << q0.right.q[6] << std::endl;
  }
  opt.config = "[dul][zsp][[30],[30]]";

  //if(arm_config==3)
  if(1)
  {
    opt.enable_joint_task=true;
    opt.enable_regularization_task=true;
    // opt.left_redundancy_preference_positions = {
    //     26.56, -25.38, -37.23, -56.89, 26.78, -12.67, -37.83};
    // opt.right_redundancy_preference_positions = {
    //     -26.56, -25.38, 37.23, -56.89, -26.78, 12.67, 37.83};
    opt.left_redundancy_preference_positions = {
        80, -34, -101, -91, 38, -6, 4};
    opt.right_redundancy_preference_positions = {
        -80, -34, 101, -91, -38, 6, -4};
  }
  else
  {
    opt.enable_joint_task=false;
    opt.enable_regularization_task=false;
  }

  if (!robot_tianji_->InverseKineDUL(pos7, q0, tool, q1, opt))
  {
    LOG_INFO("InverseKine Failed");
    return -1;
  }
  auto resultPosj = robot_tianji_->MoveJDUL(q1, velocity_input[0]*0.5, opt);
  LOG_INFO("推箱子预备点11运行成功");

  opt.config = "";
  bool ret = MoveL(ArmType::DUL, pos5, velocity_input[1]*0.5, opt, "推箱子准备点2");
  if (!ret) return -1;

  if (sweep_dis[0] < 0) // 往左边推箱子
  {
    bool ret = MoveL(ArmType::LEFT, pos6, velocity_input[1], opt, "推箱子准备点left 3");
    if (!ret) return -1;

    ret = MoveL(ArmType::RIGHT, pos6, velocity_input[1], opt, "推箱子准备点right 3");
    if (!ret) return -1;
  }
  else if (sweep_dis[0] > 0)
  {
    bool ret = MoveL(ArmType::RIGHT, pos6, velocity_input[1], opt, "推箱子准备点right 3");
    if (!ret) return -1;

    ret = MoveL(ArmType::LEFT, pos6, velocity_input[1], opt, "推箱子准备点left 3");
    if (!ret) return -1;
  }
  LOG_INFO("推箱子准备动作完成");
  usleep(100000);

  ret = MoveL(ArmType::DUL, pos10, velocity_input[1], opt, "推箱子pos10");
  if (!ret) return -1;
  LOG_INFO("推箱子到目标位置");

  ret = MoveL(ArmType::DUL, posopen, velocity_input[1], opt, "推箱子posopen");
  if (!ret) return -1;
  LOG_INFO("推箱子动作完成");
  return 0;
}

// 移出后铲
int TianjiRobot::action_sweep_shovel(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                     std::array<double, 3> BoxSize, 
                                     std::array<double, 3> teachBoxSize, 
                                     double velocity_input[2], double acceleration_input[2], 
                                     int left_or_right)
{
  LOG_INFO(__func__, " BoxSize: {} {} {}", BoxSize[0], BoxSize[1], BoxSize[2]);
  int layer = 1;
  shovelPose shovelpos = calc_sweep_shovel_pose(current_boxpose2Camera, BoxSize, teachBoxSize, layer);
  DUL_CartesianPos pos0, pos1, pos2, pos3, pos4, pos5;
  pos0 = jakapos2tianjipos(shovelpos.pos2);
  pos1 = jakapos2tianjipos(shovelpos.pos3);
  pos2 = jakapos2tianjipos(shovelpos.pos4); 
  pos3 = jakapos2tianjipos(shovelpos.pos5);
  pos4 = jakapos2tianjipos(shovelpos.pos6);
  pos5 = jakapos2tianjipos(shovelpos.pos8);

  LOG_INFO("pos0[0]:{} {} {} {} {} {}", pos0.left.x, pos0.left.y, pos0.left.z, pos0.left.rx, pos0.left.ry, pos0.left.rz);
  LOG_INFO("pos0[1]:{} {} {} {} {} {}", pos0.right.x, pos0.right.y, pos0.right.z, pos0.right.rx, pos0.right.ry, pos0.right.rz);
  LOG_INFO("pos1[0]:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("pos1[1]:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("pos2[0]:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("pos2[1]:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);
  LOG_INFO("pos3[0]:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("pos3[1]:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry, pos3.right.rz);
  LOG_INFO("pos4[0]:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("pos4[1]:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);

  OptParams opt;
  ArmType UseArm, UseArm1;
  int usehand;
  CartesianPos pos5lr;
  ToolParam single_tool;
  JointPos current_joint;
  OptParams opt_getjoint;
  JointPos ik_joint;
  OptParams opt_ik;
  if (left_or_right == -1) // 箱子朝左边操作，需要右手将箱子铲起来
  {
    UseArm = ArmType::RIGHT;
    UseArm1 = ArmType::LEFT;
    usehand = 1;
    pos5lr = pos5.right;
    current_joint = JointPos{{-62.38,-71.35,56.19,-74.19,-60.47,21.44,-0.92}};
    opt_ik.config = "[right][zsp][10]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::RIGHT, pos5lr, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "逆运动学成功，结果: " << std::endl;
      for (double q : ik_joint.q) std::cout << q << " ";
    } 
    else 
    {
      std::cout << "逆运动学失败" << std::endl;
      return -1;
    }
  }
  else if (left_or_right == 1) //箱子朝右边操作，需要左手将箱子铲起来
  {
    UseArm = ArmType::LEFT;
    UseArm1 = ArmType::RIGHT;
    usehand = -1;
    pos5lr = pos5.left;
    current_joint = JointPos{{69.9,-55.38,-69.7,-73.18,52.06,12.83,9.04}};
    opt_ik.config = "[left][zsp][-10]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::LEFT, pos5lr, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "逆运动学成功，结果: " << std::endl;
      for (double q : ik_joint.q) std::cout << q << " ";
    } 
    else 
    {
      std::cout << "逆运动学失败" << std::endl;
      return -1;
    }
  }
  auto result_movej = robot_tianji_->MoveJ(UseArm, ik_joint, 20, opt);
  action_shovel_grip(usehand, 0); // 铲子收起

  bool ret = MoveL(UseArm, pos0, velocity_input[1] * 0.5, opt, "铲点0");
  if (!ret) return -1;

  ret = MoveL(UseArm, pos1, velocity_input[1] * 0.5, opt, "铲点1");
  if (!ret) return -1;

  ret = MoveL(UseArm, pos2, velocity_input[1], opt, "铲点2");
  if (!ret) return -1;

  ret = MoveL(UseArm, pos3, velocity_input[1], opt, "铲点3");
  if (!ret) return -1;

  ret = MoveL(UseArm, pos4, velocity_input[1], opt, "铲点4");
  if (!ret) return -1;
  LOG_INFO("铲箱子动作完成");
  usleep(150000);

  DUL_CartesianPos cur_pos = action_get_current_pose(false);
  auto holdup_dis = GlobalConfig::config.HoldUp_dis;
  adjustPose holdup_Pos = calc_unstack_holdup_pose(current_boxpose2Camera, cur_pos, left_or_right, holdup_dis);
  DUL_CartesianPos holdpos1, holdpos2;
  holdpos1 = jakapos2tianjipos(holdup_Pos.pos11);
  holdpos2 = jakapos2tianjipos(holdup_Pos.pos12);
  LOG_INFO("holdpos1[0]:{} {} {} {} {} {}", holdpos1.left.x, holdpos1.left.y, holdpos1.left.z, holdpos1.left.rx, holdpos1.left.ry, holdpos1.left.rz);
  LOG_INFO("holdpos1[1]:{} {} {} {} {} {}", holdpos1.right.x, holdpos1.right.y, holdpos1.right.z, holdpos1.right.rx, holdpos1.right.ry, holdpos1.right.rz);
  LOG_INFO("holdpos2[0]:{} {} {} {} {} {}", holdpos2.left.x, holdpos2.left.y, holdpos2.left.z, holdpos2.left.rx, holdpos2.left.ry, holdpos2.left.rz);
  LOG_INFO("holdpos2[1]:{} {} {} {} {} {}", holdpos2.right.x, holdpos2.right.y, holdpos2.right.z, holdpos2.right.rx, holdpos2.right.ry, holdpos2.right.rz);

  ret = MoveL(UseArm1, holdpos1, velocity_input[1], opt, "HoldUp点1");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, holdpos2, velocity_input[1], opt, "抬起箱子");
  if (!ret) return -1;
  LOG_INFO("移出箱子后铲箱任务结束");
  return 0;
}

// 底层移出后铲
int TianjiRobot::action_sweep_shovel_bottom(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                            std::array<double, 3> BoxSize, 
                                            std::array<double, 3> teachBoxSize, 
                                            double velocity_input[2], 
                                            double acceleration_input[2], 
                                            int left_or_right)
{
  LOG_INFO(__func__, "BoxSize: {} {} {}", BoxSize[0], BoxSize[1], BoxSize[2]);
  int layer = 0;
  shovelPose shovelpos = calc_sweep_shovel_pose(current_boxpose2Camera, BoxSize, teachBoxSize, layer);
  DUL_CartesianPos pos0, pos1, pos2, pos3, pos4, pos5;
  pos0 = jakapos2tianjipos(shovelpos.pos2);
  pos1 = jakapos2tianjipos(shovelpos.pos3);
  pos2 = jakapos2tianjipos(shovelpos.pos4);
  pos3 = jakapos2tianjipos(shovelpos.pos5);
  pos4 = jakapos2tianjipos(shovelpos.pos6);
  pos5 = jakapos2tianjipos(shovelpos.pos8);

  LOG_INFO("pos0[0]:{} {} {} {} {} {}", pos0.left.x, pos0.left.y, pos0.left.z, pos0.left.rx, pos0.left.ry, pos0.left.rz);
  LOG_INFO("pos0[1]:{} {} {} {} {} {}", pos0.right.x, pos0.right.y, pos0.right.z, pos0.right.rx, pos0.right.ry, pos0.right.rz);
  LOG_INFO("pos1[0]:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("pos1[1]:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("pos2[0]:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("pos2[1]:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);
  LOG_INFO("pos3[0]:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("pos3[1]:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry, pos3.right.rz);
  LOG_INFO("pos4[0]:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("pos4[1]:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);

  OptParams opt;
  CartesianPos pos5lr;
  ToolParam single_tool;
  JointPos current_joint;
  JointPos ik_joint;
  OptParams opt_ik;

  if (left_or_right == -1) // 箱子朝左边操作，需要右手将箱子铲起来
  {
    pos5lr = pos5.right;
    current_joint = JointPos{{-62.38, -71.35, 56.19, -74.19, -60.47, 21.44, -0.92}};
    opt_ik.config = "[right][zsp][10]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::RIGHT, pos5lr, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "逆运动学成功，结果: " << std::endl;
      for (double q : ik_joint.q) std::cout << q << " ";
    } 
    else 
    {
      std::cout << "逆运动学失败" << std::endl;
      return -1;
    }
  }
  else if (left_or_right == 1) // 箱子朝右边操作，需要左手将箱子铲起来
  {
    pos5lr = pos5.left;
    current_joint = JointPos{{69.9, -55.38, -69.7, -73.18, 52.06, 12.83, 9.04}};
    opt_ik.config = "[left][zsp][-10]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::LEFT, pos5lr, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "逆运动学成功，结果: " << std::endl;
      for (double q : ik_joint.q) std::cout << q << " ";
    } 
    else 
    {
      std::cout << "逆运动学失败" << std::endl;
      return -1;
    }
  }
  else
  {
    LOG_INFO("输入参数错误, left_or_right只能为-1或1");
    return -1;
  }

  bool ret = MoveL(ArmType::DUL, pos0, velocity_input[1] * 0.4, opt, "铲点0");
  if (!ret) return -1;
  action_shovel_grip(0, 0); // 铲子收起
  usleep(800000);
  
  ret = MoveL(ArmType::DUL, pos1, velocity_input[1] * 0.4, opt, "铲点1");
  if (!ret) return -1;
  usleep(300000);

  ret = MoveL(ArmType::DUL, pos2, velocity_input[1], opt, "铲点2");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos3, velocity_input[1], opt, "铲点3");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos4, velocity_input[1], opt, "铲点4");
  if (!ret) return -1;

  LOG_INFO("铲箱子动作完成");
  usleep(300000);

  DUL_CartesianPos cur_pos = action_get_current_pose(false);
  auto holdup_dis = GlobalConfig::config.HoldUp_dis;
  adjustPose holdup_pos = calc_unstack_holdup_pose(current_boxpose2Camera, cur_pos, left_or_right, holdup_dis);
  DUL_CartesianPos holdpos1, holdpos2;
  holdpos1 = jakapos2tianjipos(holdup_pos.pos11);
  holdpos2 = jakapos2tianjipos(holdup_pos.pos12);
  LOG_INFO("holdpos2[0]:{} {} {} {} {} {}", holdpos2.left.x, holdpos2.left.y, holdpos2.left.z, holdpos2.left.rx, holdpos2.left.ry, holdpos2.left.rz);
  LOG_INFO("holdpos2[1]:{} {} {} {} {} {}", holdpos2.right.x, holdpos2.right.y, holdpos2.right.z, holdpos2.right.rx, holdpos2.right.ry, holdpos2.right.rz);

  ret = MoveL(ArmType::DUL, holdpos2, velocity_input[1], opt, "抬起箱子点");
  if (!ret) return -1;

  LOG_INFO("底层移出箱子后铲箱任务结束");
  return 0;
}

// 夹抱
int TianjiRobot::action_sweep_hug_tightly(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                            std::array<double, 3> BoxSize, 
                                            std::array<double, 3> teachBoxSize, 
                                            double velocity_input[2], 
                                            double acceleration_input[2], 
                                            int left_or_right)
{
  action_shovel_grip(0, 1);  // 铲子打开，准备推箱子
  usleep(200000);
  LOG_INFO(__func__, "BoxSize: {} {} {}", BoxSize[0], BoxSize[1], BoxSize[2]);
  int layer = 0;
  shovelPose shovelpos = calc_hug_tightly_pose(current_boxpose2Camera, BoxSize, teachBoxSize, layer);
  DUL_CartesianPos pos0,pos1,pos2;
  pos0 = jakapos2tianjipos(shovelpos.pos0);
  pos1 = jakapos2tianjipos(shovelpos.pos1);
  pos2 = jakapos2tianjipos(shovelpos.pos2);
  LOG_INFO("pos0[0]:{} {} {} {} {} {}", pos0.left.x, pos0.left.y, pos0.left.z, pos0.left.rx, pos0.left.ry, pos0.left.rz);
  LOG_INFO("pos0[1]:{} {} {} {} {} {}", pos0.right.x, pos0.right.y, pos0.right.z, pos0.right.rx, pos0.right.ry, pos0.right.rz);

  OptParams opt;
  opt.config = ""; 
  bool ret = MoveL(ArmType::DUL, pos0, velocity_input[1], opt, "铲点0");
  if (!ret) return -1;
  ret = MoveL(ArmType::DUL, pos1, velocity_input[1]*0.5, opt, "铲点1");
  if (!ret) return -1;
  ret = MoveL(ArmType::DUL, pos2, velocity_input[1], opt, "铲点2");
  if (!ret) return -1;

  LOG_INFO("夹抱箱子动作完成");
  usleep(100000);

  // DUL_CartesianPos cur_pos = action_get_current_pose(false);
  // auto holdup_dis = GlobalConfig::config.HoldUp_dis;
  // adjustPose holdup_pose = calc_unstack_holdup_pose(current_boxpose2Camera, cur_pos, left_or_right, holdup_dis);
  // DUL_CartesianPos holdpos1, holdpos2;
  // holdpos1 = jakapos2tianjipos(holdup_pose.pos11);
  // holdpos2 = jakapos2tianjipos(holdup_pose.pos12);
  // LOG_INFO("holdpos2[0]:{} {} {} {} {} {}", holdpos2.left.x, holdpos2.left.y, holdpos2.left.z, holdpos2.left.rx, holdpos2.left.ry, holdpos2.left.rz);
  // LOG_INFO("holdpos2[1]:{} {} {} {} {} {}", holdpos2.right.x, holdpos2.right.y, holdpos2.right.z, holdpos2.right.rx, holdpos2.right.ry, holdpos2.right.rz);

  // ret = MoveL(ArmType::DUL, holdpos2, velocity_input[1], opt, "抬起箱子点");
  // if (!ret) return -1;

  // LOG_INFO("底层移出后直接铲任务结束");
  return 0;
}

// 底层移出后直接铲
int TianjiRobot::action_sweep_shovel_direct(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                            std::array<double, 3> BoxSize, 
                                            std::array<double, 3> teachBoxSize, 
                                            double velocity_input[2], 
                                            double acceleration_input[2], 
                                            int left_or_right)
{
  LOG_INFO(__func__, "BoxSize: {} {} {}", BoxSize[0], BoxSize[1], BoxSize[2]);
  int layer = 0;
  shovelPose shovelpos = calc_sweep_shovel_pose(current_boxpose2Camera, BoxSize, teachBoxSize, layer);
  DUL_CartesianPos pos0, pos1, pos2, pos3, pos4;
  pos0 = jakapos2tianjipos(shovelpos.pos2);
  pos1 = jakapos2tianjipos(shovelpos.pos3);
  pos2 = jakapos2tianjipos(shovelpos.pos4);
  pos3 = jakapos2tianjipos(shovelpos.pos5);
  pos4 = jakapos2tianjipos(shovelpos.pos6);

  LOG_INFO("pos0[0]:{} {} {} {} {} {}", pos0.left.x, pos0.left.y, pos0.left.z, pos0.left.rx, pos0.left.ry, pos0.left.rz);
  LOG_INFO("pos0[1]:{} {} {} {} {} {}", pos0.right.x, pos0.right.y, pos0.right.z, pos0.right.rx, pos0.right.ry, pos0.right.rz);
  LOG_INFO("pos1[0]:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("pos1[1]:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("pos2[0]:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("pos2[1]:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);
  LOG_INFO("pos3[0]:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("pos3[1]:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry, pos3.right.rz);
  LOG_INFO("pos4[0]:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("pos4[1]:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);

  OptParams opt;
  opt.config = "[dul][Refjoint][[39.5,-68.9,-74.0,-58.9,67.07,3.5,18.7],[-49.3,-71.9,84.9,-65.6,-82.27,2.7,-26.8]]"; 
  bool ret = MoveL(ArmType::DUL, pos0, velocity_input[1], opt, "铲点0");
  if (!ret) return -1;

  action_shovel_grip(0, 0); // 铲子收起
  usleep(1000000);

  opt.config = "";
  ret = MoveL(ArmType::DUL, pos1, velocity_input[1], opt, "铲点1");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos2, velocity_input[1], opt, "铲点2");
  if (!ret) return -1;
  
  ret = MoveL(ArmType::DUL, pos3, velocity_input[1], opt, "铲点3");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos4, velocity_input[1], opt, "铲点4");
  if (!ret) return -1;

  LOG_INFO("铲箱子动作完成");
  usleep(300000);

  DUL_CartesianPos cur_pos = action_get_current_pose(false);
  auto holdup_dis = GlobalConfig::config.HoldUp_dis;
  adjustPose holdup_pose = calc_unstack_holdup_pose(current_boxpose2Camera, cur_pos, left_or_right, holdup_dis);
  DUL_CartesianPos holdpos1, holdpos2;
  holdpos1 = jakapos2tianjipos(holdup_pose.pos11);
  holdpos2 = jakapos2tianjipos(holdup_pose.pos12);
  LOG_INFO("holdpos2[0]:{} {} {} {} {} {}", holdpos2.left.x, holdpos2.left.y, holdpos2.left.z, holdpos2.left.rx, holdpos2.left.ry, holdpos2.left.rz);
  LOG_INFO("holdpos2[1]:{} {} {} {} {} {}", holdpos2.right.x, holdpos2.right.y, holdpos2.right.z, holdpos2.right.rx, holdpos2.right.ry, holdpos2.right.rz);

  ret = MoveL(ArmType::DUL, holdpos2, velocity_input[1], opt, "抬起箱子点");
  if (!ret) return -1;

  LOG_INFO("底层移出后直接铲任务结束");
  return 0;
}

// 传送带移出
int TianjiRobot::action_conveyor_push(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                      std::array<double, 3> BoxSize, 
                                      std::array<double, 3> teachBoxSize, 
                                      double velocity_input[2], double acceleration_input[2], 
                                      std::vector<double> sweep_dis)
{
  LOG_INFO(__func__, "BoxSize: {} {} {}", BoxSize[0], BoxSize[1], BoxSize[2]);
  sweep_dis[0] = sweep_dis[0] * 1.0; 
  sweep_dis[1] = sweep_dis[1] * 1.0; 
  sweep_dis[2] = sweep_dis[2] * 1.0; 
  sweepPose sweep_pose = calc_convey_shovel_pose(current_boxpose2Camera, BoxSize, teachBoxSize, sweep_dis);
  DUL_CartesianPos pos1, pos2, pos3, pos4;
  pos1 = jakapos2tianjipos(sweep_pose.pos1); // 推出箱子起始点1
  pos2 = jakapos2tianjipos(sweep_pose.pos2); // 推出箱子起始点2
  pos3 = jakapos2tianjipos(sweep_pose.pos3); // 推出箱子起始点3
  pos4 = jakapos2tianjipos(sweep_pose.pos4); // 推出箱子目标点

  LOG_INFO("action_conveyor_sweep - 推箱子点位计算完成");
  LOG_INFO("推出箱子1 - 左:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("推出箱子1 - 右:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("推出箱子2 - 左:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("推出箱子2 - 右:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);  
  LOG_INFO("推出箱子3 - 左:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("推出箱子3 - 右:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry,	pos3.right.rz);
  LOG_INFO("推出箱子目标点 - 左:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("推出箱子目标点 - 右:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);

  OptParams opt;
  OptParams opt_ik;
  action_shovel_grip(0, 1); // 铲子打开，准备推箱子

  // 移动到推箱起始点1
  DUL_JointPos q0, q1;
  DUL_ToolParam tool;
  tool.left.tool = {0, 0, 0, 0, 0, 0};
  tool.right.tool = {0, 0, 0, 0, 0, 0};
  if (robot_tianji_->getActJointDUL(q0, opt)) 
  {
    std::cout << "Current joint position: " << q0.left.q[0] << ", "
              << q0.left.q[1] << ", " << q0.left.q[2] << ", "
              << q0.left.q[3] << ", " << q0.left.q[4] << ", "
              << q0.left.q[5] << ", " << q0.left.q[6] << std::endl;
    std::cout << "Current joint position: " << q0.right.q[0] << ", "
              << q0.right.q[1] << ", " << q0.right.q[2] << ", " 
              << q0.right.q[3] << ", " << q0.right.q[4] << ", " 
              << q0.right.q[5] << ", " << q0.right.q[6] << std::endl;
  }
  opt.config = "[dul][zsp][[30],[30]]";

  if (!robot_tianji_->InverseKineDUL(pos1, q0, tool, q1, opt))
  {
    LOG_INFO("InverseKine Failed");
    return -1;
  }
  auto resultPosj = robot_tianji_->MoveJDUL(q1, velocity_input[0], opt);
  LOG_INFO("推箱子起始点1运行成功");

  opt.config = "";
  bool ret = MoveL(ArmType::DUL, pos2, velocity_input[1], opt, "推箱子准备点2");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos3, velocity_input[1], opt, "推箱子准备点3");
  if (!ret) return -1;
  LOG_INFO("推箱子准备动作完成");
  usleep(100000);

  ret = MoveL(ArmType::DUL, pos4, velocity_input[1], opt, "推箱子准备点4");
  if (!ret) return -1;
  LOG_INFO("推箱子动作完成");
  return 0;
}

// 传送带移出后铲
int TianjiRobot::action_conveyor_shovel(std::vector<std::vector<double>> &current_boxpose2Camera, 
                                        std::array<double, 3> BoxSize, 
                                        std::array<double, 3> teachBoxSize, 
                                        double velocity_input[2], 
                                        double acceleration_input[2], 
                                        int left_or_right)
{
  LOG_INFO(__func__, "BoxSize: {} {} {}", BoxSize[0], BoxSize[1], BoxSize[2]);
  int layer = 1;
  shovelPose shovelpos = calc_sweep_shovel_pose(current_boxpose2Camera, BoxSize, teachBoxSize, layer);
  DUL_CartesianPos pos0, pos1, pos2, pos3, pos4, pos5;
  pos0 = jakapos2tianjipos(shovelpos.pos2);
  pos1 = jakapos2tianjipos(shovelpos.pos3);
  pos2 = jakapos2tianjipos(shovelpos.pos4);
  pos3 = jakapos2tianjipos(shovelpos.pos5);
  pos4 = jakapos2tianjipos(shovelpos.pos6);
  pos5 = jakapos2tianjipos(shovelpos.pos8);
  LOG_INFO("pos0[0]:{} {} {} {} {} {}", pos0.left.x, pos0.left.y, pos0.left.z, pos0.left.rx, pos0.left.ry, pos0.left.rz);
  LOG_INFO("pos0[1]:{} {} {} {} {} {}", pos0.right.x, pos0.right.y, pos0.right.z, pos0.right.rx, pos0.right.ry, pos0.right.rz);
  LOG_INFO("pos1[0]:{} {} {} {} {} {}", pos1.left.x, pos1.left.y, pos1.left.z, pos1.left.rx, pos1.left.ry, pos1.left.rz);
  LOG_INFO("pos1[1]:{} {} {} {} {} {}", pos1.right.x, pos1.right.y, pos1.right.z, pos1.right.rx, pos1.right.ry, pos1.right.rz);
  LOG_INFO("pos2[0]:{} {} {} {} {} {}", pos2.left.x, pos2.left.y, pos2.left.z, pos2.left.rx, pos2.left.ry, pos2.left.rz);
  LOG_INFO("pos2[1]:{} {} {} {} {} {}", pos2.right.x, pos2.right.y, pos2.right.z, pos2.right.rx, pos2.right.ry, pos2.right.rz);
  LOG_INFO("pos3[0]:{} {} {} {} {} {}", pos3.left.x, pos3.left.y, pos3.left.z, pos3.left.rx, pos3.left.ry, pos3.left.rz);
  LOG_INFO("pos3[1]:{} {} {} {} {} {}", pos3.right.x, pos3.right.y, pos3.right.z, pos3.right.rx, pos3.right.ry, pos3.right.rz);
  LOG_INFO("pos4[0]:{} {} {} {} {} {}", pos4.left.x, pos4.left.y, pos4.left.z, pos4.left.rx, pos4.left.ry, pos4.left.rz);
  LOG_INFO("pos4[1]:{} {} {} {} {} {}", pos4.right.x, pos4.right.y, pos4.right.z, pos4.right.rx, pos4.right.ry, pos4.right.rz);

  OptParams opt;
  CartesianPos pos5lr;
  ToolParam single_tool;
  JointPos current_joint;
  JointPos ik_joint;
  OptParams opt_ik;

  if (left_or_right == -1) // 箱子朝左边操作，需要右手将箱子铲起来
  {
    pos5lr = pos5.right;
    current_joint = JointPos{{-62.38, -71.35, 56.19, -74.19, -60.47, 21.44, -0.92}};
    opt_ik.config = "[right][zsp][10]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::RIGHT, pos5lr, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "逆运动学成功，结果: " << std::endl;
      for (double q : ik_joint.q) std::cout << q << " ";
    } 
    else 
    {
      std::cout << "逆运动学失败" << std::endl;
      return -1;
    }
  }
  else if (left_or_right == 1) // 箱子朝右边操作，需要左手将箱子铲起来
  {
    pos5lr = pos5.left;
    current_joint = JointPos{{69.9, -55.38, -69.7, -73.18, 52.06, 12.83, 9.04}};
    opt_ik.config = "[left][zsp][-10]";
    bool ik_result = robot_tianji_->InverseKine(ArmType::LEFT, pos5lr, current_joint, single_tool, ik_joint, opt_ik);
    if (ik_result) 
    {
      std::cout << "逆运动学成功，结果: " << std::endl;
      for (double q : ik_joint.q) std::cout << q << " ";
    } 
    else 
    {
      std::cout << "逆运动学失败" << std::endl;
      return -1;
    }
  }
  else
  {
    LOG_INFO("输入参数错误, left_or_right只能为-1或1");
    return -1;
  }

  bool ret = MoveL(ArmType::DUL, pos0, velocity_input[1], opt, "铲点0");
  if (!ret) return -1;
  action_shovel_grip(0, 0); // 铲子收起
  usleep(1000000);
  
  ret = MoveL(ArmType::DUL, pos1, velocity_input[1], opt, "铲点1");
  if (!ret) return -1;

  ret = MoveL(ArmType::DUL, pos2, velocity_input[1], opt, "铲点2");
  if (!ret) return -1; 

  ret = MoveL(ArmType::DUL, pos3, velocity_input[1], opt, "铲点3");
  if (!ret) return -1;

  if (left_or_right == -1) // 箱子朝左边操作，需要右手将箱子铲起来
  {
    ret = MoveL(ArmType::LEFT, pos4, velocity_input[1], opt, "左臂pos4");
    if (!ret) return -1;

    ret = MoveL(ArmType::RIGHT, pos4, velocity_input[1], opt, "右臂pos4");
    if (!ret) return -1;
  }
  else if (left_or_right == 1)   //箱子朝右边操作，需要左手将箱子铲起来
  {
    ret = MoveL(ArmType::RIGHT, pos4, velocity_input[1], opt, "右臂pos4");
    if (!ret) return -1;

    ret = MoveL(ArmType::LEFT, pos4, velocity_input[1], opt, "左臂pos4");
    if (!ret) return -1;
  }
  else{
    LOG_INFO("输入失败, left_or_right只能为-1或1");
    return -1;
  }
  LOG_INFO("铲箱子动作完成");
  usleep(150000);

  DUL_CartesianPos cur_pos = action_get_current_pose(false);
  auto holdup_dis = GlobalConfig::config.HoldUp_dis;
  adjustPose holdup_pose = calc_unstack_holdup_pose(current_boxpose2Camera, cur_pos, left_or_right, holdup_dis);
  DUL_CartesianPos holdpos1, holdpos2;
  holdpos1 = jakapos2tianjipos(holdup_pose.pos11);
  holdpos2 = jakapos2tianjipos(holdup_pose.pos12);
  LOG_INFO("holdpos2[0]:{} {} {} {} {} {}", holdpos2.left.x, holdpos2.left.y, holdpos2.left.z, holdpos2.left.rx, holdpos2.left.ry, holdpos2.left.rz);
  LOG_INFO("holdpos2[1]:{} {} {} {} {} {}", holdpos2.right.x, holdpos2.right.y, holdpos2.right.z, holdpos2.right.rx, holdpos2.right.ry, holdpos2.right.rz);

  ret = MoveL(ArmType::DUL, holdpos2, velocity_input[1], opt, "抬起箱子点");
  if (!ret) return -1;
  LOG_INFO("传送带移出后铲取任务结束");
  return 0;
}

// 获取当前手臂位姿 rx ry rz为deg
tianjiArmPose TianjiRobot::get_arm_pose()
{
  tianjiArmPose result;
  result.cpoints = action_get_current_pose(false);
  result.jpoints = action_get_current_joint(false);
  return result;
}

// 双臂位姿判断
void TianjiRobot::compare_poses(const DUL_CartesianPos &cur, const DUL_CartesianPos &tar) 
{
  auto dist = [](double a, double b)
  {
    return (a - b);
  };
  LOG_INFO("左臂当前点与目标点位姿误差为(mm, deg): {}, {}, {}, {}, {}, {}", 
           dist(cur.left.x, tar.left.x), dist(cur.left.y, tar.left.y), 
           dist(cur.left.z, tar.left.z), dist(cur.left.rx, tar.left.rx), 
           dist(cur.left.ry, tar.left.ry), dist(cur.left.rz, tar.left.rz));

  LOG_INFO("右臂当前点与目标点位姿误差为(mm, deg): {}, {}, {}, {}, {}, {}", 
           dist(cur.right.x, tar.right.x), dist(cur.right.y, tar.right.y), 
           dist(cur.right.z, tar.right.z), dist(cur.right.rx, tar.right.rx), 
           dist(cur.right.ry, tar.right.ry), dist(cur.right.rz, tar.right.rz));
}

// 单臂位姿判断
void TianjiRobot::compare_pose(const CartesianPos &cur, const CartesianPos &tar) 
{
  auto dist = [](double a, double b)
  {
    return (a - b);
  };
  LOG_INFO("当前点与目标点位姿误差为(mm, deg): {}, {}, {}, {}, {}, {}", 
           dist(cur.x, tar.x), dist(cur.y, tar.y), dist(cur.z, tar.z), 
           dist(cur.rx, tar.rx), dist(cur.ry, tar.ry), dist(cur.rz, tar.rz));
}

// moveJ
bool TianjiRobot::MoveJ(ArmType arm_type, DUL_JointPos &pos, double velocity, 
                        OptParams opt, std::string output)
{
  if (arm_type == ArmType::DUL) 
  {
    auto resultPos = robot_tianji_->MoveJDUL(pos, velocity, opt);
    if (!resultPos.empty()) 
    {
      LOG_INFO("{}执行成功", output);
    } 
    else 
    {
      LOG_INFO("{}执行失败", output);
      return false;
    }
    resultPos.clear();
    return true;
  }
  else if (arm_type == ArmType::LEFT) 
  {
    auto resultPos = robot_tianji_->MoveJ(arm_type, pos.left, velocity, opt);
    if (!resultPos.empty()) 
    {
      LOG_INFO("{}执行成功", output);
    } 
    else 
    {
      LOG_INFO("{}执行失败", output);
      return false;
    }
    resultPos.clear();
    return true;
  }
  else
  {
    auto resultPos = robot_tianji_->MoveJ(arm_type, pos.right, velocity, opt);
    if (!resultPos.empty()) 
    {
      LOG_INFO("{}执行成功", output);
    } 
    else 
    {
      LOG_INFO("{}执行失败", output);
      return false;
    }
    resultPos.clear();
    return true;
  }
}

// moveL
bool TianjiRobot::MoveL(ArmType arm_type, DUL_CartesianPos &pos, double velocity, 
                        OptParams opt, std::string output)
{
  if (arm_type == ArmType::DUL) 
  {
    auto resultPos = robot_tianji_->MoveLDUL(pos, velocity, opt);
    if (!resultPos.empty()) 
    {
      LOG_INFO("{}执行成功", output);
    } 
    else 
    {
      LOG_INFO("{}执行失败", output);
      return false;
    }
    resultPos.clear();
    return true;
  }
  else if (arm_type == ArmType::LEFT) 
  {
    auto resultPos = robot_tianji_->MoveL(arm_type, pos.left, velocity, opt);
    if (!resultPos.empty()) 
    {
      LOG_INFO("{}执行成功", output);
    } 
    else 
    {
      LOG_INFO("{}执行失败", output);
      return false;
    }
    resultPos.clear();
    return true;
  }
  else
  {
    auto resultPos = robot_tianji_->MoveL(arm_type, pos.right, velocity, opt);
    if (!resultPos.empty()) 
    {
      LOG_INFO("{}执行成功", output);
    } 
    else 
    {
      LOG_INFO("{}执行失败", output);
      return false;
    }
    resultPos.clear();
    return true;
  }
}
