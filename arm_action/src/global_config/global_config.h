#pragma once
#include <yaml-cpp/yaml.h>

#include <string>
#include <vector>

#include "../robot_control/robot_control.h"

// 角度/弧度转换常量
#define PI (3.141592653589793)
#define d2r (PI / 180.0)
#define r2d (180.0 / PI)
inline RobotType glb_robot_type = RobotType::Tianji;

namespace GlobalConfig 
{
  // 定义一个只读配置结构体
  struct Config 
  {
    // redis
    std::string redis_host;
    int redis_port;
    std::string redis_password;
    std::string redis_host_vision;
    int redis_port_vision;
    std::string redis_password_vision;
    
    // 机械臂详情
    std::string robot_ip;
    std::string robot_type;

    // 末端铲子控制指令
    std::string grip_open_hex;
    std::string grip_close_hex;
    std::string grip_clear_err_hex;

    // 铲子下发后端插件名：serial（真机 Marvin）/ ros2（仿真）
    std::string shovel_grip_backend;

    // 臂机器人后端插件名：tianji_real（真机）/ tianji_sim（仿真）
    std::string arm_backend;
    std::string sim_shovel_cmd_topic;
    std::string sim_shovel_state_topic;
    int sim_shovel_ack_timeout_ms;

    // 速度参数
    double jointV;
    double LineV;
    double jointAv;
    double LineAv;

    // 工具辨识参数
    std::vector<double> tool_dynPara_left;
    std::vector<double> tool_dynPara_right;

    // 刚度参数
    std::vector<std::vector<double>> tianji_K;
    std::vector<std::vector<double>> tianji_D;

    // opt
    std::string shovel_moveL_opt;         // 铲箱子moveL参考角
    std::string adjust_high_moveL_opt;    // 粗调高层解参考角
    std::string adjust_low_moveL_opt;     // 粗调低层解参考角
    
    // 位姿数据 
    std::vector<double> preshovel_left_joint_low;     // 预铲位低层关节角
    std::vector<double> preshovel_right_joint_low;
    std::vector<double> preshovel_left_joint_mid;     // 预铲位中层关节角
    std::vector<double> preshovel_right_joint_mid;
    std::vector<double> preshovel_left_joint_high;    // 预铲位高层关节角
    std::vector<double> preshovel_right_joint_high;
    std::vector<double> preunstack_left_joint;        // 拆垛预拨位关节角
    std::vector<double> preunstack_right_joint;
    std::vector<double> left_arm_safe_joint;          // 安全位关节角
    std::vector<double> right_arm_safe_joint;
    std::vector<double> left_arm_close_joint;         // 收窄位关节角
    std::vector<double> right_arm_close_joint;
    std::vector<double> left_arm_zero_joint;          // 零位关节角
    std::vector<double> right_arm_zero_joint;

    // 铲取动作配置参数
    double modify_arm_angle_dis;
    double modify_arm_angle;
    std::vector<double> modify_arm_angle_roll;

    // 铲箱子调整系数
    double box_ratio;     // 单位mm 箱子抱紧程度
    double up_L;
    double up_ratio;      // 箱子的一半处伸进去 往下降 铲起
    double forward_L;     // 单位mm 铲子中心距箱子中心补偿
    double L1;
    double L2;
    double L3;

    // 调整步骤参数
    double up_offset;     // 单位mm 粗调下放步骤途径点相对于目标点的高度
    double back_offset;   // 单位mm 粗调下放步骤途径点相对于目标点向自身方向的偏移量

    // 放箱子调整参数
    double place_open_dis; // 单位mm 放箱子时手张开的距离

    std::vector<double> tiny_adjust_err;

    // 推箱子步骤调整系数
    double push_dis;          // 单位mm 推箱子距离
    double up_dist;      // 抬手高度相对于箱子高度的比例
    double open_dis;          // 单位mm 抬手时双手张开距离
    double back_box_ratio;    // 最高层解抬手后移距离相对于箱子长度的比例
    double up_highest_deg;    // 最高层解二关节抬手角度
    double hand_placement;
    // 拆垛移出距离参数
    std::vector<double> sweep_dis; // 200mm  箱子移出距离
    double Hold_dis;  // 抓抱左右距离（mm）
    std::vector<double> HoldUp_dis; // 抓抱后向上移动距离 [x, y, z]（mm）
    double sweep_L1;  // 拆垛需要某一个手去铲的离箱子两边的间距参数（mm）
    double sweep_L2;  // 拆垛需要某一个手去铲的离箱子前后的间距参数（mm）
    double sweep_L3;  // 拆垛需要某一个手去铲的离箱子前后的间距参数（mm）
    double sweep_L4;  // 推出箱子的手去贴合箱子需要调整的距离参数（mm）
    double theta; // 推的角度
    double unstack_box_ratio;
    double unstack_modify_arm_angle;
    double unstack_modify_arm_angle_dis;
    std::vector<double> unstack_modify_arm_angle_roll;
    double unstack_L1;
    double unstack_L2;
    double catch_L; // 拆垛时手往下接的位置
    double unstack_up_ratio;      // 箱子的一半处伸进去 往下降 铲起
    double bottom_unstack_L1;     // 底层拆垛时手往两边打开的距离

    // 铲抱示教参数
    std::vector<double> left_grasp_pose_vision;
    std::vector<double> right_grasp_pose_vision;
    std::vector<double> left_grasp_pose_teach;
    std::vector<double> right_grasp_pose_teach;
    std::vector<double> teach_box_size;

    // 夹抱示教参数
    std::vector<double> left_hug_pose_vision;
    std::vector<double> right_hug_pose_vision;
    std::vector<double> left_hug_pose_teach;
    std::vector<double> right_hug_pose_teach;
    std::vector<double> teach_hugbox_size;

    // 拆垛拨箱示教参数
    std::vector<double> left_pushPose_vision;
    std::vector<double> right_pushPose_vision;
    std::vector<double> left_pushPose_teach;
    std::vector<double> right_pushPose_teach;
    std::vector<double> teach_pushbox_size;

    // 手眼标定参数
    std::vector<double> left_arm_eye_Calibration_result;
    std::vector<double> right_arm_eye_Calibration_result;
  };

  // 全局只读变量
  inline const Config config = []() -> Config 
  {
    YAML::Node root;
    YAML::Node root2 = YAML::LoadFile(std::string(getenv("HOME")) + "/Programs/AGIInterface/Config/calibration.yaml"); // 加载手眼标定数据
    if (glb_robot_type == RobotType::Tianji) 
    {
      std::cout << "Using tianji robot config." << std::endl;
      root = YAML::LoadFile(std::string(getenv("HOME")) + "/Projects/DualArmControl/arm_action/src/global_config/global_config_tianji.yaml");
    } 
    else if (glb_robot_type == RobotType::Jaka) 
    {
      std::cout << "Using jaka robot config." << std::endl;
      root = YAML::LoadFile(std::string(getenv("HOME")) + "/Projects/DualArmControl/arm_action/src/global_config/global_config.yaml");
    } 
    else 
    {
      throw std::runtime_error("Unknown robot type: " + std::to_string(static_cast<int>(glb_robot_type)));
    }

    Config cfg;
    // redis
    cfg.redis_host = root["redis_host"].as<std::string>();
    cfg.redis_port = root["redis_port"].as<int>();
    cfg.redis_password = root["redis_password"].as<std::string>();
    cfg.redis_host_vision = root["redis_host_vision"].as<std::string>();
    cfg.redis_port_vision = root["redis_port_vision"].as<int>();
    cfg.redis_password_vision = root["redis_password_vision"].as<std::string>();

    // 机械臂详情
    cfg.robot_ip = root["robot_ip"].as<std::string>();
    cfg.robot_type = root["robot_type"].as<std::string>();

    // 末端铲子控制指令
    cfg.grip_open_hex = root["open_hex"].as<std::string>();
    cfg.grip_close_hex = root["close_hex"].as<std::string>();
    cfg.grip_clear_err_hex = root["clear_err_hex"].as<std::string>();

    // 铲子传输插件：优先 shovel_grip_backend；兼容旧字段 shovel_grip_mode
    if (root["shovel_grip_backend"]) 
    {
      cfg.shovel_grip_backend = root["shovel_grip_backend"].as<std::string>();
    } else if (root["shovel_grip_mode"]) {
      const auto mode = root["shovel_grip_mode"].as<std::string>();
      cfg.shovel_grip_backend = (mode == "sim") ? "ros2" : "serial";
    } else if (root["run_mode"] && root["run_mode"].as<std::string>() == "sim") {
      cfg.shovel_grip_backend = "ros2";
    } else {
      cfg.shovel_grip_backend = "serial";
    }
    // 臂机器人后端插件：tianji_real（真机）/ tianji_sim（仿真），缺省真机
    cfg.arm_backend = root["arm_backend"] ? root["arm_backend"].as<std::string>(): "tianji_real";
    cfg.sim_shovel_cmd_topic = root["sim_shovel_cmd_topic"]? root["sim_shovel_cmd_topic"].as<std::string>(): "/hc/shovel_grip/cmd";
    cfg.sim_shovel_state_topic = root["sim_shovel_state_topic"]? root["sim_shovel_state_topic"].as<std::string>(): "/hc/shovel_grip/state";
    cfg.sim_shovel_ack_timeout_ms = root["sim_shovel_ack_timeout_ms"]? root["sim_shovel_ack_timeout_ms"].as<int>(): 2000;

    // 速度参数
    cfg.jointV = root["jointV"].as<double>();
    cfg.LineV = root["LineV"].as<double>();
    cfg.jointAv = root["jointAv"].as<double>();
    cfg.LineAv = root["LineAv"].as<double>();

    // 工具辨识参数
    cfg.tool_dynPara_left = root["tool_dynPara_left"].as<std::vector<double>>();
    cfg.tool_dynPara_right = root["tool_dynPara_right"].as<std::vector<double>>();
    if (cfg.tool_dynPara_left.size() != 10 || cfg.tool_dynPara_right.size() != 10) 
    {
      throw std::runtime_error("工具辨识参数长度不为10");
    }

    // 刚度参数
    cfg.tianji_K = root["tianji_K"].as<std::vector<std::vector<double>>>();
    cfg.tianji_D = root["tianji_D"].as<std::vector<std::vector<double>>>();
    if (cfg.tianji_K.size() != 2 || cfg.tianji_D.size() != 2 ||
        cfg.tianji_K[0].size() != 7 || cfg.tianji_K[1].size() != 7 ||
        cfg.tianji_D[0].size() != 7 || cfg.tianji_D[1].size() != 7) 
    {
      throw std::runtime_error("Tianji K/D 参数必须为 2x7 形式");
    }

    // opt
    cfg.shovel_moveL_opt = root["shovel_moveL_opt"].as<std::string>();
    cfg.adjust_high_moveL_opt = root["adjust_high_moveL_opt"].as<std::string>();
    cfg.adjust_low_moveL_opt = root["adjust_low_moveL_opt"].as<std::string>();

    // 位姿数据 
    cfg.preshovel_left_joint_low = root["preshovel_left_joint_low"].as<std::vector<double>>();
    cfg.preshovel_right_joint_low = root["preshovel_right_joint_low"].as<std::vector<double>>();
    cfg.preshovel_left_joint_mid = root["preshovel_left_joint_mid"].as<std::vector<double>>();
    cfg.preshovel_right_joint_mid = root["preshovel_right_joint_mid"].as<std::vector<double>>();
    cfg.preshovel_left_joint_high = root["preshovel_left_joint_high"].as<std::vector<double>>();
    cfg.preshovel_right_joint_high = root["preshovel_right_joint_high"].as<std::vector<double>>();

    cfg.preunstack_left_joint = root["preunstack_left_joint"].as<std::vector<double>>();
    cfg.preunstack_right_joint = root["preunstack_right_joint"].as<std::vector<double>>();

    cfg.left_arm_safe_joint = root["left_arm_safe_joint"].as<std::vector<double>>();
    cfg.right_arm_safe_joint = root["right_arm_safe_joint"].as<std::vector<double>>();

    cfg.left_arm_close_joint = root["left_arm_close_joint"].as<std::vector<double>>();
    cfg.right_arm_close_joint = root["right_arm_close_joint"].as<std::vector<double>>();

    cfg.left_arm_zero_joint = root["left_arm_zero_joint"].as<std::vector<double>>();
    cfg.right_arm_zero_joint = root["right_arm_zero_joint"].as<std::vector<double>>();

    // 铲取动作配置参数
    cfg.modify_arm_angle = root["modify_arm_angle"].as<double>();
    cfg.modify_arm_angle_dis = root["modify_arm_angle_dis"].as<double>();
    cfg.modify_arm_angle_roll = root["modify_arm_angle_roll"].as<std::vector<double>>();

    // 铲箱子调整系数
    cfg.box_ratio = root["box_ratio"].as<double>();
    cfg.up_L = root["up_L"].as<double>();
    cfg.up_ratio = root["up_ratio"].as<double>();
    cfg.forward_L = root["forward_L"].as<double>();
    cfg.L1 = root["L1"].as<double>();
    cfg.L2 = root["L2"].as<double>();
    cfg.L3 = root["L3"].as<double>();

    // 调整步骤参数
    cfg.up_offset = root["up_offset"].as<double>();
    cfg.back_offset = root["back_offset"].as<double>();

    // 放箱子调整参数
    cfg.place_open_dis = root["place_open_dis"].as<double>();

    cfg.tiny_adjust_err = root["tiny_adjust_err"].as<std::vector<double>>();

    // 推箱子步骤调整系数
    cfg.push_dis = root["push_dis"].as<double>();
    cfg.up_dist = root["up_dist"].as<double>();
    cfg.open_dis = root["open_dis"].as<double>();
    cfg.back_box_ratio = root["back_box_ratio"].as<double>();
    cfg.up_highest_deg = root["up_highest_deg"].as<double>();
    cfg.hand_placement = root["hand_placement"].as<double>();

    // 拆垛移出距离参数
    cfg.sweep_dis = root["sweep_dis"].as<std::vector<double>>();
    cfg.Hold_dis = root["Hold_dis"].as<double>();
    cfg.HoldUp_dis = root["HoldUp_dis"].as<std::vector<double>>();
    cfg.sweep_L1 = root["sweep_L1"].as<double>();
    cfg.sweep_L2 = root["sweep_L2"].as<double>();
    cfg.sweep_L3 = root["sweep_L3"].as<double>();
    cfg.sweep_L4 = root["sweep_L4"].as<double>();
    cfg.theta = root["theta"].as<double>(); //推的角度
    cfg.theta *= d2r;
    cfg.unstack_box_ratio = root["unstack_box_ratio"].as<double>();
    cfg.unstack_modify_arm_angle = root["unstack_modify_arm_angle"].as<double>();
    cfg.unstack_modify_arm_angle_dis = root["unstack_modify_arm_angle_dis"].as<double>();
    cfg.unstack_modify_arm_angle_roll = root["unstack_modify_arm_angle_roll"].as<std::vector<double>>();
    cfg.unstack_L1 = root["unstack_L1"].as<double>();
    cfg.unstack_L2 = root["unstack_L2"].as<double>();
    cfg.catch_L = root["catch_L"].as<double>();
    cfg.unstack_up_ratio = root["unstack_up_ratio"].as<double>();
    cfg.bottom_unstack_L1 = root["bottom_unstack_L1"].as<double>();

    // 铲抱示教参数
    cfg.left_grasp_pose_vision = root["left_grasp_pose_vision"].as<std::vector<double>>();
    cfg.left_grasp_pose_vision[3] *= d2r; // 转化为弧度
    cfg.left_grasp_pose_vision[4] *= d2r;
    cfg.left_grasp_pose_vision[5] *= d2r;
    cfg.right_grasp_pose_vision = root["right_grasp_pose_vision"].as<std::vector<double>>();
    cfg.right_grasp_pose_vision[3] *= d2r; // 转化为弧度
    cfg.right_grasp_pose_vision[4] *= d2r;
    cfg.right_grasp_pose_vision[5] *= d2r;

    cfg.left_grasp_pose_teach = root["left_grasp_pose_teach"].as<std::vector<double>>();
    cfg.left_grasp_pose_teach[3] *= d2r; // 转化为弧度
    cfg.left_grasp_pose_teach[4] *= d2r;
    cfg.left_grasp_pose_teach[5] *= d2r;
    cfg.right_grasp_pose_teach = root["right_grasp_pose_teach"].as<std::vector<double>>();
    cfg.right_grasp_pose_teach[3] *= d2r; // 转化为弧度
    cfg.right_grasp_pose_teach[4] *= d2r;
    cfg.right_grasp_pose_teach[5] *= d2r;

    // 铲抱示教参数
    cfg.left_hug_pose_vision = root["left_hug_pose_vision"].as<std::vector<double>>();
    cfg.left_hug_pose_vision[3] *= d2r; // 转化为弧度
    cfg.left_hug_pose_vision[4] *= d2r;
    cfg.left_hug_pose_vision[5] *= d2r;
    cfg.right_hug_pose_vision = root["right_hug_pose_vision"].as<std::vector<double>>();
    cfg.right_hug_pose_vision[3] *= d2r; // 转化为弧度
    cfg.right_hug_pose_vision[4] *= d2r;
    cfg.right_hug_pose_vision[5] *= d2r;

    cfg.left_hug_pose_teach = root["left_hug_pose_teach"].as<std::vector<double>>();
    cfg.left_hug_pose_teach[3] *= d2r; // 转化为弧度
    cfg.left_hug_pose_teach[4] *= d2r;
    cfg.left_hug_pose_teach[5] *= d2r;
    cfg.right_hug_pose_teach = root["right_hug_pose_teach"].as<std::vector<double>>();
    cfg.right_hug_pose_teach[3] *= d2r; // 转化为弧度
    cfg.right_hug_pose_teach[4] *= d2r;
    cfg.right_hug_pose_teach[5] *= d2r;

    // 拆垛拨箱参数
    cfg.left_pushPose_vision = root["left_pushPose_vision"].as<std::vector<double>>();
    cfg.left_pushPose_vision[3] *= d2r;
    cfg.left_pushPose_vision[4] *= d2r;
    cfg.left_pushPose_vision[5] *= d2r;

    cfg.right_pushPose_vision = root["right_pushPose_vision"].as<std::vector<double>>();
    cfg.right_pushPose_vision[3] *= d2r;
    cfg.right_pushPose_vision[4] *= d2r;
    cfg.right_pushPose_vision[5] *= d2r;

    cfg.teach_pushbox_size = root["teach_pushbox_size"].as<std::vector<double>>();
    cfg.teach_box_size = root["teach_box_size"].as<std::vector<double>>();
    cfg.teach_hugbox_size = root["teach_hugbox_size"].as<std::vector<double>>();
    cfg.left_pushPose_teach = root["left_pushPose_teach"].as<std::vector<double>>();
    cfg.left_pushPose_teach[3] *= d2r;
    cfg.left_pushPose_teach[4] *= d2r;
    cfg.left_pushPose_teach[5] *= d2r;
    cfg.right_pushPose_teach = root["right_pushPose_teach"].as<std::vector<double>>();
    cfg.right_pushPose_teach[3] *= d2r;
    cfg.right_pushPose_teach[4] *= d2r;
    cfg.right_pushPose_teach[5] *= d2r;

    // 解析左臂手眼标定数据
    YAML::Node leftArm = root2["Eye2ArmLeft"];
    cfg.left_arm_eye_Calibration_result.push_back(leftArm["translation"]["x"].as<double>());
    cfg.left_arm_eye_Calibration_result.push_back(leftArm["translation"]["y"].as<double>());
    cfg.left_arm_eye_Calibration_result.push_back(leftArm["translation"]["z"].as<double>());
    cfg.left_arm_eye_Calibration_result.push_back(leftArm["euler_degree"]["yaw"].as<double>());
    cfg.left_arm_eye_Calibration_result.push_back(leftArm["euler_degree"]["pitch"].as<double>());
    cfg.left_arm_eye_Calibration_result.push_back(leftArm["euler_degree"]["roll"].as<double>());
    cfg.left_arm_eye_Calibration_result[3] *= d2r; // 转化为弧度
    cfg.left_arm_eye_Calibration_result[4] *= d2r;
    cfg.left_arm_eye_Calibration_result[5] *= d2r;

    // 解析右臂手眼标定数据
    YAML::Node rightArm = root2["Eye2ArmRight"];
    cfg.right_arm_eye_Calibration_result.push_back(rightArm["translation"]["x"].as<double>());
    cfg.right_arm_eye_Calibration_result.push_back(rightArm["translation"]["y"].as<double>());
    cfg.right_arm_eye_Calibration_result.push_back(rightArm["translation"]["z"].as<double>());
    cfg.right_arm_eye_Calibration_result.push_back(rightArm["euler_degree"]["yaw"].as<double>());
    cfg.right_arm_eye_Calibration_result.push_back(rightArm["euler_degree"]["pitch"].as<double>());
    cfg.right_arm_eye_Calibration_result.push_back(rightArm["euler_degree"]["roll"].as<double>());
    cfg.right_arm_eye_Calibration_result[3] *= d2r; // 转化为弧度
    cfg.right_arm_eye_Calibration_result[4] *= d2r;
    cfg.right_arm_eye_Calibration_result[5] *= d2r;

    return cfg;
  }();
}
