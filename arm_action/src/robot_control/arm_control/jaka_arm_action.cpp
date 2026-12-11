#include <Eigen/Geometry>
#include <chrono>
#include <iomanip>
#include <thread>

#include "../../SignalHandler.h"
#include "../../global_config/global_config.h"
#include "jaka_arm_action.h"

JakaRobot::JakaRobot()
{
  /*LOG_INFO("开始连接jaka机器人");
  auto robot_ip = GlobalConfig::config.robot_ip;
  ret_ = robot_.login_in(robot_ip);
  ASSERT_TRUE_OR_EXIT(ret_ == ERR_SUCC, "login");

  char version[128];
  robot_.get_sdk_version(version);
  LOG_INFO("成功连接机器人，版本号: {}", version);
  break;*/
}

JakaRobot::~JakaRobot() {}

void JakaRobot::init()
{
  /*if (GlobalConfig::config.is_debug == 0)
  {
    ret_ = robot_.clear_error();
    ret_ = robot_.disable_robot();
    robot_.power_off();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    ret_ = robot_.power_on();
    ASSERT_TRUE_OR_EXIT(ret_ == ERR_SUCC, "power on");
    check_error(robot_, true);

    ret_ = robot_.enable_robot();
    if (ret_ != ERR_SUCC)
    {
      LOG_INFO("使能失败! ret = {}", ret_);
    }
    check_state(robot_);

    RobotState state;
    ret_ = robot_.get_robot_state(&state);
    if (!state.servoEnabled)
    {
      ErrorCode code;
      robot_.get_last_error(&code);
      LOG_INFO("机器人错误! error code = {}, msg = {}", code.code, code.message);
      robot_.power_off();
      exit(1);
    }

    int ret_lr[2];
    ret_ = robot_.clear_error();
    ret_lr[0] = robot_.set_collision_level(JAKA_LEFT, GlobalConfig::config.set_collision_level);
    ret_lr[1] = robot_.set_collision_level(JAKA_RIGHT, GlobalConfig::config.set_collision_level);
    if (ret_lr[0] == ERR_SUCC && ret_lr[1] == ERR_SUCC)
    {
      LOG_INFO("设置碰撞级别成功");
    }
    else
    {
      LOG_INFO("设置碰撞级别失败");
    }

    int col_lev_left;
    int col_lev_right;
    robot_.get_collision_level(JAKA_LEFT, &col_lev_left);
    robot_.get_collision_level(JAKA_RIGHT, &col_lev_right);
    LOG_INFO("左臂碰撞级别: {}", col_lev_left);
    LOG_INFO("右臂碰撞级别: {}", col_lev_right);

    double rpy_G[3] = {0 * d2r, 100 * d2r, 0 * d2r}; // 初始化重力参数
    set_gravity(rpy_G); // 设置重力参数
    init_ftsensor(); // 初始化力矩传感器
  }*/
}

// 设置重力参数
void JakaRobot::set_gravity(double rpy[3])
{ // input rpy (rad)
  (void)rpy;
  /*double rpy_G1[3];
  ArmErr = robot_.set_gravity_direction(rpy);
  robot_.get_gravity_direction(rpy_G1);
  if (ArmErr == ERR_SUCC)
  {
    LOG_INFO("set_gravity_direction : {}, {}, {}", rpy_G1[0] * r2d, rpy_G1[1] * r2d, rpy_G1[2] * r2d);
  }
  else
  {
    LOG_INFO("set_gravity_direction error");
  }*/
}

// 初始化力矩传感器
void JakaRobot::init_ftsensor()
{
  /*robot_.robot_zero_ftsensor(JAKA_LEFT, 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  robot_.robot_zero_ftsensor(JAKA_RIGHT, 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  LOG_INFO("力矩传感器初始化完成");*/
}

// 清错
void JakaRobot::action_clear_error()
{
  /*ret_ = robot_.power_on();
  ASSERT_TRUE_OR_EXIT(ret_ == ERR_SUCC, "power on");
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  check_error(robot_, true);

  ret_ = robot_.enable_robot();
  if (ret_ != ERR_SUCC)
  {
    LOG_INFO("使能失败! ret = {}", ret_);
  }
  check_state(robot_);

  JointValue jstep_pos[2]{{0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0}};
  for (int i = 0; i < 1; i++)
  {
    MoveMode moveop[2] = {INCR, INCR};
    double vel[2] = {1, 1};
    double acc[2] = {1, 1};
    double tol[2] = {0, 0};
    double id[2] = {0, 0};
    ret_ = robot_.robot_run_multi_movj(-1, moveop, ABS, jstep_pos, vel, acc); // 相对运动
    if (ret_ != 0) LOG_INFO("多次moveJ运动失败! ret = {}", ret_);
  }

  int level[2] = {};
  ret_ = robot_.get_collision_level(JAKA_LEFT, level);
  ret_ = robot_.get_collision_level(JAKA_RIGHT, level + 1);
  if (ret_ == ERR_SUCC) LOG_INFO("获取碰撞级别成功, level: {}, {}", level[0], level[1]);

  ret_ = robot_.set_collision_level(JAKA_LEFT, GlobalConfig::config.set_collision_level);
  if (ret_ == ERR_SUCC) LOG_INFO("设置碰撞级别成功");
  ret_ = robot_.set_collision_level(JAKA_RIGHT,GlobalConfig::config.set_collision_level);
  if (ret_ == ERR_SUCC) LOG_INFO("设置碰撞级别成功");

  while (!SignalHandler::stopFlag)
  {
    std::this_thread::sleep_for(std::chrono::seconds(2));
    int error[2] = {-1, -1};
    ret_ = robot_.robot_is_in_error(error);
    if (ret_ == ERR_SUCC)
    {
      LOG_INFO("机器人有错误 {} {}", error[0] ? "true" : "false", error[1] ? "true" : "false");
    }
    ErrorCode code;
    ret_ = robot_.get_last_error(&code);
    if (code.code != 0)
    {
      LOG_INFO("错误码 = {}, {}", code.code, code.message);
      std::this_thread::sleep_for(std::chrono::seconds(1));
      robot_.clear_error();
    }
    else
    {
      LOG_INFO("no error!!!");
      break;
    }
  }*/
}

// 拖动
void JakaRobot::action_enter_drag_mode()
{
  /*ret_ = robot_.power_on();
  ASSERT_TRUE_OR_EXIT(ret_ == ERR_SUCC, "power on");
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  check_error(robot_, true);

  ret_ = robot_.enable_robot();
  if (ret_ != ERR_SUCC)
  {
    LOG_INFO("使能失败! ret = {}", ret_);
  }
  check_state(robot_);*/
}

int JakaRobot::action_single_moveJ(std::vector<std::vector<double>> &target_pos, 
                                   double velocity_input[2], double acceleration_input[2])
{
  (void)target_pos;
  (void)velocity_input;
  (void)acceleration_input;
  return 0;
  /*if (GlobalConfig::config.is_debug == 1) return 0;

  std::vector<double> left_arm_safe_joint = target_pos[0];
  std::vector<double> right_arm_safe_joint = target_pos[1];

  timespec cur_time;
  clock_gettime(CLOCK_REALTIME, &cur_time);
  robot_.edg_recv(&cur_time);

  std::array<JointValue, 2> jpos;
  CartesianPose cpos[2];
  robot_.edg_get_stat(0, &jpos[0], &cpos[0]);
  robot_.edg_get_stat(1, &jpos[1], &cpos[1]);

  std::vector<std::array<JointValue, 2>> movej_joint_pos;
  JointValue jstep_pos[2];
  for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i)
  {
    jstep_pos[0].jVal[i] = left_arm_safe_joint[i];
    jstep_pos[1].jVal[i] = right_arm_safe_joint[i];
  }
  std::array<JointValue, 2> jstep_pos_array;
  jstep_pos_array[0] = jstep_pos[0];
  jstep_pos_array[1] = jstep_pos[1];
  movej_joint_pos.push_back(jstep_pos_array);

  for (u_int i = 0; i < movej_joint_pos.size(); i++)
  {
    MoveMode moveop[2] = {ABS, ABS};

    double tol[2] = {0, 0};
    double id[2] = {0, 0};
    JointValue movej_joint_pos_array[2] = {movej_joint_pos[i][0],
                                           movej_joint_pos[i][1]};
    ret_ = robot_.robot_run_multi_movj(-1, moveop, FALSE, movej_joint_pos_array,
                                       velocity_input,
                                       acceleration_input); // 相对运动
    LOG_INFO("movej_joint_pos_array: {}, {}, {}, {}",
             movej_joint_pos_array[0].jVal[0], 
             movej_joint_pos_array[0].jVal[1],
             movej_joint_pos_array[1].jVal[0],
             movej_joint_pos_array[1].jVal[1]);
  }

  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    while (!SignalHandler::stopFlag)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if (check_inpos(robot_)) break;
    }
  }
  return 0;*/
}

int JakaRobot::action_pushstack()
{
  return 0;
  /*action_safe_position_();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  std::vector<std::vector<double>> boxcenter_pos_BaseArm = getTargetPoseByBoxId(curbox_id[0]); //获取合箱子的中心点位
  std::vector<std::vector<double>> boxcenter_pos_BaseArm;
  std::vector<double> left_pushstack_target_teach_pos;
  std::vector<double> right_pushstack_target_teach_pos;

  left_pushstack_target_teach_pos = GlobalConfig::config.left_pushstack_target_teach_pos;
  right_pushstack_target_teach_pos = GlobalConfig::config.right_pushstack_target_teach_pos;

  boxcenter_pos_BaseArm.push_back(left_pushstack_target_teach_pos);
  boxcenter_pos_BaseArm.push_back(right_pushstack_target_teach_pos);
  moveAdjustPose adjust_Pos = calc_move_adjust_pose(boxcenter_pos_BaseArm, push_offset);
  //计算调整箱子的手臂点位 
  JointValue joint_pos[2]; 
  CartesianPose Arm_PushReadyPos[2]; 
  CartesianPose Arm_PushPos[2];

  Arm_PushReadyPos[0].tran = adjust_Pos.pos3[0].tran;
  Arm_PushReadyPos[0].rpy = adjust_Pos.pos3[0].rpy;
  Arm_PushReadyPos[1].tran = adjust_Pos.pos3[1].tran;
  Arm_PushReadyPos[1].rpy = adjust_Pos.pos3[1].rpy;

  Arm_PushPos[0].tran = adjust_Pos.pos4[0].tran;
  Arm_PushPos[0].rpy = adjust_Pos.pos4[0].rpy;
  Arm_PushPos[1].tran = adjust_Pos.pos4[1].tran;
  Arm_PushPos[1].rpy = adjust_Pos.pos4[1].rpy;

  std::vector<double> left_arm_safe_joint =
  GlobalConfig::config.left_arm_safe_joint; std::vector<double>
  right_arm_safe_joint = GlobalConfig::config.right_arm_safe_joint;

  if (push_offset[4] < 0) 
  {
    joint_pos[0] = {-0.187221, -1.2657, -1.87743, -1.7908, -0.374809, -1.20318, 1.2973};
    // 左手合 safe位
    joint_pos[1] = {0.0427606, -0.783391, 1.37712, -1.93578, -4.02225, -1.18607, -2.45875};
    // 右手需示教 
    joint_pos[0] = {left_arm_safe_joint[0], left_arm_safe_joint[1], left_arm_safe_joint[2], 
                    left_arm_safe_joint[3], left_arm_safe_joint[4], left_arm_safe_joint[5], 
                    left_arm_safe_joint[6]};  
    // 左手合 safe位
    joint_pos[1] = {0.0427606, -0.783391, 1.37712, -1.93578, -4.02225, -1.18607, -2.45875};
  } 
  else if (push_offset[4] > 0) 
  {
    joint_pos[0] = {0.110706, -1.10172,-1.78498,-1.82015,0.865579,-1.47091,2.84724};  
    // 左手需示教
    joint_pos[1] = {0.210853,-1.19969,1.70985,-1.94391,-2.78289,-1.08621,-1.4948};
    // 右手 safe位 
    joint_pos[0] = {0.110706, -1.10172, -1.78498, -1.82015, 0.865579, -1.47091, 2.84724};
    // 左手需示教 
    joint_pos[1] = {right_arm_safe_joint[0], right_arm_safe_joint[1], right_arm_safe_joint[2], 
                    right_arm_safe_joint[3], right_arm_safe_joint[4], right_arm_safe_joint[5], 
                    right_arm_safe_joint[6]};
  }

  MoveMode moveop[2] = {ABS, ABS};
  ArmErr = robot_.robot_run_multi_movj(-1, moveop, 1, joint_pos, VelocityJ, AccelerationJ);  
  
  // 合箱子准备 
  ArmPose arm_pose[2];
  arm_pose[0].joints = joint_pos[0];
  arm_pose[1].joints = joint_pos[1];
  if (GlobalConfig::config.is_debug == 0) 
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 0);
    if (Arm_state == 1) 
    {
      LOG_INFO("预准备点运行成功");
    } 
    else 
    {
      LOG_INFO("预准备点运行失败");
      return -1;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  double VelocityL1[2] = {VelocityL[0] * 1.5, VelocityL[1] * 1.5};
  double AccelerationL1[2] = {AccelerationL[0] * 1.5, AccelerationL[1] * 1.5}; 
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, Arm_PushReadyPos, VelocityL1, AccelerationL1);
  
  // 合箱子准备
  arm_pose[0].cartesian = Arm_PushReadyPos[0];
  arm_pose[1].cartesian = Arm_PushReadyPos[1];
  if (GlobalConfig::config.is_debug == 0) 
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1) 
    {
      LOG_INFO("push点运行成功");
    } 
    else 
    {
      LOG_INFO("push点运行失败");
      return -1;
    }
  }

  if (GlobalConfig::config.armMotionMode == 1) // 示教模式
  {
    LOG_INFO("请开始合箱子动作示教,等待....");
    return 0;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, Arm_PushPos, VelocityL, AccelerationL);
  
  // 合箱子 
  arm_pose[0].cartesian = Arm_PushPos[0]; 
  arm_pose[1].cartesian = Arm_PushPos[1]; 
  if(GlobalConfig::config.is_debug == 0) 
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1) 
    {
      LOG_INFO("push点2运行成功");
    } 
    else 
    {
      LOG_INFO("push点2运行失败");
      return -1;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  ArmErr = robot_.robot_run_multi_movj(-1, moveop, 1, joint_pos, VelocityJ, AccelerationJ);  
  
  // 回收至准备 
  arm_pose[0].joints = joint_pos[0]; 
  arm_pose[1].joints = joint_pos[1]; 
  if(GlobalConfig::config.is_debug == 0) 
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 0);
    if (Arm_state) 
    {
      LOG_INFO("收回至准备点运行成功");
    } 
    else 
    {
      LOG_INFO("收回至准备点运行失败");
      return -1;
    }
  }
  return 0;*/
}

int JakaRobot::action_unstack(std::array<double, 3> BoxSize, double velocity_input[2], 
                              std::vector<int> &box_id)
{
  (void)BoxSize;
  (void)velocity_input;
  (void)box_id;
  return 0;
  /*double offset_theta = GlobalConfig::config.theta; // 根据当前箱子状态-> 计算推或移的点位
  std::vector<double> push_offset{0, 0};
  push_offset.push_back(offset_theta);

  std::vector<std::vector<double>> boxcenter_pos_BaseArm;
  if (GlobalConfig::config.armMotionMode == 0)
  {
    boxcenter_pos_BaseArm = getTargetPoseByBoxId(box_id[0]); // 获取拆垛箱子中心点位
  }
  else if (GlobalConfig::config.armMotionMode == 1) // 示教模式
  {
    boxcenter_pos_BaseArm.push_back(
        {GlobalConfig::config.self_left_grasp_pose_vision[0],
         GlobalConfig::config.self_left_grasp_pose_vision[1],
         GlobalConfig::config.self_left_grasp_pose_vision[2],
         GlobalConfig::config.self_left_grasp_pose_vision[3],
         GlobalConfig::config.self_left_grasp_pose_vision[4],
         GlobalConfig::config.self_left_grasp_pose_vision[5]});
    boxcenter_pos_BaseArm.push_back(
        {GlobalConfig::config.self_right_grasp_pose_vision[0],
         GlobalConfig::config.self_right_grasp_pose_vision[1],
         GlobalConfig::config.self_right_grasp_pose_vision[2],
         GlobalConfig::config.self_right_grasp_pose_vision[3],
         GlobalConfig::config.self_right_grasp_pose_vision[4],
         GlobalConfig::config.self_right_grasp_pose_vision[5]});
  }
  print_vector(push_offset);
  moveAdjustPose adjust_Pos = calc_move_adjust_pose(boxcenter_pos_BaseArm, push_offset);

  CartesianPose Arm_PushReadyPos[2];
  CartesianPose Arm_PushPos[2];
  CartesianPose Arm_testPos[2];
  MoveMode moveop[2] = {ABS, ABS};
  Arm_PushReadyPos[0].tran = adjust_Pos.pos1[0].tran;
  Arm_PushReadyPos[0].rpy = adjust_Pos.pos1[0].rpy;
  Arm_PushReadyPos[1].tran = adjust_Pos.pos1[1].tran;
  Arm_PushReadyPos[1].rpy = adjust_Pos.pos1[1].rpy;

  Arm_PushPos[0].tran = adjust_Pos.pos2[0].tran;
  Arm_PushPos[0].rpy = adjust_Pos.pos2[0].rpy;
  Arm_PushPos[1].tran = adjust_Pos.pos2[1].tran;
  Arm_PushPos[1].rpy = adjust_Pos.pos2[1].rpy;

  std::vector<double> safe_pose_cartsian = GlobalConfig::config.right_arm_safe_cartesian;
  Arm_PushReadyPos[1].tran = {safe_pose_cartsian[0], safe_pose_cartsian[1],
                              safe_pose_cartsian[2]};
  Arm_PushReadyPos[1].rpy = {safe_pose_cartsian[3], safe_pose_cartsian[4],
                             safe_pose_cartsian[5]};
  Arm_PushPos[1].tran = Arm_PushReadyPos[1].tran;
  Arm_PushPos[1].rpy = Arm_PushReadyPos[1].rpy;

  {
    std::ostringstream _oss;
    _oss << "Arm_PushReadyPos[0]" << Arm_PushReadyPos[0].tran << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_PushReadyPos[0]" << Arm_PushReadyPos[0].rpy << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_PushReadyPos[1]" << Arm_PushReadyPos[1].tran << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_PushReadyPos[1]" << Arm_PushReadyPos[1].rpy << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  {
    std::ostringstream _oss;
    _oss << "Arm_PushPos[0]" << Arm_PushPos[0].tran << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_PushPos[0]" << Arm_PushPos[0].rpy << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_PushPos[1]" << Arm_PushPos[1].tran << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_PushPos[1]" << Arm_PushPos[1].rpy << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  double VelocityL[2] = {velocity_input[1], velocity_input[1]};
  double AccelerationL[2] = {velocity_input[1] * 2, velocity_input[1] * 2};
  double VelocityJ[2] = {velocity_input[0], velocity_input[0]};
  double AccelerationJ[2] = {velocity_input[0] * 2, velocity_input[0] * 2};

  std::vector<double> right_arm_safe_joint = GlobalConfig::config.right_arm_safe_joint;
  JointValue joint_pos[2] = {
      {0.110706, -1.10172, -1.78498, -1.82015, 0.865579, -1.47091, 2.84724},
      {// 第二组从vector中提取
       right_arm_safe_joint[0], right_arm_safe_joint[1],
       right_arm_safe_joint[2], right_arm_safe_joint[3],
       right_arm_safe_joint[4], right_arm_safe_joint[5],
       right_arm_safe_joint[6]}};
  ArmErr = robot_.robot_run_multi_movj(-1, moveop, 1, joint_pos, VelocityJ,
                                       AccelerationJ); // 拆跺准备
  
  ArmPose arm_pose[2];
  arm_pose[0].joints = joint_pos[0];
  arm_pose[1].joints = joint_pos[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 0);
    if (Arm_state == 1)
    {
      LOG_INFO("预准备点运行成功");
    }
    else
    {
      LOG_INFO("预准备点运行失败");
      return -1;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  double VelocityL1[2] = {VelocityL[0] * 1.5, VelocityL[1] * 1.5};
  double AccelerationL1[2] = {AccelerationL[0] * 1.5, AccelerationL[1] * 1.5};
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, Arm_PushReadyPos, VelocityL1, AccelerationL1); // 拆跺准备
  arm_pose[0].cartesian = Arm_PushReadyPos[0];
  arm_pose[1].cartesian = Arm_PushReadyPos[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("push点运行成功");
    }
    else
    {
      LOG_INFO("push点运行失败");
      return -1;
    }
  }
  if (GlobalConfig::config.armMotionMode == 1) ///示教模式
  {
    LOG_INFO("请开始拆箱子示教！等待....)");
    return 0;
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, Arm_PushPos, VelocityL, AccelerationL); // 拆跺
  arm_pose[0].cartesian = Arm_PushPos[0];
  arm_pose[1].cartesian = Arm_PushPos[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("push点2运行成功");
    }
    else
    {
      LOG_INFO("push点2运行失败");
      return -1;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  ArmErr = robot_.robot_run_multi_movj(-1, moveop, 1, joint_pos, VelocityJ, AccelerationJ); // 拆跺准备
  arm_pose[0].joints = joint_pos[0];
  arm_pose[1].joints = joint_pos[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 0);
    if (Arm_state)
    {
      LOG_INFO("收回至准备点运行成功");
    }
    else
    {
      LOG_INFO("收回至准备点运行失败");
      return -1;
    }
  }
  return 0;*/
}

int JakaRobot::action_stack(std::vector<std::vector<double>> &relative_pos, 
                            double velocity_input[2], double acceleration_input[2], 
                            double Waist_pitch_deg)
{
  (void)relative_pos;
  (void)velocity_input;
  (void)acceleration_input;
  (void)Waist_pitch_deg;
  return 0;
  /*ArmPose arm_pose[2]; // 读取当前手臂位置
  arm_pose[0] = get_arm_pose(robot_, JAKA_LEFT);
  arm_pose[1] = get_arm_pose(robot_, JAKA_RIGHT);
  {
    std::ostringstream _oss;
    _oss << "arm_pose[0]:" << arm_pose[0].cartesian << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "arm_pose[1]:" << arm_pose[1].cartesian << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  int boxid;
  {
    std::ostringstream _oss;
    _oss << "grasp_box_id_: " << grasp_box_id_ << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  std::vector<std::vector<double>> curbox = getTargetPoseByBoxId(grasp_box_id_);

  {
    std::ostringstream _oss;
    _oss << "curbox: " << curbox[0][0] << " " << curbox[0][1] << " "
         << curbox[0][2] << " " << curbox[0][3] << " " << curbox[0][4] << " "
         << curbox[0][5] << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "curbox: " << curbox[1][0] << " " << curbox[1][1] << " "
         << curbox[1][2] << " " << curbox[1][3] << " " << curbox[1][4] << " "
         << curbox[1][5] << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  std::vector<double> relative_pose1 = {40, 0, 400, 0, 0, 0};
  {
    std::ostringstream _oss;
    _oss << "relative_pose1" << relative_pose1 << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  ArmPose arm_relative_pose1[2];
  arm_relative_pose1[0] = calc_apply_relative_pose(arm_pose[0], relative_pose1);
  arm_relative_pose1[1] = calc_apply_relative_pose(arm_pose[1], relative_pose1);
  {
    std::ostringstream _oss;
    _oss << "arm_relative_pose1[0]" << arm_relative_pose1[0].cartesian << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "arm_relative_pose1[1]" << arm_relative_pose1[1].cartesian << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  double VelocityL[2] = {velocity_input[1], velocity_input[1]};
  double AccelerationL[2] = {acceleration_input[1], acceleration_input[1]};
  MoveMode moveop[2] = {ABS, ABS};
  CartesianPose arm_pose1[2] = {arm_relative_pose1[0].cartesian, arm_relative_pose1[1].cartesian};
  
  {
    std::ostringstream _oss;
    _oss << "arm_pose1[0]" << arm_pose1[0] << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "arm_pose1[1]" << arm_pose1[1] << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  LOG_INFO("moving to 抬升pos......");

  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, arm_pose1, VelocityL, AccelerationL); // 双臂抬升运动
  LOG_INFO("抬升位运行test...");
  if (ArmErr == ERR_SUCC)
  { // 准备位运行成功，跳转至下一步
    LOG_INFO("抬升位运行成功");
  }
  else
  {
    LOG_INFO("抬升位运行失败");
    return -1;
  }
  while (!SignalHandler::stopFlag)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (check_inpos(robot_))
    {
      LOG_INFO("目标点运行到位");
      break;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(3000));
  // 获取需要堆叠箱子的位置
  // 要获取夹抱的boxId

  nlohmann::json resultJson = {{"grasp_is_ok", 0}, {"can_put", 1}};

  LOG_INFO("堆叠2......发送: {}", resultJson.dump());
  RedisClient::getInstance().set("grasp_state_arm", resultJson.dump()); // 设置结果

  while (!SignalHandler::stopFlag)
  {
    LOG_INFO("waiting redis(grasp_state_arm)......等待boxId");
    // 检查是否有新的动作命令
    std::string command = RedisClient::getInstance().get("grasp_state_arm");

    if (!command.empty())
    {
      auto commandJson = nlohmann::json::parse(command);
      // 打印命令
      LOG_INFO("收到命令: {}", command);
      auto ans = commandJson["can_put"].get<int>();
      if (ans == 2)
      {
        boxid = commandJson["box_id"].get<int>();
        LOG_INFO("收到命令 box_id2: {}", boxid);
        break;
      }
      if (ans == -1)
      {
        LOG_ERROR("无法获取box_id2!!");
        return -1;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  std::vector<std::vector<double>> stack_box = getTargetPoseByBoxId(boxid);
  {
    std::ostringstream _oss;
    _oss << "stack_box0" << stack_box[0] << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "stack_box1" << stack_box[1] << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  // 计算需要堆叠箱子的位姿与夹抱箱子的位姿差
  std::vector<std::vector<double>> stack_box_relative_pose;
  stack_box_relative_pose.push_back(Tr2PosVector(PosVector2Tr(stack_box[0]) * PosVector2Tr(relative_pos[0])));
  stack_box_relative_pose.push_back(Tr2PosVector(PosVector2Tr(stack_box[1]) * PosVector2Tr(relative_pos[1])));

  {
    std::ostringstream _oss;
    _oss << "shijiao xiangduiguanxi0 " << relative_pos[0] << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "shijiao xiangduiguanxi1 " << relative_pos[1] << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  {
    std::ostringstream _oss;
    _oss << "stack_box_relative_pose[0]" << stack_box_relative_pose[0] << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "stack_box_relative_pose[1]" << stack_box_relative_pose[1] << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "curbox: " << curbox[0][0] << " " << curbox[0][1] << " "
         << curbox[0][2] << " " << curbox[0][3] << " " << curbox[0][4] << " "
         << curbox[0][5] << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "curbox: " << curbox[1][0] << " " << curbox[1][1] << " "
         << curbox[1][2] << " " << curbox[1][3] << " " << curbox[1][4] << " "
         << curbox[1][5] << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  std::vector<double> curbox0 = {curbox[0][0], curbox[0][1], curbox[0][2],
                                 curbox[0][3], curbox[0][4], curbox[0][5]};
  std::vector<double> curbox1 = {curbox[1][0], curbox[1][1], curbox[1][2],
                                 curbox[1][3], curbox[1][4], curbox[1][5]};
  Eigen::Matrix4d Delta_box_left = calc_relative_pose(curbox[0], stack_box_relative_pose[0]);
  Eigen::Matrix4d Delta_box_right = calc_relative_pose(curbox[1], stack_box_relative_pose[1]);

  {
    std::ostringstream _oss;
    _oss << "Delta_box_left" << Delta_box_left << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Delta_box_right" << Delta_box_right << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  //计算手臂需要运动的位置
  {
    std::ostringstream _oss;
    _oss << "arm_pose[0]" << arm_pose[0].cartesian << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "arm_pose[1]" << arm_pose[1].cartesian << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  Eigen::Matrix4d Tr_armpose_left = Pos2Tr(arm_pose[0].cartesian);
  Tr_armpose_left = Pos2Tr(arm_pose[0].cartesian) * Delta_box_left;
  Eigen::Matrix4d Tr_armpose_right = Pos2Tr(arm_pose[1].cartesian);
  Tr_armpose_right = Pos2Tr(arm_pose[1].cartesian) * Delta_box_right;
  {
    std::ostringstream _oss;
    _oss << "Tr_armpose_left" << Tr_armpose_left << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Tr_armpose_right" << Tr_armpose_right << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }

  CartesianPose Arm_move_pose[2] = {Tr2Pos(Tr_armpose_left),
                                    Tr2Pos(Tr_armpose_right)};
  {
    std::ostringstream _oss;
    _oss << "Arm_move_pose" << Arm_move_pose[0].tran << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_move_pose" << Arm_move_pose[0].rpy << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_move_pose" << Arm_move_pose[1].tran << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  {
    std::ostringstream _oss;
    _oss << "Arm_move_pose" << Arm_move_pose[1].rpy << "\n"
         << '\n';
    LOG_DEBUG("{}", _oss.str());
  }
  std::pair<std::array<double, 6>, std::array<double, 6>> target_box_pos;
  std::copy(stack_box_relative_pose[0].begin(),
            stack_box_relative_pose[0].end(), target_box_pos.first.begin());
  std::copy(stack_box_relative_pose[1].begin(),
            stack_box_relative_pose[1].end(), target_box_pos.second.begin());
  return 0;*/
}

int JakaRobot::action_grasp(std::pair<std::array<double, 6>, std::array<double, 6>> target_pos, 
                            std::array<double, 3> BoxSize, double force_ratio_input, 
                            double velocity_input[2], double acceleration_input[2])
{
  (void)target_pos;
  (void)BoxSize;
  (void)force_ratio_input;
  (void)velocity_input;
  (void)acceleration_input;
  return 0;
  /*moveGripPose grip_pose = calc_move_grip_pose(target_pos); // 计算抓取过程点位
  if (GlobalConfig::config.is_debug == 1)
    return 0;

  // 设置力控坐标系接口
  robot_.robot_set_cst_ftframe(JAKA_LEFT, 1);
  robot_.robot_set_cst_ftframe(JAKA_RIGHT, 1);

  // 设置恒力柔顺参数接口
  // 给定初始值
  double force_ratio_init = (force_ratio_input > 0 && force_ratio_input < 100)
                                ? force_ratio_input
                                : 1;

  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 0, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 1, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 2, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 3, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 4, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 5, 0, 5, 0, 0);

  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 0, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 1, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 2, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 3, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 4, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 5, 0, 5, 0, 0);

  // 运动至准备位
  std::vector<double> left_arm_safe_joint = GlobalConfig::config.left_arm_safe_joint;
  std::vector<double> right_arm_safe_joint = GlobalConfig::config.right_arm_safe_joint;
  JointValue ArmRedeayPos[2];
  for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i)
  {
    ArmRedeayPos[0].jVal[i] = left_arm_safe_joint[i];
    ArmRedeayPos[1].jVal[i] = right_arm_safe_joint[i];
  }
  // 需要能到yaml中去
  // norm第一个是关节速度，第二个是笛卡尔速度
  // const double normVelocity[2] = {0.5, 100};
  // const double normAcceleration[2] = {1, 200};
  double normVelocityj[2] = {velocity_input[0], velocity_input[0]}; // 定义左右臂的关节速度和加速度
  double normAccelerationj[2] = {acceleration_input[0], acceleration_input[0]};
  double VelocityL[2] = {velocity_input[1], velocity_input[1]}; // 定义左右臂的笛卡尔速度和加速度
  double AccelerationL[2] = {acceleration_input[1], acceleration_input[1]};
  ArmPose arm_pose[2];
  MoveMode moveop[2] = {ABS, ABS};
  ArmErr = robot_.robot_run_multi_movj(-1, moveop, 1, ArmRedeayPos, normVelocityj, normAccelerationj);

  arm_pose[0].joints = ArmRedeayPos[0];
  arm_pose[1].joints = ArmRedeayPos[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 0);
    if (Arm_state == 1)
    {
      LOG_INFO("准备点运行成功");
    }
    else
    {
      LOG_INFO("准备点运行失败");
      return -1;
    }
  }

  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos4, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos4, "P4点");
  arm_pose[0].cartesian = grip_pose.pos4[0];
  arm_pose[1].cartesian = grip_pose.pos4[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P4点位运行成功");
    }
    else
    {
      LOG_INFO("P4点位运行失败");
      return -1;
    }
  }

  if (GlobalConfig::config.is_grip_p2_stop)
  {
    LOG_INFO("P4 stop!!  and return");
    return 0;
  }

  // 运动至P3
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos3, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos3, "P3点");
  arm_pose[0].cartesian = grip_pose.pos3[0];
  arm_pose[1].cartesian = grip_pose.pos3[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P3点位运行成功");
    }
    else
    {
      LOG_INFO("P3点位运行失败");
      return -1;
    }
  }

  if (GlobalConfig::config.armMotionMode == 1) // 示教模式
  {
    LOG_INFO("请开始抓取箱子示教！等待....");
    return 0;
  }

  // 运动至P2
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos2, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos2, "P2点");
  arm_pose[0].cartesian = grip_pose.pos2[0];
  arm_pose[1].cartesian = grip_pose.pos2[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P2点位运行成功");
    }
    else
    {
      LOG_INFO("P2点位运行失败");
      return -1;
    }
  }

  VelocityL[0] /= 2;
  VelocityL[1] /= 2;

  AccelerationL[0] /= 2;
  AccelerationL[1] /= 2;

  // 运动至P5
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos5, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos5, "P5点");
  arm_pose[0].cartesian = grip_pose.pos5[0];
  arm_pose[1].cartesian = grip_pose.pos5[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P5点位运行成功");
    }
    else
    {
      LOG_INFO("P5点位运行失败");
      return -1;
    }
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  nlohmann::json resultJson = {{"grasp_is_ok", 1}};

  LOG_INFO("grasp_is_ok: {}", resultJson.dump());
  RedisClient::getInstance().set("grasp_state_arm", resultJson.dump()); // 设置结果

  int grasp_is_continue = 0;
  while (!SignalHandler::stopFlag)
  {
    LOG_INFO("waiting redis(grasp_state_arm)......");
    // 检查是否有新的动作命令
    std::string command = RedisClient::getInstance().get("grasp_state_arm");
    if (!command.empty())
    {
      auto commandJson = nlohmann::json::parse(command);
      LOG_INFO("收到命令: {}", command);
      grasp_is_continue = commandJson["grasp_is_ok"].get<int>();
      if (grasp_is_continue == 2)
      {
        LOG_INFO("grasp is continue!!");
        break;
      }
      if (grasp_is_continue == 0)
      {
        LOG_ERROR("grasp is stop!!");
        return -1;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // 运动至P5
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos5, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos5, "P5点");
  arm_pose[0].cartesian = grip_pose.pos5[0];
  arm_pose[1].cartesian = grip_pose.pos5[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P5点位运行成功");
    }
    else
    {
      LOG_INFO("P5点位运行失败");
      return -1;
    }
  }

  // 运动至P6
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos6, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos6, "P6点");
  arm_pose[0].cartesian = grip_pose.pos6[0];
  arm_pose[1].cartesian = grip_pose.pos6[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P6点位运行成功");
    }
    else
    {
      LOG_INFO("P6点位运行失败");
      return -1;
    }
  }
  return 0;*/
}

int JakaRobot::action_shovel(std::pair<std::array<double, 6>, std::array<double, 6>> target_pos, 
                             std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                             double force_ratio_input, double velocity_input[2], 
                             double acceleration_input[2])
{
  (void)target_pos;
  (void)BoxSize;
  (void)teachBoxSize;
  (void)force_ratio_input;
  (void)velocity_input;
  (void)acceleration_input;
  return 0;
  /*moveGripPose grip_pose = calc_move_grip_pose(target_pos);
  // 设置力控坐标系接口
  robot_.robot_set_cst_ftframe(JAKA_LEFT, 1);
  robot_.robot_set_cst_ftframe(JAKA_RIGHT, 1);

  // 设置恒力柔顺参数接口
  // 给定初始值
  double force_ratio_init = (force_ratio_input > 0 && force_ratio_input < 100)
                                ? force_ratio_input
                                : 1;

  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 0, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 1, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 2, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 3, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 4, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_LEFT, 5, 0, 5, 0, 0);

  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 0, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 1, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 2, 1, 10, force_ratio_init, 2.0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 3, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 4, 0, 5, 0, 0);
  robot_.robot_set_cst_ftconfig(JAKA_RIGHT, 5, 0, 5, 0, 0);

  // 运动至准备位
  std::vector<double> left_arm_safe_joint = GlobalConfig::config.left_arm_safe_joint;
  std::vector<double> right_arm_safe_joint = GlobalConfig::config.right_arm_safe_joint;
  JointValue ArmRedeayPos[2];
  for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i)
  {
    ArmRedeayPos[0].jVal[i] = left_arm_safe_joint[i];
    ArmRedeayPos[1].jVal[i] = right_arm_safe_joint[i];
  }
  // 需要能到yaml中去
  // norm 第一个是关节速度，第二个是笛卡尔速度

  double normVelocityj[2] = {velocity_input[0], velocity_input[0]}; // 定义左右臂的关节速度和加速度
  double normAccelerationj[2] = {acceleration_input[0], acceleration_input[0]};
  double VelocityL[2] = {velocity_input[1], velocity_input[1]}; // 定义左右臂的笛卡尔速度和加速度
  double AccelerationL[2] = {acceleration_input[1], acceleration_input[1]};

  ArmPose arm_pose[2];
  MoveMode moveop[2] = {ABS, ABS};
  ArmErr = robot_.robot_run_multi_movj(-1, moveop, 1, ArmRedeayPos, normVelocityj, normAccelerationj);

  arm_pose[0].joints = ArmRedeayPos[0];
  arm_pose[1].joints = ArmRedeayPos[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 0);
    if (Arm_state == 1)
    {
      LOG_INFO("准备点运行成功");
    }
    else
    {
      LOG_INFO("准备点运行失败");
      return -1;
    }
  }

  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos4, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos4, "P4点");
  arm_pose[0].cartesian = grip_pose.pos4[0];
  arm_pose[1].cartesian = grip_pose.pos4[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P4点位运行成功");
    }
    else
    {
      LOG_INFO("P4点位运行失败");
      return -1;
    }
  }
  if (GlobalConfig::config.is_grip_p2_stop)
  {
    LOG_INFO("P4 stop!!  and return");
    return 0;
  }

  // 运动至P3
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos3, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos3, "P3点");
  arm_pose[0].cartesian = grip_pose.pos3[0];
  arm_pose[1].cartesian = grip_pose.pos3[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P3点位运行成功");
    }
    else
    {
      LOG_INFO("P3点位运行失败");
      return -1;
    }
  }

  if (GlobalConfig::config.armMotionMode == 1) // 示教模式
  {
    LOG_INFO("请开始抓取箱子示教！等待....");
    return 0;
  }

  // 运动至P2
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos2, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos2, "P2点");
  arm_pose[0].cartesian = grip_pose.pos2[0];
  arm_pose[1].cartesian = grip_pose.pos2[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P2点位运行成功");
    }
    else
    {
      LOG_INFO("P2点位运行失败");
      return -1;
    }
  }

  VelocityL[0] /= 2;
  VelocityL[1] /= 2;

  AccelerationL[0] /= 2;
  AccelerationL[1] /= 2;

  // 运动至P5
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos5, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos5, "P5点");
  arm_pose[0].cartesian = grip_pose.pos5[0];
  arm_pose[1].cartesian = grip_pose.pos5[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P5点位运行成功");
    }
    else
    {
      LOG_INFO("P5点位运行失败");
      return -1;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  nlohmann::json resultJson = {{"grasp_is_ok", 1}};

  LOG_INFO("grasp_is_ok: {}", resultJson.dump());
  RedisClient::getInstance().set("grasp_state_arm", resultJson.dump()); // 设置结果

  int grasp_is_continue = 0;
  while (!SignalHandler::stopFlag)
  {
    LOG_INFO("waiting redis(grasp_state_arm)......");
    // 检查是否有新的动作命令
    std::string command = RedisClient::getInstance().get("grasp_state_arm");
    if (!command.empty())
    {
      auto commandJson = nlohmann::json::parse(command);
      LOG_INFO("收到命令: {}", command);
      grasp_is_continue = commandJson["grasp_is_ok"].get<int>();
      if (grasp_is_continue == 2)
      {
        LOG_INFO("grasp is continue!!");
        break;
      }
      if (grasp_is_continue == 0)
      {
        LOG_ERROR("grasp is stop!!");
        return -1;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // 运动至P5
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos5, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos5, "P5点");
  arm_pose[0].cartesian = grip_pose.pos5[0];
  arm_pose[1].cartesian = grip_pose.pos5[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P5点位运行成功");
    }
    else
    {
      LOG_INFO("P5点位运行失败");
      return -1;
    }
  }

  // 运动至P6
  ArmErr = robot_.robot_run_multi_movl(-1, moveop, 1, grip_pose.pos6, VelocityL, AccelerationL);
  printPoseArray(grip_pose.pos6, "P6点");
  arm_pose[0].cartesian = grip_pose.pos6[0];
  arm_pose[1].cartesian = grip_pose.pos6[1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1)
    {
      LOG_INFO("P6点位运行成功");
    }
    else
    {
      LOG_INFO("P6点位运行失败");
      return -1;
    }
  }
  return 0;*/
}

int JakaRobot::action_adjust(std::vector<std::vector<double>> &current_boxpose2Camera, 
                             std::vector<std::vector<double>> &target_boxpose2Camera, 
                             std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize, 
                             double velocity_input[2], double acceleration_input[2])
{
  (void)current_boxpose2Camera;
  (void)target_boxpose2Camera;
  (void)BoxSize;
  (void)teachBoxSize;
  (void)velocity_input;
  (void)acceleration_input;
  return 0;
  /*double VelocityL[2] = {velocity_input[1], velocity_input[1]};// 定义左右臂的笛卡尔速度和加速度 
  double AccelerationL[2] = {acceleration_input[1], acceleration_input[1]}; 
  ArmPose arm_pose[2];
  MoveMode moveop1[2] = {ABS, ABS};
  ArmErr = robot_.robot_run_multi_movl(-1, moveop1, TRUE, adjustpos.pos3, VelocityL, AccelerationL); 
  arm_pose[0].cartesian = place_pose.pos2[0];
  arm_pose[1].cartesian = place_pose.pos2[1];
  if (GlobalConfig::config.is_debug == 0) 
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
    if (Arm_state == 1) 
    {
      LOG_INFO("调整姿态运行成功");
    } 
    else 
    {
      LOG_INFO("调整姿态运行失败");
      return -1;
    }
  }
  return 0;*/
}

int JakaRobot::action_place(std::pair<std::array<double, 6>, std::array<double, 6>> target_pos, 
                            double velocity_input[2], double acceleration_input[2], 
                            std::array<double, 3> BoxSize, std::array<double, 3> teachBoxSize)
{
  (void)target_pos;
  (void)velocity_input;
  (void)acceleration_input;
  (void)BoxSize;
  (void)teachBoxSize;
  return 0;
  // 进行判断当前位置与目标位置高度差，先提升至目标位置高度上方，再平面运动至目标位置上方（避障用）

  /*double VelocityL[2] = {velocity_input[1], velocity_input[1]}; // 定义左右臂的笛卡尔速度和加速度
  double AccelerationL[2] = {acceleration_input[1], acceleration_input[1]};
  ArmPose arm_pose[2];
  // 移动至 目标位置point2
  {
    MoveMode moveop1[2] = {ABS, ABS};
    ArmErr = robot_.robot_run_multi_movl(-1, moveop1, TRUE, place_pose.pos2, VelocityL, AccelerationL);
    arm_pose[0].cartesian = place_pose.pos2[0];
    arm_pose[1].cartesian = place_pose.pos2[1];
    if (GlobalConfig::config.is_debug == 0)
    {
      LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
      if (Arm_state == 1)
      {
        LOG_INFO("P2点位运行成功");
      }
      else
      {
        LOG_INFO("P2点位运行失败");
        return -1;
      }
    }
  }

  // 下落并开启力矩检测模式
  {
    MoveMode moveop1[2] = {ABS, ABS};
    ArmErr = robot_.robot_run_multi_movl(-1, moveop1, TRUE, place_pose.pos3,VelocityL, AccelerationL);
    arm_pose[0].cartesian = place_pose.pos3[0];
    arm_pose[1].cartesian = place_pose.pos3[1];
    if (GlobalConfig::config.is_debug == 0)
    {
      LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
      if (Arm_state == 1)
      {
        LOG_INFO("P3点位运行运行成功");
      }
      else
      {
        LOG_INFO("P3点位运行运行失败");
        return -1;
      }
    }
  }

  // 到位 松开手臂
  {
    MoveMode moveop1[2] = {ABS, ABS};
    ArmErr = robot_.robot_run_multi_movl(-1, moveop1, TRUE, place_pose.pos4, VelocityL, AccelerationL);

    arm_pose[0].cartesian = place_pose.pos4[0];
    arm_pose[1].cartesian = place_pose.pos4[1];
    if (GlobalConfig::config.is_debug == 0)
    {
      LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
      if (Arm_state == 1)
      {
        LOG_INFO("P4点位运行成功");
      }
      else
      {
        LOG_INFO("P4点位运行失败\n");
        return -1;
      }
    }
  }

  // 收回手臂
  {
    MoveMode moveop1[2] = {ABS, ABS};
    ArmErr = robot_.robot_run_multi_movl(-1, moveop1, TRUE, place_pose.pos5, VelocityL, AccelerationL);
    arm_pose[0].cartesian = place_pose.pos5[0];
    arm_pose[1].cartesian = place_pose.pos5[1];
    if (GlobalConfig::config.is_debug == 0)
    {
      LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      auto Arm_state = check_inpos_chc(robot_, arm_pose, 1);
      if (Arm_state == 1)
      {
        LOG_INFO("P5点位运行中\n");
      }
      else
      {
        LOG_INFO("P5点位运行失败\n");
        return -1;
      }
    }
  }
  LOG_INFO("放置完毕");
  return 0;*/
}

void JakaRobot::action_home_pose()
{
  /*timespec cur_time;
  clock_gettime(CLOCK_REALTIME, &cur_time);
  robot_.edg_recv(&cur_time);
  std::array<JointValue, 2> jpos;
  CartesianPose cpos[2];
  robot_.edg_get_stat(0, &jpos[0], &cpos[0]);
  robot_.edg_get_stat(1, &jpos[1], &cpos[1]);
  std::vector<std::array<JointValue, 2>> movej_joint_pos;
  JointValue jstep_pos[2];
  for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i)
  {
    jstep_pos[0].jVal[i] = left_arm_home_joint[i];
    jstep_pos[1].jVal[i] = right_arm_home_joint[i];
  }
  std::array<JointValue, 2> jstep_pos_array;
  jstep_pos_array[0] = jstep_pos[0];
  jstep_pos_array[1] = jstep_pos[1];
  movej_joint_pos.push_back(jstep_pos_array);

  for (u_int i = 0; i < movej_joint_pos.size(); i++)
  {
    MoveMode moveop[2] = {ABS, ABS};

    double vel[2] = {0.5, 0.5};
    double acc[2] = {0.5, 0.5};
    double tol[2] = {0, 0};
    double id[2] = {0, 0};
    JointValue movej_joint_pos_array[2] = {movej_joint_pos[i][0], movej_joint_pos[i][1]};
    ret_ = robot_.robot_run_multi_movj(-1, moveop, FALSE, movej_joint_pos_array, vel, acc); // 相对运动
    LOG_INFO(
        "movej_joint_pos_array: {}, {}, {}, {}",
        movej_joint_pos_array[0].jVal[0], movej_joint_pos_array[0].jVal[1],
        movej_joint_pos_array[1].jVal[0], movej_joint_pos_array[1].jVal[1]);
  }

  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    while (!SignalHandler::stopFlag)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if (check_inpos(robot_))
      {
        break;
      }
    }
  }*/
}

void JakaRobot::action_safe_pose()
{
  /*timespec cur_time;
  clock_gettime(CLOCK_REALTIME, &cur_time);

  robot_.edg_recv(&cur_time);
  std::array<JointValue, 2> jpos;
  CartesianPose cpos[2];
  robot_.edg_get_stat(0, &jpos[0], &cpos[0]);
  robot_.edg_get_stat(1, &jpos[1], &cpos[1]);

  std::vector<std::array<JointValue, 2>> movej_joint_pos;
  JointValue jstep_pos[2];
  for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i)
  {
    jstep_pos[0].jVal[i] = left_arm_safe_joint[i];
    jstep_pos[1].jVal[i] = right_arm_safe_joint[i];
  }
  std::array<JointValue, 2> jstep_pos_array;
  jstep_pos_array[0] = jstep_pos[0];
  jstep_pos_array[1] = jstep_pos[1];
  movej_joint_pos.push_back(jstep_pos_array);

  for (u_int i = 0; i < movej_joint_pos.size(); i++)
  {
    MoveMode moveop[2] = {ABS, ABS};

    double vel[2] = {0.5 * 3.4, 0.5 * 3.4};
    double acc[2] = {1 * 3.4, 1 * 3.4};
    [[maybe_unused]] double tol[2] = {0, 0};
    [[maybe_unused]] double id[2] = {0, 0};
    JointValue movej_joint_pos_array[2] = {movej_joint_pos[i][0], movej_joint_pos[i][1]};
    ret_ = robot_.robot_run_multi_movj(-1, moveop, FALSE, movej_joint_pos_array, vel, acc); // 相对运动
    LOG_INFO(
        "movej_joint_pos_array: {}, {}, {}, {}",
        movej_joint_pos_array[0].jVal[0], movej_joint_pos_array[0].jVal[1],
        movej_joint_pos_array[1].jVal[0], movej_joint_pos_array[1].jVal[1]);
  }
  ArmPose arm_pose[2];
  arm_pose[0].joints = movej_joint_pos[0][0];
  arm_pose[1].joints = movej_joint_pos[0][1];
  if (GlobalConfig::config.is_debug == 0)
  {
    LOG_INFO("等待机器人到达安全位置...(未连接机器人可能导致程序崩溃！)");
    while (!SignalHandler::stopFlag)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if (check_inpos_chc(robot_, arm_pose, 0))
      {
        break;
      }
    }
  }*/
}

ArmPose JakaRobot::get_jaka_arm_pose(JAKAZuRobot &robot, int arm_id)
{
  (void)robot;
  (void)arm_id;
  /*ArmPose result;
  timespec next;
  clock_gettime(CLOCK_REALTIME, &next);
  robot.edg_recv(&next);
  robot.edg_get_stat(arm_id, &result.joints, &result.cartesian);
  result.cartesian.rpy.rx *= d2r;
  result.cartesian.rpy.ry *= d2r;
  result.cartesian.rpy.rz *= d2r;
  return result;*/
}

bool JakaRobot::check_jointsEqual(const ArmPose &targetJoints, const ArmPose &actJoints, 
                                  int MoveMode, double threshold)
{
  (void)targetJoints;
  (void)actJoints;
  (void)MoveMode;
  (void)threshold;
  return true;
  /*double squared_diff = 0.0;
  bool result = false;
  if (MoveMode == 0)
  {
    for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i)
    {
      double diff = targetJoints.joints.jVal[i] - actJoints.joints.jVal[i];
      squared_diff += diff * diff;
    }
    double euclidean_dist = std::sqrt(squared_diff);
    result = (euclidean_dist <= threshold);
  }

  if (MoveMode == 1)
  {
    double diff_cartx =
        targetJoints.cartesian.tran.x - actJoints.cartesian.tran.x;
    double diff_carty =
        targetJoints.cartesian.tran.y - actJoints.cartesian.tran.y;
    double diff_cartz =
        targetJoints.cartesian.tran.z - actJoints.cartesian.tran.z;
    double diff_cartrx =
        targetJoints.cartesian.rpy.rx - actJoints.cartesian.rpy.rx;
    double diff_cartry =
        targetJoints.cartesian.rpy.ry - actJoints.cartesian.rpy.ry;
    double diff_cartrz =
        targetJoints.cartesian.rpy.rz - actJoints.cartesian.rpy.rz;

    double euclidean_distxyz =
        std::sqrt(diff_cartx * diff_cartx + diff_carty * diff_carty +
                  diff_cartz * diff_cartz);
    result = (euclidean_distxyz <= threshold * 300);

    double euclidean_distrpy =
        std::sqrt(diff_cartrx * diff_cartrx + diff_cartry * diff_cartry +
                  diff_cartrz * diff_cartrz);
    result = result && (euclidean_distrpy <= threshold * 300);
  }
  return result;*/
}

int JakaRobot::check_inpos_chc(JAKAZuRobot &robot, ArmPose arm_pose[2], int MoveMode)
{
  (void)robot;
  (void)arm_pose;
  (void)MoveMode;
  return 0;
  /*const double MOVING_THRESHOLD = 2e-2;
  const double INPOS_THRESHOLD = 3.0e-2;
  const int MAX_STABLE_CHECKS = 10;
  const int STUCK_CONSECUTIVE_COUNT = 2;
  std::vector<ArmPose> before_robot_pose(2);
  int count = 0;
  int consecutive_stuck_count = 0;
  while (!SignalHandler::stopFlag)
  {
    ArmPose actArmPose[2] = {get_jaka_arm_pose(robot, JAKA_LEFT),
                             get_jaka_arm_pose(robot, JAKA_RIGHT)};

    bool check1 = check_jointsEqual(arm_pose[0], actArmPose[0], MoveMode,
                                    INPOS_THRESHOLD);
    bool check2 = check_jointsEqual(arm_pose[1], actArmPose[1], MoveMode,
                                    INPOS_THRESHOLD);
    bool inpos[2] = {check1, check2};

    if (inpos[0] && inpos[1])
    {
      printf("Both robots are inpos\n");
      return 1;
    }

    if (count % MAX_STABLE_CHECKS == 0 ||
        count % (MAX_STABLE_CHECKS + 1) == 0)
    {
      if (count == 0)
      {
        before_robot_pose[0] = actArmPose[0];
        before_robot_pose[1] = actArmPose[1];
      }
      else
      {
        printf("检测未到位的机械臂是否卡住\n");

        bool is_stuck = true;
        if (!inpos[0])
        {
          is_stuck = is_stuck && check_jointsEqual(before_robot_pose[0],
                                                   actArmPose[0], MoveMode,
                                                   MOVING_THRESHOLD);
          before_robot_pose[0] = actArmPose[0];
        }
        if (!inpos[1])
        {
          is_stuck = is_stuck && check_jointsEqual(before_robot_pose[1],
                                                   actArmPose[1], MoveMode,
                                                   MOVING_THRESHOLD);
          before_robot_pose[1] = actArmPose[1];
        }

        if (is_stuck)
        {
          consecutive_stuck_count++;
          printf("Consecutive stuck count: %d\n", consecutive_stuck_count);
        }
        else
        {
          consecutive_stuck_count = 0;
        }

        if (consecutive_stuck_count >= STUCK_CONSECUTIVE_COUNT)
        {
          printf("Active robots are stuck for %d consecutive checks!\n",
                 STUCK_CONSECUTIVE_COUNT);
          printf("inpos state %d %d\n", inpos[0], inpos[1]);
          return 0;
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    count++;
  }
  return 0;*/
}

void TorqueMonitor::monitoringLoop()
{
  /*while (running_)
  {
    robot_.robot_get_ftsensor_stat(
        JAKA_LEFT, 1, &left_sensor_.status, &left_sensor_.errcode,
        left_sensor_.ft_org.data(), left_sensor_.ft_act.data());

    robot_.robot_get_ftsensor_stat(
        JAKA_RIGHT, 2, &right_sensor_.status, &right_sensor_.errcode,
        right_sensor_.ft_org.data(), right_sensor_.ft_act.data());

    processTorqueData(left_sensor_.ft_act[0]);
    processTorqueData(left_sensor_.ft_act[1]);
    processTorqueData(left_sensor_.ft_act[2]);
    processTorqueData(right_sensor_.ft_act[0]);
    processTorqueData(right_sensor_.ft_act[1]);
    processTorqueData(right_sensor_.ft_act[2]);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }*/
}

void TorqueMonitor::processTorqueData(double current_torque)
{
  (void)current_torque;
  /*std::lock_guard<std::mutex> lock(data_mutex_);

  torque_history_.push_back(current_torque);
  if (torque_history_.size() > window_size_)
  {
    torque_history_.pop_front();
  }

  if (torque_history_.size() >= 3)
  {
    double sum = 0.0;
    for (const auto &val : torque_history_)
    {
      sum += val;
    }
    double average = sum / torque_history_.size();
    LOG_INFO("average_torque:{}", average);
    if (current_torque > average * threshold_multiplier_)
    {
      onTorqueExceedThreshold(current_torque, average);
    }
  }*/
}

void TorqueMonitor::onTorqueExceedThreshold(double current_torque, double average)
{
  (void)current_torque;
  (void)average;
  /*LOG_INFO("警告: 力矩异常! 当前值: {}, 平均值: {}", current_torque, average);
  errno_t arm_err = robot_.motion_abort();
  if (arm_err == ERR_SUCC)
  {
    LOG_INFO("力矩已达到设置阈值，停止运动!");
  }
  else
  {
    LOG_INFO("停止运动失败!");
  }*/
}

void TorqueMonitor::start()
{
  /*if (!running_)
  {
    running_ = true;
    monitor_thread_ = std::thread(&TorqueMonitor::monitoringLoop, this);
  }*/
}

void TorqueMonitor::stop()
{
  /*running_ = false;
  if (monitor_thread_.joinable())
  {
    monitor_thread_.join();
  }*/
}

TorqueMonitor::TorqueStats TorqueMonitor::getTorqueStats() const
{
  /*td::lock_guard<std::mutex> lock(data_mutex_);
  TorqueStats stats{};

  if (!torque_history_.empty())
  {
    stats.current_value = torque_history_.back();
    double sum = 0.0;
    for (const auto &val : torque_history_)
    {
      sum += val;
    }
    stats.average = sum / torque_history_.size();
    stats.data_points = torque_history_.size();
  }
  return stats;*/
}

void TorqueMonitor::setThresholdMultiplier(double multiplier)
{
  (void)multiplier;
  // threshold_multiplier_ = multiplier;
}
