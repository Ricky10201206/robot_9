#pragma once

#include <iostream>
#include <nlohmann/json.hpp>
#include <string>

#include "logger.h"
#include "tianji_robot.h"

// 机械臂类型枚举
enum class RobotType 
{
  Unknown = 0, 
  Tianji = 1, 
  Jaka = 2
};

// 示教/位姿信息反馈
struct ExecuteDetail 
{
  std::vector<double> cur_left_flange_pose;
  std::vector<double> cur_right_flange_pose;
  std::vector<double> cur_left_joint_pose;
  std::vector<double> cur_right_joint_pose;
  std::vector<double> cur_left_vision_pose;
  std::vector<double> cur_right_vision_pose;
};

// 任务执行状态枚举
enum class ExecuteStatus 
{
  SUCCESS = 0,            // 成功
  FAILED = 1,             // 失败
  INVALID_PARAMS = 2,     // 无效参数
  INVALID_ACTION = 3,     // 无效动作
  RETRY = 4,              // 重试
  DISABLE = 5,            // 下使能
  DO_NOT_RETRY = 6,       // 不允许重试
  CANCELLED = 7           // 取消成功
};

// 执行结果
struct ExecuteResult 
{
  ExecuteStatus status;
  ExecuteDetail detail;
};

// Tianji机械臂动作枚举
enum class TianjiArmAction 
{
  UNDEFINED = 0,                // 未定义
  ZERO_POSE = 1,                // 零位
  SAFE_POSE = 2,                // 安全位
  CLOSE_POSE = 3,               // 收窄位
  PLACE = 4,                    // 放置
  CLAMP = 5,                    // 夹抱
  SWITCH_MODE = 6,              // 切换模式
  GET_CURRENT_POSE = 7,         // 获取当前位姿
  TEACH = 8,                    // 示教
  SWEEP = 10,                   // 拆垛拨缝
  CANCEL = 11,                  // 取消任务
  PUSH = 15,                    // 推箱
  ADJUST = 16,                  // 调整
  SHOVEL = 17,                  // 铲箱
  PRESHOVEL = 18,               // 铲箱预备位
  SHOVEL_GRIP = 19,             // 夹爪开闭
  SWEEP_PUSH = 20,              // 拆垛推箱子
  SWEEP_SHOVEL = 21,            // 拆垛铲箱子，手接
  PRESWEEP = 22,                // 拆垛拨缝预备位
  SWEEP_PUSH_BOTTOM = 23,       // 拆垛底部推箱子，手不接
  SWEEP_SHOVEL_BOTTOM = 24,     // 拆垛底部铲箱子，
  SWEEP_SHOVEL_DIRECT = 25,     // 拆垛底部直接铲箱子，不推
  CONVEY_PUSH = 26,             // 传送带推箱子
  CONVEY_SHOVEL = 27            // 传送带铲箱子
};

// Jaka机械臂动作枚举
enum class JakaArmAction 
{
  UNDEFINED = 0,                // 未定义
  CLEAR_ERR = 1,                // 清错
  DRAG = 2,                     // 拖动
  GRASP = 3,                    // 抱取
  STACK = 4                     // 堆叠
};

RobotType parseRobotType(const std::string& value);

ExecuteResult TianjiAction(const TianjiArmAction action, const nlohmann::json &params, long long taskTimeStamp = 0);

ExecuteResult JakaAction(const JakaArmAction action, const nlohmann::json &params);
