#include <JAKAZuRobot.h>
#include <jktypes.h>

#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>

#include "robot_control.h"
#include "../SignalHandler.h"
#include "../global_config/global_config.h"
#include "../task_manager/TaskManager.h"
#include "arm_control/tianji_arm_action.h"
#include "arm_control/jaka_arm_action.h"
#include "points_calculation/chc_common.h"
#define Exhibition 1

RobotType parseRobotType(const std::string& value) 
{
  if (value == "tianji" || value == "Tianji") 
  {
    return RobotType::Tianji;
  }
  if (value == "jaka" || value == "Jaka") 
  {
    return RobotType::Jaka;
  }
  return RobotType::Unknown;
}

// 执行Tianji机械臂动作
ExecuteResult TianjiAction(const TianjiArmAction action, const nlohmann::json &params, long long taskTimeStamp) 
{
  TianjiRobot tianji;
  ExecuteResult result;
  bool enable = tianji.check_arm_state(); // 执行任务前先检查机械臂状态
  if (!enable && action != TianjiArmAction::SWITCH_MODE) // 机械臂状态异常 不执行后续任务
  {
    result.status = ExecuteStatus::DISABLE;
    return result;
  }

  try 
  {
    switch (action) 
    {
      case TianjiArmAction::UNDEFINED: 
      {
        LOG_INFO("动作尚未定义");
        result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::ZERO_POSE: 
      {
        LOG_INFO("执行回零位动作");
        bool ret = tianji.action_zero_pose();
        if (!ret) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SAFE_POSE: 
      {
        LOG_INFO("执行回安全位动作");
        int left_or_right = 0, arm_config = 0;
        if (!params.contains("left_or_right") || !params.contains("arm_config")) // 无参数默认双手回
        {
          left_or_right = 0;
        } 
        else 
        {
          left_or_right = params["left_or_right"].get<int>(); // 0双手回 1左手先回 -1右手先回
          arm_config = params["arm_config"].get<int>(); // 解的id
        }
        bool ret = tianji.action_safe_pose(left_or_right, arm_config);
        if (!ret) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::CLOSE_POSE:
      {
        LOG_INFO("执行回收窄位动作");
        int left_or_right;
        if (!params.contains("left_or_right")) // 无参数默认双手回
        {
          left_or_right = 0;
        } 
        else 
        {
          left_or_right = params["left_or_right"].get<int>(); // 0双手回 1左手先回 -1右手先回
        }

        bool ret = tianji.action_close_pose(left_or_right);
        if (!ret) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }
      
      case TianjiArmAction::PLACE: 
      {
        LOG_INFO("执行放置动作");
        if (!params.contains("place_mode")) 
        {
          LOG_ERROR("缺少place_mode参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto place_mode = params["place_mode"].get<int>();
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
        
        int ret = tianji.action_place(velocity_input, acceleration_input, place_mode);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::CLAMP: 
      {
        LOG_INFO("执行夹抱动作");
        if (!params.contains("rt_target")) 
        {
          LOG_ERROR("缺少rt_target参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto target_rt = params["rt_target"].get<std::vector<std::vector<double>>>();

        if (!params.contains("size")) 
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        std::array<double, 3> Size = params["size"].get<std::array<double, 3>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 单位转换到mm
        
        //示教箱子尺寸，单位mm
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_hugbox_size[0],
                                              GlobalConfig::config.teach_hugbox_size[1],
                                              GlobalConfig::config.teach_hugbox_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};

        int ret = tianji.action_clamp(target_rt, BoxSize, teachBoxSize, 
                                      velocity_input, acceleration_input);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SWITCH_MODE: 
      {
        LOG_INFO("切换模式:mode 0:位置模式 1:关节阻抗 2:笛卡尔阻抗 3:下使能");
        LOG_INFO("关节阻抗时:type 0:普通关节阻抗 1:拖动 2:笛卡尔空间x方向拖动 3:y拖动 4:z拖动");

        if (!params.contains("mode")) // 0:位置模式 1:关节阻抗 2:笛卡尔阻抗 3:下使能
        {
          LOG_ERROR("缺少mode参数"); 
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto mode = params["mode"].get<int>();

        int type = 0;
        if (mode == 1) // 仅有关节阻抗需要type参数
        {
          if (!params.contains("type")) // 0:普通关节阻抗 1:拖动 2:笛卡尔空间x方向拖动 3:y拖动 4:z拖动
          {
            LOG_ERROR("缺少type参数");
            result.status = ExecuteStatus::INVALID_PARAMS;
            break;
          }
          type = params["type"].get<int>();
        }

        int ret = tianji.action_switch_mode(mode, type);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS; 
        break;
      }

      case TianjiArmAction::GET_CURRENT_POSE: 
      {
        LOG_INFO("获取当前位姿");
        DUL_CartesianPos pos = tianji.action_get_current_pose(true);
        result.detail.cur_left_flange_pose = {pos.left.x, pos.left.y, pos.left.z, 
                                              pos.left.rx, pos.left.ry, pos.left.rz};
        result.detail.cur_right_flange_pose = {pos.right.x, pos.right.y, pos.right.z, 
                                               pos.right.rx, pos.right.ry, pos.right.rz};
        
        DUL_JointPos joint = tianji.action_get_current_joint(true);
        result.detail.cur_left_joint_pose = {joint.left.q[0], joint.left.q[1], 
                                             joint.left.q[2], joint.left.q[3], 
                                             joint.left.q[4], joint.left.q[5], 
                                             joint.left.q[6]};
        result.detail.cur_right_joint_pose = {joint.right.q[0], joint.right.q[1], 
                                              joint.right.q[2], joint.right.q[3], 
                                              joint.right.q[4], joint.right.q[5], 
                                              joint.right.q[6]};
        result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::TEACH: 
      {
        LOG_INFO("示教模式开始");
        LOG_INFO("params: {}", params);

        if (!params.contains("boxId"))
        {
          LOG_ERROR("缺少boxId参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto boxId = params["boxId"].get<int>();
        LOG_INFO("boxId: {}", boxId);

        std::string data = RedisClient::getInstance_vision().lrange("thread_safe_queue", 0, 0);
        LOG_INFO("视觉redis数据: {}", data);

        auto j_data = nlohmann::json::parse(data);
        PerceptionJsonParser perJsPara;
        PerceptionData vison_data;
        std::vector<std::vector<double>> current_rt;
        if (perJsPara.parse(j_data, vison_data)) 
        {
          auto boxOpt = perJsPara.findBoxByGlobalIdx(vison_data, boxId);
          if (boxOpt.has_value()) 
          {
            const BoxInfo &box = boxOpt.value();
            current_rt = box.RT_box_to_camera;
          } 
          else 
          {
            LOG_ERROR("未找到boxId: {} 的箱子", boxId);
            result.status = ExecuteStatus::FAILED;
            break;
          }
        }
        result.detail = tianji.action_teach(current_rt);
        result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SWEEP: 
      {
        std::array<double, 3> BoxSize = {0, 0, 0};
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_pushbox_size[0], 
                                              GlobalConfig::config.teach_pushbox_size[1], 
                                              GlobalConfig::config.teach_pushbox_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
        
        std::vector<std::vector<double>> current_rt;
        std::vector<std::vector<double>> current_flangepose2Base;
        int left_or_right = 0;
        int arm_config = 0;
        int model = params.contains("model") ? params["model"].get<int>() : 0;

        if (model == 0) // model=0: 从params解算rt_current, left_or_right, size, arm_config
        {
          if (!params.contains("rt_current")) 
          {
            LOG_ERROR("缺少rt_current参数");
            result.status = ExecuteStatus::INVALID_PARAMS;
            break;
          }
          current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

          if (!params.contains("left_or_right")) // 左右手推
          {
            LOG_ERROR("缺少left_or_right参数");
            result.status = ExecuteStatus::INVALID_PARAMS;
            break;
          }
          left_or_right = params["left_or_right"].get<int>();

          if (!params.contains("size")) // Box Size
          {
            LOG_ERROR("缺少size参数");
            result.status = ExecuteStatus::INVALID_PARAMS;
            break;
          }
          auto Size = params["size"].get<std::vector<double>>();
          BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000};  // 将箱子的单位转换成mm

          if (!params.contains("arm_config")) { // 获取解的id
            result.status = ExecuteStatus::INVALID_PARAMS;
            spdlog::error("未得到arm_config参数");
            break;
          }
          arm_config = params["arm_config"].get<int>();
        }
        else if (model == 1)
        {
          const std::string SWEEP_PARAMS_KEY = "sweep_unstack_params";
          long long paramsTs = 0;

          const std::string ACTION_CHANNEL = "arm_action_command";
          int current_task_id = -1;
          {
            try 
            {
              std::string cur_cmd = RedisClient::getInstance().get(ACTION_CHANNEL);
              if (!cur_cmd.empty()) 
              {
                auto cur_json = nlohmann::json::parse(cur_cmd);
                if (cur_json.contains("taskID")) 
                {
                  current_task_id = cur_json["taskID"].get<int>();
                }
              }
            } 
            catch (...) {}
          }
          LOG_INFO("PushStack等待参数, 当前任务taskID={}", current_task_id);

          auto hasNewCommand = [&]() -> bool 
          {
            try 
            {
              std::string cmd = RedisClient::getInstance().get(ACTION_CHANNEL);
              if (cmd.empty()) return false;
              auto cmd_json = nlohmann::json::parse(cmd);
              if (cmd_json.contains("taskID")) 
              {
                int new_id = cmd_json["taskID"].get<int>();
                if (new_id != current_task_id) 
                {
                  LOG_INFO("检测到新指令taskID={}, 当前taskID={}", new_id, current_task_id);
                  return true;
                }
                else if (cmd_json.contains("cmd") && cmd_json["cmd"].get<int>() == 1) 
                {
                  LOG_INFO("检测到取消指令taskID={}, 当前taskID={}", new_id, current_task_id);
                  return true;
                }
              }
              return false;
            } 
            catch (...) 
            {
              return false;
            }
          };

          while (!SignalHandler::stopFlag) 
          {
            std::string sweep_params_str;
            try 
            {
              sweep_params_str = RedisClient::getInstance().get(SWEEP_PARAMS_KEY);
            } 
            catch (const std::exception &e) 
            {
              LOG_ERROR("读取Redis key {}异常: {}", SWEEP_PARAMS_KEY, e.what());
            }

            if (!sweep_params_str.empty()) 
            {
              try 
              {
                auto pj = nlohmann::json::parse(sweep_params_str);
                if (pj.contains("timeStamp")) 
                {
                  paramsTs = pj["timeStamp"].get<long long>();
                }
              } 
              catch (const std::exception &e) 
              {
                LOG_WARN("sweep_unstack_params JSON解析异常: {}", e.what());
              }
            }

            if (paramsTs > taskTimeStamp)
            {
              LOG_INFO("sweep_unstack_params time 大于任务发布时间");
              break;
            }

            if (hasNewCommand()) 
            {
              LOG_INFO("model=1 长时间未得到sweep_unstack_params参数但收到hasNewCommand");
              result.status = ExecuteStatus::INVALID_PARAMS;
              break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
        }
        int ret = tianji.action_sweep(current_rt, current_flangepose2Base, 
                                      BoxSize, teachBoxSize, 
                                      velocity_input, acceleration_input, 
                                      left_or_right, arm_config, model);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::CANCEL: 
      {
        LOG_INFO("执行取消任务动作");
        tianji.action_cancel();
        result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::PUSH: 
      {
        // ===== PushStack参数来源: 独立Redis key通道(优先) =====
        // 协议(v1): 上层向key push_stack_params写JSON, 不走arm_action_command的params.
        //   {
        //     "timeStamp":     1756345678901,        // ms时间戳(建议, 上层丢弃过期数据用)
        //     "size":          [0.40, 0.30, 0.25],   // double[3], 箱子尺寸, 单位m
        //     "left_or_right": -1,                   // int, -1=左手推, 1=右手推, 0=双手
        //     "arm_config":    3,                    // int, 手臂构型解id
        //     "rt_current":    4x4矩阵,              // 当前箱子位姿(相机坐标系, m)
        //     "rt_target":     4x4矩阵               // 目标箱子位姿(相机坐标系, m)
        //   }
        // 消费规则: 读取→校验5个必需字段→读取成功后立即清空key(防陈旧数据被重复消费)
        std::vector<double> Size;
        int left_or_right = 0;
        int arm_config = 0;
        std::vector<std::vector<double>> current_rt;
        std::vector<std::vector<double>> target_rt;
        bool params_ok = false;
        const std::string PUSH_PARAMS_KEY = "push_stack_params";
        // 新鲜度校验: 仅消费timeStamp晚于当前任务时间戳的push_stack_params,
        // 否则说明是任务下发前的陈旧数据, 等待100ms后重新读取, 直到上层刷新为止
        // 同时监听arm_action_command: 若有新指令到达则提前退出, 让主循环处理新指令
        // 注意: 当前正在执行的指令本身就写在arm_action_command中(主循环处理完才清空),
        // 因此需要对比taskID, 只有key中的taskID与当前任务不同时才算新指令
        const std::string ACTION_CHANNEL = "arm_action_command";
        int current_task_id = -1;
        {
          try 
          {
            std::string cur_cmd = RedisClient::getInstance().get(ACTION_CHANNEL);
            if (!cur_cmd.empty()) 
            {
              auto cur_json = nlohmann::json::parse(cur_cmd);
              if (cur_json.contains("taskID")) 
              {
                current_task_id = cur_json["taskID"].get<int>();
              }
            }
          } 
          catch (...) {}
        }
        LOG_INFO("PushStack等待参数, 当前任务taskID={}", current_task_id);

        auto hasNewCommand = [&]() -> bool 
        {
          try 
          {
            std::string cmd = RedisClient::getInstance().get(ACTION_CHANNEL);
            if (cmd.empty()) return false;
            auto cmd_json = nlohmann::json::parse(cmd);
            if (cmd_json.contains("taskID")) 
            {
              int new_id = cmd_json["taskID"].get<int>();
              if (new_id != current_task_id) 
              {
                LOG_INFO("检测到新指令taskID={}, 当前taskID={}", new_id, current_task_id);
                return true;
              }
              else if (cmd_json.contains("cmd") && cmd_json["cmd"].get<int>() == 1) 
              {
                LOG_INFO("检测到取消指令taskID={}, 当前taskID={}", new_id, current_task_id);
                return true;
              }
            }
            return false;
          } 
          catch (...) 
          {
            return false;
          }
        };
      
        while (!params_ok && !SignalHandler::stopFlag) 
        {
          std::string push_params_str;
          try 
          {
            push_params_str = RedisClient::getInstance().get(PUSH_PARAMS_KEY);
          } 
          catch (const std::exception &e) 
          {
            LOG_ERROR("读取独立参数通道{}异常: {}", PUSH_PARAMS_KEY, e.what());
          }

          if (!push_params_str.empty()) 
          {
            try 
            {
              auto pj = nlohmann::json::parse(push_params_str);
              long long paramsTs = 0;
              if (pj.contains("timeStamp")) 
              {
                paramsTs = pj["timeStamp"].get<long long>();
              }

              if (paramsTs > taskTimeStamp) 
              {
                if (pj.contains("size") && pj.contains("left_or_right") &&
                    pj.contains("arm_config") && pj.contains("rt_current") &&
                    pj.contains("rt_target")) 
                {
                  Size = pj["size"].get<std::vector<double>>();
                  left_or_right = pj["left_or_right"].get<int>();
                  arm_config = pj["arm_config"].get<int>();
                  current_rt = pj["rt_current"].get<std::vector<std::vector<double>>>();
                  target_rt = pj["rt_target"].get<std::vector<std::vector<double>>>();
                  if (Size.size() >= 3) 
                  {
                    params_ok = true;
                    // 注意: 推箱过程中action_PushStack_会从该key持续读取rt_current更新感知,
                    // 此处不得清空, 由上层在下一任务前刷新整个key
                    // RedisClient::getInstance().set(PUSH_PARAMS_KEY, "");
                    LOG_INFO("PushStack独立参数通道读取成功: timeStamp={}, size=[{},{},{}], left_or_right={}, arm_config={}",
                            paramsTs, Size[0], Size[1], Size[2], left_or_right, arm_config);
                  } 
                  else 
                  {
                    LOG_ERROR("PushStack独立参数通道: size字段元素不足3个");
                  }
                } 
                else 
                {
                  LOG_ERROR("PushStack独立参数通道: 缺少必需字段(需size/left_or_right/arm_config/rt_current/rt_target)");
                }
              } 
              else 
              {
                LOG_WARN("PushStack独立参数通道: 数据过期(数据timeStamp={} <= 任务timeStamp={}), 等待100ms后重新读取",
                        paramsTs, taskTimeStamp);
              }
            } 
            catch (const std::exception &e) 
            {
              LOG_ERROR("PushStack独立参数通道: JSON解析失败: {}", e.what());
            }
          } 
          else 
          {
            LOG_WARN("PushStack独立参数通道: {}为空, 等待100ms后重新读取", PUSH_PARAMS_KEY);
          }

          // 检查是否有新指令到达(若有则提前退出, 让主循环处理新指令)
          if (!params_ok && hasNewCommand()) 
          {
            LOG_INFO("PushStack独立参数通道: 等待期间收到新指令, 提前退出推箱任务");
            result.status = ExecuteStatus::FAILED;
            break;
          }

          if (!params_ok) 
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
        }

        if (!params_ok) 
        {
          LOG_ERROR("PushStack独立参数通道: 未获取到新鲜参数, 终止推箱任务");
          result.status = ExecuteStatus::FAILED;
          break;
        }

        // 单位转到到mm
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000};
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0],
                                              GlobalConfig::config.teach_box_size[1],
                                              GlobalConfig::config.teach_box_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};

        int ret;
        if (left_or_right == 0)
        {
          calc_relative_box(current_rt, target_rt, -1);
          ret = tianji.action_tiny_adjust(current_rt, target_rt, BoxSize, teachBoxSize, 
                                          velocity_input, acceleration_input);
          
          params_ok = false;
          taskTimeStamp = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
          LOG_INFO("更新 taskTimeStamp = {}", taskTimeStamp);
          while (!params_ok && !SignalHandler::stopFlag) 
          {
            std::string push_params_str;
            try 
            {
              push_params_str = RedisClient::getInstance().get(PUSH_PARAMS_KEY);
            } 
            catch (const std::exception &e) 
            {
              LOG_ERROR("读取独立参数通道{}异常: {}", PUSH_PARAMS_KEY, e.what());
            }
            if (!push_params_str.empty()) 
            {
              try 
              {
                auto pj = nlohmann::json::parse(push_params_str);
                long long paramsTs = 0;
                if (pj.contains("timeStamp")) 
                {
                  if (pj["timeStamp"].is_string()) 
                  {
                    paramsTs = std::stoll(pj["timeStamp"].get<std::string>());
                  } 
                  else 
                  {
                    paramsTs = pj["timeStamp"].get<long long>();
                  }
                }

                if (paramsTs > taskTimeStamp) 
                {
                  if (pj.contains("size") && pj.contains("left_or_right") &&
                      pj.contains("arm_config") && pj.contains("rt_current") &&
                      pj.contains("rt_target")) 
                  {
                    Size = pj["size"].get<std::vector<double>>();
                    left_or_right = pj["left_or_right"].get<int>();
                    arm_config = pj["arm_config"].get<int>();
                    current_rt = pj["rt_current"].get<std::vector<std::vector<double>>>();
                    if (Size.size() >= 3) 
                    {
                      params_ok = true;
                      // 注意: 推箱过程中action_PushStack_会从该key持续读取rt_current更新感知,
                      // 此处不得清空, 由上层在下一任务前刷新整个key
                      // RedisClient::getInstance().set(PUSH_PARAMS_KEY, "");
                      LOG_INFO("PushStack独立参数通道读取成功: timeStamp={}, size=[{},{},{}], left_or_right={}, arm_config={}",
                              paramsTs, Size[0], Size[1], Size[2], left_or_right, arm_config);
                    } 
                    else 
                    {
                      LOG_ERROR("PushStack独立参数通道: size字段元素不足3个");
                    }
                  } 
                  else 
                  {
                    LOG_ERROR("PushStack独立参数通道: 缺少必需字段(需size/left_or_right/arm_config/rt_current/rt_target)");
                  }
                } 
                else 
                {
                  LOG_WARN("PushStack独立参数通道: 数据过期(数据timeStamp={} <= 任务timeStamp={}), 等待100ms后重新读取",
                          paramsTs, taskTimeStamp);
                }
              } 
              catch (const std::exception &e) 
              {
                LOG_ERROR("PushStack独立参数通道: JSON解析失败: {}", e.what());
              }
            } 
            else 
            {
              LOG_WARN("PushStack独立参数通道: {}为空, 等待100ms后重新读取", PUSH_PARAMS_KEY);
            }

            // 检查是否有新指令到达
            if (!params_ok && hasNewCommand()) 
            {
              LOG_INFO("PushStack独立参数通道: 等待期间收到新指令, 提前退出");
              result.status = ExecuteStatus::FAILED;
              break;
            }

            if (!params_ok) 
            {
              std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
          }

          if (!params_ok) 
          {
            LOG_ERROR("PushStack独立参数通道: 调整后未获取到新鲜参数, 终止推箱任务");
            result.status = ExecuteStatus::FAILED;
            break;
          }

          LOG_INFO("双手调整结束 输出最终调整后最终误差:");
          calc_relative_box(current_rt, target_rt, 1);
        }
        else 
        {
          ret = tianji.action_push(current_rt, target_rt, BoxSize, teachBoxSize, 
                                   velocity_input, acceleration_input, 
                                   left_or_right, arm_config);
        }
        if (ret == 1) result.status = ExecuteStatus::DO_NOT_RETRY;
        else if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::ADJUST: 
      {
        LOG_INFO("执行调整动作");
        int adjust_mode;
        std::array<double, 3> BoxSize;
        std::vector<std::vector<double>> current_rt;
        if (!params.contains("rt_target")) 
        {
          LOG_ERROR("缺少rt_target参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto target_rt = params["rt_target"].get<std::vector<std::vector<double>>>();

        if(!params.contains("arm_config")) // 解的id
        {
          LOG_ERROR("缺少arm_config参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto arm_config = params["arm_config"].get<int>();

        if (!params.contains("adjust")) // 无adjust参数则为普通粗调任务
        {
          LOG_INFO("执行普通粗调动作");
          adjust_mode = 0;
          if (!params.contains("size")) // Box Size
          {
            LOG_ERROR("缺少size参数");
            result.status = ExecuteStatus::INVALID_PARAMS;
            break;
          }
          auto Size = params["size"].get<std::vector<double>>();
          BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 单位转到到mm
        } 
        else 
        {
          auto adjust = params["adjust"].get<int>();
          if (adjust == 1) // adjust参数为1 执行精调
          {
            LOG_INFO("执行精调任务");
            adjust_mode = 1;
            if (!params.contains("rt_current")) 
            {
              LOG_ERROR("缺少rt_current参数");
              result.status = ExecuteStatus::INVALID_PARAMS;
              break;
            }
            current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();
          } 
          else if (adjust == 2) // adjust为2 执行粗调下放
          {
            LOG_INFO("执行粗调下放任务");
            adjust_mode = 2;
            if (!params.contains("size")) // Box Size
            {
              LOG_ERROR("缺少size参数");
              result.status = ExecuteStatus::INVALID_PARAMS;
              break;
            }
            auto Size = params["size"].get<std::vector<double>>();
            BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 单位转到到mm
          }
          else if (adjust == 3) // adjust为3执行夹抱粗调
          {
            LOG_INFO("执行夹抱粗调任务");
            adjust_mode = 3;
            if (!params.contains("size")) // Box Size
            {
              LOG_ERROR("缺少size参数");
              result.status = ExecuteStatus::INVALID_PARAMS;
              break;
            }
            auto Size = params["size"].get<std::vector<double>>();
            BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 单位转到到mm
          }
        }

        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
        if (params.contains("speed")) // 速度
        {
          auto speed = params["speed"].get<float>();
          if (speed > 1.0f) speed = 1.0f;
          velocity_input[1] *= speed;
        }

        std::array<double, 3> teachBoxSize;
        if (adjust_mode == 3 ) // 夹抱调整采用不同示教箱子数据
        {
          teachBoxSize = {GlobalConfig::config.teach_hugbox_size[0],
                          GlobalConfig::config.teach_hugbox_size[1],
                          GlobalConfig::config.teach_hugbox_size[2]};
        }
        else
        {
          teachBoxSize = {GlobalConfig::config.teach_box_size[0],
                          GlobalConfig::config.teach_box_size[1],
                          GlobalConfig::config.teach_box_size[2]};
        }

        int ret = tianji.action_adjust(current_rt, target_rt, BoxSize, teachBoxSize, 
                                       velocity_input, acceleration_input, adjust_mode, 
                                       arm_config);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SHOVEL: 
      {
        LOG_INFO("执行铲取动作");
        std::pair<std::array<double, 6>, std::array<double, 6>> target_pos;
        if (!params.contains("rt_target") || !params.contains("size")) 
        {
          LOG_ERROR("缺少rt_target参数或size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto target_rt = params["rt_target"].get<std::vector<std::vector<double>>>();
        std::array<double, 3> Size = params["size"].get<std::array<double, 3>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 单位转换到mm
        
        //示教箱子尺寸，单位mm
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0],
                                              GlobalConfig::config.teach_box_size[1],
                                              GlobalConfig::config.teach_box_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};

        int ret = tianji.action_shovel(target_rt, BoxSize, teachBoxSize, 
                                       velocity_input, acceleration_input);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::PRESHOVEL: 
      {
        LOG_INFO("执行预铲取动作");
        if (!params.contains("arm_config")) // 预铲位id
        {
          LOG_ERROR("缺少arm_config参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto arm_config = params["arm_config"].get<int>();

        bool ret = tianji.action_preshovel(arm_config);
        if (!ret) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SHOVEL_GRIP: 
      {
        LOG_INFO("执行夹爪开闭动作");
        int left_or_right; // -1左手 1右手 0双手
        if (!params.contains("left_or_right")) 
        {
          left_or_right = 0; // 默认双手
        } 
        else 
        {
          left_or_right = params["left_or_right"].get<int>();
        }
        
        if (!params.contains("grip")) // 1开 0关
        {
          LOG_ERROR("缺少grip参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto grip = params["grip"].get<int>();
        
        int ret = tianji.action_shovel_grip(left_or_right, grip);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SWEEP_PUSH: 
      {
        LOG_INFO("执行拆垛推箱动作");
        if (!params.contains("rt_current")) 
        {
          LOG_ERROR("缺少rt_current参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

        if (!params.contains("sweep_dis")) // 推的距离
        {
          LOG_ERROR("缺少sweep_dis参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto sweep_dis = params["sweep_dis"].get<std::vector<double>>();
        sweep_dis[0] *= 1000;
        sweep_dis[1] *= 1000;
        sweep_dis[2] *= 1000;

        if (!params.contains("size")) // Box Size
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto Size = params["size"].get<std::vector<double>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 将箱子的单位转换成mm

        if(!params.contains("arm_config")) // 解的id
        {
          LOG_ERROR("缺少arm_config参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto arm_config = params["arm_config"].get<int>();

        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0], 
                                              GlobalConfig::config.teach_box_size[1], 
                                              GlobalConfig::config.teach_box_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
#if Exhibition
        int ret = tianji.action_sweep_push_bottom(current_rt, BoxSize, teachBoxSize, 
                                                 velocity_input, acceleration_input, 
                                                 sweep_dis,arm_config);
#else   
        int ret = tianji.action_sweep_push(current_rt, BoxSize, teachBoxSize, 
                                                 velocity_input, acceleration_input, 
                                                 sweep_dis,arm_config);   
#endif                                                                                         
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SWEEP_SHOVEL: 
      {
        LOG_INFO("执行拆垛铲箱动作");
        if (!params.contains("rt_current")) 
        {
          LOG_ERROR("缺少rt_current参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

        if (!params.contains("size")) // Box Size
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto Size = params["size"].get<std::vector<double>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 将箱子的单位转换成mm
        
        if(!params.contains("left_or_right")) // 左右手铲
        {
          LOG_ERROR("缺少left_or_right参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto left_or_right = params["left_or_right"].get<int>();

        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
#if Exhibition
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_hugbox_size[0], 
                                              GlobalConfig::config.teach_hugbox_size[1], 
                                              GlobalConfig::config.teach_hugbox_size[2]};
        int ret = tianji.action_sweep_hug_tightly(current_rt, BoxSize, teachBoxSize, 
                                                   velocity_input, acceleration_input, 
                                                   left_or_right);
#else
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0], 
                                              GlobalConfig::config.teach_box_size[1], 
                                              GlobalConfig::config.teach_box_size[2]};
        int ret = tianji.action_sweep_shovel(current_rt, BoxSize, teachBoxSize, 
                                                   velocity_input, acceleration_input, 
                                                   left_or_right);
#endif                                                  
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::PRESWEEP: 
      {
        LOG_INFO("执行拆垛预拨动作");
        bool ret = tianji.action_presweep();
        if (!ret) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SWEEP_PUSH_BOTTOM: 
      {
        LOG_INFO("执行拆垛底层推箱动作");
        if (!params.contains("rt_current")) 
        {
          LOG_ERROR("缺少rt_current参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

        if (!params.contains("sweep_dis")) // 推的距离
        {
          LOG_ERROR("缺少sweep_dis参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto sweep_dis = params["sweep_dis"].get<std::vector<double>>(); // 单位m
        sweep_dis[0] *= 1000;
        sweep_dis[1] *= 1000;
        sweep_dis[2] *= 1000;

        if (!params.contains("size")) // Box Size
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto Size = params["size"].get<std::vector<double>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 将箱子的单位转换成mm
        if(!params.contains("arm_config")) // 解的id
        {
          LOG_ERROR("缺少arm_config参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto arm_config = params["arm_config"].get<int>();
        
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0], 
                                              GlobalConfig::config.teach_box_size[1], 
                                              GlobalConfig::config.teach_box_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};

        int ret = tianji.action_sweep_push_bottom(current_rt, BoxSize, teachBoxSize, 
                                                        velocity_input, acceleration_input, 
                                                        sweep_dis,arm_config);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SWEEP_SHOVEL_BOTTOM: 
      {
        LOG_INFO("执行拆垛底层铲箱动作");
        if (!params.contains("rt_current")) 
        {
          LOG_ERROR("缺少rt_current参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

        if (!params.contains("size")) // Box Size
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto Size = params["size"].get<std::vector<double>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 将箱子的单位转换成mm

        if(!params.contains("left_or_right")) // 左右手铲
        {
          LOG_ERROR("缺少left_or_right参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto left_or_right = params["left_or_right"].get<int>();

        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
#if Exhibition 
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_hugbox_size[0], 
                                              GlobalConfig::config.teach_hugbox_size[1], 
                                              GlobalConfig::config.teach_hugbox_size[2]};
        int ret = tianji.action_sweep_hug_tightly(current_rt, BoxSize, teachBoxSize, 
                                                   velocity_input, acceleration_input, 
                                                   left_or_right);
#else  
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0], 
                                              GlobalConfig::config.teach_box_size[1], 
                                              GlobalConfig::config.teach_box_size[2]};    
        int ret = tianji.action_sweep_shovel_bottom(current_rt, BoxSize, teachBoxSize, 
                                                          velocity_input, acceleration_input, 
                                                          left_or_right);
#endif                                                         
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::SWEEP_SHOVEL_DIRECT: 
      {
        LOG_INFO("执行拆垛直接铲箱动作");
        if (!params.contains("rt_current")) 
        {
          LOG_ERROR("缺少rt_current参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

        if (!params.contains("size")) // Box Size
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto Size = params["size"].get<std::vector<double>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 将箱子的单位转换成mm

        if(!params.contains("left_or_right")) // 左右手铲
        {
          LOG_ERROR("缺少left_or_right参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }        
        auto left_or_right = params["left_or_right"].get<int>();
        
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
#if Exhibition 
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_hugbox_size[0], 
                                              GlobalConfig::config.teach_hugbox_size[1], 
                                              GlobalConfig::config.teach_hugbox_size[2]};
        int ret = tianji.action_sweep_hug_tightly(current_rt, BoxSize, teachBoxSize, 
                                                   velocity_input, acceleration_input, 
                                                   left_or_right); 
#else     
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0], 
                                              GlobalConfig::config.teach_box_size[1], 
                                              GlobalConfig::config.teach_box_size[2]};                                                    
        int ret = tianji.action_sweep_shovel_bottom(current_rt, BoxSize, teachBoxSize, 
                                                          velocity_input, acceleration_input, 
                                                          left_or_right);
#endif                                                          
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::CONVEY_PUSH: 
      {
        LOG_INFO("执行传送带推箱动作");
        if (!params.contains("rt_current")) 
        {
          LOG_ERROR("缺少rt_current参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

        if (!params.contains("sweep_dis")) // 推的距离
        {
          LOG_ERROR("缺少sweep_dis参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        } 
        auto sweep_dis = params["sweep_dis"].get<std::vector<double>>();
        sweep_dis[0] *= 1000;
        sweep_dis[1] *= 1000;
        sweep_dis[2] *= 1000;

        if (!params.contains("size")) // Box Size
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto Size = params["size"].get<std::vector<double>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 将箱子的单位转换成mm
        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0], 
                                              GlobalConfig::config.teach_box_size[1], 
                                              GlobalConfig::config.teach_box_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};

        int ret = tianji.action_conveyor_push(current_rt, BoxSize, teachBoxSize, 
                                                    velocity_input, acceleration_input, 
                                                    sweep_dis);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case TianjiArmAction::CONVEY_SHOVEL: 
      {
        if (!params.contains("rt_current")) 
        {
          LOG_ERROR("缺少rt_current参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto current_rt = params["rt_current"].get<std::vector<std::vector<double>>>();

        if (!params.contains("size")) // Box Size
        {
          LOG_ERROR("缺少size参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto Size = params["size"].get<std::vector<double>>();
        std::array<double, 3> BoxSize = {Size[0] * 1000, Size[1] * 1000, Size[2] * 1000}; // 将箱子的单位转换成mm

        if(!params.contains("left_or_right")) // 左右手铲
        {
          LOG_ERROR("缺少left_or_right参数");
          result.status = ExecuteStatus::INVALID_PARAMS;
          break;
        }
        auto left_or_right = params["left_or_right"].get<int>();

        std::array<double, 3> teachBoxSize = {GlobalConfig::config.teach_box_size[0], 
                                              GlobalConfig::config.teach_box_size[1], 
                                              GlobalConfig::config.teach_box_size[2]};
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
        
        int ret = tianji.action_conveyor_shovel(current_rt, BoxSize, teachBoxSize, 
                                                      velocity_input, acceleration_input, 
                                                      left_or_right);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;
      }

      default: 
      {
        result.status = ExecuteStatus::INVALID_ACTION;
        break;
      }
    }
  } 
  catch (const std::exception &e) 
  {
    LOG_ERROR("Error executing arm action: {}", e.what());
    result.status = ExecuteStatus::FAILED;
  }
  return result;
}

// 执行Jaka机械臂动作
ExecuteResult JakaAction(const JakaArmAction action, const nlohmann::json &params)
{
  (void)params;
  JakaRobot jaka_robot;
  ExecuteResult result;
  try
  {
    switch (action) 
    {
      case JakaArmAction::UNDEFINED: 
      {
        LOG_INFO("动作尚未定义");
        result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case JakaArmAction::CLEAR_ERR: 
      {
        LOG_INFO("清错");
        jaka_robot.action_clear_error();
        result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case JakaArmAction::DRAG: 
      {
        LOG_INFO("拖动");
        jaka_robot.action_enter_drag_mode();
        result.status = ExecuteStatus::SUCCESS;
        break;
      }

      case JakaArmAction::GRASP: 
      {
        /*LOG_INFO("执行抓取动作");
        LOG_INFO("params: {}", params);
        std::pair<std::array<double, 6>, std::array<double, 6>> target_pos;
        if (GlobalConfig::config.armMotionMode == 0) 
        {
          if (!params.contains("boxId")) 
          {
            LOG_ERROR("缺少boxId参数");
            result.status = ExecuteStatus::INVALID_PARAMS;
            break;
          }
          auto boxId = params["boxId"].get<int>();
          // grasp_box_id_ = boxId;
          LOG_INFO("boxId: {}", boxId);

          std::string data = RedisClient::getInstance_vision().lrange("thread_safe_queue", 0, 0);
          LOG_INFO("视觉redis数据: {}", data);

          auto j_data = nlohmann::json::parse(data);
          LOG_INFO("j_data: {}", j_data);

          PerceptionJsonParser perJsPara;
          PerceptionData vison_data;
          std::vector<std::vector<double>> j_data_vector;
          if (perJsPara.parse(j_data, vison_data)) 
          {
            auto boxOpt = perJsPara.findBoxByGlobalIdx(vison_data, boxId);
            if (boxOpt.has_value()) 
            {
              const BoxInfo &box = boxOpt.value();
              j_data_vector = box.RT_box_to_camera;
            }
            else 
            {
              result.status = ExecuteStatus::FAILED;
              break;
            }
          }
          // target_pos = calc_grasp_pose_(j_data_vector);
        } 
        else if (GlobalConfig::config.armMotionMode == 1) // 示教模式
        {
          std::array<double, 6> target_pos_left = {
              GlobalConfig::config.self_left_grasp_pose_vision[0],
              GlobalConfig::config.self_left_grasp_pose_vision[1],
              GlobalConfig::config.self_left_grasp_pose_vision[2],
              GlobalConfig::config.self_left_grasp_pose_vision[3],
              GlobalConfig::config.self_left_grasp_pose_vision[4],
              GlobalConfig::config.self_left_grasp_pose_vision[5]};
          std::array<double, 6> target_pos_right = {
              GlobalConfig::config.self_right_grasp_pose_vision[0],
              GlobalConfig::config.self_right_grasp_pose_vision[1],
              GlobalConfig::config.self_right_grasp_pose_vision[2],
              GlobalConfig::config.self_right_grasp_pose_vision[3],
              GlobalConfig::config.self_right_grasp_pose_vision[4],
              GlobalConfig::config.self_right_grasp_pose_vision[5]};
          target_pos = {target_pos_left, target_pos_right};
        }
        std::array<double, 3> BoxSize;
        double force_ratio_input = GlobalConfig::config.grasp_force_ratio;
        double velocity_input[2] = {GlobalConfig::config.jointV, GlobalConfig::config.LineV};
        double acceleration_input[2] = {GlobalConfig::config.jointAv, GlobalConfig::config.LineAv};
        int ret = jaka_robot.action_grasp(target_pos, BoxSize, force_ratio_input, 
                                          velocity_input, acceleration_input);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;*/
      }

      case JakaArmAction::STACK: 
      {
        // 堆叠好的箱子之间的相对关系，以下方堆叠箱子为基坐标
        /*std::vector<std::vector<double>> relative_pos;

        std::vector<double> stack_boxUp_teach_posl = {
            GlobalConfig::config.stack_boxUp_teach_posl[0],
            GlobalConfig::config.stack_boxUp_teach_posl[1],
            GlobalConfig::config.stack_boxUp_teach_posl[2],
            GlobalConfig::config.stack_boxUp_teach_posl[3],
            GlobalConfig::config.stack_boxUp_teach_posl[4],
            GlobalConfig::config.stack_boxUp_teach_posl[5]};

        std::vector<double> stack_boxDown_teach_posl = {
            GlobalConfig::config.stack_boxDown_teach_posl[0],
            GlobalConfig::config.stack_boxDown_teach_posl[1],
            GlobalConfig::config.stack_boxDown_teach_posl[2],
            GlobalConfig::config.stack_boxDown_teach_posl[3],
            GlobalConfig::config.stack_boxDown_teach_posl[4],
            GlobalConfig::config.stack_boxDown_teach_posl[5]};

        std::vector<double> stack_boxUp_teach_posr = {
            GlobalConfig::config.stack_boxUp_teach_posr[0],
            GlobalConfig::config.stack_boxUp_teach_posr[1],
            GlobalConfig::config.stack_boxUp_teach_posr[2],
            GlobalConfig::config.stack_boxUp_teach_posr[3],
            GlobalConfig::config.stack_boxUp_teach_posr[4],
            GlobalConfig::config.stack_boxUp_teach_posr[5]};

        std::vector<double> stack_boxDown_teach_posr = {
            GlobalConfig::config.stack_boxDown_teach_posr[0],
            GlobalConfig::config.stack_boxDown_teach_posr[1],
            GlobalConfig::config.stack_boxDown_teach_posr[2],
            GlobalConfig::config.stack_boxDown_teach_posr[3],
            GlobalConfig::config.stack_boxDown_teach_posr[4],
            GlobalConfig::config.stack_boxDown_teach_posr[5]};

        Eigen::Matrix4d TR_relativel, TR_relativer;
        // TR_relativel = calc_relative_pose(stack_boxDown_teach_posl, stack_boxUp_teach_posl);
        // TR_relativer = calc_relative_pose(stack_boxDown_teach_posr, stack_boxUp_teach_posr);
        // relative_pos.push_back(Tr2PosVector(TR_relativel));
        // relative_pos.push_back(Tr2PosVector(TR_relativer));

        double velocity_input[2] = {0.5, 100};
        double acceleration_input[2] = {0.5, 200};
        double Waist_pitch_deg = 0; // 腰部俯仰动作
        int ret = jaka_robot.action_stack(relative_pos, velocity_input, acceleration_input, 
                                          Waist_pitch_deg);
        if (ret != 0) result.status = ExecuteStatus::FAILED;
        else result.status = ExecuteStatus::SUCCESS;
        break;*/
      }

      default: 
      {
        result.status = ExecuteStatus::INVALID_ACTION;
        break;
      }
    }
  } 
  catch (const std::exception &e) 
  {
    LOG_ERROR("Error executing arm action: {}", e.what());
    result.status = ExecuteStatus::FAILED;
  }
  return result;
}
