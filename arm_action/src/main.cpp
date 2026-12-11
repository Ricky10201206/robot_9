#include <JAKAZuRobot.h>

#include <Eigen/Dense>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <nlohmann/json.hpp>
#include <queue>
#include <sstream>
#include <thread>
#include <mutex>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#include "logger.h"
#include "SignalHandler.h"
#include "global_config/global_config.h"
#include "redis/RedisClient.h"
#include "robot_control/robot_control.h"
#include "status/AgvStatus.h"
#include "task/ActionTask.h"
#include "task/MoveTask.h"
#include "task_manager/TaskManager.h"
#include "arm_control/tianji_arm_action.h"
#include "arm_control/jaka_arm_action.h"

static void setMainThreadCpuAffinityAndPriority(int cpu, int priority) {
  // 为什么：把调度与亲和性绑定到主线程，能减少线程被迁移到其它CPU导致的抖动。
  // 同时对权限不足/CPU不存在/优先级越界做显式处理，避免静默失败。

  const long nprocs = sysconf(_SC_NPROCESSORS_ONLN);
  if (nprocs <= 0) {
    LOG_ERROR("无法获取CPU核数，跳过CPU亲和性设置");
  } else if (cpu < 0 || cpu >= nprocs) {
    LOG_ERROR("请求CPU {} 超出范围(系统CPU数: {})，跳过CPU亲和性设置", cpu, nprocs);
  } else {
    pthread_t tid = pthread_self();
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(static_cast<unsigned>(cpu), &cpuset);

    const int rc = pthread_setaffinity_np(tid, sizeof(cpu_set_t), &cpuset);
    if (rc != 0) {
      LOG_ERROR("设置main线程CPU亲和性失败: rc={} (errno={})", rc, rc);
    } else {
      LOG_INFO("main线程CPU亲和性已绑定到CPU {}", cpu);
    }
  }

  // realtime priority: SCHED_FIFO/SCHED_RR 的 sched_priority 通常由 1..max 决定。
  // 该操作可能需要 CAP_SYS_NICE/以 root 运行，否则会失败并明确记录。
  {
    const int policy = SCHED_FIFO;
    const int minPrio = sched_get_priority_min(policy);
    const int maxPrio = sched_get_priority_max(policy);
    if (minPrio == -1 || maxPrio == -1) {
      LOG_ERROR("获取调度策略优先级范围失败，跳过优先级设置");
      return;
    }

    int targetPrio = priority;
    if (targetPrio < minPrio) {
      LOG_ERROR("请求优先级{} 小于范围下限{}，将其钳到下限后继续", priority, minPrio);
      targetPrio = minPrio;
    } else if (targetPrio > maxPrio) {
      LOG_ERROR("请求优先级{} 大于范围上限{}，将其钳到上限后继续", priority, maxPrio);
      targetPrio = maxPrio;
    }

    pthread_t tid = pthread_self();
    sched_param param;
    param.sched_priority = targetPrio;

    const int rc = pthread_setschedparam(tid, policy, &param);
    if (rc != 0) {
      LOG_ERROR(
          "设置main线程实时优先级失败: rc={} (errno={})。常见原因: 权限不足(CAP_SYS_NICE/root)，或内核限制",
          rc, rc);
    } else {
      LOG_INFO("main线程实时优先级已设置为 {}", targetPrio);
    }
  }
}


int main() {
  Logger::init();

  // 需求：main线程 CPU亲和性=CPU2，优先级=60
  setMainThreadCpuAffinityAndPriority(/*cpu=*/2, /*priority=*/99);

  LOG_INFO("Starting arm control service...");
  LOG_INFO("启动主程序");
  SignalHandler::init();

  // 连接机器人
  const std::string robot_type = GlobalConfig::config.robot_type;
  const auto type = parseRobotType(robot_type);
  if (type != RobotType::Tianji)
  {
    LOG_INFO("机械臂类型不为tianji, 请检查机械臂类型参数");
    return -1;
  }
  TianjiRobot tianji;
  tianji.init();

  LOG_INFO("[redis] 开始连接1...");
  RedisClient &redis = RedisClient::getInstance();
  std::string redis_host = GlobalConfig::config.redis_host;
  int redis_port = GlobalConfig::config.redis_port;
  std::string redis_password = GlobalConfig::config.redis_password;
  if (!redis.connect(redis_host, redis_port, redis_password)) {
    LOG_ERROR("[redis] 连接1失败");
    return -1;
  }
  LOG_INFO("[redis] 连接1成功");

  LOG_INFO("[redis] 开始连接2...");
  RedisClient &redis_vision = RedisClient::getInstance_vision();
  std::string redis_host_vision = GlobalConfig::config.redis_host_vision;
  int redis_port_vision = GlobalConfig::config.redis_port_vision;
  std::string redis_password_vision = GlobalConfig::config.redis_password_vision;
  if (!redis_vision.connect(redis_host_vision, redis_port_vision, redis_password_vision)) 
  {
    LOG_ERROR("[redis] 连接2失败");
    return -1;
  }
  LOG_INFO("[redis] 连接2成功");

  const std::string ACTION_CHANNEL = "arm_action_command";
  const std::string RESULT_CHANNEL = "arm_action_result";
  const std::string POSE_PUBLISH_KEY  = "arm_current_pose_result";
  int cancel_flag = 0;
  int cancelTaskId = 0;

  std::mutex commandQueueMutex;
  std::condition_variable commandQueueCv;
  std::queue<std::string> commandQueue;
  std::atomic<bool> stopSubscription{false};

  auto enqueueCommand = [&](std::string command) 
  {
    std::lock_guard<std::mutex> lock(commandQueueMutex);
    // 高频指令场景（如连续快速下发Unstack）：上一次动作（MoveL等）尚未执行完时，
    // 队列中积压的旧指令携带的是过期位姿参数，继续执行存在拨空/碰撞风险，
    // 因此全部丢弃，只保留最新一条指令执行
    if (!commandQueue.empty()) 
    {
      LOG_WARN("队列中存在{}条积压指令，全部丢弃，只执行最新指令", commandQueue.size());
      std::queue<std::string> emptyQueue; 
      std::swap(commandQueue, emptyQueue); 
    }
    commandQueue.push(std::move(command));
    commandQueueCv.notify_one();
  };

  auto shouldStop = [&]() 
  {
    return SignalHandler::stopFlag || stopSubscription.load();
  };

  // ====== GET_CURRENT_POSE 定时广播线程 ======
  // 独立线程每 20ms 读取双臂当前位姿，主动写入 Redis key arm_current_pose_result，
  // 不走 arm_action_command，不进入运动指令队列，不受动作执行阻塞影响。
  // 消费方无需发送请求、无需 taskID，随时 GET 即可获取最新位姿。
  std::thread posePublishThread;
  const bool posePublishEnabled = (type == RobotType::Tianji);
  //const bool posePublishEnabled = false; //实车现在用false，免得打印，后面需要改成true

  if (posePublishEnabled) 
  {
    // 启动时清空位姿发布 key，避免消费方读到上一轮的旧数据
    redis.set(POSE_PUBLISH_KEY, "");

    posePublishThread = std::thread([&]() 
    {
      LOG_INFO("位姿广播线程启动，周期 20ms");
      while (!shouldStop()) 
      {
        auto loopStart = std::chrono::steady_clock::now();

        try 
        {
          // 20ms周期广播, log传false避免刷日志
          DUL_CartesianPos pos = tianji.action_get_current_pose(false);
          DUL_JointPos jointPos = tianji.action_get_current_joint(false);

          auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::system_clock::now().time_since_epoch()).count();

          auto status = tianji.get_arm_state();
          if (status.empty())
          {
            LOG_INFO("获取机械臂状态失败, 暂停任务");
            return false;
          }
          nlohmann::json poseJson = 
          {
            {"timestamp", now_ms},
            {"status", {status[0], status[1]}},
            {"curPos", 
              {
                {"left_flange_pose",  {pos.left.x,  pos.left.y,  pos.left.z,  pos.left.rx,  pos.left.ry,  pos.left.rz}},
                {"right_flange_pose", {pos.right.x, pos.right.y, pos.right.z, pos.right.rx, pos.right.ry, pos.right.rz}},
                {"left_joint_pose",   {jointPos.left.q[0], jointPos.left.q[1], jointPos.left.q[2],
                                        jointPos.left.q[3], jointPos.left.q[4], jointPos.left.q[5], jointPos.left.q[6]}},
                {"right_joint_pose",  {jointPos.right.q[0], jointPos.right.q[1], jointPos.right.q[2],
                                        jointPos.right.q[3], jointPos.right.q[4], jointPos.right.q[5], jointPos.right.q[6]}}
              }
            }
          };
          redis.set(POSE_PUBLISH_KEY, poseJson.dump());
        } 
        catch (const std::exception &e) 
        {
          LOG_ERROR("位姿广播线程异常: {}", e.what());
        }

        // 精确补偿到 20ms：扣除本次循环耗时后 sleep 剩余时间
        auto elapsed = std::chrono::steady_clock::now() - loopStart;
        auto sleepTime = std::chrono::milliseconds(20) - elapsed;
        if (sleepTime.count() > 0) 
        {
          std::this_thread::sleep_for(sleepTime);
        }
      }
      LOG_INFO("位姿广播线程退出");
    });
  }

  // 启动时仅在 Redis 中存在旧任务且其 timestamp 早于当前时间时，返回 RETRY 并清空。
  // 否则保留该命令并入队处理。
  {
    const std::string pending = redis.get(ACTION_CHANNEL);
    if (!pending.empty()) 
    {
      try 
      {
        auto pendingJson = nlohmann::json::parse(pending);
        if (pendingJson.contains("taskID") && pendingJson.contains("timeStamp")) 
        {
          const int taskId = pendingJson["taskID"].get<int>();
          
          // 兼容两种字段名和时间戳格式（字符串或数值）
          long long taskTs = 0;
          std::string timeStr;

          if (pendingJson["timeStamp"].is_string()) 
          {
            timeStr = pendingJson["timeStamp"].get<std::string>();
            taskTs = std::stoll(timeStr);
          } 
          else 
          {
            taskTs = pendingJson["timeStamp"].get<long long>();
            timeStr = std::to_string(taskTs);
          }

          // 将毫秒时间戳转换为可读时间格式
          std::time_t seconds = taskTs / 1000;
          std::tm* tm_info = std::localtime(&seconds);
          char timeBuffer[64];
          std::strftime(timeBuffer, sizeof(timeBuffer), "%Y-%m-%d %H:%M:%S", tm_info);
          
          LOG_INFO("检测到命令 - taskID: {}, timeStamp: {} ms ({}), 类型: {}", 
                   taskId, 
                   taskTs,
                   timeBuffer,
                   "timeStamp");
          
          const long long nowTs = std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::system_clock::now().time_since_epoch()).count();
          if (taskTs < nowTs) 
          {
            nlohmann::json retryJson = {
                {"taskID", taskId},
                {"status", static_cast<int>(ExecuteStatus::RETRY)},
                {"error", "retry"}};
            LOG_INFO("启动检测到旧命令(taskID={})，返回 RETRY 并清空 Redis", taskId);
            redis.set(RESULT_CHANNEL, retryJson.dump());
            redis.set(ACTION_CHANNEL, "");
          } 
          else 
          {
            LOG_INFO("启动时检测到未处理命令，先入队");
            enqueueCommand(pending);
          }
        } 
        else 
        {
          LOG_INFO("启动时检测到未处理命令(无 timestamp)，先入队");
          enqueueCommand(pending);
        }
      } catch (const std::exception &e) {
        LOG_ERROR("解析启动 pending command 失败: {}，保留命令以便后续处理", e.what());
        enqueueCommand(pending);
      }
    } 
    else 
    {
      redis.set(ACTION_CHANNEL, "");
      LOG_INFO("机械臂启动清空指令 等待机械臂动作指令...");
    }
  }

  auto onKeyspaceEvent = [&](const std::string &key, const std::string &eventType) 
  {
    if (key != ACTION_CHANNEL || eventType != "set") return;

    std::string command = redis.get(ACTION_CHANNEL);
    if (command.empty()) return;

    try 
    {
      auto commandJson = nlohmann::json::parse(command);
      if (commandJson.contains("cmd") && commandJson["cmd"].get<int>() == 1) 
      {
        const int taskId = commandJson.value("taskID", 0);
        cancelTaskId = taskId;
        LOG_INFO("收到取消任务: {}", command);

        const ExecuteResult queryResult = TianjiAction(TianjiArmAction::CANCEL, 
                                                       commandJson.value("params", nlohmann::json::object()));
        cancel_flag = 1;
      }
    } 
    catch (const std::exception &e) 
    {
      LOG_ERROR("取消任务查询异常: {}", e.what());
      redis.set(RESULT_CHANNEL, R"({"status": "failed", "error": "取消任务内部错误"})");
    }

    LOG_INFO("收到 Redis 事件: {} -> {}，入队命令", key, eventType);
    enqueueCommand(std::move(command));
  };

  std::thread redisSubscriberThread([&]() 
  {
    if (!redis.subscribeKeyspaceEvents({ACTION_CHANNEL}, onKeyspaceEvent, shouldStop, 500)) 
    {
      LOG_ERROR("Redis keyspace subscription failed.");
    }
  });

  {
    const std::string pending = redis.get(ACTION_CHANNEL);
    if (!pending.empty()) 
    {
      LOG_INFO("启动时检测到未处理命令，先入队");
      enqueueCommand(pending);
    }
  }

  ExecuteResult result;
  while (!SignalHandler::stopFlag) 
  {
    std::string command;
    {
      std::unique_lock<std::mutex> lock(commandQueueMutex);
      commandQueueCv.wait_for(lock, std::chrono::milliseconds(500), [&] 
      {
        return !commandQueue.empty() || SignalHandler::stopFlag;
      });
      if (SignalHandler::stopFlag && commandQueue.empty()) break;
      
      // 为什么：wait_for 超时返回时不保证谓词为真，若此时队列仍为空，
      // 调用 front()/pop() 是未定义行为，会产生野指针在 command 析构时触发 free 崩溃。
      if (commandQueue.empty()) continue;
      command = std::move(commandQueue.front());
      commandQueue.pop();
    }
    if (command.empty()) continue;

    try 
    {
      auto commandJson = nlohmann::json::parse(command);
      if (commandJson.contains("cmd") && commandJson["cmd"].get<int>() == 1)
      {
        redis.set(ACTION_CHANNEL, "");
        LOG_INFO("已执行取消命令: {}, 命令直接出队", command);
        continue;
      }

      LOG_INFO("收到命令: {}", command);
      if (!commandJson.contains("taskID") || 
          !commandJson.contains("action") || 
          !commandJson.contains("params")) 
      {
        redis.set(RESULT_CHANNEL, R"({"status": "failed", "error": "Invalid command format"})");
        LOG_ERROR("命令格式无效");
        continue;
      }

      int taskId = commandJson["taskID"].get<int>();
      LOG_INFO("taskID: {}", taskId);

      // 任务时间戳(兼容字符串/数值两种格式), 供动作内部校验感知数据新鲜度使用
      long long taskTimeStamp = 0;
      if (commandJson.contains("timeStamp")) 
      {
        try 
        {
          if (commandJson["timeStamp"].is_string()) 
          {
            taskTimeStamp = std::stoll(commandJson["timeStamp"].get<std::string>());
          } 
          else 
          {
            taskTimeStamp = commandJson["timeStamp"].get<long long>();
          }
        } 
        catch (const std::exception &e) 
        {
          LOG_WARN("解析任务timeStamp失败: {}, 按0处理", e.what());
        }
      }

      auto action = static_cast<TianjiArmAction>(commandJson["action"].get<int>());
      LOG_INFO("动作: {}", static_cast<int>(action));

      auto params = commandJson["params"];
      result = TianjiAction(action, params, taskTimeStamp);
      nlohmann::json resultJson;

      if (cancel_flag == 1 && cancelTaskId == taskId)
      {
        resultJson = {{"taskID", taskId}, {"status", 7}, {"info", "cancelled"}};
        cancel_flag = 0;
        cancelTaskId = 0;
      }
      else
      {
        if (cancel_flag == 1) // 残留的取消任务 直接重置
        {
          cancel_flag = 0;
          cancelTaskId = 0;
        }

        LOG_INFO("执行结果: {}", static_cast<int>(result.status));
        switch (result.status) 
        {
          case ExecuteStatus::SUCCESS:
          {
            if (action == TianjiArmAction::TEACH) 
            {
              resultJson = 
              {
                {"status", 0},
                {"taskID", taskId},
                {"teachRst", 
                  {
                    {"left_vision_teach", result.detail.cur_left_vision_pose},
                    {"right_vision_teach", result.detail.cur_right_vision_pose},
                    {"left_pose_teach", result.detail.cur_left_flange_pose},
                    {"right_pose_teach", result.detail.cur_right_flange_pose}
                  }
                }
              };
            } 
            else if (action == TianjiArmAction::GET_CURRENT_POSE) 
            {
              resultJson = 
              {
                {"status", 0},
                {"taskID", taskId},
                {"curPos", 
                  {
                    {"left_flange_pose", result.detail.cur_left_flange_pose}, 
                    {"right_flange_pose", result.detail.cur_right_flange_pose}, 
                    {"left_joint_pose", result.detail.cur_left_joint_pose},
                    {"right_joint_pose", result.detail.cur_right_joint_pose}
                  }
                }
              };
            } 
            else 
            {
              resultJson = {{"taskID", taskId}, {"status", 0}};
            }
            break;
          }

          case ExecuteStatus::FAILED:
          {
            resultJson = {{"taskID", taskId}, {"status", 1}, {"error", "failed"}};
            break;
          }

          case ExecuteStatus::INVALID_ACTION:
          {
            resultJson = {{"taskID", taskId}, {"status", 2}, {"error", "invalid_action"}};
            break;
          }

          case ExecuteStatus::INVALID_PARAMS:
          {
            resultJson = {{"taskID", taskId}, {"status", 3}, {"error", "invalid_params"}};
            break;
          }

          case ExecuteStatus::RETRY:
          {
            resultJson = {{"taskID", taskId}, {"status", 4}, {"error", "retry"}};
            break;
          }

          case ExecuteStatus::DISABLE:
          {
            resultJson = {{"taskID", taskId}, {"status", 5}, {"error", "disable"}};
            break;
          }

          case ExecuteStatus::DO_NOT_RETRY:
          {
            resultJson = {{"taskID", taskId}, {"status", 6}, {"detail", "do not retry"}};
            break;
          }

          default: 
          {
            resultJson = {{"taskID", taskId}, {"status", 1}, {"error", "invalid_return_status"}};
            break;
          }
        }
      }
      LOG_INFO("返回结果: {}", resultJson.dump());
      redis.set(RESULT_CHANNEL, resultJson.dump());
      redis.set(ACTION_CHANNEL, "");
      LOG_INFO("任务完成，等待新指令...");
    } 
    catch (const std::exception &e) 
    {
      LOG_ERROR("主循环异常: {}", e.what());
      redis.set(RESULT_CHANNEL, R"({"status": "failed", "error": "内部错误"})");
    }
  }

  stopSubscription.store(true);
  if (redisSubscriberThread.joinable()) 
  {
    redisSubscriberThread.join();
  }
  if (posePublishThread.joinable()) {
    posePublishThread.join();
  }

  LOG_INFO("服务关闭");
  return 0;
}
