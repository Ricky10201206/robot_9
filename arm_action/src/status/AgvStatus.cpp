#include "AgvStatus.h"
#include "../SignalHandler.h"
#include "../redis/RedisClient.h"
#include "logger.h"
#include <chrono>
#include <iostream>
#include <nlohmann/json.hpp>
#include <thread>

using json = nlohmann::json;

AgvStatus::~AgvStatus() {}

void AgvStatus::startMonitoring() {
  LOG_INFO("[AgvStatus] Monitoring thread started.");
  workerThread_ = std::thread(&AgvStatus::run, this);
}

void AgvStatus::stopMonitoring() {
  if (workerThread_.joinable()) {
    workerThread_.join();
    LOG_INFO("[AgvStatus] Thread exiting.");
  }
}

TaskStatus AgvStatus::getTaskStatusByTaskId(const int &taskId) {
  for (const auto &taskListInfo : taskGroupStatus.stTaskStatusList_) {
    if (taskListInfo.taskId == taskId) {
      return taskListInfo.status;
    }
  }
  LOG_WARN("[AgvStatus] TaskId: {} not found", taskId);
  return TaskStatus::NO_START;
}

void AgvStatus::run() {
  RedisClient &redis = RedisClient::getInstance();

  while (!SignalHandler::stopFlag) {
    std::string data = redis.get(TASK_REDIS_KEY);
    if (!data.empty()) {
      parseStatus(data, AGV_TASK_DATA);
    }

    data = redis.get(ACTION_REDIS_KEY);
    if (!data.empty()) {
      parseStatus(data, AGV_ACTION_DATA);
    }

    data = redis.get(AGV_REDIS_KEY);
    if (!data.empty()) {
      parseStatus(data, AGV_SELF_DATA);
    }

    std::this_thread::sleep_for(
        std::chrono::milliseconds(400)); // 400ms轮询一次
  }
  LOG_INFO("[AgvStatus] Monitoring thread stop");
}

void AgvStatus::parseStatus(const std::string &jsonStr,
                            const RedisDataType &dataType) {
  try {
    json j = json::parse(jsonStr);
    switch (dataType) {
    case AGV_TASK_DATA: {
      taskGroupStatus.curCycleNumber_ = j.value("curCycleNumber", 1);
      taskGroupStatus.cycleTotalNumber_ = j.value("cycleTotalNumber", 1);
      taskGroupStatus.taskGroupCmdID_ = j.value("taskGroupCmdID", "");
      taskGroupStatus.taskGroupId_ = j.value("taskGroupID", "");
      taskGroupStatus.taskGroupName_ = j.value("taskGroupName", "");

      taskGroupStatus.stTaskStatusList_.clear();
      for (auto &item : j["taskStatusList"]) {
        TaskInfo info;
        info.cycleNumber = item.value("cycleNumber", 1);
        info.status = static_cast<TaskStatus>(item.value("status", 0));
        info.taskId = item.value("taskID", INVALID_VALUE);
        taskGroupStatus.stTaskStatusList_.push_back(info);
      }
      // std::cout << "[AgvStatus] TaskState: " << jsonStr << std::endl;

    } break;
    case AGV_ACTION_DATA: {
      actionStatus.liftHeight = j.value("liftHeight", INVALID_VALUE);
      actionStatus.waistAngle = j.value("waistAngle", INVALID_VALUE);
      actionStatus.rotationAngle = j.value("rotationAngle", INVALID_VALUE);
      actionStatus.pitchAngle = j.value("pitchAngle", INVALID_VALUE);
      actionStatus.leftHandCurrent = j.value("leftHandCurrent", INVALID_VALUE);
      actionStatus.rightHandCurrent =
          j.value("rightHandCurrent", INVALID_VALUE);
      // std::cout << "[AgvStatus] actionState: " << jsonStr << std::endl;
    } break;
    case AGV_SELF_DATA: {
      agvState.agvId = j.value("agvID", "");

      // 解析 battery 子对象
      if (j.contains("battery") && j["battery"].is_object()) {
        auto batteryObj = j["battery"];
        agvState.batteryInfo.current = batteryObj.value("current", 0.0);
        agvState.batteryInfo.power = batteryObj.value("power", 0.0);
      }

      // fault 布尔值
      agvState.fault = j.value("fault", false);

      // faultDetail 数组
      agvState.faultDetails.clear();
      if (j.contains("faultDetail") && j["faultDetail"].is_array()) {
        for (auto &item : j["faultDetail"]) {
          FaultDetail fd;
          fd.code = item.value("code", 0);
          fd.description = item.value("message", "");
          fd.module = item.value("module", 0);
          agvState.faultDetails.push_back(fd);
        }
      }

      // loadState 和 mode
      agvState.loadState = j.value("loadState", 0);
      agvState.mode = j.value("mode", 0);

      // position 子对象
      if (j.contains("position") && j["position"].is_object()) {
        auto posObj = j["position"];
        agvState.position.angle = posObj.value("angle", INVALID_VALUE);
        agvState.position.x = posObj.value("x", INVALID_VALUE);
        agvState.position.y = posObj.value("y", INVALID_VALUE);
      }

      // safety
      agvState.safety = j.value("safety", 0);

      // velocity 子对象
      if (j.contains("velocity") && j["velocity"].is_object()) {
        auto velObj = j["velocity"];
        agvState.velInfo.vx = velObj.value("vx", INVALID_VALUE);
        agvState.velInfo.vy = velObj.value("vy", INVALID_VALUE);
        agvState.velInfo.w = velObj.value("w", INVALID_VALUE);
      }

      LOG_DEBUG("[AgvStatus] agvState: {}", jsonStr);
    } break;
    default:
      break;
    }
  } catch (...) {
    LOG_ERROR("Failed to parse JSON in TaskStatus");
  }
}