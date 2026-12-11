#pragma once
#include "StatusBase.h"
#include <string>
#include <thread>
#include <vector>

#include "../task/TaskTypes.h"

class AgvStatus : public StatusBase {
public:
  ~AgvStatus();
  void startMonitoring() override;
  void stopMonitoring() override;
  TaskStatus getTaskStatusByTaskId(const int &taskId);
  inline ActionStatus getActionStatus() const { return actionStatus; }

private:
  TaskGroupStatus taskGroupStatus; // 底盘任务状态

  ActionStatus actionStatus; // 执行机构状态

  AgvState agvState; // agv本体状态

  std::thread workerThread_;

  void run();
  void parseStatus(const std::string &jsonStr,
                   const RedisDataType &dataType) override;
};