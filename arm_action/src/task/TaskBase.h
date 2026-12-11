#pragma once
#include <string>
#include <memory>
#include "../redis/RedisClient.h"
#include "TaskTypes.h"

class RedisClient;

class TaskBase {
public:
    virtual ~TaskBase() = default;
    virtual void start() = 0;
    virtual void cancel() = 0;
    void setTaskId(int id) { taskId_ = id; }
    int getTaskId() const { return taskId_; }
    std::string getTaskGroupCmdID() const { return taskGroupCmdID_; }
    TaskType getTaskType() const { return taskType_; }

protected:
    int taskId_;

    std::string taskGroupCmdID_;  // 任务组id

    TaskType taskType_;

    RedisClient& redisClient_ = RedisClient::getInstance();
};