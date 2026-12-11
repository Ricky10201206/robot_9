#pragma once
#include <string>
#include <thread>
#include <functional>

#define TASK_REDIS_KEY "taskGroupStatus"
#define ACTION_REDIS_KEY "actionStatus"
#define AGV_REDIS_KEY "agvState"

enum RedisDataType {
    AGV_TASK_DATA,
    AGV_ACTION_DATA,
    AGV_SELF_DATA
};

class RedisClient;

class StatusBase {
public:
    virtual ~StatusBase() = default;
    virtual void startMonitoring() = 0;
    virtual void stopMonitoring() = 0;
    virtual void parseStatus(const std::string& jsonStr, const RedisDataType& dataType) = 0;
};