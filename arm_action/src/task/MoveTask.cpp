#include "MoveTask.h"

#include "logger.h"

MoveTask::MoveTask()
{
    taskType_ = TaskType::MOVE;
}

void MoveTask::start()
{
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();

    // 构建 taskList 数组
    json taskList = json::array();

    // 第一个任务项，没用到这个任务，可以随意设置
    json task1;
    task1["taskID"] = 999;
    task1["dest"]["x"] = 1;
    task1["dest"]["y"] = 1;
    task1["dest"]["angle"] = 1;
    task1["dest"]["stationName"] = "temp";
    task1["dest"]["stationID"] = -1;
    task1["actionType"] = 1;
    task1["wait"] = 1;

    // 第二个任务项
    json task2;
    task2["taskID"] = taskId_;
    task2["dest"]["x"] = tar_x_;
    task2["dest"]["y"] = tar_y_;
    task2["dest"]["angle"] = tar_angle_;
    task2["dest"]["stationName"] = "";
    task2["dest"]["stationID"] = 1;
    task2["actionType"] = 1;
    task2["wait"] = 1;

    // 添加到 taskList
    taskList.push_back(task1);  
    taskList.push_back(task2);

    int timestampInt = static_cast<int>(milliseconds);
    taskGroupCmdID_ = std::to_string(timestampInt);

    // 构建主任务 JSON
    json taskJson;
    taskJson["taskGroupID"] = "taskGroup1";
    taskJson["taskGroupCmdID"] = taskGroupCmdID_.c_str();  // 每次发送这个 ID 都需要不同
    taskJson["taskStartTimeStamp"] = static_cast<int64_t>(milliseconds); // 时间戳
    taskJson["taskGroupName"] = "abc";
    taskJson["cycleTime"] = 1;
    taskJson["taskList"] = taskList;
    taskJson["taskGroupCmd"] = 1;  // 1 启动，2 取消

    // 存储到 Redis
    redisClient_.set("taskGroupCmd", taskJson.dump());

    LOG_INFO("[MoveTask] task_cmd_id: {}, task_id: {} start", getTaskGroupCmdID(), getTaskId());
}

void MoveTask::cancel() {
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();

    // 构建主任务 JSON
    json taskJson;
    taskJson["taskGroupID"] = "taskGroup1";
    taskJson["taskGroupCmdID"] = taskGroupCmdID_.c_str();  // 每次发送这个 ID 都需要不同
    taskJson["taskStartTimeStamp"] = static_cast<int64_t>(milliseconds); // 时间戳
    taskJson["taskGroupName"] = "abc";
    taskJson["cycleTime"] = 1;
    taskJson["taskGroupCmd"] = 2;  // 1 启动，2 取消

    // 存储到 Redis
    redisClient_.set("taskGroupCmd", taskJson.dump());
}

void MoveTask::setTarget(const int &taskId, const double &x, const double &y, const double &angle)
{
    taskId_ = taskId;
    tar_x_ = x;
    tar_y_ = y;
    tar_angle_ = angle;
}
