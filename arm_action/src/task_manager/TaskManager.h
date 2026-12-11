#pragma once
#include "../task/TaskBase.h"
#include "../status/AgvStatus.h"

#include <memory>

class TaskManager {
public:

    TaskManager();
    
    void executeTasks();

    void startMonitoring();

    void stopWorkerThreads();

    void buildMoveTask(const int& taskId, const double& x, const double& y, const double& angle);

    void buildActionTask(const AcitonGroup& actionGroup, const double& param1, const double& param2 = 0);

private:
    std::vector<std::shared_ptr<TaskBase>> tasks_;
    std::vector<std::thread> taskThreads_;

    std::shared_ptr<AgvStatus> pAgvStatus;

    void addTask(std::shared_ptr<TaskBase> task);

    bool AcitonTaskIsRunning(std::shared_ptr<TaskBase> task);

};