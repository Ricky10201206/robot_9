#include "TaskManager.h"
#include "logger.h"
#include "../SignalHandler.h"
#include <chrono>
#include <iostream>
#include <thread>
#include "../task/MoveTask.h"
#include "../task/ActionTask.h"

TaskManager::TaskManager()
{
    
}

void TaskManager::startMonitoring()
{
    pAgvStatus = std::make_shared<AgvStatus>();
    pAgvStatus->startMonitoring();  // 启动状态监控线程
}

void TaskManager::stopWorkerThreads()
{
    pAgvStatus->stopMonitoring();
}

void TaskManager::addTask(std::shared_ptr<TaskBase> task)
{
    tasks_.push_back(task);
    LOG_INFO("task: {} is pushed", task->getTaskId());
}

bool TaskManager::AcitonTaskIsRunning(std::shared_ptr<TaskBase> task)
{
    const auto actionTask = std::dynamic_pointer_cast<ActionTask>(task);
    if (actionTask  == nullptr){
        LOG_ERROR("actionTask is nullptr");
        return true;
    }

    switch (actionTask->getActionGroup())
    {
    case AcitonGroup::WAIST_LIFT:
        return std::abs(actionTask->getLiftHeight() - pAgvStatus->getActionStatus().liftHeight) > 0.1;
    case AcitonGroup::WAIST_ANGLE:
        return std::abs(actionTask->getWaistAngle() - pAgvStatus->getActionStatus().waistAngle) > 0.1;
    case AcitonGroup::HEAD_VER:
        return std::abs(actionTask->getPitchAngle() - pAgvStatus->getActionStatus().pitchAngle) > 0.1;
    case AcitonGroup::HEAD_HOR:
        return std::abs(actionTask->getRotationAngle() - pAgvStatus->getActionStatus().rotationAngle) > 0.1;
    case AcitonGroup::WAIST_LIFT_AND_WAIST_ANGLE:
        return std::abs(actionTask->getLiftHeight() - pAgvStatus->getActionStatus().liftHeight) > 0.1 ||
               std::abs(actionTask->getWaistAngle() - pAgvStatus->getActionStatus().waistAngle) > 0.1;
    case AcitonGroup::WAIST_LIFT_AND_HEAD_VER:
        return std::abs(actionTask->getLiftHeight() - pAgvStatus->getActionStatus().liftHeight) > 0.1 ||
               std::abs(actionTask->getPitchAngle() - pAgvStatus->getActionStatus().pitchAngle) > 0.1;
    case AcitonGroup::WAIST_ANGLE_AND_HEAD_VER:
        return std::abs(actionTask->getWaistAngle() - pAgvStatus->getActionStatus().waistAngle) > 0.1 ||
               std::abs(actionTask->getPitchAngle() - pAgvStatus->getActionStatus().pitchAngle) > 0.1;
    default:
        return false;
    }

    return false;
}

void TaskManager::buildMoveTask(const int &taskId, const double &x, const double &y, const double &angle)
{
    auto moveTask = std::make_shared<MoveTask>();
    moveTask->setTarget(taskId, x, y, angle);
    addTask(moveTask);
}

void TaskManager::buildActionTask(const AcitonGroup &actionGroup, const double &param1, const double &param2)
{
    auto actionTask = std::make_shared<ActionTask>();
    actionTask->setTarget(actionGroup, param1, param2);
    addTask(actionTask);
}

void TaskManager::executeTasks() {
    for (auto& task : tasks_) {
        // 任务执行
        task->start();

        switch (task->getTaskType())
        {
        case TaskType::MOVE:
        {
            while (TaskStatus::NO_START == pAgvStatus->getTaskStatusByTaskId(task->getTaskId())
                || TaskStatus::RUNING == pAgvStatus->getTaskStatusByTaskId(task->getTaskId()))
            {
                if (SignalHandler::stopFlag)
                {
                    task->cancel();
                    LOG_INFO("[TaskManager] task_cmd_id: {}, task_id: {} canceled",
                             task->getTaskGroupCmdID(), task->getTaskId());
                    tasks_.clear();
                    return;
                }

                // 若任务未开始或者正在执行中，则等待任务完成
                LOG_INFO("task_cmd_id: {}, task_id: {} is running", task->getTaskGroupCmdID(),
                         task->getTaskId());

                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            }
            LOG_INFO("[TaskManager] task_cmd_id: {}, task_id: {} finished", task->getTaskGroupCmdID(),
                     task->getTaskId());
            
        }
            break;
        case TaskType::ACTION:
        {
            while (AcitonTaskIsRunning(task))
            {
                if (SignalHandler::stopFlag)
                {
                    //task->cancel(); // 执行机构任务取消待完善，TODO
                    LOG_INFO("[ActionTask] ActionTask stop");
                    tasks_.clear();
                    return;
                }

                // 若任务未开始或者正在执行中，则等待任务完成
                LOG_INFO("[ActionTask] ActionTask is running");
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            }
            
            LOG_INFO("[TaskManager] task: {} finished", task->getTaskId());
        }
            break;
        default:
            break;
        }
        
    }
    tasks_.clear();
}