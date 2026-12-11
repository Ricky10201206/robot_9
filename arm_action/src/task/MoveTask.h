#pragma once
#include "TaskBase.h"
#include <nlohmann/json.hpp>

using json = nlohmann::json;

class MoveTask : public TaskBase {
public:

    MoveTask();
    void start() override;
    void cancel() override;

    void setTarget(const int& taskId, const double& x, const double& y, const double& angle);

private:

    double tar_x_;  // 单位：m
    double tar_y_;  // 单位：m
    double tar_angle_;  // 单位：弧度
};