#pragma once
#include "TaskBase.h"
#include <nlohmann/json.hpp>

using json = nlohmann::json;

class ActionTask : public TaskBase {
public:
    ActionTask();
    void start() override;
    void cancel() override;

    void setTarget(const AcitonGroup& actionGroup, const double& param1, const double& param2 = 0);

    // start 获取任务值
    AcitonGroup getActionGroup() const {return actionGroup_;}
    double getLiftHeight() const {return liftHeight_;}
    double getWaistAngle() const {return waistAngle_;}
    double getRotationAngle() const {return  rotationAngle_;}
    double getPitchAngle() const {return pitchAngle_;}
    // end

private:
    double liftHeight_;  // 腰部升降高度，mm
    double waistAngle_;  // 腰部俯仰角度，度
    double rotationAngle_;  // 头部水平旋转角度，度
    double pitchAngle_;  // 头部俯仰角度，度
    double leftHandCurrent_;  // 左手电流，mA
    double rightHandCurrent_; // 右手电流，mA
    AcitonGroup actionGroup_;   // 机构组合,枚举

    int ctrlType_;  // 执行机构控制类型

    int makeCtrlType(bool liftHeight, bool waistAngle, bool rotationAngle, bool pitchAngle, bool leftHandCurrent, bool rightHandCurrent);

};