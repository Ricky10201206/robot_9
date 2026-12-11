#include "ActionTask.h"

ActionTask::ActionTask()
    : liftHeight_(INVALID_VALUE)
    , waistAngle_(INVALID_VALUE)
    , rotationAngle_(INVALID_VALUE)
    , pitchAngle_(INVALID_VALUE)
    , leftHandCurrent_(INVALID_VALUE)
    , rightHandCurrent_(INVALID_VALUE)
    , actionGroup_(AcitonGroup::UNDEFINE)
    , ctrlType_(0)
{
    taskType_ = TaskType::ACTION;
}

int ActionTask::makeCtrlType(bool useLiftHeight,
                             bool useWaistAngle,
                             bool useRotationAngle,
                             bool usePitchAngle,
                             bool useLeftHandCurrent,
                             bool useRightHandCurrent)
{
    int ctrlType = 0;
    if (useLiftHeight)        ctrlType |= (1 << 0);  // bit 0
    if (useWaistAngle)        ctrlType |= (1 << 1);  // bit 1
    if (useRotationAngle)     ctrlType |= (1 << 2);  // bit 2
    if (usePitchAngle)        ctrlType |= (1 << 3);  // bit 3
    if (useLeftHandCurrent)   ctrlType |= (1 << 4);  // bit 4
    if (useRightHandCurrent)  ctrlType |= (1 << 5);  // bit 5
    return ctrlType;
}

void ActionTask::start()
{
    json taskJson;

    // 填充各个参数字段
    taskJson["liftHeight"] = liftHeight_;
    taskJson["waistAngle"] = waistAngle_;
    taskJson["rotationAngle"] = rotationAngle_;
    taskJson["pitchAngle"] = pitchAngle_;
    taskJson["leftHandCurrent"] = leftHandCurrent_;
    taskJson["rightHandCurrent"] = rightHandCurrent_;
    taskJson["ctrlType"] = ctrlType_; 
    
    redisClient_.set("actionCmd", taskJson.dump());

    std::printf("[ActionTask] actionGroup: %d started\n", (int)actionGroup_);
}

void ActionTask::cancel() {
    // 可以发送取消命令或更新状态
}

void ActionTask::setTarget(const AcitonGroup &actionGroup, const double &param1, const double &param2)
{
    actionGroup_ = actionGroup;
    switch (actionGroup_)
    {
    case AcitonGroup::WAIST_LIFT:
        liftHeight_ = param1;
        ctrlType_ = makeCtrlType(true, false, false, false, false, false);
        break;
    case AcitonGroup::WAIST_ANGLE:
        waistAngle_ = param1;
        ctrlType_ = makeCtrlType(false, true, false, false, false, false);
        break;
    case AcitonGroup::HEAD_HOR:
        rotationAngle_ = param1;
        ctrlType_ = makeCtrlType(false, false, true, false, false, false);
        break;
    case AcitonGroup::HEAD_VER:
        pitchAngle_ = param1;
        ctrlType_ = makeCtrlType(false, false, false, true, false, false);
        break;
    case AcitonGroup::WAIST_LIFT_AND_WAIST_ANGLE:
        liftHeight_ = param1;
        waistAngle_ = param2;
        ctrlType_ = makeCtrlType(true, true, false, false, false, false);
        break;
    case AcitonGroup::WAIST_LIFT_AND_HEAD_VER:
        liftHeight_ = param1;
        pitchAngle_ = param2;
        ctrlType_ = makeCtrlType(true, false, false, true, false, false);
        break;
    case AcitonGroup::WAIST_ANGLE_AND_HEAD_VER:
        waistAngle_ = param1;
        pitchAngle_ = param2;
        ctrlType_ = makeCtrlType(false, true, false, true, false, false);
        break;
    default:
        break;
    }

}
