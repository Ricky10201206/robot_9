#pragma once
#include <vector>

#define INVALID_VALUE -1

// 任务状态值
enum class TaskStatus {
  NO_START = 0,        // 未开始
  RUNING = 1,          // 执行中
  FINISHED = 2,        // 已完成
  CANCELED = 3,        // 已取消
  ABNORMAL_FINISH = 4, // 异常完成
  FORCED_FINISH = 5    // 强制完成
};

enum class TaskType {
  MOVE = 0,  // 底盘移动
  ACTION = 1 // 执行机构动作
};

struct TaskInfo {
  int cycleNumber;
  TaskStatus status;
  int taskId;
};

// agv上报的底盘任务状态
struct TaskGroupStatus {
  std::string taskGroupCmdID_;             // 任务组指令id
  std::string taskGroupId_;                // 任务组id
  std::string taskGroupName_;              // 任务组名称
  int curCycleNumber_;                     // 当前循环id
  int cycleTotalNumber_;                   // 任务组总循环数
  std::vector<TaskInfo> stTaskStatusList_; // 任务组任务状态列表

  TaskGroupStatus()
      : taskGroupCmdID_(""), taskGroupId_(""), taskGroupName_(""),
        curCycleNumber_(0), cycleTotalNumber_(0) {}
};

enum class AcitonGroup {
  UNDEFINE = 0,                   // 无效值
  WAIST_LIFT = 1,                 // 腰部升降
  WAIST_ANGLE = 2,                // 腰部俯仰
  HEAD_HOR = 3,                   // 头部水平旋转
  HEAD_VER = 4,                   // 头部俯仰
  WAIST_LIFT_AND_WAIST_ANGLE = 5, // 腰部升降 + 腰部俯仰
  WAIST_LIFT_AND_HEAD_VER = 6,    // 腰部升降 + 头部俯仰
  WAIST_ANGLE_AND_HEAD_VER = 7,   // 腰部俯仰 + 头部俯仰
};

// agv上报的执行机构状态
struct ActionStatus {
  double liftHeight;       // 腰部升降高度，单位:mm
  double waistAngle;       // 腰部俯仰角度，单位:度
  double rotationAngle;    // 头部水平旋转角度，单位:度
  double pitchAngle;       // 头部俯仰角度，单位:度
  double leftHandCurrent;  // 左手当前电流值，单位：安培
  double rightHandCurrent; // 右手当前电流值，单位：安培
  ActionStatus()
      : liftHeight(INVALID_VALUE), waistAngle(INVALID_VALUE),
        rotationAngle(INVALID_VALUE), pitchAngle(INVALID_VALUE),
        leftHandCurrent(INVALID_VALUE), rightHandCurrent(INVALID_VALUE) {}
};

struct BatteryInfo {
  double current; // 当前电流值，单位：安培
  double power;   // 当前电量，单位：未知，最好百分比
  BatteryInfo() : current(INVALID_VALUE), power(INVALID_VALUE) {}
};

struct FaultDetail {
  int code;                // 错误码
  std::string description; // 错误描述
  int module;              // 错误模块id
};

struct Position {
  double x;     // 当前x坐标，单位：米
  double y;     // 当前y坐标，单位：米
  double angle; // 角度，单位：弧度

  Position() : x(INVALID_VALUE), y(INVALID_VALUE), angle(INVALID_VALUE) {}
};

struct VelInfo {
  double vx; // x轴速度，单位：米/秒
  double vy; // y轴速度，单位：米/秒
  double w;  // 角速度，单位：弧度/秒
};

// agv状态信息
struct AgvState {
  std::string agvId;                     // agv编号
  BatteryInfo batteryInfo;               // 电池信息
  bool fault;                            // 是否故障
  std::vector<FaultDetail> faultDetails; // 错误详情
  int loadState;
  int mode;          // 模式,1表示手动模式，其他为自动
  Position position; // 位置信息
  int safety; // 0是安全防护未触发，1安全防护减速区触发，2安全防护停止区触发
  VelInfo velInfo; // 速度信息
};
