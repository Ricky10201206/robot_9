#include <iostream>
#include <cmath>
#include <algorithm>
#include "RelPushBox.h"

// =================  配置参数 =================
const double DT = 0.01;              // 步长
const double TOTAL_TIME = 10.0;       // 超时总时间

// 控制目标
const double TARGET_X = 2.0;          // 目标位置
const double TARGET_THETA = -M_PI/6;  // 目标角度：-30度

// 运动参数
const double PUSH_SPEED = 0.15;       // 推箱子的速度
const double ROTATE_SPEED = 0.05;     // 旋转的速度

// PID 参数 (需要根据实际效果调整)
const double KP = 5.0;
const double KI = 0.0;
const double KD = 1.0;
const double OUTPUT_LIMIT = 0.1;      // 偏置量的限幅 (防止推歪了)
