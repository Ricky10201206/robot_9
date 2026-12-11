#include "SignalHandler.h"
#include <chrono>
#include <iostream>

// 定义一个原子布尔变量作为停止标志,初始值为false
std::atomic<bool> SignalHandler::stopFlag(false);
// 定义条件变量用于线程同步
std::condition_variable SignalHandler::exitCondition;

// 信号处理函数
void SignalHandler::signalHandler(int signal) {
  // 当收到SIGINT(Ctrl+C)或SIGTERM信号时
  if ((signal == SIGINT || signal == SIGTERM)) {
    // 设置停止标志为true
    stopFlag = true;
    // 通知所有等待的线程
    exitCondition.notify_all();
  }
}

// 初始化信号处理
void SignalHandler::init() {
  // 创建sigaction结构体
  struct sigaction sa;
  // 设置信号处理函数
  sa.sa_handler = signalHandler;
  // 清空标志位
  sa.sa_flags = 0;
  // 清空信号掩码
  sigemptyset(&sa.sa_mask);
  // 注册SIGINT(Ctrl+C)信号处理
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  sigaction(SIGQUIT, &sa, nullptr);
}
