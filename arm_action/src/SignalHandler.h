#pragma once
#include <atomic>
#include <csignal>
#include <condition_variable>
#include <chrono>

class SignalHandler {
public:
    static std::atomic<bool> stopFlag;
    static std::condition_variable exitCondition;

    static void init();
    static void signalHandler(int signal);
};