#include <iostream>
#include <signal.h>
#include <atomic>
#include <getopt.h>

#include "joint_driver.h"
#include "redis_bridge.h"
#include <filesystem>

namespace fs = std::filesystem;

std::shared_ptr<RedisBridge> g_bridge;

void signalHandler(int)
{
    JOINT_LOG_WARN("Signal received, stopping...");
    if (g_bridge) g_bridge->stop();
}

int main(int argc, char** argv)
{
    bool debug_mode = false;
    std::string config_file;
    for (uint i = 1; i < argc; ++i)
    {
        if (strcmp(argv[i], "-d") == 0 || strcmp(argv[i], "-D") == 0 || strcmp(argv[i], "--debug") == 0)
            debug_mode = true;
        else if (strcmp(argv[i], "-c") == 0 && i + 1 < argc) config_file = argv[++i];
    }
    fs::path rel_path  = "config/config.yaml";
    fs::path exe_dir   = fs::canonical("/proc/self/exe").parent_path().parent_path().parent_path();
    fs::path full_path = exe_dir / rel_path;
    if (config_file.empty()) config_file = full_path.string();

    // Setup signal handlers
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    // Initialize logger
    joint_driver::Logger::setDebugMode(debug_mode);
    JOINT_LOG_INFO("JointDriver Redis Bridge starting ...");
    // joint_driver::Logger::setup("./logs", debug_mode);

    try
    {
        // Load configurations
        joint_driver::JointConfig config;
        if (!joint_driver::JointConfig::fromYAML(config_file, config)) return 1;

        // Create robot manager
        auto manager = std::make_shared<joint_driver::RobotManager>();
        uint32_t ret = manager->init(config);
        if (ret != joint_driver::SUCCESS)
        {
            JOINT_LOG_ERROR("Failed to init manager: {}!", joint_driver::getErrorDesc(ret));
            return 1;
        }

        // Create Redis wrapper
        auto redis = std::make_shared<RedisWrapper>("127.0.0.1", 6379, "");
        redis->enableKeyspaceNotifications();

        // // Create and run bridge
        g_bridge = std::make_shared<RedisBridge>(manager, redis);
        // g_bridge->setKey("head_control", "head_result", "head_status");
        g_bridge->startSubscription();
        g_bridge->run();

        // 关键：显式清理顺序
        JOINT_LOG_INFO("Main: stopping bridge...");
        g_bridge.reset(); // 释放 bridge

        manager->close();
        JOINT_LOG_INFO("Main: stopping manager...");
        manager.reset(); // 释放 manager, 这会触发 EtherCATAdapter::close()

        JOINT_LOG_INFO("Main: stopping redis...");
        redis.reset(); // 最后释放 redis
    }
    catch (const std::exception& e)
    {
        JOINT_LOG_ERROR("Redis Bridge Exception: {}!", e.what());
        return 1;
    }

    JOINT_LOG_INFO("Redis Bridge Exited.");
    return 0;
}