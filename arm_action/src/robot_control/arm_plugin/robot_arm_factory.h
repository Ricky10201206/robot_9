#pragma once

#include "HCRobot.h"

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

// 臂机器人创建抽象：tianji_real（真机）/ tianji_sim（仿真）等插件实现此工厂注册。
// 工厂只负责"怎么造 + 生命周期"，接口复用 RobotInterface，不新增抽象。
using RobotArmCreator = std::function<std::unique_ptr<RobotInterface>()>;

class RobotArmFactory 
{
  public:
    static RobotArmFactory &instance();

    void registerPlugin(const std::string &name, RobotArmCreator creator);

    // 按 GlobalConfig::config.arm_backend 创建对应后端；未注册或创建失败抛异常
    static std::unique_ptr<RobotInterface> create();

    static std::vector<std::string> registeredBackends();

  private:
    RobotArmFactory() = default;

    std::mutex mutex_;
    std::unordered_map<std::string, RobotArmCreator> creators_;
};

#define ROBOT_ARM_REGISTER_PLUGIN(backend_name, creator_expr)                  \
  namespace {                                                                    \
  struct RobotArmPluginReg_##backend_name {                                    \
    RobotArmPluginReg_##backend_name() {                                       \
      RobotArmFactory::instance().registerPlugin(#backend_name, creator_expr); \
    }                                                                          \
  };                                                                           \
  static RobotArmPluginReg_##backend_name                                      \
      g_robot_arm_plugin_reg_##backend_name;                                   \
  }
