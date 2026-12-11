#include "arm_plugin/robot_arm_factory.h"

#include "tianji_sim_robot.h"
#include "logger.h"

namespace {
  // 与 HC_ROBOT/src/plugins/arm_robot_sim_plugin.cpp 同路径：
  // RobotFactory1::CreateRobot(TIANJI_SIM) → tianji_sim_robot（内部走 hc_sim ROS2 API）。
  struct TianjiSimArmPlugin 
  {
    TianjiSimArmPlugin() 
    {
      RobotArmFactory::instance().registerPlugin("tianji_sim", []() 
      {
        auto robot = RobotFactory1::CreateRobot(RobotType_tianji::TIANJI_SIM);
        if (!robot) 
        {
          LOG_ERROR(
              "[TianjiSimArmPlugin] RobotFactory1::CreateRobot(TIANJI_SIM) "
              "returned null");
        }
        return robot;
      });
    }
  };

  static TianjiSimArmPlugin g_tianji_sim_arm_plugin;
}
