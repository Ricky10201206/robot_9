#include "arm_plugin/robot_arm_factory.h"

#include "tianji_robot.h"
#include "logger.h"

namespace {
  struct TianjiRealArmPlugin 
  {
    TianjiRealArmPlugin() 
    {
      RobotArmFactory::instance().registerPlugin("tianji_real", []() 
      {
        auto robot = tianji_robotFactory::CreateRobot();
        if (!robot) 
        {
          LOG_ERROR(
              "[TianjiRealArmPlugin] tianji_robotFactory::CreateRobot returned "
              "null");
        }
        return robot;
      });
    }
  };

  static TianjiRealArmPlugin g_tianji_real_arm_plugin;
}
