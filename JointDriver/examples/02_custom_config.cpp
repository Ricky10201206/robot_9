/**
 * @file 02_custom_config.cpp
 * @brief Example: programmatic configuration without YAML
 */

#include "joint_driver.h"
#include "communication/sim_adapter.h"
#include <iostream>

int main()
{
    using namespace joint_driver;

    // Create configuration programmatically
    // JointConfig config;
    // config.name          = "Custom6DOF";
    // config.dof           = 6;
    // config.use_cartesian = true;

    // // Set joint limits (radians)
    // config.joint_min  = JointVector::Constant(6, -M_PI);
    // config.joint_max  = JointVector::Constant(6, M_PI);
    // config.joint_home = JointVector::Zero(6);
    // config.max_vels   = JointVector::Constant(6, 1.0);
    // config.max_accs   = JointVector::Constant(6, 5.0);

    // // DH parameters for a 6-DOF arm (example)
    // config.dh.a     = {0, 0, 0, 0, 0, 0};
    // config.dh.alpha = {M_PI / 2, 0, M_PI / 2, -M_PI / 2, M_PI / 2, 0};
    // config.dh.d     = {0.1, 0, 0.2, 0, 0.1, 0.05};
    // config.dh.theta = {0, 0, 0, 0, 0, 0};

    // // Use simulation mode
    // config.comm.type = CommConfig::Type::Sim;

    // // Control parameters
    // // config.control.control_freq_hz  = 50.0;
    // // config.control.ethercat_freq_hz = 500.0;

    // config.print();

    // // Create driver
    // RobotDriver driver;
    // driver.init(config);

    // // Connect to simulation
    // // auto bus = std::make_unique<SimAdapter>(config.comm.sim);
    // // driver.connect(std::move(bus));

    // driver.powerOn();

    // // Move to zero position
    // driver.moveJ(config.joint_home, 0.5);

    // // Move to some target
    // JointVector target(6);
    // target << 0.5, 0.3, 0.2, 0.1, 0.0, 0.0;
    // driver.moveJ(target, 0.3);

    // driver.infoStatus();
    // driver.powerOff();

    return 0;
}