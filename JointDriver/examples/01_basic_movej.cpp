#include "joint_driver.h"
#include <iostream>
#include <thread>
#include <chrono>

int main(int argc, char** argv)
{
    std::string config_file = "config/arm_config.yaml";
    if (argc > 1) { config_file = argv[1]; }

    std::cout << "Loading config from: " << config_file << std::endl;

    // try
    // {
    //     // Load configuration
    //     auto config = joint_driver::JointConfig::fromYAML(config_file);
    //     config.print();

    //     // Create driver
    //     joint_driver::RobotDriver driver;

    //     // Initialize driver
    //     uint32_t ret = driver.init(config);
    //     if (ret != joint_driver::SUCCESS)
    //     {
    //         std::cerr << "Failed to init driver: 0x" << std::hex << ret << std::endl;
    //         return 1;
    //     }

    //     // Power on
    //     ret = driver.powerOn();
    //     if (ret != joint_driver::SUCCESS)
    //     {
    //         std::cerr << "Failed to power on: 0x" << std::hex << ret << std::endl;
    //         return 1;
    //     }

    //     // Wait a bit for motors to enable
    //     std::this_thread::sleep_for(std::chrono::milliseconds(500));

    //     // Move to target positions (degrees converted to radians)
    //     joint_driver::JointVector target(config.dof);
    //     target << 30.0 * joint_driver::DEG2RAD, 45.0 * joint_driver::DEG2RAD, 60.0 * joint_driver::DEG2RAD;

    //     std::cout << "Moving to target: ";
    //     for (int i = 0; i < config.dof; ++i) { std::cout << target(i) * joint_driver::RAD2DEG << " "; }
    //     std::cout << " deg" << std::endl;

    //     ret = driver.moveJ(target, 0.5);
    //     if (ret != joint_driver::SUCCESS) { std::cerr << "Move failed: 0x" << std::hex << ret << std::endl; }

    //     // Print final status
    //     driver.infoStatus();

    //     // Power off
    //     driver.powerOff();
    // }
    // catch (const std::exception& e)
    // {
    //     std::cerr << "Error: " << e.what() << std::endl;
    //     return 1;
    // }

    return 0;
}