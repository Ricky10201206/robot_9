#ifndef ARMCONTROL_H
#define ARMCONTROL_H
#include "tianji_robot.h"
#include <cstdio>
#include <iostream>
#include <memory>
#include <sstream>
#include <random>


class ArmControl
{
public:
    explicit ArmControl();
    ~ArmControl();
    bool init(std::string &ip);
    bool setMode(int mode);
    bool getCurrentJoint(std::vector<std::vector<double>> &joints);
    bool getCurrentCartesian(std::vector<std::vector<double>> &cartes);
    bool zeroArm(const bool left_flag);
    bool movePoseByJoint(const DUL_CartesianPos &tar_carte, OptParams &opt);
    bool homeBoth();
    void moveJ(const std::vector<std::vector<double>> &joints);

private:
    std::unique_ptr<RobotInterface> m_robot;
    bool m_initialized;
};

#endif // ARMCONTROL_H
