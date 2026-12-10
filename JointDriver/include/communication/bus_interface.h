#ifndef JOINT_DRIVER_COMMUNICATION_BUS_INTERFACE_H
#define JOINT_DRIVER_COMMUNICATION_BUS_INTERFACE_H

#include <cstdint>
#include <vector>

#include "common/types.h"
#include "common/error.h"

namespace joint_driver
{

class RobotManager;

class BusInterface
{
public:
    virtual ~BusInterface() = default;

    virtual uint32_t init()                                           = 0;
    virtual uint32_t start()                                          = 0;
    virtual uint32_t close()                                          = 0;
    virtual uint32_t zeroAxes(const std::array<bool, MAX_AXES>& mask) = 0;
    virtual uint32_t readJoints(JointVector& positions, uint64_t* ts) = 0;
    virtual uint32_t getPower(std::vector<bool>& enabled)             = 0;
    virtual uint32_t isMoving(std::vector<bool>& moving)              = 0;
    virtual uint32_t pushCommand(const MotorCommand& cmd)             = 0;
    virtual int getAxisCount() const                                  = 0;
    virtual bool isOperational() const                                = 0;
    virtual uint32_t getLastError() const                             = 0;
    virtual void setRobotManager(RobotManager* mgr)                   = 0;
};

} // namespace joint_driver

#endif // JOINT_DRIVER_COMMUNICATION_BUS_INTERFACE_H