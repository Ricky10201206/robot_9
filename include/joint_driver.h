#ifndef JOINT_DRIVER_H
#define JOINT_DRIVER_H

#include "robot.h"
#include "robot_manager.h"
#include "common/types.h"
#include "common/error.h"
#include "common/config.h"
#include "communication/bus_interface.h"
#if defined(JOINT_DRIVER_USE_ETHERCAT)
#  include "communication/ethercat_adapter.h"
#elif defined(JOINT_DRIVER_USE_CAN)
#  include "communication/can_adapter.h"
#elif defined(JOINT_DRIVER_USE_SIM)
#  include "communication/sim_adapter.h"
#else
#  error "No communication backend defined."
#endif
#include "motion/kinematics.h"
#include "motion/trajectory.h"
#include "utils/logger.h"
#include "utils/simple_queue.h"

#endif // JOINT_DRIVER_H