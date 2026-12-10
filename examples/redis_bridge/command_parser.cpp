#include "command_parser.h"
#include "utils/logger.h"
#include <stdexcept>

int parseCommand(const json& msg, Command& cmd)
{
    try
    {
        cmd.task_id = msg["taskID"];

        // static int64_t last_task_id = cmd.task_id;
        // if (cmd.task_id == last_task_id) return 1;
        // last_task_id = cmd.task_id;

        cmd.arm_id = msg["armID"];
        cmd.params = msg["params"];

        if (cmd.arm_id < 0 || cmd.arm_id > 5)
        {
            JOINT_LOG_ERROR("Unsupported arm id: {}!", cmd.arm_id);
            return -1;
        }

        cmd.action_val = msg["action"];
        switch (cmd.action_val)
        {
            case 0:
                cmd.action = ActionType::LINK;
                break;
            case 1:
                cmd.action = ActionType::POWER_ON;
                break;
            case 2:
                cmd.action = ActionType::POWER_OFF;
                break;
            case 3:
                cmd.action = ActionType::ESTOP;
                break;
            case 4:
                cmd.action = ActionType::ZERO_AXES;
                break;
            case 6:
                cmd.action = ActionType::CLEAR_FAULT;
                break;
            case 20:
                cmd.action = ActionType::MOVE_J_ABS;
                break;
            case 22:
                cmd.action = ActionType::MOVE_L_ABS;
                break;
            case 24:
                cmd.action = ActionType::PTP;
                break;
            case 26:
                cmd.action = ActionType::SPEED_J;
                break;
            case 27:
                cmd.action = ActionType::SPEED_L;
                break;
            case 30:
                cmd.action = ActionType::STOP;
                break;
            case 99:
                cmd.action = ActionType::EXIT;
                break;
            default:
                cmd.action = ActionType::UNKNOWN;
                break;
        }
        return 0;
    }
    catch (const json::parse_error& e)
    {
        JOINT_LOG_ERROR("JSON parse error: {}!", e.what());
        return -1;
    }
}