#ifndef COMMAND_PARSER_H
#define COMMAND_PARSER_H

#include <string>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

// Base: -1 ~ 19, Move: 20 ~ 30, Cancel: 30, Exit: 99
enum class ActionType
{
    UNKNOWN     = -100,
    LINK        = 0,
    POWER_ON    = 1,
    POWER_OFF   = 2,
    ESTOP       = 3,
    ZERO_AXES   = 4,
    CLEAR_FAULT = 6,
    MOVE_J_ABS  = 20,
    MOVE_L_ABS  = 22,
    PTP         = 24,
    SPEED_J     = 26,
    SPEED_L     = 27,
    STOP        = 30,
    EXIT        = 99,
};

// arm_id: 0-dual arm, 1-left arm, 2-right arm, 3-body, 4-head, 5-single arm
struct Command
{
    int arm_id        = 0;
    int action_val    = -100;
    int64_t task_id   = -1;
    ActionType action = ActionType::UNKNOWN;
    json params       = json::object();
    bool is_running   = false;
    std::string key;
};

inline std::string toString(const ActionType& action)
{
    switch (action)
    {
        case ActionType::LINK:
            return "LINK";
        case ActionType::POWER_ON:
            return "POWER_ON";
        case ActionType::POWER_OFF:
            return "POWER_OFF";
        case ActionType::ESTOP:
            return "ESTOP";
        case ActionType::ZERO_AXES:
            return "ZERO_AXES";
        case ActionType::CLEAR_FAULT:
            return "CLEAR_FAULT";
        case ActionType::MOVE_J_ABS:
            return "MOVE_J_ABS";
        case ActionType::MOVE_L_ABS:
            return "MOVE_L_ABS";
        case ActionType::PTP:
            return "PTP";
        case ActionType::SPEED_J:
            return "SPEED_J";
        case ActionType::SPEED_L:
            return "SPEED_L";
        case ActionType::STOP:
            return "STOP";
        case ActionType::EXIT:
            return "EXIT";
        default:
            return "UNKNOWN";
    }
}
int parseCommand(const json& msg, Command& cmd);

#endif // COMMAND_PARSER_H