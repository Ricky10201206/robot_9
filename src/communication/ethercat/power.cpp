// power.cpp
#include "communication/ethercat/power.hpp"
#include "utils/logger.h"

using PatternU16 = basic_bit_pattern<std::uint16_t>;

enum class Cia402State
{
    none                   = -1,
    not_ready_to_switch_on = 0,
    switch_on_disabled,
    ready_to_switch_on,
    switched_on,
    operation_enabled,
    quick_stop_active,
    fault_reaction_active,
    fault,
};

enum OperationType : std::uint8_t
{
    op_mode_no  = 0,
    op_mode_pp  = 1,
    op_mode_vl  = 2,
    op_mode_pv  = 3,
    op_mode_hm  = 6,
    op_mode_ip  = 7,
    op_mode_csp = 8,
    op_mode_csv = 9,
    op_mode_cst = 10,
};

static constexpr std::array<std::pair<PatternU16, Cia402State>, 8> state_patterns = {{
    {{0x004f, 0x0040}, Cia402State::switch_on_disabled},
    {{0x006f, 0x0021}, Cia402State::ready_to_switch_on},
    {{0x006f, 0x0023}, Cia402State::switched_on},
    {{0x006f, 0x0027}, Cia402State::operation_enabled},
    {{0x006f, 0x0007}, Cia402State::quick_stop_active},
    {{0x004f, 0x000f}, Cia402State::fault_reaction_active},
    {{0x004f, 0x0008}, Cia402State::fault},
    {{0x004f, 0x0000}, Cia402State::not_ready_to_switch_on},
}};

static constexpr std::array<std::pair<Cia402State, PatternU16>, 8> enable_transition_commands = {{
    {Cia402State::not_ready_to_switch_on, {0x0081 | 0x0006, 0x0006}},
    {Cia402State::switch_on_disabled, {0x0081 | 0x0006, 0x0006}},
    {Cia402State::ready_to_switch_on, {0x0088 | 0x0007, 0x0007}},
    {Cia402State::switched_on, {0x0080 | 0x000F, 0x000F}},
    {Cia402State::operation_enabled, {0, 0}},
    {Cia402State::quick_stop_active, {0x0084 | 0x000F, 0x000B}},
    {Cia402State::fault_reaction_active, {0x0080, 0x0080}},
    {Cia402State::fault, {0x0080, 0x0080}},
}};

static constexpr std::array<std::pair<Cia402State, PatternU16>, 7> disable_transition_commands = {{
    {Cia402State::not_ready_to_switch_on, {0x0081 | 0x0006, 0x0000}},
    {Cia402State::switch_on_disabled, {0x0081 | 0x0006, 0x0000}},
    {Cia402State::ready_to_switch_on, {0x0088 | 0x0007, 0x0000}},
    {Cia402State::switched_on, {0x0080 | 0x000F, 0x0006}},
    {Cia402State::operation_enabled, {0x0080 | 0x000F, 0x0007}},
    {Cia402State::fault_reaction_active, {0x0080 | 0x000F, 0x0080}},
    {Cia402State::fault, {0x0080 | 0x0008, 0x0080}},
}};

// static constexpr std::array<std::pair<PatternU16, Cia402State>, 8> state_patterns = {{
//     {{0x004f, 0x0040}, Cia402State::switch_on_disabled},
//     {{0x006f, 0x0021}, Cia402State::ready_to_switch_on},
//     {{0x006f, 0x0023}, Cia402State::switched_on},
//     {{0x006f, 0x0027}, Cia402State::operation_enabled},
//     {{0x006f, 0x0007}, Cia402State::quick_stop_active},
//     {{0x004f, 0x000f}, Cia402State::fault_reaction_active},
//     {{0x004f, 0x0008}, Cia402State::fault},
//     {{0x0000, 0x0000}, Cia402State::not_ready_to_switch_on},
// }};

// static constexpr std::array<std::pair<Cia402State, PatternU16>, 8> enable_transition_commands = {{
//     {Cia402State::not_ready_to_switch_on, {0x0081 | 0x0006, 0x0006}},
//     {Cia402State::switch_on_disabled, {0x0081 | 0x0006, 0x0006}},
//     {Cia402State::ready_to_switch_on, {0x0088 | 0x0007, 0x0007}},
//     {Cia402State::switched_on, {0x0080 | 0x000F, 0x000F}},
//     {Cia402State::operation_enabled, {0, 0}},
//     {Cia402State::quick_stop_active, {0, 0}},
//     {Cia402State::fault_reaction_active, {0, 0}},
//     {Cia402State::fault, {0x0080, 0x0080}},
// }};

// static constexpr std::array<std::pair<Cia402State, PatternU16>, 5> disable_transition_commands = {{
//     {Cia402State::not_ready_to_switch_on, {0x0081 | 0x0006, 0x0006}},
//     {Cia402State::switch_on_disabled, {0x0081 | 0x0006, 0x0006}},
//     {Cia402State::ready_to_switch_on, {0x0088 | 0x0007, 0x0007}},
//     {Cia402State::switched_on, {0x0080 | 0x000F, 0x0007}},
//     {Cia402State::operation_enabled, {0x0080 | 0x000F, 0x0007}},
// }};

Cia402State toCia402State(std::uint16_t status_word)
{
    for (const auto& [pattern, state] : state_patterns)
        if (pattern == status_word) return state;
    return Cia402State::fault;
}

std::optional<PatternU16> getEnableCommand(Cia402State state)
{
    for (const auto& [s, c] : enable_transition_commands)
        if (s == state) return c;
    return std::nullopt;
}

std::optional<PatternU16> getDisableCommand(Cia402State state)
{
    for (const auto& [s, c] : disable_transition_commands)
        if (s == state) return c;
    return std::nullopt;
}

const char* toString(Cia402State state)
{
    switch (state)
    {
        case Cia402State::none:
            return "none";
        case Cia402State::not_ready_to_switch_on:
            return "not ready to switch on";
        case Cia402State::switch_on_disabled:
            return "switch on disabled";
        case Cia402State::ready_to_switch_on:
            return "ready to switch on";
        case Cia402State::switched_on:
            return "switched on";
        case Cia402State::operation_enabled:
            return "operation enabled";
        case Cia402State::quick_stop_active:
            return "quick stop active";
        case Cia402State::fault_reaction_active:
            return "fault reaction active";
        case Cia402State::fault:
            return "fault";
        default:
            return "invalid";
    }
}

void Power::onCycle()
{
    if (!axis) return;
    if (axis->home_mode)
    {
        *axis->mode_of_operation = static_cast<uint8_t>(axis->mode);
        return;
    }

    if (!status) *axis->target_position = *axis->position_actual_value;

    auto state = toCia402State(*axis->status_word);
    // JOINT_LOG_DEBUG("[power] state: {}", toString(state));

    std::optional<PatternU16> command;
    if (enable) command = getEnableCommand(state);
    else command = getDisableCommand(state);

    if (!command)
    {
        error   = true;
        errorid = -1;
    }
    else
    {
        *axis->control_word << *command;
        error   = false;
        errorid = 0;

        if (state == Cia402State::switched_on)
            if (axis->mode_of_operation) *axis->mode_of_operation = static_cast<uint8_t>(axis->mode);
    }

    valid = true;

    auto old_state = toCia402State(axis->old_status_word);
    if (old_state != state)
    {
        JOINT_LOG_INFO(
            "[power] Axis {} state changed from '{}' to '{}'", axis->axis_id, toString(old_state), toString(state)
        );
        axis->old_status_word = *axis->status_word;
    }

    if (axis->mode_of_operation_display && axis->old_mode != *axis->mode_of_operation_display)
    {
        JOINT_LOG_INFO(
            "[power] Axis {} mode changed from {} to {}", axis->axis_id, static_cast<int>(axis->old_mode),
            static_cast<int>(*axis->mode_of_operation_display)
        );
        axis->old_mode = *axis->mode_of_operation_display;
    }

    status = (state == Cia402State::operation_enabled);
}