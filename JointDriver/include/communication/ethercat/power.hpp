#pragma once

#include "axis.hpp"
#include "bit_pattern.hpp"
#include <optional>

class Power
{
public:
    // in out
    axis_data* axis;

    // in
    bool enable;

    // out
    bool status;
    bool valid;
    bool error;
    int errorid;

    void onCycle();
};
