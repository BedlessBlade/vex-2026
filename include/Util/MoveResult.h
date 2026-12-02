#pragma once

#include <cstdint>

enum class MoveResult : uint8_t {
    Idle,
    Running,
    Reached,
    TimedOut,
    Cancelled,
    SensorFault,
    InvalidTarget
};