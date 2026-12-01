#pragma once

#include "pros/motors.hpp"
#include "Util/Singleton.h"
#include <cstdint>
#include <array>

class XDrive : public Singleton<XDrive> {
    friend class Singleton<XDrive>;

public:
    bool Initialize();
    void Drive(float x, float y, float rotation);

    void DriveFieldRelative(
        float x,
        float y,
        float rotation,
        float heading
    );

    std::array<float, 4> GetEncoderPositions() const;

private:
    XDrive();

    pros::Motor front_left_motor;
    pros::Motor front_right_motor;
    pros::Motor back_left_motor;
    pros::Motor back_right_motor;
};
