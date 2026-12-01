#include "Constants.h"
#include "XDrive.h"

#include <algorithm>
#include <cmath>



XDrive::XDrive()
    : front_left_motor(kFrontLeftMotorPort),
      front_right_motor(kFrontRightMotorPort),
      back_left_motor(kBackLeftMotorPort),
      back_right_motor(kBackRightMotorPort) 
{}


bool XDrive::Initialize() {
    for (const auto* motor : {&front_left_motor, &front_right_motor,
                              &back_left_motor, &back_right_motor}) {
        if (motor->set_encoder_units(pros::MotorUnits::degrees) != 1) {
            return false;
        }
    }
    return true;
}


void XDrive::Drive(float x, float y, float rotation) {

    float fl = y + x + rotation;  // left front motor speed
    float fr = y - x - rotation;  // right front motor speed
    float bl = y - x + rotation;  // left back motor speed
    float br = y + x - rotation;  // right back motor speed

    const float scale = std::max({
        1.0f,
        std::abs(fl),
        std::abs(fr),
        std::abs(bl),
        std::abs(br)
    });

    const float multiplier = kMaxRPM / scale;

    // Set the motor speeds
    front_left_motor.move_velocity(fl * multiplier);
    front_right_motor.move_velocity(fr * multiplier);
    back_left_motor.move_velocity(bl * multiplier);
    back_right_motor.move_velocity(br * multiplier);
}


std::array<float, 4> XDrive::GetEncoderPositions() const {
    return {
        static_cast<float>(front_left_motor.get_position()),
        static_cast<float>(front_right_motor.get_position()),
        static_cast<float>(back_left_motor.get_position()),
        static_cast<float>(back_right_motor.get_position())
    };
}


void XDrive::DriveFieldRelative(
    float x,
    float y,
    float rotation,
    float heading
) {
    const float c = std::cos(heading);
    const float s = std::sin(heading);

    const float x_field = x * c - y * s;
    const float y_field = x * s + y * c;

    Drive(x_field, y_field, rotation);
}
