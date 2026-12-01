#include "Robot.h"
#include "Constants.h"
#include "Subsystems/XDrive.h"
#include "Util/InputProfile.h"
#include "Subsystems/WheelOdometry.h"

#include "pros/imu.hpp"

#include <cmath>


static pros::Imu imu(kImuPort);


void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

bool IsSlowMode(pros::Controller& controller) {
	return controller.get_digital(
		pros::E_CONTROLLER_DIGITAL_L1
	);
}

void initialize() {
	imu.reset(true);

	WheelOdometry::GetInstance().Initialize(
		imu.get_rotation() * kDegreesToRadians
	);

	pros::lcd::initialize();

	pros::lcd::register_btn1_cb(on_center_button);

	XDrive::GetInstance();
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {
    pros::Controller master(pros::E_CONTROLLER_MASTER);
    auto& drive = XDrive::GetInstance();

	auto& odometry = WheelOdometry::GetInstance();

    while (true) {

		const float heading = imu.get_rotation() * kDegreesToRadians;

		if (!odometry.Update(heading)) {
			drive.Drive(0.0f, 0.0f, 0.0f);
			pros::delay(kLoopPeriodMs);
			continue;
		}

        float x = master.get_analog(ANALOG_LEFT_X)
            * kJoystickScale;

        float y = master.get_analog(ANALOG_LEFT_Y)
            * kJoystickScale;

        float rotation = master.get_analog(ANALOG_RIGHT_X)
            * kJoystickScale;

        x = InputProfile::Expo(
            InputProfile::Deadband(x, kTranslationDeadband),
            kTranslationExpo);

        y = InputProfile::Expo(
            InputProfile::Deadband(y, kTranslationDeadband),
            kTranslationExpo);

        rotation = InputProfile::Expo(
            InputProfile::Deadband(rotation, kRotationDeadband),
            kRotationExpo);

		if (IsSlowMode(master)) {
			x *= kSlowTranslationScale;
			y *= kSlowTranslationScale;
			rotation *= kSlowRotationScale;
		}

        if (std::isfinite(heading)) {
            drive.DriveFieldRelative(x, y, rotation, heading);
        } else {
            drive.Drive(0.0f, 0.0f, 0.0f);
        }

        pros::delay(kLoopPeriodMs);
    }
}