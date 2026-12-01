#include "Robot.h"
#include "Constants.h"
#include "Subsystems/XDrive.h"
#include "Util/InputProfile.h"
#include "Subsystems/WheelOdometry.h"

#include "pros/imu.hpp"

#include <cmath>


static pros::Imu imu(kImuPort);

static constexpr int kOdometryStatusLine = 0;

static bool TryInitializeOdometry(float imuHeading) {
    if (!std::isfinite(imuHeading) || !XDrive::GetInstance().Initialize() ||
        !WheelOdometry::GetInstance().Initialize(imuHeading)) {
        return false;
    }

    pros::lcd::clear_line(kOdometryStatusLine);
    return true;
}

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
    pros::lcd::initialize();
    pros::lcd::register_btn1_cb(on_center_button);

    if (!TryInitializeOdometry(imu.get_rotation() * kDegreesToRadians)) {
        pros::lcd::set_text(kOdometryStatusLine, "Odometry waiting for sensors");
    }
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {
    pros::Controller master(pros::E_CONTROLLER_MASTER);
    auto& drive = XDrive::GetInstance();
    auto& odometry = WheelOdometry::GetInstance();

    while (true) {
        const float imuHeading = imu.get_rotation() * kDegreesToRadians;
        const bool poseReady = odometry.IsInitialized()
            ? odometry.Update(imuHeading)
            : TryInitializeOdometry(imuHeading);

        if (!poseReady) {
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

        drive.DriveFieldRelative(x, y, rotation, odometry.GetPose().heading);

        pros::delay(kLoopPeriodMs);
    }
}
