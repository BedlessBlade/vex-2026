#include "Robot.h"
#include "Constants.h"
#include "Subsystems/XDrive.h"
#include "Util/InputProfile.h"
#include "Subsystems/WheelOdometry.h"
#include "Subsystems/PointFollower.h"
#include "Subsystems/PathFollower.h"

#include "pros/imu.hpp"

#include <cmath>
#include <algorithm>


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
    auto& follower = PointFollower::GetInstance();

    WheelOdometry::Pose2D target{};
    bool targetInitialized = false;

    uint32_t previousTime = pros::millis();

    while (true) {
        const uint32_t now = pros::millis();
        const float dt = (now - previousTime) * 0.001f;
        previousTime = now;

        const float imuHeading =
            imu.get_rotation() * kDegreesToRadians;

        const bool poseReady = odometry.IsInitialized()
            ? odometry.Update(imuHeading)
            : TryInitializeOdometry(imuHeading);

        if (!poseReady || dt <= 0.0f || dt > 0.1f) {
            drive.Drive(0.0f, 0.0f, 0.0f);

            targetInitialized = false;

            pros::delay(kLoopPeriodMs);
            continue;
        }

        const auto& pose = odometry.GetPose();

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

        if constexpr (kTeleopUsePointFollower) {

            // Initialize the virtual target.
            if (!targetInitialized) {
                target = pose;
                follower.Reset();
                targetInitialized = true;
            }

            // Stop and discard accumulated error at idle.
            if (x == 0.0f && y == 0.0f &&
                rotation == 0.0f) {

                target = pose;
                follower.Reset();

                pros::delay(kLoopPeriodMs);
                continue;
            }

            // Normalize diagonal joystick inputs.
            const float magnitudeSquared = x * x + y * y;

            if (magnitudeSquared > 1.0f) {
                const float scale =
                    1.0f / std::sqrt(magnitudeSquared);

                x *= scale;
                y *= scale;
            }

            // Integrate the requested translation.
            if (x != 0.0f || y != 0.0f) {
                target.x += x * kTeleopMaxSpeed * dt;
                target.y += y * kTeleopMaxSpeed * dt;
            } else {
                target.x = pose.x;
                target.y = pose.y;
            }

            // Integrate the requested rotation.
            if (rotation != 0.0f) {
                target.heading +=
                    rotation * kTeleopMaxAngularSpeed * dt;
            } else {
                target.heading = pose.heading;
            }

            // Limit accumulated position error.
            const float dx = target.x - pose.x;
            const float dy = target.y - pose.y;

            const float errorSquared = dx * dx + dy * dy;

            if (errorSquared >
                kTeleopMaxPositionError *
                kTeleopMaxPositionError) {

                const float scale =
                    kTeleopMaxPositionError /
                    std::sqrt(errorSquared);

                target.x = pose.x + dx * scale;
                target.y = pose.y + dy * scale;
            }

            // Limit accumulated heading error.
            target.heading = pose.heading + std::clamp(
                target.heading - pose.heading,
                -kTeleopMaxHeadingError,
                 kTeleopMaxHeadingError
            );

            // Update the target without resetting the PIDs.
            follower.SetTarget(
                target.x,
                target.y,
                target.heading,
                false
            );

            follower.Update(dt, false);

        } else {
            // Conventional field-centric driving.
            drive.DriveFieldRelative(
                x, y, rotation, pose.heading
            );
        }

        pros::delay(kLoopPeriodMs);
    }
}

