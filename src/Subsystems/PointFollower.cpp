#include "Subsystems/PointFollower.h"
#include "Subsystems/XDrive.h"

#include <cmath>

void PointFollower::SetTarget(
    float x,
    float y,
    float heading,
    bool reset
) {
    target = {x, y, heading};

    if (reset) {
        Reset();
    }
}

void PointFollower::Reset() {
    xPID.Reset();
    yPID.Reset();
    headingPID.Reset();

    XDrive::GetInstance().Drive(0.0f, 0.0f, 0.0f);

};

bool PointFollower::AtTarget() const {
    const auto& pose = WheelOdometry::GetInstance().GetPose();

    const float dx = target.x - pose.x;
    const float dy = target.y - pose.y;

    const float headingError = std::remainder(
        target.heading - pose.heading,
        2.0f * kPi
    );

    const bool positionReached = dx * dx + dy * dy <= 
        kPointPositionTolerance * kPointPositionTolerance;

    const bool headingReached = std::abs(headingError) <= kPointHeadingTolerance;

    return positionReached && headingReached;
};

bool PointFollower::Update(float dt, bool stopAtTarget) {
    auto& drive = XDrive::GetInstance();

    if (stopAtTarget && AtTarget()) {
        drive.Drive(0.0f, 0.0f, 0.0f);
        return true;
    }

    const auto& pose = WheelOdometry::GetInstance().GetPose();

    float x = xPID.Calculate(target.x, pose.x, dt);
    float y = yPID.Calculate(target.y, pose.y, dt);

    float headingError = std::remainder(
        target.heading - pose.heading,
        2.0f * kPi
    );

    const float rotation = headingPID.Calculate(
        pose.heading + headingError,
        pose.heading,
        dt
    );

    const float magnitudeSquared = x * x + y * y;

    if (magnitudeSquared > kPointMaxSpeed * kPointMaxSpeed) {

        const float scale = kPointMaxSpeed / std::sqrt(magnitudeSquared);
        
        x *= scale;
        y *= scale;
    }

    drive.DriveFieldRelative(
        x, y, rotation, pose.heading
    );

    return false;
};

