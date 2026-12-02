#include "Subsystems/PointFollower.h"
#include "Subsystems/XDrive.h"

#include <cmath>
#include <algorithm>

void PointFollower::SetTarget(
    float x,
    float y,
    float heading,
    bool reset
) {
    if (!std::isfinite(x) ||
        !std::isfinite(y) ||
        !std::isfinite(heading)) {

        Reset();

        result = MoveResult::InvalidTarget;

        return;
        }


    if (reset || !IsActive()) {
        Reset();
    }
    
    target = {x, y, heading};
    result = MoveResult::Running;
}

MoveResult PointFollower::EndMove(MoveResult finalResult) {
    Reset();
    result = finalResult;
    return result;
}

void PointFollower::Reset() {
    xPID.Reset();
    yPID.Reset();
    headingPID.Reset();

    elapsedTime = 0.0f;
    result = MoveResult::Idle;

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

MoveResult PointFollower::Update(float dt, bool stopAtTarget) {
    if (!IsActive())
        return result;

    auto& drive = XDrive::GetInstance();
    auto& odometry = WheelOdometry::GetInstance();

    if (!odometry.IsInitialized())
        return EndMove(MoveResult::SensorFault);

    const auto& pose = odometry.GetPose();

    if (!std::isfinite(pose.x) ||
        !std::isfinite(pose.y) ||
        !std::isfinite(pose.heading) ||
        !std::isfinite(dt) ||
        dt <= 0.0f)
        return EndMove(MoveResult::SensorFault);

    if (stopAtTarget) {
        elapsedTime += dt;

        if (AtTarget())
            return EndMove(MoveResult::Reached);

        if (elapsedTime >= kPointTimeoutMs * 0.001f)
            return EndMove(MoveResult::TimedOut);
    }

    float x = xPID.Calculate(target.x, pose.x, dt);
    float y = yPID.Calculate(target.y, pose.y, dt);

    const float headingError = std::remainder(
        target.heading - pose.heading,
        2.0f * kPi
    );

    const float rotation = headingPID.Calculate(
        pose.heading + headingError,
        pose.heading,
        dt
    );

    if (!std::isfinite(x) ||
        !std::isfinite(y) ||
        !std::isfinite(rotation))
        return EndMove(MoveResult::SensorFault);

    const float magnitudeSquared = x * x + y * y;

    if (magnitudeSquared >
        kPointMaxSpeed * kPointMaxSpeed) {

        const float scale =
            kPointMaxSpeed / std::sqrt(magnitudeSquared);

        x *= scale;
        y *= scale;
    }

    drive.DriveFieldRelative(
        x, y, rotation, pose.heading
    );

    return result;
}

MoveResult PointFollower::GetResult() const {
    return result;
}

bool PointFollower::IsActive() const {
    return result == MoveResult::Running;
}

void PointFollower::Cancel() {
    if (IsActive())
        EndMove(MoveResult::Cancelled);
}