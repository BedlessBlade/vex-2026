#include "Subsystems/WheelOdometry.h"
#include "Constants.h"
#include "Subsystems/XDrive.h"

#include <cmath>

bool WheelOdometry::Initialize(float imuHeading) {
    return ResetPose(Pose2D{}, imuHeading);
}

bool WheelOdometry::Update(float imuHeading) {
    if (!initialized || !std::isfinite(imuHeading))
        return false;

    const auto encoders = XDrive::GetInstance().GetEncoderPositions();

    for (float encoder : encoders) {
        if (!std::isfinite(encoder))
            return false;
    }

    

    const float fl = (encoders[0] - previousEncoders[0]) * kMetersPerDegree;
    const float fr = (encoders[1] - previousEncoders[1]) * kMetersPerDegree;
    const float bl = (encoders[2] - previousEncoders[2]) * kMetersPerDegree;
    const float br = (encoders[3] - previousEncoders[3]) * kMetersPerDegree;

    constexpr float factor = kInverseSqrt2 * 0.5f;

    const float dxRobot = (fl - fr - bl + br) * factor;
    const float dyRobot = (fl + fr + bl + br) * factor;

    const float heading = imuHeading + headingOffset;

    const float midpointHeading = (pose.heading + heading) * 0.5f;

    const float c = std::cos(midpointHeading);
    const float s = std::sin(midpointHeading);

    pose.x += dxRobot * c + dyRobot * s;
    pose.y += -dxRobot * s + dyRobot * c;
    pose.heading = heading;

    previousEncoders = encoders;

    return true;
}

bool WheelOdometry::ResetPose(
    const Pose2D& newPose,
    float imuHeading
) {
    const auto encoders = XDrive::GetInstance().GetEncoderPositions();

    if (!std::isfinite(imuHeading))
        return false;

    for (float encoder : encoders) {
        if (!std::isfinite(encoder))
            return false;
    }
    
    pose = newPose;

    headingOffset = pose.heading - imuHeading;

    previousEncoders = encoders;
    initialized = true;

    return true;
}

const WheelOdometry::Pose2D& WheelOdometry::GetPose() const {
    return pose;
}