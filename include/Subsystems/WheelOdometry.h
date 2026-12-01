#pragma once

#include "Util/Singleton.h"
#include <array>

class WheelOdometry : public Singleton<WheelOdometry> {
    friend class Singleton<WheelOdometry>;

public:
    struct Pose2D {
        float x = 0.0f;
        float y = 0.0f;
        float heading = 0.0f;
    };

    bool Initialize(float imuHeading);
    bool IsInitialized() const { return initialized; }
    bool Update(float imuHeading);

    bool ResetPose(const Pose2D& pose, float imuHeading);

    const Pose2D& GetPose() const;

private:
    WheelOdometry() = default;

    Pose2D pose;

    std::array<float, 4> previousEncoders{};

    float headingOffset = 0.0f;

    bool initialized = false;

};
