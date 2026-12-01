#pragma once

#include "Util/Singleton.h"
#include "Util/PidController.h"
#include "Subsystems/WheelOdometry.h"
#include "Constants.h"

class PointFollower : public Singleton<PointFollower> {
    friend class Singleton<PointFollower>;

public:
    void SetTarget(float x, float y, float heading, bool reset = true);

    bool Update(float dt);

    void Reset();

    bool AtTarget() const;

private:
    PointFollower() = default;

    WheelOdometry::Pose2D target{};

    PidController xPID {
        kPathXP,
        kPathXI,
        kPathXD,
        kDriveTau,
        kMinVoltage,
        kMaxVoltage
    };

    PidController yPID {
        kPathXP,
        kPathXI,
        kPathXD,
        kDriveTau,
        kMinVoltage,
        kMaxVoltage
    };

    PidController headingPID {
        kPointHeadingP,
        kPointHeadingI,
        kPointHeadingD,
        kPointTau,
        -kPointMaxRotation,
        kPointMaxRotation
    };

};