#pragma once

#include "Util/Singleton.h"
#include "Util/PidController.h"
#include "Subsystems/WheelOdometry.h"
#include "Constants.h"

class PointFollower : public Singleton<PointFollower> {
    friend class Singleton<PointFollower>;

public:
    void SetTarget(float x, float y, float heading, bool reset = true);

    bool Update(float dt, bool stopAtTarger = true);

    void Reset();

    bool AtTarget() const;

private:
    PointFollower() = default;

    WheelOdometry::Pose2D target{};

    PidController xPID {
        kPathXP,
        kPathXI,
        kPathXD,
        kPathTau,
        -1.0f,
        1.0f
    };

    PidController yPID {
        kPathYP,
        kPathYI,
        kPathYD,
        kPathTau,
        -1.0f,
        1.0f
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