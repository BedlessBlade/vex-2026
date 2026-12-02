#pragma once

#include "Util/Singleton.h"
#include "Util/PidController.h"
#include "Subsystems/WheelOdometry.h"
#include "Constants.h"

#include "Util/MoveResult.h"

class PointFollower : public Singleton<PointFollower> {
    friend class Singleton<PointFollower>;

public:
    void SetTarget(float x, float y, float heading, bool reset = true);

    MoveResult Update(float dt, bool stopAtTarger = true);

    MoveResult GetResult() const;

    bool IsActive() const;

    void Cancel();

    void Reset();

    bool AtTarget() const;

private:
    PointFollower() = default;

    MoveResult EndMove(MoveResult finalResults);

    MoveResult result = MoveResult::Idle;

    float elapsedTime = 0.0f;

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