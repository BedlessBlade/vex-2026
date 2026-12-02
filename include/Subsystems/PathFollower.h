#pragma once

#include "Util/Singleton.h"
#include "Util/MoveResult.h"
#include "Subsystems/PointFollower.h"
#include "Subsystems/WheelOdometry.h"

#include <cstddef>

class PathFollower : public Singleton<PathFollower> {
    friend class Singleton<PathFollower>;

public:
    bool SetPath(
        const WheelOdometry::Pose2D* points,
        std::size_t count
    );

    MoveResult Update(float dt);

    MoveResult GetResult() const;

    bool IsActive() const;
    bool IsFinished() const;

    void Cancel();
    void Reset();

private:
    PathFollower() = default;

    MoveResult EndMove(MoveResult finalResult);

    const WheelOdometry::Pose2D* waypoints = nullptr;

    std::size_t pointCount = 0;
    std::size_t currentIndex = 0;

    float elapsedTime = 0.0f;

    MoveResult result = MoveResult::Idle;
};