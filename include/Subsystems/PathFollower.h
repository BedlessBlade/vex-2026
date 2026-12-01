#pragma once

#include "Util/Singleton.h"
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
    
    bool Update(float dt);

    bool IsFinished() const;

    void Reset();


private:
    PathFollower() = default;

    const WheelOdometry::Pose2D* waypoints = nullptr;

    std::size_t pointCount = 0;
    std::size_t currentIndex = 0;

    bool finished = true;
};