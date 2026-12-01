#include "Subsystems/PathFollower.h"
#include "Subsystems/XDrive.h"
#include "Constants.h"

#include <cmath>

bool PathFollower::SetPath(
    const WheelOdometry::Pose2D* points,
    std::size_t count
) {
    Reset();

    if (points == nullptr || count == 0)
        return false;

    waypoints = points;
    pointCount = count;
    currentIndex = 0;
    finished = false;

    PointFollower::GetInstance().SetTarget(
        waypoints[0].x,
        waypoints[0].y,
        waypoints[0].heading
    );

    return true;
}


bool PathFollower::Update(float dt) {
    if (finished)
        return true;

    auto& follower = PointFollower::GetInstance();

    const auto& pose = WheelOdometry::GetInstance().GetPose();

    while (currentIndex < pointCount - 1) {
        const auto& point = waypoints[currentIndex];

        const float dx = point.x - pose.x;
        const float dy = point.y - pose.y;

        const float distanceSquared = dx * dx + dy * dy;

        if (distanceSquared > kWayPointTolerance * kWayPointTolerance)
            break;
        
        currentIndex++;

        const auto& next = waypoints[currentIndex];

        follower.SetTarget(
            next.x,
            next.y,
            next.heading,
            false
        );
    }

    if (follower.update(dt)) {
        finished = true;
    }
    
    return finished;
}

bool PathFollower::IsFinished() const {
    return finished;
}

void PathFollower::Reset() {
    waypoints = nullptr;
    pointCount = 0;
    currentIndex = 0;
    finished = true;

    PointFollower::GetInstance().Reset();
}