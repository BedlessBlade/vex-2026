
#include "Subsystems/PathFollower.h"
#include "Constants.h"

#include <cmath>

bool PathFollower::SetPath(
    const WheelOdometry::Pose2D* points,
    std::size_t count
) {
    Reset();

    if (points == nullptr || count == 0) {
        result = MoveResult::InvalidTarget;
        return false;
    }

    for (std::size_t i = 0; i < count; i++) {
        if (!std::isfinite(points[i].x) ||
            !std::isfinite(points[i].y) ||
            !std::isfinite(points[i].heading)) {

            result = MoveResult::InvalidTarget;
            return false;
        }
    }

    waypoints = points;
    pointCount = count;
    currentIndex = 0;

    result = MoveResult::Running;

    PointFollower::GetInstance().SetTarget(
        waypoints[0].x,
        waypoints[0].y,
        waypoints[0].heading
    );

    return true;
}

MoveResult PathFollower::Update(float dt) {
    if (!IsActive())
        return result;

    auto& follower = PointFollower::GetInstance();
    auto& odometry = WheelOdometry::GetInstance();

    if (!odometry.IsInitialized() ||
        !std::isfinite(dt) ||
        dt <= 0.0f)
        return EndMove(MoveResult::SensorFault);

    const auto& pose = odometry.GetPose();

    if (!std::isfinite(pose.x) ||
        !std::isfinite(pose.y) ||
        !std::isfinite(pose.heading))
        return EndMove(MoveResult::SensorFault);

    elapsedTime += dt;

    if (elapsedTime >= kPathTimeoutMs * 0.001f)
        return EndMove(MoveResult::TimedOut);

    if (!follower.IsActive())
        return EndMove(follower.GetResult());

    while (currentIndex < pointCount - 1) {
        const auto& point = waypoints[currentIndex];

        const float dx = point.x - pose.x;
        const float dy = point.y - pose.y;

        const float distanceSquared = dx * dx + dy * dy;

        if (distanceSquared >
            kWaypointTolerance * kWaypointTolerance)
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

    if (currentIndex == pointCount - 1 &&
        follower.AtTarget()) {
        return EndMove(MoveResult::Reached);
    }

    const MoveResult pointResult =
        follower.Update(dt, false);

    if (pointResult != MoveResult::Running)
        return EndMove(pointResult);

    return result;
}

MoveResult PathFollower::GetResult() const {
    return result;
}

bool PathFollower::IsActive() const {
    return result == MoveResult::Running;
}

bool PathFollower::IsFinished() const {
    return !IsActive();
}

void PathFollower::Cancel() {
    if (IsActive())
        EndMove(MoveResult::Cancelled);
}

MoveResult PathFollower::EndMove(MoveResult finalResult) {
    Reset();
    result = finalResult;
    return result;
}

void PathFollower::Reset() {
    waypoints = nullptr;
    pointCount = 0;
    currentIndex = 0;

    elapsedTime = 0.0f;
    result = MoveResult::Idle;

    PointFollower::GetInstance().Reset();
}
