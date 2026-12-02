#pragma once

#include <array>
#include <cstdint>

class AprilTagCalculator {
public:
    struct Point2D {
        float x;
        float y;
    };

    struct Detection {
        uint8_t id;
        std::array<Point2D, 4> corners;
    };

    struct Pose3D {
        float x;
        float y;
        float z;

        float roll;
        float pitch;
        float yaw;
    };

    static bool EstimatePosition(
        const Detection& detection,
        float tagSize,
        Pose3D& result
    );

    static bool EstimatePose(
        const Detection& detection,
        float tagSize,
        Pose3D& result
    );
};