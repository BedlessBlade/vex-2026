#pragma once

#include "Util/Singleton.h"
#include "Util/AprilTagCalculator.h"
#include "pros/ai_vision.hpp"

#include <cstdint>

class AprilTagVision : public Singleton<AprilTagVision> {
    friend class Singleton<AprilTagVision>;

public:
    enum class ReadResult : uint8_t {
        Found,
        NotFound,
        SensorFault
    };

    bool Initialize();

    ReadResult GetTag(
        uint8_t id,
        AprilTagCalculator::Detection& detection
    );

private:
    AprilTagVision();

    pros::AIVision sensor;

    bool initialized = false;
};

