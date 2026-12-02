#include "Subsystems/AprilTagVision.h"
#include "Constants.h"
#include "pros/error.h"

AprilTagVision::AprilTagVision()
    : sensor(kAiVisionPort)
{}

bool AprilTagVision::Initialize() {
    initialized = false;

    if (sensor.enable_detection_types(
        pros::AivisionModeType::tags
    ) != PROS_SUCCESS)
        return false;

    if (sensor.disable_detection_types(
        pros::AivisionModeType::colors,
        pros::AivisionModeType::objects
    ) != PROS_SUCCESS)
        return false;

    initialized = true;

    return true;
}

AprilTagVision::ReadResult AprilTagVision::GetTag(
    uint8_t id,
    AprilTagCalculator::Detection& detection
) {
    detection = {};

    if (!initialized)
        return ReadResult::SensorFault;

    const int32_t count = sensor.get_object_count();

    if (count == PROS_ERR || count < 0)
        return ReadResult::SensorFault;

    for (int32_t i = 0; i < count; i++) {

        const auto object = sensor.get_object(i);

        if (!pros::AIVision::is_type(
            object,
            pros::AivisionDetectType::tag
        )) {
            continue;
        }

        if (object.id != id)
            continue;

        const auto& tag = object.object.tag;

        detection.id = object.id;

        detection.corners = {{
            {
                static_cast<float>(tag.x0),
                static_cast<float>(tag.y0)
            },
            {
                static_cast<float>(tag.x1),
                static_cast<float>(tag.y1)
            },
            {
                static_cast<float>(tag.x2),
                static_cast<float>(tag.y2)
            },
            {
                static_cast<float>(tag.x3),
                static_cast<float>(tag.y3)
            }
        }};

        return ReadResult::Found;
    }

    return ReadResult::NotFound;
}


