#pragma once

#include "Util/Singleton.h"

class TrapezoidalProfile {

public:
    bool Generate(
        float revolutions,
        float maxRPM,
        float maxAcceleration
    );

    float GetVelocity(float time) const;
    float GetPosition(float time) const;

    float GetDuration() const;

    bool IsFinished(float time) const;

private:

    float acceleration = 0.0f;
    float peakRPM = 0.0f;
    float rampTime = 0.0f;
    float totalTime = 0.0f;
    float distance = 0.0f;
};

