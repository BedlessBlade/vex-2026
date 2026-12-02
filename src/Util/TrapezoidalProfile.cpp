#include "Util/TrapezoidalProfile.h"

#include <algorithm>
#include <cmath>


bool TrapezoidalProfile::Generate(
    float revolutions,
    float maxRPM,
    float acceleration
) {
    *this = TrapezoidalProfile{};

    if (!std::isfinite(revolutions) ||
        !std::isfinite(maxRPM) ||
        !std::isfinite(acceleration) ||
        revolutions <= 0.0f || 
        maxRPM <= 0.0f ||
        acceleration <= 0.0f)
        
        return false;

    this->acceleration = acceleration;
    distance = revolutions;

    peakRPM = std::min(
        maxRPM,
        std::sqrt(60.0f * acceleration * revolutions)
    );

    rampTime = peakRPM / acceleration;

    totalTime = 60.0f * revolutions / peakRPM + rampTime;
    
    return true;

}

float TrapezoidalProfile::GetVelocity(float time) const {
    return std::max(
        0.0f,
        std::min({
            acceleration * time,
            peakRPM,
            acceleration * (totalTime - time)
        })
    );
}

float TrapezoidalProfile::GetPosition(float time) const {
    if (time <= 0.0f)
        return 0.0f;
    
    if (time >= totalTime)
        return distance;

    if (time < rampTime) {
        return acceleration * time * time / 120.0f;
    }

    if (time < totalTime - rampTime) {
        return peakRPM * rampTime / 120.0f
            + peakRPM * (time - rampTime) / 60.0f;
    }

    const float remaining = totalTime - time;

    return distance - acceleration * remaining * remaining / 120.0f;
}

float TrapezoidalProfile::GetDuration() const {
    return totalTime;
}

bool TrapezoidalProfile::IsFinished(float time) const {
    return time >= totalTime;
}

