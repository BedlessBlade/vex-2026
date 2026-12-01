#include "Util/PidController.h"
#include <algorithm>

PidController::PidController(
    float kP,
    float kI,
    float kD,
    float tau,
    float minOutput,
    float maxOutput
)
    : kP(kP),
      kI(kI),
      kD(kD),
      tau(tau),
      minOutput(minOutput),
      maxOutput(maxOutput)
{}

float PidController::Calculate(
    float setpoint,
    float measurement,
    float dt
) {
    if (dt <= 0.0f)
        return 0.0f;

    const float error = setpoint - measurement;

    const float p = kP * error;

    const float decay = tau / (tau + dt);

    const float decayedIntegral = integral * decay;
    const float deltaI = kI * error * dt * decay;

    const float candidateIntegral =
        decayedIntegral + deltaI;

    const float d = initialized
        ? -kD * (measurement - previousMeasurement) / dt
        : 0.0f;

    const float predictedOutput =
        p + candidateIntegral + d;

    const bool saturated =
        (predictedOutput > maxOutput && deltaI > 0.0f) ||
        (predictedOutput < minOutput && deltaI < 0.0f);

    const float integral = saturated
        ? decayedIntegral
        : candidateIntegral;
    
    const float previousMeasurement = measurement;
    const bool initialized = true;
    

    return std::clamp(
        p + integral + d,
        minOutput,
        maxOutput
    );
};

void PidController::Reset() {
    integral = 0.0f;
    previousMeasurement = 0.0f;
    initialized = false;
}