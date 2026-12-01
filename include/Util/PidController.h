#pragma once

class PidController {
public:
    PidController(
        float kP,
        float kI,
        float kD,
        float tau,
        float minOutput,
        float maxOutput
    );

    float Calculate(float setpoint,
                    float measurement,
                    float dt);

    void Reset();

private:
    // Configuration
    const float kP;
    const float kI;
    const float kD;
    const float tau;

    const float minOutput;
    const float maxOutput;

    // Persistent state
    float integral = 0.0f;
    float previousMeasurement = 0.0f;

    bool initialized = false;
};