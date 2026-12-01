#pragma once

namespace InputProfile {
    constexpr float Expo(float input, float strength) {
        return (1.0f - strength) * input
             + strength * input * input * input;
    }

    constexpr float Deadband(float input, float threshold) {
        return (input > -threshold && input < threshold)
            ? 0.0f : input;
    }
}

 