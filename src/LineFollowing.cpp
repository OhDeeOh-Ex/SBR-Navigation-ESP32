
#include "LineFollowing.h"
#include <cmath>

LineResult calculateLineFollowing(
    const float sensorValues[6],
    float Kp
) {
    // Positions of the six sensors
    const float positions[6] = {
        -5.0f, -3.0f, -1.0f, 
         1.0f,  3.0f,  5.0f
    };

    float weightedSum = 0.0f;
    float totalStrength = 0.0f;

    // Step 1: Calculate weighted sensor position
    for (int i = 0; i < 6; i++) {
        float strength = sensorValues[i];

        if (!std::isfinite(strength))
            return {0.0f, 0.0f, false};

        // Clamp calibrated values between 0 and 1
        if (strength < 0.0f) strength = 0.0f;
        if (strength > 1.0f) strength = 1.0f;

        weightedSum += positions[i] * strength;
        totalStrength += strength;
    }

    // Step 2: Detect if the line is missing
    // Threshold will be refined after calibration
    if (totalStrength < 0.15f) {
        return {0.0f, 0.0f, false};
    }

    // Step 3: Calculate tracking error
    float error = weightedSum / totalStrength;

    // Step 4: P control
    float steering = Kp * error;

    // Step 5: Limit the steering output
    if (steering > 1.0f) steering = 1.0f;
    if (steering < -1.0f) steering = -1.0f;

    return {error, steering, true};
}
