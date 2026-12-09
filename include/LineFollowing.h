#pragma once

struct LineResult {
    float error;         // Line position: -5 to +5
    float steering;      // Normalised output: -1 to +1
    bool lineDetected;   // True if a line is visible
};

LineResult calculateLineFollowing(
    const float sensorValues[6],
    float Kp
);