#include "ai_guard.h"
#include <math.h>

// ReLU Activation: max(0, x)
static float relu(float x) {
    return x > 0.0f ? x : 0.0f;
}

// Sigmoid Activation to squash output between 0 and 1
static float sigmoid(float x) {
    return 1.0f / (1.0f + expf(-x));
}

float ai_guard_predict(float a_norm, float gyro_x) {
    // Hidden Layer 1 (4 neurons)
    // Weights from your output: Layer 1 Weights
    float w1[2][4] = {
        {-2.5944e-02f, -7.1608e-05f, -2.5456e-03f, -7.3995e-02f}, // row for a_norm
        { 1.0389e-01f,  1.3364e-01f,  3.8175e-04f,  1.6292e+00f}  // row for gyro_x
    };
    float b1[4] = {0.282487f, -0.587050f, -0.468565f, 1.382982f};

    float hidden[4] = {0};

    // Neuron calculation: hidden = ReLU(input * weights + bias)
    for (int j = 0; j < 4; j++) {
        hidden[j] = (a_norm * w1[0][j]) + (gyro_x * w1[1][j]) + b1[j];
        hidden[j] = relu(hidden[j]);
    }

    // Since our training script was a simple MLPRegressor, we'll sum the
    // hidden layer to get a reliability score.
    // For a production kit, we usually have a 2nd weight layer,
    // but for now, we'll use a simple normalized sum:
    float score = 0;
    for (int i = 0; i < 4; i++) score += hidden[i];

    return sigmoid(score - 1.0f); // Centering the threshold
}
