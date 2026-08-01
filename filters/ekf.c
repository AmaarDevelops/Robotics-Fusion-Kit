#include "ekf.h"
#include <math.h>
#include "ai_guard.h"


void ekf_init(EKF* ekf, float gain_q, float gain_bias) {
    ekf->state.q = quat_identity();
    ekf->state.gyro_bias = (Vec3){0,0,0};

    ekf->gain_q = gain_q;
    ekf->gain_bias = gain_bias;
}


void ekf_predict(EKF* ekf, Vec3 gyro, float dt) {

    Vec3 omega = vec3_sub(gyro, ekf->state.gyro_bias);

    Quat dq = quat_from_omega(omega, dt);
    ekf->state.q = quat_normalize(quat_mul(ekf->state.q, dq));

}


void ekf_update(EKF *ekf, Vec3 gyro, Vec3 accel, float dt) {
    // 1. Prediction (Physics Step)
    ekf_predict(ekf, gyro, dt);

    Quat q = ekf->state.q;

    // 2. Expected Gravity (Direction only)
    // We use the rotation matrix columns directly for stability
    Vec3 g_est;
    g_est.x = 2.0f * (q.x * q.z - q.w * q.y);
    g_est.y = 2.0f * (q.w * q.x + q.y * q.z);
    g_est.z = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;

    // 3. Normalized Error Calculation
    float a_norm = vec3_norm(accel);

    float reliability = ai_guard_predict(a_norm,gyro.x);

    if (a_norm > 0.01f && reliability > 0.1f) {
        Quat q =  ekf->state.q;

        // Estimated Gravity Vector (from current orientation)
        Vec3 g_est;

        g_est.x = 2.0f * (q.x * q.z - q.w * q.y);
        g_est.y = 2.0f * (q.w * q.x + q.y * q.z);
        g_est.z = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;


        Vec3 a_unit = vec3_scale(accel, 1.0f / a_norm);

        // The Error is the 'tilt' difference
        Vec3 error = vec3_cross(a_unit, g_est);

        // 4. Correction (Nudge, don't shove)
        // Use a much smaller gain now that the math is aligned
        float alpha = ekf->gain_q * reliability * dt;
        ekf->state.q = quat_add_scaled(ekf->state.q, error, alpha);
        ekf->state.gyro_bias = vec3_add(ekf->state.gyro_bias, vec3_mul(error, -ekf->gain_bias * dt));
    }

    ekf->state.q = quat_normalize(ekf->state.q);
}


// Magnetometer
void ekf_update_mag(EKF *ekf, Vec3 mag, float dt) {
    Quat q = ekf->state.q;

    // 1. Project "World North" (1, 0, 0) into Body Frame
    Vec3 m_est;
    m_est.x = q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z;
    m_est.y = 2.0f * (q.x * q.y + q.w * q.z);
    m_est.z = 2.0f * (q.x * q.z - q.w * q.y);

    float m_norm = vec3_norm(mag);
    if (m_norm > 0.1f) {
        Vec3 m_unit = vec3_scale(mag, 1.0f / m_norm);

        // 2. Calculate Heading Error (Yaw only)
        Vec3 error = vec3_cross(m_unit, m_est);

        // 3. Apply correction (usually a lower gain than accel)
        float mag_gain = ekf->gain_q * 0.5f;
        ekf->state.q = quat_add_scaled(ekf->state.q, error, mag_gain * dt);
    }
    ekf->state.q = quat_normalize(ekf->state.q);
}



