#include <stdlib.h>
#include <math.h>
#include "sensors.h"



/* Tunable Parameters */
#define GYRO_NOISE 0.0011f
#define ACC_NOISE 0.001f
#define MAG_NOISE 0.01f


// Random gaussian noise
static float rand_noise(float mag){
    return ((float)rand() / RAND_MAX - 0.5f) * 2.0f * mag;
}



void sensors_read(MotionState *s, SensorData* out, float t) {

    // 1. Gyro with Drift
    float drift_x = 0.05f;
    
    out->gyro.x = s->omega.x + rand_noise(GYRO_NOISE) + drift_x;
    out->gyro.y = s->omega.y + rand_noise(GYRO_NOISE);
    out->gyro.z = s->omega.z + rand_noise(GYRO_NOISE);


    // 2. Accelerometer (Gravity + THE KICK)
    Vec3 g_world = {0, 0, -1};
    Vec3 g_body = quat_rotate_inv(g_world, s->q);
    out->accel = g_body;


    // the "Kick" disturbance here
    float cycle = fmodf(t, 3.0f);
    if (cycle > 1.0f && cycle < 1.2f) {
        out->accel.x += 20.0f; // This simulates sudden linear movement
    }

    out->accel.x += rand_noise(ACC_NOISE);
    out->accel.y += rand_noise(ACC_NOISE);
    out->accel.z += rand_noise(ACC_NOISE);

    // 3. Magnetometer
    Vec3 mag_world = {1, 0, 0};
    out->mag = quat_rotate_inv(mag_world, s->q);
    out->mag.x += rand_noise(MAG_NOISE);
    out->mag.y += rand_noise(MAG_NOISE);
    out->mag.z += rand_noise(MAG_NOISE);
}





