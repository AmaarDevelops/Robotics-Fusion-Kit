#ifndef EKF_H
#define EKF_H

#include "../utils/math3d.h"
#include "../sim/sensors.h"


typedef struct {
    Quat q;
    Vec3 gyro_bias;
} EKFState;



typedef struct {
    EKFState state;
    float gain_q;
    float gain_bias;
} EKF;



void ekf_init(EKF* ekf, float gain_q, float gain_bias);
void ekf_predict(EKF* ekf, Vec3 gyro, float dt);
void ekf_update(EKF* ekf, Vec3 gyro, Vec3 accel, float dt);
void ekf_update_mag(EKF *ekf, Vec3 mag, float dt);



#endif
