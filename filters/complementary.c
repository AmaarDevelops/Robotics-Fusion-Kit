#include "complementary.h"
#include "../utils/math3d.h"
#include <math.h>

/* Estimate orientation from acceleration only */
static Quat accel_to_quat(Vec3 accel){
    accel = vec3_scale(accel, 1.0f / vec3_norm(accel));

    float pitch = asinf(-accel.x);
    float roll = atan2f(accel.y,accel.z);


    Quat q_roll = {cosf(roll/2), sinf(roll/2),0,0};
    Quat q_pitch = {cosf(pitch/2), 0 , sinf(pitch/2),0};


    return quat_normalize(quat_mul(q_roll,q_pitch));

}


void complementary_init(ComplementaryFilter *f, float alpha){
    f->q_est = quat_identity();
    f->alpha = alpha;
}



void complementary_update(ComplementaryFilter* f, SensorData* s, float dt){
    // -- Gyro integration --
    Quat dq = quat_from_omega(s->gyro,dt);
    f->q_est = quat_normalize((quat_mul(f->q_est,dq)));


    // -- Accel integration --
    Quat q_acc = accel_to_quat(s->accel);
    q_acc = quat_normalize(q_acc);


    // Blend
    f->q_est.w = f->alpha * f->q_est.w + (1 - f->alpha) * q_acc.w;
    f->q_est.x = f->alpha * f->q_est.x + (1 - f->alpha) * q_acc.x;
    f->q_est.y = f->alpha * f->q_est.y + (1 - f->alpha) * q_acc.y;
    f->q_est.z = f->alpha * f->q_est.z + (1 - f->alpha) * q_acc.z;

    f->q_est = quat_normalize(f->q_est);



}




