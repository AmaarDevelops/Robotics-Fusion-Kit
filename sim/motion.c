#include "motion.h"



/* Simple rigid body motion model  */

void motion_init(MotionState *s){
    s->q = quat_identity();
    s->omega = (Vec3){0.01f,-0.02f,0.015f};  // Small initial rotation
}




void motion_step(MotionState *s, Vec3 torque, float dt ){
    // Assume unit inertia for simplicity
    Vec3 omega_dot = torque;

    // update angular velocity
    s->omega = vec3_add(s->omega,vec3_scale(omega_dot,dt));

    // Quaternion Integration
    Quat dq = quat_from_omega(s->omega,dt);
    s->q = quat_mul(s->q,dq);
    s->q = quat_normalize(s->q);

}






