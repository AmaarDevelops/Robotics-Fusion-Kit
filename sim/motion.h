#ifndef MOTION_H
#define MOTION_H

#include "../utils/math3d.h"


typedef struct {
    Quat q;         // Orientation
    Vec3 omega;    // Angular velocity

} MotionState;


void motion_init(MotionState* s);
void motion_step(MotionState* s, Vec3 torque, float dt);



#endif
