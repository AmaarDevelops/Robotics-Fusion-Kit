#ifndef SENSORS_H
#define SENSORS_H

#include "motion.h"
#include "../utils/math3d.h"



typedef struct {
    Vec3 gyro;
    Vec3 accel;
    Vec3 mag;

} SensorData;



void sensors_read(MotionState* s, SensorData* out, float t);




#endif
