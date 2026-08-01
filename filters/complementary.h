#ifndef COMPLEMENTARY_H
#define COMPLEMENTARY_H

#include "../utils/math3d.h"
#include "../sim/sensors.h"



typedef struct {
    Quat q_est;
    float alpha;   // gyro weight (0.95 - 0.99)

} ComplementaryFilter;


void complementary_init(ComplementaryFilter* f, float alpha);
void complementary_update(ComplementaryFilter* f, SensorData* s, float dt);



#endif
