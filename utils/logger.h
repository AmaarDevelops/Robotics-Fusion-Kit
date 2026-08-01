#ifndef LOGGER_H
#define LOGGER_H

#include <stdio.h>

typedef struct {
    FILE *fp;
} Logger;


int logger_init(Logger *log, const char *filename);


void logger_log(
    Logger *log,
    float t,
    float true_pitch,
    float true_yaw,
    float gyro_x,
    float accel_x,
    float a_norm,
    float ai_trust,
    float ekf_pitch,
    float ekf_yaw
);

void logger_close(Logger *log);

#endif
