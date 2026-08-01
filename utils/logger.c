#include "logger.h"

int logger_init(Logger *log, const char *filename) {
    log->fp = fopen(filename, "w");
    if (!log->fp) return 0;
    fprintf(log->fp, "time,true_pitch,true_yaw,gyro_x,accel_x,a_norm,ai_trust,ekf_pitch,ekf_yaw\n");
    return 1;
}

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
) {
    if (!log->fp) return;
    fprintf(log->fp, "%f,%f,%f,%f,%f,%f,%f,%f,%f\n",
            t, true_pitch, true_yaw, gyro_x, accel_x, a_norm, ai_trust, ekf_pitch, ekf_yaw);
}

void logger_close(Logger *log) {
    if (log->fp) fclose(log->fp);
}
