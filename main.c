#include "sim/motion.h"
#include "sim/sensors.h"
#include "utils/logger.h"
#include "utils/math3d.h"
#include  "filters/complementary.h"
#include "filters/ekf.h"
#include "filters/ai_guard.h"



int main(void){


    /* Simulation Paramters */
    float dt = 0.01f;
    float T = 20.0f;


    /*  Motion Truth  */
    MotionState s;
    motion_init(&s);

    /* Sensor simulation */
    SensorData sensor_out;
    sensors_read(&s,&sensor_out,0.0f);


    /*  Complementary Update */
    ComplementaryFilter f;
    complementary_init(&f, 0.98);


    /* EKF Update  */
    EKF ekf;

    float q_gain = 0.1f;     // Trust the accelerometer this much
    float bias_gain = 0.5f;  // Learn the gyro bias this slowly

    ekf_init(&ekf,q_gain,bias_gain);


    /* Logging */
    Logger log;
    logger_init(&log, "fusion_log.csv");


    /* ==== Simulation Loop ==== */
    for (float t = 0; t < T; t+=dt){

        Vec3 tau = {0.0f,0.0f,0.0f};

        // Motion Update
        motion_step(&s,tau,dt);


        // Sensor Read
        sensors_read(&s, &sensor_out,t);


        // Complementary Filter Update
        complementary_update(&f,&sensor_out,dt);



        Vec3 gyro_input = sensor_out.gyro;


        // EKF update
        ekf_update(&ekf,gyro_input,sensor_out.accel, dt);
        ekf_update_mag(&ekf, sensor_out.mag, dt);



        // 3. Convert the "Computer Math" to "Human Degrees" for the log
        EulerAngles true_euler = quat_to_euler(s.q);
        EulerAngles ekf_euler  = quat_to_euler(ekf.state.q);

        printf("Pitch: %f | Yaw: %f | Mag X: %f\n",
            ekf_euler.pitch,
            ekf_euler.yaw,
            sensor_out.mag.x);


        // Total acceleration magnitude
        float a_norm = vec3_norm(sensor_out.accel);

        // Calculate AI reliability score for logging
        float ai_trust = ai_guard_predict(a_norm,sensor_out.gyro.x);


        // 4. Log the Pitch in Degrees
        logger_log(&log, t,
            true_euler.pitch,
            true_euler.yaw,      // New column for truth
            sensor_out.gyro.x,
            sensor_out.accel.x,
            a_norm,
            ai_trust,
            ekf_euler.pitch,
            ekf_euler.yaw        // New column for EKF estimate
        );
    }

    logger_close(&log);

    printf("Simulation Completed.\n");

    return 0;



}






