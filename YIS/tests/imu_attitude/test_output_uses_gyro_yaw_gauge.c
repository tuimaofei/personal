#include "imu_attitude.h"
#include <math.h>
#include <stdio.h>

static void quat_to_euler(float q0, float q1, float q2, float q3,
                          float *roll, float *pitch, float *yaw)
{
    const float rad_to_deg = 57.295779513082320876f;
    const float sin_pitch = fmaxf(-1.0f, fminf(1.0f, 2.0f * (q0 * q2 - q3 * q1)));

    *roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                   1.0f - 2.0f * (q1 * q1 + q2 * q2)) * rad_to_deg;
    *pitch = asinf(sin_pitch) * rad_to_deg;
    *yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                  1.0f - 2.0f * (q2 * q2 + q3 * q3)) * rad_to_deg;
}

static float absf(float value)
{
    return value < 0.0f ? -value : value;
}

int main(void)
{
    IMU_Attitude_t att;
    float roll;
    float pitch;
    float yaw;
    uint32_t ts_us = 0U;
    int i;

    IMU_Attitude_Init(&att, 0);

    for (i = 0; i < 10; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 0.0f,
                                  ts_us);
    }

    for (i = 0; i < 200; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 20.0f,
                                  ts_us);
    }

    quat_to_euler(att.output_q0, att.output_q1, att.output_q2, att.output_q3,
                  &roll, &pitch, &yaw);

    if (!att.gyro_yaw_initialized) {
        printf("gyro yaw gauge was not initialized\n");
        return 1;
    }
    if (absf(yaw - att.gyro_yaw_raw) > 0.05f) {
        printf("output yaw %.3f did not use gyro yaw %.3f\n", yaw, att.gyro_yaw_raw);
        return 1;
    }

    return 0;
}
