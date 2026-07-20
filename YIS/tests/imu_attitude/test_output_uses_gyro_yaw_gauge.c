#include "imu_attitude.h"
#include <math.h>
#include <stdio.h>

static float quaternion_dot(const IMU_Attitude_t *att)
{
    return fabsf(att->q0 * att->output_q0 +
                 att->q1 * att->output_q1 +
                 att->q2 * att->output_q2 +
                 att->q3 * att->output_q3);
}

int main(void)
{
    IMU_Attitude_t att;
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
                                  0.0f, 85.0f, 0.0f,
                                  ts_us);
    }

    for (i = 0; i < 200; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  35.0f, -10.0f, 25.0f,
                                  ts_us);
        if (quaternion_dot(&att) < 0.999999f) {
            printf("output quaternion diverged from continuous state at high tilt: dot=%.6f\n",
                   quaternion_dot(&att));
            return 1;
        }
    }

    return 0;
}
