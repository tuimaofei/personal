#include "imu_attitude.h"
#include <math.h>
#include <stdio.h>

static float absf(float value)
{
    return value < 0.0f ? -value : value;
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

    for (i = 0; i < 5; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 8.0f, 0.0f, 0.0f,
                                  2147.0f, 0.0f, 0.0f,
                                  ts_us);
    }

    if (absf(att.roll_raw) < 20.0f) {
        printf("test setup did not create a large roll error: %.3f\n", att.roll_raw);
        return 1;
    }

    for (i = 0; i < 160; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 0.0f,
                                  ts_us);
    }

    if (absf(att.roll_raw) > 5.0f || absf(att.pitch_raw) > 5.0f) {
        printf("tilt did not recover after static accel: roll=%.3f pitch=%.3f\n",
               att.roll_raw,
               att.pitch_raw);
        return 1;
    }

    if (att.attitude_unreliable) {
        printf("attitude_unreliable flag was not cleared\n");
        return 1;
    }

    return 0;
}
