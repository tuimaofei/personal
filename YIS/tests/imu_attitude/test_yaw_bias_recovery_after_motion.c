#include "imu_attitude.h"
#include <math.h>
#include <stdio.h>

static int expect_greater(const char *name, float value, float limit)
{
    if (value <= limit) {
        printf("%s %.3f <= %.3f\n", name, value, limit);
        return 1;
    }

    return 0;
}

static int expect_abs_less(const char *name, float value, float limit)
{
    const float abs_value = fabsf(value);

    if (abs_value >= limit) {
        printf("%s abs %.3f >= %.3f\n", name, abs_value, limit);
        return 1;
    }

    return 0;
}

int main(void)
{
    IMU_Attitude_t att;
    uint32_t ts_us = 0U;
    int i;

    IMU_Attitude_Init(&att, 0);

    for (i = 0; i < 400; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 0.0f,
                                  ts_us);
    }

    for (i = 0; i < 120; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 180.0f,
                                  ts_us);
    }

    for (i = 0; i < 240; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 0.80f,
                                  ts_us);
    }

    if (expect_greater("recovered z gyro bias dps",
                       att.gyro_bias[2] * 57.295779513082320876f,
                       0.60f)) {
        return 1;
    }

    return expect_abs_less("residual z gyro dps",
                           0.80f - att.gyro_bias[2] * 57.295779513082320876f,
                           0.20f);
}
