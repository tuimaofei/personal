#include "imu_attitude.h"
#include <stdio.h>

static int expect_greater(const char *name, float value, float limit)
{
    if (value <= limit) {
        printf("%s %.3f <= %.3f\n", name, value, limit);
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

    for (i = 0; i < 80; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 120.0f,
                                  ts_us);
    }

    return expect_greater("dynamic acc trust", att.acc_trust, 0.60f);
}
