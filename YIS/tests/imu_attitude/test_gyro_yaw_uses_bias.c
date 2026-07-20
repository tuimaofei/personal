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

    for (i = 0; i < 600; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 2.0f,
                                  ts_us);
    }

    if (!att.gyro_bias_initialized) {
        printf("gyro bias did not initialize\n");
        return 1;
    }
    if (absf(att.gyro_yaw_raw) > 0.2f) {
        printf("startup gyro yaw retained %.3f deg despite initialized bias %.3f dps\n",
               att.gyro_yaw_raw,
               att.gyro_bias[2] * 57.295779513082320876f);
        return 1;
    }

    return 0;
}
