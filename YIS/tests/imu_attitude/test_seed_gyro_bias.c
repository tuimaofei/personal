#include "imu_attitude.h"

#include <math.h>
#include <stdio.h>

int main(void)
{
    IMU_Attitude_t att;
    uint32_t timestamp_us = 0U;
    int i;

    IMU_Attitude_Init(&att, 0);
    if (!IMU_Attitude_InitFromAccel(&att, 0.0f, 0.0f, 1.0f, timestamp_us)) {
        return 1;
    }
    IMU_Attitude_SeedGyroBiasDps(&att, 0.0f, 0.0f, 5.2f);
    for (i = 0; i < 400; i++) {
        timestamp_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 5.2f, timestamp_us);
    }
    if (!att.gyro_bias_initialized) {
        printf("seeded gyro bias was not marked initialized\n");
        return 1;
    }
    if (fabsf(att.yaw) > 0.2f) {
        printf("seeded 5.2 dps bias retained %.3f deg yaw\n", att.yaw);
        return 1;
    }
    return 0;
}
