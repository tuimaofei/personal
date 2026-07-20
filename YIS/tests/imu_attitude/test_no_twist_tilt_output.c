#include "imu_attitude.h"

#include <math.h>
#include <stdio.h>

static void gravity_from_quat(float q0, float q1, float q2, float q3, float g[3])
{
    g[0] = 2.0f * (q1 * q3 - q0 * q2);
    g[1] = 2.0f * (q0 * q1 + q2 * q3);
    g[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
}

int main(void)
{
    IMU_Attitude_t baseline;
    IMU_Attitude_t candidate;
    float fused_g[3];
    float output_g[3];
    float output_dot_fused;
    uint32_t timestamp_us = 0U;
    int i;

    IMU_Attitude_Init(&baseline, 0);
    IMU_Attitude_Init(&candidate, 0);
    IMU_Attitude_SetOutputMode(&candidate, IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT);

    for (i = 0; i < 400; i++) {
        timestamp_us += 5000U;
        (void)IMU_Attitude_Update(&baseline, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 0.0f, timestamp_us);
        (void)IMU_Attitude_Update(&candidate, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 0.0f, timestamp_us);
    }
    for (i = 0; i < 200; i++) {
        timestamp_us += 5000U;
        (void)IMU_Attitude_Update(&baseline, 0.15f, 0.0f, 0.989f,
                                  20.0f, 70.0f, 30.0f, timestamp_us);
        (void)IMU_Attitude_Update(&candidate, 0.15f, 0.0f, 0.989f,
                                  20.0f, 70.0f, 30.0f, timestamp_us);
    }

    candidate.gyro_yaw_q0 = 0.965925826f;
    candidate.gyro_yaw_q1 = 0.0f;
    candidate.gyro_yaw_q2 = 0.0f;
    candidate.gyro_yaw_q3 = 0.258819045f;
    candidate.gyro_yaw_initialized = true;
    IMU_Attitude_SetOutputMode(&candidate, IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT);

    gravity_from_quat(candidate.q0, candidate.q1, candidate.q2, candidate.q3,
                      fused_g);
    gravity_from_quat(candidate.output_q0, candidate.output_q1,
                      candidate.output_q2, candidate.output_q3, output_g);
    if (fabsf(fused_g[0] - output_g[0]) > 1.0e-5f ||
        fabsf(fused_g[1] - output_g[1]) > 1.0e-5f ||
        fabsf(fused_g[2] - output_g[2]) > 1.0e-5f) {
        printf("no-twist output did not preserve fused gravity direction\n");
        return 1;
    }

    output_dot_fused = fabsf(candidate.q0 * candidate.output_q0 +
                             candidate.q1 * candidate.output_q1 +
                             candidate.q2 * candidate.output_q2 +
                             candidate.q3 * candidate.output_q3);
    if (output_dot_fused > 0.999999f) {
        printf("no-twist output did not retain an independent gyro gauge\n");
        return 1;
    }
    if (fabsf(baseline.q0 - baseline.output_q0) > 1.0e-6f ||
        fabsf(baseline.q1 - baseline.output_q1) > 1.0e-6f ||
        fabsf(baseline.q2 - baseline.output_q2) > 1.0e-6f ||
        fabsf(baseline.q3 - baseline.output_q3) > 1.0e-6f) {
        printf("default output mode changed\n");
        return 1;
    }
    return 0;
}
