#include "imu_attitude.h"
#include <math.h>
#include <stdio.h>

static float wrap_180(float value)
{
    while (value >= 180.0f) {
        value -= 360.0f;
    }
    while (value < -180.0f) {
        value += 360.0f;
    }
    return value;
}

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
    float out_roll;
    float out_pitch;
    float out_yaw;
    uint32_t ts_us = 0U;
    int i;

    IMU_Attitude_Init(&att, 0);

    for (i = 0; i < 400; i++) {
        ts_us += 5000U;
        (void)IMU_Attitude_Update(&att, 0.0f, 0.0f, 1.0f,
                                  0.0f, 0.0f, 0.0f,
                                  ts_us);
    }

    IMU_Attitude_SetPitchOffset(&att, 0.75f);
    quat_to_euler(att.output_q0, att.output_q1, att.output_q2, att.output_q3,
                  &out_roll, &out_pitch, &out_yaw);

    if (expect_abs_less("pitch output field", att.pitch - (att.pitch_raw + 0.75f), 0.02f) != 0) {
        return 1;
    }
    if (expect_abs_less("output quaternion pitch", out_pitch - (att.pitch_raw + 0.75f), 0.02f) != 0) {
        return 1;
    }
    if (expect_abs_less("output quaternion yaw unchanged", wrap_180(out_yaw - att.yaw_raw), 0.02f) != 0) {
        return 1;
    }
    if (fabsf(att.output_q2 - att.q2) <= 0.001f) {
        printf("output quaternion did not reflect pitch offset\n");
        return 1;
    }

    return 0;
}
