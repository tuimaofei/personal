#include "imu_attitude.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

static void feed(IMU_Attitude_t *att, uint32_t timestamp_us, float gz)
{
    (void)IMU_Attitude_Update(att, 0.0f, 0.0f, 9.80665f,
                             0.0f, 0.0f, gz, timestamp_us);
}

int main(void)
{
    IMU_Attitude_t a;
    IMU_Attitude_t b;
    IMU_Attitude_t before;
    IMU_Attitude_Config_t config_a = {
        1.0f, 0.03f, 0.2f, 0.08f, 0.035f, 0.0008f, 0.018f, 0.030f
    };
    IMU_Attitude_Config_t config_b = {
        5.0f, 0.03f, 0.2f, 0.08f, 0.035f, 0.0008f, 0.018f, 0.030f
    };
    uint32_t t;

    IMU_Attitude_Init(&a, &config_a);
    IMU_Attitude_Init(&b, &config_b);
    assert(fabsf(a.config.kp - 1.0f) < 1.0e-6f);
    assert(fabsf(b.config.kp - 5.0f) < 1.0e-6f);

    config_b.kp = 7.0f;
    IMU_Attitude_Init(&b, &config_b);
    assert(fabsf(a.config.kp - 1.0f) < 1.0e-6f);
    assert(fabsf(b.config.kp - 7.0f) < 1.0e-6f);
    assert(IMU_Attitude_InitFromAccel(&a, 0.0f, 0.0f, 9.80665f, 1000U));
    assert(IMU_Attitude_InitFromAccel(&b, 0.0f, 0.0f, 9.80665f, 1000U));

    for (t = 6000U; t <= 1506000U; t += 5000U) {
        float gz = (t < 506000U) ? 0.0f : 30.0f;
        feed(&a, t, gz);
        feed(&b, t, gz);
    }

    assert(fabsf(a.output_q0 - b.output_q0) < 1.0e-6f);
    assert(fabsf(a.output_q1 - b.output_q1) < 1.0e-6f);
    assert(fabsf(a.output_q2 - b.output_q2) < 1.0e-6f);
    assert(fabsf(a.output_q3 - b.output_q3) < 1.0e-6f);

    before = b;
    feed(&a, 1511000U, 45.0f);
    assert(memcmp(&before, &b, sizeof(b)) == 0);
    return 0;
}
