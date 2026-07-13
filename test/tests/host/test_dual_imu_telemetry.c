#include "dual_imu_telemetry.h"
#include <assert.h>
#include <string.h>

const ICM45686_Diagnostics_t *ICM45686_GetDiagnostics(const ICM45686_HandleTypeDef *h)
{
    return &h->diagnostics;
}

uint8_t VOFA_TaskFloats(VOFA_Handle_t *vofa, uint32_t now_us,
                        const float *values, uint32_t count)
{
    (void)vofa;
    (void)now_us;
    (void)values;
    (void)count;
    return 1U;
}

int main(void)
{
    DualImuApp_t app;
    float frame[DUAL_IMU_TELEMETRY_COUNT];
    size_t count;

    memset(&app, 0, sizeof(app));
    app.icm_sample_timestamp_us = 2000000U;
    app.yis_sample_timestamp_us = 3000000U;
    app.icm_data.accel_m_s2_x = 3.0f;
    app.icm_data.gyro_dps_z = 8.0f;
    app.yis_data.accel_x = 9.0f;
    app.yis_data.angle_z = 14.0f;
    app.yis_data.q0 = 15.0f;
    app.yis_data.q3 = 18.0f;
    app.icm_attitude.output_q0 = 19.0f;
    app.icm_attitude.output_q3 = 22.0f;
    app.yis_attitude.output_q0 = 23.0f;
    app.yis_attitude.output_q3 = 26.0f;
    app.icm_attitude.gyro_bias[0] = 27.0f;
    app.yis_attitude.gyro_bias[2] = 32.0f;
    app.icm_attitude.acc_trust = 33.0f;
    app.yis_attitude.update_rate_hz = 38.0f;
    app.icm_online = 1U;
    app.initialized = 1U;
    app.icm_initialized = 1U;
    app.yis_initialized = 1U;
    app.icm_sample_count = 40U;
    app.yis_sample_count = 41U;
    app.icm45686.diagnostics.not_ready_count = 42U;
    app.icm45686.diagnostics.retry_count = 47U;
    app.icm45686.diagnostics.init_attempt_count = 51U;
    app.icm45686.diagnostics.init_failure_count = 52U;
    app.icm45686.diagnostics.whoami_before_reset = 0xE9U;
    app.icm45686.diagnostics.whoami_after_reset = 0xE9U;
    app.icm45686.diagnostics.failed_reg = 0x72U;
    app.icm45686.diagnostics.expected_value = 0xE9U;
    app.icm45686.diagnostics.actual_value = 0x00U;
    app.icm45686.diagnostics.hal_error_code = 58U;
    app.icm45686.diagnostics.accel_config_before = 6U;
    app.yis_diagnostics.crc_error_count = 20U;
    app.yis_diagnostics.length_error_count = 28U;
    app.yis_timestamp_fallback_count = 49U;
    app.yis_duplicate_count = 50U;

    count = DualImuTelemetry_Pack(&app, 1.0f, frame, DUAL_IMU_TELEMETRY_COUNT);
    assert(count == 60U);
    assert(frame[TELEM_MCU_TIME_S] == 1.0f);
    assert(frame[TELEM_ICM_TIME_S] == 2.0f);
    assert(frame[TELEM_YIS_TIME_S] == 3.0f);
    assert(frame[TELEM_ICM_ACCEL_X] == 3.0f);
    assert(frame[TELEM_ICM_GYRO_Z] == 8.0f);
    assert(frame[TELEM_YIS_ACCEL_X] == 9.0f);
    assert(frame[TELEM_YIS_GYRO_Z] == 14.0f);
    assert(frame[TELEM_YIS_REF_Q0] == 15.0f);
    assert(frame[TELEM_YIS_REF_Q3] == 18.0f);
    assert(frame[TELEM_ICM_Q0] == 19.0f);
    assert(frame[TELEM_ICM_Q3] == 22.0f);
    assert(frame[TELEM_YIS_Q0] == 23.0f);
    assert(frame[TELEM_YIS_Q3] == 26.0f);
    assert(frame[TELEM_ICM_BIAS_X] == 27.0f);
    assert(frame[TELEM_YIS_BIAS_Z] == 32.0f);
    assert(frame[TELEM_ICM_ACC_TRUST] == 33.0f);
    assert(frame[TELEM_YIS_RATE_HZ] == 38.0f);
    assert((uint32_t)frame[TELEM_STATUS_BITS] == 51U);
    assert(frame[TELEM_ICM_SAMPLE_COUNT] == 40.0f);
    assert(frame[TELEM_YIS_SAMPLE_COUNT] == 41.0f);
    assert(frame[TELEM_ICM_NOT_READY_COUNT] == 42.0f);
    assert(frame[TELEM_ICM_RETRY_COUNT] == 47.0f);
    assert(frame[TELEM_YIS_INVALID_COUNT] == 48.0f);
    assert(frame[TELEM_YIS_TIMESTAMP_FALLBACK_COUNT] == 49.0f);
    assert(frame[TELEM_YIS_DUPLICATE_COUNT] == 50.0f);
    assert(frame[TELEM_ICM_INIT_ATTEMPT_COUNT] == 51.0f);
    assert(frame[TELEM_ICM_INIT_FAILURE_COUNT] == 52.0f);
    assert(frame[TELEM_ICM_WHOAMI_BEFORE] == 233.0f);
    assert(frame[TELEM_ICM_WHOAMI_AFTER] == 233.0f);
    assert(frame[TELEM_ICM_FAILED_REG] == 114.0f);
    assert(frame[TELEM_ICM_EXPECTED_VALUE] == 233.0f);
    assert(frame[TELEM_ICM_ACTUAL_VALUE] == 0.0f);
    assert(frame[TELEM_ICM_HAL_ERROR_CODE] == 58.0f);
    assert(frame[TELEM_ICM_ACCEL_CONFIG_BEFORE] == 6.0f);

    assert(DualImuTelemetry_Pack(&app, 0.0f, frame, 59U) == 0U);
    return 0;
}
