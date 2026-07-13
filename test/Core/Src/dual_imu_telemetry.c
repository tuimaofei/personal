#include "dual_imu_telemetry.h"

#include <string.h>

size_t DualImuTelemetry_Pack(const DualImuApp_t *app, float mcu_time_s,
                             float *f, size_t capacity)
{
    const ICM45686_Diagnostics_t *icm;
    uint32_t status = 0U;
    uint32_t yis_invalid;

    if (app == 0 || f == 0 || capacity < DUAL_IMU_TELEMETRY_COUNT) {
        return 0U;
    }
    icm = ICM45686_GetDiagnostics(&app->icm45686);
    if (app->icm_online) status |= DUAL_IMU_STATUS_ICM_ONLINE;
    if (app->initialized) status |= DUAL_IMU_STATUS_ALGORITHMS_INITIALIZED;
    if (app->icm_attitude.attitude_unreliable) status |= DUAL_IMU_STATUS_ICM_ATTITUDE_UNRELIABLE;
    if (app->yis_attitude.attitude_unreliable) status |= DUAL_IMU_STATUS_YIS_ATTITUDE_UNRELIABLE;
    if (app->icm_initialized) status |= DUAL_IMU_STATUS_ICM_ALGORITHM_INITIALIZED;
    if (app->yis_initialized) status |= DUAL_IMU_STATUS_YIS_ALGORITHM_INITIALIZED;
    yis_invalid = app->yis_diagnostics.crc_error_count +
                  app->yis_diagnostics.length_error_count +
                  app->yis_diagnostics.queue_overflow_count +
                  app->yis_diagnostics.rx_restart_error_count;

    f[0] = mcu_time_s;
    f[1] = (float)app->icm_sample_timestamp_us * 0.000001f;
    f[2] = (float)app->yis_sample_timestamp_us * 0.000001f;
    f[3] = app->icm_data.accel_m_s2_x; f[4] = app->icm_data.accel_m_s2_y; f[5] = app->icm_data.accel_m_s2_z;
    f[6] = app->icm_data.gyro_dps_x; f[7] = app->icm_data.gyro_dps_y; f[8] = app->icm_data.gyro_dps_z;
    f[9] = app->yis_data.accel_x; f[10] = app->yis_data.accel_y; f[11] = app->yis_data.accel_z;
    f[12] = app->yis_data.angle_x; f[13] = app->yis_data.angle_y; f[14] = app->yis_data.angle_z;
    f[15] = app->yis_data.q0; f[16] = app->yis_data.q1; f[17] = app->yis_data.q2; f[18] = app->yis_data.q3;
    f[19] = app->icm_attitude.output_q0; f[20] = app->icm_attitude.output_q1; f[21] = app->icm_attitude.output_q2; f[22] = app->icm_attitude.output_q3;
    f[23] = app->yis_attitude.output_q0; f[24] = app->yis_attitude.output_q1; f[25] = app->yis_attitude.output_q2; f[26] = app->yis_attitude.output_q3;
    f[27] = app->icm_attitude.gyro_bias[0]; f[28] = app->icm_attitude.gyro_bias[1]; f[29] = app->icm_attitude.gyro_bias[2];
    f[30] = app->yis_attitude.gyro_bias[0]; f[31] = app->yis_attitude.gyro_bias[1]; f[32] = app->yis_attitude.gyro_bias[2];
    f[33] = app->icm_attitude.acc_trust; f[34] = app->yis_attitude.acc_trust;
    f[35] = app->icm_attitude.update_dt_s; f[36] = app->yis_attitude.update_dt_s;
    f[37] = app->icm_attitude.update_rate_hz; f[38] = app->yis_attitude.update_rate_hz;
    f[39] = (float)status;
    f[40] = (float)app->icm_sample_count; f[41] = (float)app->yis_sample_count;
    f[42] = (float)icm->not_ready_count; f[43] = (float)icm->spi_error_count;
    f[44] = (float)icm->all_zero_count; f[45] = (float)icm->all_ff_count;
    f[46] = (float)icm->same_frame_count; f[47] = (float)icm->retry_count;
    f[48] = (float)yis_invalid;
    f[49] = (float)app->yis_timestamp_fallback_count;
    f[50] = (float)app->yis_duplicate_count;
    f[51] = (float)icm->init_attempt_count;
    f[52] = (float)icm->init_failure_count;
    f[53] = (float)icm->whoami_before_reset;
    f[54] = (float)icm->whoami_after_reset;
    f[55] = (float)icm->failed_reg;
    f[56] = (float)icm->expected_value;
    f[57] = (float)icm->actual_value;
    f[58] = (float)icm->hal_error_code;
    f[59] = (float)icm->accel_config_before;
    return DUAL_IMU_TELEMETRY_COUNT;
}

void DualImuTelemetry_Init(DualImuTelemetry_t *telemetry,
                           DualImuApp_t *app, VOFA_Handle_t *vofa)
{
    if (telemetry == 0) return;
    memset(telemetry, 0, sizeof(*telemetry));
    telemetry->app = app;
    telemetry->vofa = vofa;
}

void DualImuTelemetry_Task(DualImuTelemetry_t *telemetry, uint32_t now_us)
{
    float frame[DUAL_IMU_TELEMETRY_COUNT];
    float time_s;

    if (telemetry == 0 || telemetry->app == 0 || telemetry->vofa == 0) return;
    if (!telemetry->started) {
        telemetry->start_us = now_us;
        telemetry->started = 1U;
    }
    time_s = (float)(now_us - telemetry->start_us) * 0.000001f;
    if (DualImuTelemetry_Pack(telemetry->app, time_s, frame,
                              DUAL_IMU_TELEMETRY_COUNT) != DUAL_IMU_TELEMETRY_COUNT) return;
    (void)VOFA_TaskFloats(telemetry->vofa, now_us, frame, DUAL_IMU_TELEMETRY_COUNT);
}
