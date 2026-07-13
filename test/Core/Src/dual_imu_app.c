#include "dual_imu_app.h"

#include <math.h>
#include <string.h>

#define DUAL_IMU_ICM_PERIOD_US              5000U
#define DUAL_IMU_ICM_RETRY_US             500000U
#define DUAL_IMU_ALIGNMENT_DURATION_US   1000000U
#define DUAL_IMU_YIS_MIN_DT_US               1000U
#define DUAL_IMU_YIS_MAX_DT_US              20000U
#define DUAL_IMU_ICM_NOT_READY_TIMEOUT_US   50000U
#define DUAL_IMU_MAX_ICM_ERRORS                  5U
#define DUAL_IMU_STATIC_GYRO_DPS               2.0f
#define DUAL_IMU_ACCEL_NORM_MIN                7.8f
#define DUAL_IMU_ACCEL_NORM_MAX               11.8f

enum { DUAL_IMU_SOURCE_ICM = 0, DUAL_IMU_SOURCE_YIS = 1 };

static uint8_t dual_imu_is_static(const float acc[3], const float gyro[3])
{
    float acc_norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    float gyro_norm = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);

    return (acc_norm >= DUAL_IMU_ACCEL_NORM_MIN &&
            acc_norm <= DUAL_IMU_ACCEL_NORM_MAX &&
            gyro_norm < DUAL_IMU_STATIC_GYRO_DPS) ? 1U : 0U;
}

static void dual_imu_reset_alignment(DualImuApp_t *app, uint8_t source)
{
    memset(app->alignment_acc_sum[source], 0, sizeof(app->alignment_acc_sum[source]));
    app->alignment_sample_count[source] = 0U;
    app->alignment_timing[source] = 0U;
}

static void dual_imu_try_finish_alignment(DualImuApp_t *app, uint8_t source,
                                          uint32_t now_us)
{
    float count;
    IMU_Attitude_t *attitude;
    uint32_t timestamp_us;

    if ((source == DUAL_IMU_SOURCE_ICM && app->icm_initialized) ||
        (source == DUAL_IMU_SOURCE_YIS && app->yis_initialized)) {
        return;
    }

    if (!app->alignment_timing[source]) {
        app->alignment_start_us[source] = now_us;
        app->alignment_timing[source] = 1U;
        return;
    }

    if ((uint32_t)(now_us - app->alignment_start_us[source]) < DUAL_IMU_ALIGNMENT_DURATION_US ||
        app->alignment_sample_count[source] == 0U) {
        return;
    }

    count = (float)app->alignment_sample_count[source];
    attitude = (source == DUAL_IMU_SOURCE_ICM) ? &app->icm_attitude : &app->yis_attitude;
    timestamp_us = (source == DUAL_IMU_SOURCE_ICM) ?
                   app->icm_sample_timestamp_us : app->yis_sample_timestamp_us;
    if (!IMU_Attitude_InitFromAccel(attitude,
                                    app->alignment_acc_sum[source][0] / count,
                                    app->alignment_acc_sum[source][1] / count,
                                    app->alignment_acc_sum[source][2] / count,
                                    timestamp_us)) {
        return;
    }
    if (source == DUAL_IMU_SOURCE_ICM) {
        app->icm_initialized = 1U;
    } else {
        app->yis_initialized = 1U;
    }
    app->initialized = (uint8_t)(app->icm_initialized && app->yis_initialized);
}

static void dual_imu_alignment_sample(DualImuApp_t *app, uint8_t source,
                                      const float acc[3], const float gyro[3],
                                      uint32_t now_us)
{
    uint8_t is_static = dual_imu_is_static(acc, gyro);

    if (!is_static) {
        dual_imu_reset_alignment(app, source);
        return;
    }

    if (source == DUAL_IMU_SOURCE_ICM) {
        app->last_icm_receive_us = now_us;
    } else {
        app->last_yis_receive_us = now_us;
    }
    app->alignment_acc_sum[source][0] += acc[0];
    app->alignment_acc_sum[source][1] += acc[1];
    app->alignment_acc_sum[source][2] += acc[2];
    app->alignment_sample_count[source]++;
    dual_imu_try_finish_alignment(app, source, now_us);
}

void DualImuApp_Init(DualImuApp_t *app, SPI_HandleTypeDef *spi,
                     UART_HandleTypeDef *yis_uart, uint32_t now_us)
{
    if (app == 0) {
        return;
    }

    memset(app, 0, sizeof(*app));
    ICM45686_Bind(&app->icm45686, spi);
    (void)YIS106_Begin(&app->yis106, yis_uart);
    IMU_Attitude_Init(&app->icm_attitude, 0);
    IMU_Attitude_Init(&app->yis_attitude, 0);
    SampleScheduler_Init(&app->icm_scheduler, now_us, DUAL_IMU_ICM_PERIOD_US);
    app->next_icm_retry_us = now_us;
}

void DualImuApp_OnIcmSample(DualImuApp_t *app,
                            const ICM45686_Data_t *sample, uint32_t now_us)
{
    float acc_native[3];
    float gyro_native[3];
    float acc[3];
    float gyro[3];

    if (app == 0 || sample == 0 || !sample->valid) {
        return;
    }

    app->icm_data = *sample;
    app->icm_sample_timestamp_us = now_us;
    app->last_icm_receive_us = now_us;
    app->icm_last_valid_us = now_us;
    app->icm_sample_count++;
    acc_native[0] = sample->accel_m_s2_x;
    acc_native[1] = sample->accel_m_s2_y;
    acc_native[2] = sample->accel_m_s2_z;
    gyro_native[0] = sample->gyro_dps_x;
    gyro_native[1] = sample->gyro_dps_y;
    gyro_native[2] = sample->gyro_dps_z;
    AxisMap_Apply(&AXIS_MAP_ICM45686, acc_native, acc);
    AxisMap_Apply(&AXIS_MAP_ICM45686, gyro_native, gyro);

    if (!app->icm_initialized) {
        dual_imu_alignment_sample(app, DUAL_IMU_SOURCE_ICM, acc, gyro, now_us);
    } else {
        (void)IMU_Attitude_Update(&app->icm_attitude,
                                  acc[0], acc[1], acc[2],
                                  gyro[0], gyro[1], gyro[2], now_us);
    }
}

void DualImuApp_OnYisSample(DualImuApp_t *app,
                            const YIS106_Data_t *sample, uint32_t receive_time_us)
{
    float acc_native[3];
    float gyro_native[3];
    float acc[3];
    float gyro[3];
    uint32_t host_time_us;
    uint32_t source_timestamp = 0U;
    uint32_t source_delta = 0U;
    uint32_t timestamp_us;
    uint8_t source_valid = 0U;

    if (app == 0 || sample == 0 || !sample->accel_valid || !sample->angle_valid) {
        return;
    }

    host_time_us = (sample->host_receive_timestamp_us != 0U) ?
                   sample->host_receive_timestamp_us : receive_time_us;
    if (sample->sample_timestamp_valid) {
        source_timestamp = sample->sample_timestamp;
        source_valid = 1U;
    } else if (sample->data_ready_timestamp_valid) {
        source_timestamp = sample->data_ready_timestamp;
        source_valid = 1U;
    }

    if (source_valid) {
        if (app->yis_sensor_timestamp_valid &&
            source_timestamp == app->last_yis_sensor_timestamp) {
            app->yis_duplicate_count++;
            return;
        }
        if (app->yis_sensor_timestamp_valid &&
            SampleTimestamp_IsPlausible(app->last_yis_sensor_timestamp,
                                        source_timestamp,
                                        DUAL_IMU_YIS_MIN_DT_US,
                                        DUAL_IMU_YIS_MAX_DT_US)) {
            source_delta = (uint32_t)(source_timestamp - app->last_yis_sensor_timestamp);
        } else {
            app->yis_timestamp_fallback_count++;
        }
        app->last_yis_sensor_timestamp = source_timestamp;
        app->yis_sensor_timestamp_valid = 1U;
    } else {
        app->yis_timestamp_fallback_count++;
    }

    if (!app->yis_filter_timestamp_valid) {
        timestamp_us = host_time_us;
        app->yis_filter_timestamp_valid = 1U;
    } else if (source_delta != 0U) {
        timestamp_us = app->yis_filter_timestamp_us + source_delta;
    } else if ((uint32_t)(host_time_us - app->yis_filter_timestamp_us) >= DUAL_IMU_YIS_MIN_DT_US &&
               (uint32_t)(host_time_us - app->yis_filter_timestamp_us) <= DUAL_IMU_YIS_MAX_DT_US) {
        timestamp_us = host_time_us;
    } else {
        timestamp_us = app->yis_filter_timestamp_us + DUAL_IMU_ICM_PERIOD_US;
    }
    app->yis_filter_timestamp_us = timestamp_us;

    app->yis_data = *sample;
    app->yis_sample_timestamp_us = timestamp_us;
    app->last_yis_receive_us = host_time_us;
    app->yis_sample_count++;
    acc_native[0] = sample->accel_x;
    acc_native[1] = sample->accel_y;
    acc_native[2] = sample->accel_z;
    gyro_native[0] = sample->angle_x;
    gyro_native[1] = sample->angle_y;
    gyro_native[2] = sample->angle_z;
    AxisMap_Apply(&AXIS_MAP_YIS106, acc_native, acc);
    AxisMap_Apply(&AXIS_MAP_YIS106, gyro_native, gyro);

    if (!app->yis_initialized) {
        dual_imu_alignment_sample(app, DUAL_IMU_SOURCE_YIS, acc, gyro, host_time_us);
    } else {
        (void)IMU_Attitude_Update(&app->yis_attitude,
                                  acc[0], acc[1], acc[2],
                                  gyro[0], gyro[1], gyro[2], timestamp_us);
    }
}

void DualImuApp_OnYisRxEvent(DualImuApp_t *app,
                             UART_HandleTypeDef *uart, uint16_t size,
                             uint32_t receive_time_us)
{
    if (app == 0 || size == 0U || !YIS106_IsRxUart(&app->yis106, uart)) {
        return;
    }
    (void)YIS106_RxEventCallback(&app->yis106,
                                 YIS106_GetRxBuffer(&app->yis106), size,
                                 receive_time_us);
}

void DualImuApp_Task(DualImuApp_t *app, uint32_t now_us)
{
    YIS106_Data_t yis_sample;

    if (app == 0) {
        return;
    }

    YIS106_Task(&app->yis106);
    while (YIS106_GetData(&app->yis106, &yis_sample)) {
        DualImuApp_OnYisSample(app, &yis_sample, yis_sample.host_receive_timestamp_us);
    }
    (void)YIS106_GetDiagnostics(&app->yis106, &app->yis_diagnostics);

    if (!app->icm_online && (int32_t)(now_us - app->next_icm_retry_us) >= 0) {
        if (ICM45686_Init(&app->icm45686) == HAL_OK) {
            app->icm_online = 1U;
            app->icm_consecutive_errors = 0U;
            app->icm_last_valid_us = now_us;
        } else {
            app->next_icm_retry_us = now_us + DUAL_IMU_ICM_RETRY_US;
        }
    }

    if (app->icm_online && SampleScheduler_TakeDue(&app->icm_scheduler, now_us)) {
        ICM45686_SampleResult_t result = ICM45686_ReadSample(&app->icm45686,
                                                             &app->icm_data,
                                                             now_us);
        if (result == ICM45686_SAMPLE_OK || result == ICM45686_SAMPLE_SAME_FRAME) {
            app->icm_consecutive_errors = 0U;
            DualImuApp_OnIcmSample(app, &app->icm_data, now_us);
        } else if (result == ICM45686_SAMPLE_NOT_READY) {
            if ((uint32_t)(now_us - app->icm_last_valid_us) >= DUAL_IMU_ICM_NOT_READY_TIMEOUT_US) {
                app->icm_online = 0U;
                app->next_icm_retry_us = now_us + DUAL_IMU_ICM_RETRY_US;
            }
        } else {
            app->icm_consecutive_errors++;
            if (app->icm_consecutive_errors >= DUAL_IMU_MAX_ICM_ERRORS) {
                app->icm_online = 0U;
                app->next_icm_retry_us = now_us + DUAL_IMU_ICM_RETRY_US;
            }
        }
    }
}
