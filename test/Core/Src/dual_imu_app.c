#include "dual_imu_app.h"

#include <math.h>
#include <string.h>

#define ALIGNMENT_DURATION_US 1000000U
#define YIS_RETRY_US 500000U
#define MIN_DT_US 1000U
#define MAX_DT_US 20000U
#define STATIC_GYRO_DPS 2.0f
#define ICM42688_STARTUP_GYRO_DPS 6.0f
#define ACCEL_NORM_MIN 7.8f
#define ACCEL_NORM_MAX 11.8f
#define ICM45686_INPUT_HZ 200.0f
#define ICM45686_LOWPASS_HZ 50.0f

static uint8_t is_static_sample(uint8_t source,
                                const float acc[3], const float gyro[3])
{
    float an = sqrtf(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
    float gn = sqrtf(gyro[0]*gyro[0] + gyro[1]*gyro[1] + gyro[2]*gyro[2]);
    float gyro_limit = (source == TRIPLE_IMU_ICM42688) ?
                       ICM42688_STARTUP_GYRO_DPS : STATIC_GYRO_DPS;
    return (an >= ACCEL_NORM_MIN && an <= ACCEL_NORM_MAX &&
            gn < gyro_limit) ? 1U : 0U;
}

static IMU_Attitude_t *attitude_for(DualImuApp_t *app, uint8_t source)
{
    if (source == TRIPLE_IMU_ICM45686) return &app->icm45686_attitude;
    if (source == TRIPLE_IMU_ICM42688) return &app->icm42688_attitude;
    return &app->yis_attitude;
}

static void reset_alignment(DualImuApp_t *app, uint8_t source)
{
    memset(app->alignment_acc_sum[source], 0,
           sizeof(app->alignment_acc_sum[source]));
    memset(app->alignment_gyro_sum[source], 0,
           sizeof(app->alignment_gyro_sum[source]));
    app->alignment_sample_count[source] = 0U;
    app->alignment_timing[source] = 0U;
}

static void process_physical_sample(DualImuApp_t *app, uint8_t source,
                                    const float acc[3], const float gyro[3],
                                    uint32_t filter_time_us,
                                    uint32_t receive_time_us)
{
    IMU_Attitude_t *attitude = attitude_for(app, source);
    float calibrated_acc[3], calibrated_gyro[3];
    float count;

    app->sample_timestamp_us[source] = filter_time_us;
    app->receive_timestamp_us[source] = receive_time_us;
    app->sample_count[source]++;
    InstallationCalibration_AddSample(&app->installation_calibration, source,
                                      acc, gyro, receive_time_us);
    if (!InstallationCalibration_IsReady(&app->installation_calibration)) return;
    InstallationCalibration_Apply(&app->installation_calibration, source,
                                  acc, calibrated_acc);
    InstallationCalibration_Apply(&app->installation_calibration, source,
                                  gyro, calibrated_gyro);
    acc = calibrated_acc;
    gyro = calibrated_gyro;
    if (!app->initialized[source]) {
        if (!is_static_sample(source, acc, gyro)) {
            reset_alignment(app, source);
            return;
        }
        if (!app->alignment_timing[source]) {
            app->alignment_start_us[source] = receive_time_us;
            app->alignment_timing[source] = 1U;
        }
        app->alignment_acc_sum[source][0] += acc[0];
        app->alignment_acc_sum[source][1] += acc[1];
        app->alignment_acc_sum[source][2] += acc[2];
        app->alignment_gyro_sum[source][0] += gyro[0];
        app->alignment_gyro_sum[source][1] += gyro[1];
        app->alignment_gyro_sum[source][2] += gyro[2];
        app->alignment_sample_count[source]++;
        if ((uint32_t)(receive_time_us - app->alignment_start_us[source]) <
            ALIGNMENT_DURATION_US) return;
        count = (float)app->alignment_sample_count[source];
        if (IMU_Attitude_InitFromAccel(attitude,
                                      app->alignment_acc_sum[source][0] / count,
                                      app->alignment_acc_sum[source][1] / count,
                                      app->alignment_acc_sum[source][2] / count,
                                      filter_time_us)) {
            if (source == TRIPLE_IMU_ICM45686) {
                app->icm45686_shadow_initialized =
                    IMU_Attitude_InitFromAccel(
                        &app->icm45686_shadow_attitude,
                        app->alignment_acc_sum[source][0] / count,
                        app->alignment_acc_sum[source][1] / count,
                        app->alignment_acc_sum[source][2] / count,
                        filter_time_us) ? 1U : 0U;
            }
            if (source == TRIPLE_IMU_ICM42688) {
                IMU_Attitude_SeedGyroBiasDps(
                    attitude,
                    app->alignment_gyro_sum[source][0] / count,
                    app->alignment_gyro_sum[source][1] / count,
                    app->alignment_gyro_sum[source][2] / count);
            }
            app->initialized[source] = 1U;
        }
        return;
    }
    (void)IMU_Attitude_Update(attitude, acc[0], acc[1], acc[2],
                             gyro[0], gyro[1], gyro[2], filter_time_us);
    if (source == TRIPLE_IMU_ICM45686 &&
        app->icm45686_shadow_initialized) {
        (void)IMU_Attitude_Update(&app->icm45686_shadow_attitude,
                                 acc[0], acc[1], acc[2],
                                 gyro[0], gyro[1], gyro[2], filter_time_us);
    }
}

static uint32_t remote_filter_time(DualImuApp_t *app, uint8_t source,
                                   const RemoteImuSample_t *sample)
{
    uint32_t delta;
    if (!app->timestamp_valid[source]) {
        app->timestamp_valid[source] = 1U;
        app->last_sender_timestamp_us[source] = sample->sender_timestamp_us;
        app->filter_timestamp_us[source] = sample->receive_timestamp_us;
        return app->filter_timestamp_us[source];
    }
    delta = sample->sender_timestamp_us - app->last_sender_timestamp_us[source];
    app->last_sender_timestamp_us[source] = sample->sender_timestamp_us;
    if (delta < MIN_DT_US || delta > MAX_DT_US) {
        delta = sample->receive_timestamp_us - app->filter_timestamp_us[source];
        app->timestamp_fallback_count[source]++;
        if (delta < MIN_DT_US || delta > MAX_DT_US) delta = 5000U;
    }
    app->filter_timestamp_us[source] += delta;
    return app->filter_timestamp_us[source];
}

static void process_remote(DualImuApp_t *app, uint8_t source,
                           const RemoteImuSample_t *sample,
                           const AxisMap_t *map)
{
    float acc[3], gyro[3];
    uint32_t timestamp_us = remote_filter_time(app, source, sample);
    AxisMap_Apply(map, sample->accel_m_s2, acc);
    AxisMap_Apply(map, sample->gyro_dps, gyro);
    if (source == TRIPLE_IMU_ICM45686)
        IMU_LowPass_Update(&app->icm45686_lowpass, acc, gyro);
    process_physical_sample(app, source, acc, gyro, timestamp_us,
                            sample->receive_timestamp_us);
}

static void process_yis(DualImuApp_t *app, const YIS106_Data_t *sample,
                        uint32_t receive_time_us)
{
    float acc_native[3] = {sample->accel_x, sample->accel_y, sample->accel_z};
    float gyro_native[3] = {sample->angle_x, sample->angle_y, sample->angle_z};
    float acc[3], gyro[3];
    uint32_t source_timestamp_us = 0U, timestamp_us, delta;
    uint8_t source_valid = 0U;
    if (!sample->accel_valid || !sample->angle_valid) return;
    if (sample->sample_timestamp_valid) {
        source_timestamp_us = sample->sample_timestamp; source_valid = 1U;
    } else if (sample->data_ready_timestamp_valid) {
        source_timestamp_us = sample->data_ready_timestamp; source_valid = 1U;
    }
    if (!app->timestamp_valid[TRIPLE_IMU_YIS106]) {
        app->timestamp_valid[TRIPLE_IMU_YIS106] = 1U;
        app->filter_timestamp_us[TRIPLE_IMU_YIS106] = receive_time_us;
        app->last_sender_timestamp_us[TRIPLE_IMU_YIS106] = source_timestamp_us;
    } else {
        delta = source_valid ?
            source_timestamp_us - app->last_sender_timestamp_us[TRIPLE_IMU_YIS106] : 0U;
        app->last_sender_timestamp_us[TRIPLE_IMU_YIS106] = source_timestamp_us;
        if (!source_valid || delta < MIN_DT_US || delta > MAX_DT_US) {
            delta = receive_time_us - app->receive_timestamp_us[TRIPLE_IMU_YIS106];
            app->timestamp_fallback_count[TRIPLE_IMU_YIS106]++;
            if (delta < MIN_DT_US || delta > MAX_DT_US) delta = 5000U;
        }
        app->filter_timestamp_us[TRIPLE_IMU_YIS106] += delta;
    }
    timestamp_us = app->filter_timestamp_us[TRIPLE_IMU_YIS106];
    AxisMap_Apply(&AXIS_MAP_YIS106, acc_native, acc);
    AxisMap_Apply(&AXIS_MAP_YIS106, gyro_native, gyro);
    app->yis_data = *sample;
    process_physical_sample(app, TRIPLE_IMU_YIS106, acc, gyro,
                            timestamp_us, receive_time_us);
}

void DualImuApp_Init(DualImuApp_t *app,
                     UART_HandleTypeDef *icm45686_uart,
                     UART_HandleTypeDef *icm42688_uart,
                     UART_HandleTypeDef *yis_uart, uint32_t now_us)
{
    if (app == 0) return;
    memset(app, 0, sizeof(*app));
    (void)RemoteImuStream_Init(&app->icm45686_stream, icm45686_uart);
    (void)RemoteImuStream_Init(&app->icm42688_stream, icm42688_uart);
    app->yis_uart = yis_uart;
    app->yis_rx_started = (YIS106_Begin(&app->yis106, yis_uart) == YIS106_OK);
    app->next_yis_retry_us = now_us + YIS_RETRY_US;
    IMU_Attitude_Init(&app->icm45686_attitude, 0);
    IMU_Attitude_Init(&app->icm45686_shadow_attitude, 0);
    IMU_Attitude_SetOutputMode(&app->icm45686_shadow_attitude,
                               IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT);
    IMU_Attitude_Init(&app->icm42688_attitude, 0);
    IMU_Attitude_SetOutputMode(&app->icm42688_attitude,
                               IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT);
    IMU_Attitude_Init(&app->yis_attitude, 0);
    InstallationCalibration_Init(&app->installation_calibration);
    IMU_LowPass_Init(&app->icm45686_lowpass, ICM45686_INPUT_HZ,
                     ICM45686_LOWPASS_HZ);
}

void DualImuApp_OnRemoteRxEvent(DualImuApp_t *app,
                                UART_HandleTypeDef *uart, uint16_t size,
                                uint32_t receive_time_us)
{
    RemoteImuStream_t *stream = 0;
    if (app == 0 || size == 0U) return;
    if (RemoteImuStream_IsUart(&app->icm45686_stream, uart))
        stream = &app->icm45686_stream;
    else if (RemoteImuStream_IsUart(&app->icm42688_stream, uart))
        stream = &app->icm42688_stream;
    if (stream != 0)
        (void)RemoteImuStream_RxEvent(stream,
                                     RemoteImuStream_GetRxBuffer(stream),
                                     size, receive_time_us);
}

void DualImuApp_OnYisRxEvent(DualImuApp_t *app,
                             UART_HandleTypeDef *uart, uint16_t size,
                             uint32_t receive_time_us)
{
    if (app == 0 || size == 0U || !YIS106_IsRxUart(&app->yis106, uart)) return;
    (void)YIS106_RxEventCallback(&app->yis106, YIS106_GetRxBuffer(&app->yis106),
                                 size, receive_time_us);
}

void DualImuApp_OnUartError(DualImuApp_t *app, UART_HandleTypeDef *uart)
{
    if (app == 0) return;
    RemoteImuStream_OnUartError(&app->icm45686_stream, uart);
    RemoteImuStream_OnUartError(&app->icm42688_stream, uart);
}

void DualImuApp_Task(DualImuApp_t *app, uint32_t now_us)
{
    RemoteImuSample_t remote;
    YIS106_Data_t yis;
    if (app == 0) return;
    while (RemoteImuStream_GetSample(&app->icm45686_stream, &remote)) {
        app->icm45686_data = remote;
        process_remote(app, TRIPLE_IMU_ICM45686, &remote, &AXIS_MAP_ICM45686);
    }
    while (RemoteImuStream_GetSample(&app->icm42688_stream, &remote)) {
        app->icm42688_data = remote;
        process_remote(app, TRIPLE_IMU_ICM42688, &remote, &AXIS_MAP_ICM42688);
    }
    if (!app->yis_rx_started && (int32_t)(now_us - app->next_yis_retry_us) >= 0) {
        app->yis_rx_started = (YIS106_Begin(&app->yis106, app->yis_uart) == YIS106_OK);
        app->next_yis_retry_us = now_us + YIS_RETRY_US;
    }
    if (app->yis_rx_started) YIS106_Task(&app->yis106);
    while (app->yis_rx_started && YIS106_GetData(&app->yis106, &yis))
        process_yis(app, &yis, yis.host_receive_timestamp_us);
    (void)YIS106_GetDiagnostics(&app->yis106, &app->yis_diagnostics);
}
