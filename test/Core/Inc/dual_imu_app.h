#ifndef DUAL_IMU_APP_H
#define DUAL_IMU_APP_H

#include "YIS106.h"
#include "axis_map.h"
#include "imu_attitude.h"
#include "installation_calibration.h"
#include "imu_lowpass.h"
#include "remote_imu_stream.h"
#include <stdint.h>

enum {
    TRIPLE_IMU_ICM45686 = 0,
    TRIPLE_IMU_ICM42688 = 1,
    TRIPLE_IMU_YIS106 = 2,
    TRIPLE_IMU_SOURCE_COUNT = 3
};

typedef struct {
    RemoteImuStream_t icm45686_stream;
    RemoteImuStream_t icm42688_stream;
    YIS106_HandleTypeDef yis106;
    RemoteImuSample_t icm45686_data;
    RemoteImuSample_t icm42688_data;
    YIS106_Data_t yis_data;
    YIS106_Diagnostics_t yis_diagnostics;
    IMU_Attitude_t icm45686_attitude;
    IMU_Attitude_t icm45686_shadow_attitude;
    IMU_Attitude_t icm42688_attitude;
    IMU_Attitude_t yis_attitude;
    InstallationCalibration_t installation_calibration;
    IMU_LowPass_t icm45686_lowpass;
    UART_HandleTypeDef *yis_uart;
    float alignment_acc_sum[TRIPLE_IMU_SOURCE_COUNT][3];
    float alignment_gyro_sum[TRIPLE_IMU_SOURCE_COUNT][3];
    uint32_t alignment_sample_count[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t alignment_start_us[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t filter_timestamp_us[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t sample_timestamp_us[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t receive_timestamp_us[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t last_sender_timestamp_us[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t sample_count[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t timestamp_fallback_count[TRIPLE_IMU_SOURCE_COUNT];
    uint32_t next_yis_retry_us;
    uint8_t alignment_timing[TRIPLE_IMU_SOURCE_COUNT];
    uint8_t timestamp_valid[TRIPLE_IMU_SOURCE_COUNT];
    uint8_t initialized[TRIPLE_IMU_SOURCE_COUNT];
    uint8_t icm45686_shadow_initialized;
    uint8_t yis_rx_started;
} DualImuApp_t;

void DualImuApp_Init(DualImuApp_t *app,
                     UART_HandleTypeDef *icm45686_uart,
                     UART_HandleTypeDef *icm42688_uart,
                     UART_HandleTypeDef *yis_uart, uint32_t now_us);
void DualImuApp_Task(DualImuApp_t *app, uint32_t now_us);
void DualImuApp_OnRemoteRxEvent(DualImuApp_t *app,
                                UART_HandleTypeDef *uart, uint16_t size,
                                uint32_t receive_time_us);
void DualImuApp_OnYisRxEvent(DualImuApp_t *app,
                             UART_HandleTypeDef *uart, uint16_t size,
                             uint32_t receive_time_us);
void DualImuApp_OnUartError(DualImuApp_t *app, UART_HandleTypeDef *uart);

#endif
