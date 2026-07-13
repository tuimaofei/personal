#ifndef DUAL_IMU_APP_H
#define DUAL_IMU_APP_H

#include "YIS106.h"
#include "axis_map.h"
#include "icm45686.h"
#include "imu_attitude.h"
#include "sample_scheduler.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    ICM45686_HandleTypeDef icm45686;
    YIS106_HandleTypeDef yis106;
    ICM45686_Data_t icm_data;
    YIS106_Data_t yis_data;
    YIS106_Diagnostics_t yis_diagnostics;
    IMU_Attitude_t icm_attitude;
    IMU_Attitude_t yis_attitude;
    SampleScheduler_t icm_scheduler;
    float alignment_acc_sum[2][3];
    uint32_t alignment_sample_count[2];
    uint32_t alignment_start_us[2];
    uint32_t next_icm_retry_us;
    uint32_t last_yis_sensor_timestamp;
    uint32_t yis_filter_timestamp_us;
    uint32_t icm_sample_timestamp_us;
    uint32_t yis_sample_timestamp_us;
    uint32_t last_icm_receive_us;
    uint32_t last_yis_receive_us;
    uint32_t icm_last_valid_us;
    uint32_t icm_sample_count;
    uint32_t yis_sample_count;
    uint32_t yis_timestamp_fallback_count;
    uint32_t yis_duplicate_count;
    uint8_t alignment_timing[2];
    uint8_t icm_online;
    uint8_t icm_consecutive_errors;
    uint8_t yis_sensor_timestamp_valid;
    uint8_t yis_filter_timestamp_valid;
    uint8_t icm_initialized;
    uint8_t yis_initialized;
    uint8_t initialized;
} DualImuApp_t;

void DualImuApp_Init(DualImuApp_t *app, SPI_HandleTypeDef *spi,
                     UART_HandleTypeDef *yis_uart, uint32_t now_us);
void DualImuApp_Task(DualImuApp_t *app, uint32_t now_us);
void DualImuApp_OnIcmSample(DualImuApp_t *app,
                            const ICM45686_Data_t *sample, uint32_t now_us);
void DualImuApp_OnYisSample(DualImuApp_t *app,
                            const YIS106_Data_t *sample, uint32_t receive_time_us);
void DualImuApp_OnYisRxEvent(DualImuApp_t *app,
                             UART_HandleTypeDef *uart, uint16_t size,
                             uint32_t receive_time_us);

#endif
