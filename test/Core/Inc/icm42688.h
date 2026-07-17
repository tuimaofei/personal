#ifndef ICM42688_H
#define ICM42688_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define ICM42688_RX_DMA_BUFFER_SIZE 64U
#define ICM42688_VOFA_FRAME_SIZE 28U
#define ICM42688_SAMPLE_QUEUE_SIZE 8U

typedef enum {
    ICM42688_OK = 0,
    ICM42688_ERROR_PARAM,
    ICM42688_ERROR_HAL
} ICM42688_StatusTypeDef;

typedef struct {
    int16_t raw_accel_x;
    int16_t raw_accel_y;
    int16_t raw_accel_z;
    int16_t raw_gyro_x;
    int16_t raw_gyro_y;
    int16_t raw_gyro_z;
    float accel_m_s2_x;
    float accel_m_s2_y;
    float accel_m_s2_z;
    float gyro_dps_x;
    float gyro_dps_y;
    float gyro_dps_z;
    uint32_t timestamp_us;
    uint8_t valid;
} ICM42688_Data_t;

typedef struct {
    uint32_t rx_event_count;
    uint32_t rx_byte_count;
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;
    uint32_t resync_byte_count;
    uint32_t queue_overflow_count;
    uint32_t rx_restart_error_count;
    uint32_t uart_error_count;
    uint32_t last_uart_error;
    uint16_t last_rx_size;
    uint8_t queue_depth;
} ICM42688_Diagnostics_t;

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t rx_dma_buffer[ICM42688_RX_DMA_BUFFER_SIZE];
    uint8_t window[ICM42688_VOFA_FRAME_SIZE];
    uint8_t window_len;
    ICM42688_Data_t queue[ICM42688_SAMPLE_QUEUE_SIZE];
    uint8_t queue_head;
    uint8_t queue_count;
    ICM42688_Diagnostics_t diagnostics;
} ICM42688_HandleTypeDef;

ICM42688_StatusTypeDef ICM42688_Begin(ICM42688_HandleTypeDef *hdev,
                                      UART_HandleTypeDef *uart);
ICM42688_StatusTypeDef ICM42688_StartReceive(ICM42688_HandleTypeDef *hdev);
ICM42688_StatusTypeDef ICM42688_RxEventCallback(ICM42688_HandleTypeDef *hdev,
                                                const uint8_t *data,
                                                uint16_t len,
                                                uint32_t receive_time_us);
void ICM42688_ErrorCallback(ICM42688_HandleTypeDef *hdev,
                            UART_HandleTypeDef *uart);
bool ICM42688_GetData(ICM42688_HandleTypeDef *hdev, ICM42688_Data_t *output);
bool ICM42688_IsRxUart(ICM42688_HandleTypeDef *hdev, UART_HandleTypeDef *uart);
uint8_t *ICM42688_GetRxBuffer(ICM42688_HandleTypeDef *hdev);
void ICM42688_GetDiagnostics(const ICM42688_HandleTypeDef *hdev,
                             ICM42688_Diagnostics_t *output);

#endif
