#ifndef REMOTE_IMU_STREAM_H
#define REMOTE_IMU_STREAM_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define REMOTE_IMU_FLOAT_COUNT 9U
#define REMOTE_IMU_FRAME_SIZE 40U
#define REMOTE_IMU_RX_DMA_SIZE 128U
#define REMOTE_IMU_QUEUE_SIZE 8U

typedef enum {
    REMOTE_IMU_OK = 0,
    REMOTE_IMU_ERROR_PARAM,
    REMOTE_IMU_ERROR_HAL
} RemoteImuStatus_t;

typedef struct {
    uint32_t sequence;
    uint32_t sender_timestamp_us;
    uint32_t receive_timestamp_us;
    float accel_m_s2[3];
    float gyro_dps[3];
    uint8_t valid;
} RemoteImuSample_t;

typedef struct {
    uint32_t rx_event_count;
    uint32_t rx_byte_count;
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;
    uint32_t resync_byte_count;
    uint32_t queue_overflow_count;
    uint32_t rx_restart_error_count;
    uint32_t uart_error_count;
    uint32_t sequence_gap_count;
    uint32_t last_sequence;
} RemoteImuDiagnostics_t;

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t rx_dma_buffer[REMOTE_IMU_RX_DMA_SIZE];
    uint8_t window[REMOTE_IMU_FRAME_SIZE];
    uint8_t window_len;
    RemoteImuSample_t queue[REMOTE_IMU_QUEUE_SIZE];
    uint8_t queue_head;
    uint8_t queue_count;
    uint8_t sequence_valid;
    RemoteImuDiagnostics_t diagnostics;
} RemoteImuStream_t;

RemoteImuStatus_t RemoteImuStream_Init(RemoteImuStream_t *stream,
                                       UART_HandleTypeDef *uart);
RemoteImuStatus_t RemoteImuStream_StartReceive(RemoteImuStream_t *stream);
RemoteImuStatus_t RemoteImuStream_RxEvent(RemoteImuStream_t *stream,
                                          const uint8_t *data, uint16_t len,
                                          uint32_t receive_timestamp_us);
void RemoteImuStream_OnUartError(RemoteImuStream_t *stream,
                                 UART_HandleTypeDef *uart);
bool RemoteImuStream_GetSample(RemoteImuStream_t *stream,
                               RemoteImuSample_t *sample);
bool RemoteImuStream_IsUart(const RemoteImuStream_t *stream,
                            const UART_HandleTypeDef *uart);
uint8_t *RemoteImuStream_GetRxBuffer(RemoteImuStream_t *stream);
const RemoteImuDiagnostics_t *RemoteImuStream_GetDiagnostics(
    const RemoteImuStream_t *stream);

#endif
