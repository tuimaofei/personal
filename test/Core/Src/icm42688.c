#include "icm42688.h"

#include <math.h>
#include <string.h>

#define ICM42688_ACCEL_LSB_PER_G 4096.0f
#define ICM42688_GYRO_LSB_PER_DPS 16.4f
#define ICM42688_GRAVITY_M_S2 9.80665f

static bool tail_matches(const uint8_t *frame)
{
    return frame[24] == 0x00U &&
           frame[25] == 0x00U &&
           frame[26] == 0x80U &&
           frame[27] == 0x7FU;
}

static float read_float_le(const uint8_t *p)
{
    float value;
    memcpy(&value, p, sizeof(value));
    return value;
}

static bool raw_float_to_i16(float value, int16_t *out)
{
    float rounded;

    if (out == 0 || !isfinite(value) ||
        value < -32768.0f || value > 32767.0f) {
        return false;
    }
    rounded = roundf(value);
    if (fabsf(value - rounded) > 1.0e-4f) {
        return false;
    }
    *out = (int16_t)rounded;
    return true;
}

static bool decode_frame(const uint8_t *frame, ICM42688_Data_t *sample,
                         uint32_t timestamp_us)
{
    float raw[6];
    int16_t values[6];
    unsigned int i;

    for (i = 0U; i < 6U; ++i) {
        raw[i] = read_float_le(&frame[i * 4U]);
        if (!raw_float_to_i16(raw[i], &values[i])) {
            return false;
        }
    }

    memset(sample, 0, sizeof(*sample));
    sample->raw_accel_x = values[0];
    sample->raw_accel_y = values[1];
    sample->raw_accel_z = values[2];
    sample->raw_gyro_x = values[3];
    sample->raw_gyro_y = values[4];
    sample->raw_gyro_z = values[5];
    sample->accel_m_s2_x = ((float)values[0] / ICM42688_ACCEL_LSB_PER_G) * ICM42688_GRAVITY_M_S2;
    sample->accel_m_s2_y = ((float)values[1] / ICM42688_ACCEL_LSB_PER_G) * ICM42688_GRAVITY_M_S2;
    sample->accel_m_s2_z = ((float)values[2] / ICM42688_ACCEL_LSB_PER_G) * ICM42688_GRAVITY_M_S2;
    sample->gyro_dps_x = (float)values[3] / ICM42688_GYRO_LSB_PER_DPS;
    sample->gyro_dps_y = (float)values[4] / ICM42688_GYRO_LSB_PER_DPS;
    sample->gyro_dps_z = (float)values[5] / ICM42688_GYRO_LSB_PER_DPS;
    sample->timestamp_us = timestamp_us;
    sample->valid = 1U;
    return true;
}

static void push_sample(ICM42688_HandleTypeDef *hdev,
                        const ICM42688_Data_t *sample)
{
    uint8_t tail;

    if (hdev->queue_count >= ICM42688_SAMPLE_QUEUE_SIZE) {
        hdev->diagnostics.queue_overflow_count++;
        return;
    }

    tail = (uint8_t)((hdev->queue_head + hdev->queue_count) %
                     ICM42688_SAMPLE_QUEUE_SIZE);
    hdev->queue[tail] = *sample;
    hdev->queue_count++;
    hdev->diagnostics.queue_depth = hdev->queue_count;
}

static void process_full_window(ICM42688_HandleTypeDef *hdev,
                                uint32_t receive_time_us)
{
    ICM42688_Data_t sample;

    if (!tail_matches(hdev->window)) {
        return;
    }

    if (decode_frame(hdev->window, &sample, receive_time_us)) {
        hdev->diagnostics.valid_frame_count++;
        push_sample(hdev, &sample);
    } else {
        hdev->diagnostics.invalid_frame_count++;
    }
    hdev->window_len = 0U;
}

static void feed_byte(ICM42688_HandleTypeDef *hdev, uint8_t byte,
                      uint32_t receive_time_us)
{
    if (hdev->window_len < ICM42688_VOFA_FRAME_SIZE) {
        hdev->window[hdev->window_len++] = byte;
        if (hdev->window_len == ICM42688_VOFA_FRAME_SIZE) {
            process_full_window(hdev, receive_time_us);
        }
        return;
    }

    memmove(&hdev->window[0], &hdev->window[1], ICM42688_VOFA_FRAME_SIZE - 1U);
    hdev->window[ICM42688_VOFA_FRAME_SIZE - 1U] = byte;
    hdev->diagnostics.resync_byte_count++;
    process_full_window(hdev, receive_time_us);
}

ICM42688_StatusTypeDef ICM42688_Begin(ICM42688_HandleTypeDef *hdev,
                                      UART_HandleTypeDef *uart)
{
    if (hdev == 0 || uart == 0) {
        return ICM42688_ERROR_PARAM;
    }

    memset(hdev, 0, sizeof(*hdev));
    hdev->uart = uart;
    return ICM42688_StartReceive(hdev);
}

ICM42688_StatusTypeDef ICM42688_StartReceive(ICM42688_HandleTypeDef *hdev)
{
    HAL_StatusTypeDef status;

    if (hdev == 0 || hdev->uart == 0) {
        return ICM42688_ERROR_PARAM;
    }

    status = HAL_UARTEx_ReceiveToIdle_DMA(hdev->uart,
                                          hdev->rx_dma_buffer,
                                          ICM42688_RX_DMA_BUFFER_SIZE);
    if (status != HAL_OK) {
        hdev->diagnostics.rx_restart_error_count++;
        return ICM42688_ERROR_HAL;
    }
    return ICM42688_OK;
}

ICM42688_StatusTypeDef ICM42688_RxEventCallback(ICM42688_HandleTypeDef *hdev,
                                                const uint8_t *data,
                                                uint16_t len,
                                                uint32_t receive_time_us)
{
    uint16_t i;
    ICM42688_StatusTypeDef result = ICM42688_OK;

    if (hdev == 0 || data == 0 || len == 0U ||
        len > ICM42688_RX_DMA_BUFFER_SIZE) {
        return ICM42688_ERROR_PARAM;
    }

    hdev->diagnostics.rx_event_count++;
    hdev->diagnostics.rx_byte_count += len;
    hdev->diagnostics.last_rx_size = len;

    for (i = 0U; i < len; ++i) {
        feed_byte(hdev, data[i], receive_time_us);
    }

    if (ICM42688_StartReceive(hdev) != ICM42688_OK) {
        result = ICM42688_ERROR_HAL;
    }
    return result;
}

void ICM42688_ErrorCallback(ICM42688_HandleTypeDef *hdev,
                            UART_HandleTypeDef *uart)
{
    if (hdev == 0 || uart == 0 || hdev->uart != uart) {
        return;
    }
    hdev->diagnostics.uart_error_count++;
    hdev->diagnostics.last_uart_error = uart->ErrorCode;
    (void)ICM42688_StartReceive(hdev);
}

bool ICM42688_GetData(ICM42688_HandleTypeDef *hdev, ICM42688_Data_t *output)
{
    if (hdev == 0 || output == 0 || hdev->queue_count == 0U) {
        return false;
    }

    *output = hdev->queue[hdev->queue_head];
    hdev->queue_head = (uint8_t)((hdev->queue_head + 1U) %
                                 ICM42688_SAMPLE_QUEUE_SIZE);
    hdev->queue_count--;
    hdev->diagnostics.queue_depth = hdev->queue_count;
    return true;
}

bool ICM42688_IsRxUart(ICM42688_HandleTypeDef *hdev, UART_HandleTypeDef *uart)
{
    return hdev != 0 && uart != 0 && hdev->uart == uart;
}

uint8_t *ICM42688_GetRxBuffer(ICM42688_HandleTypeDef *hdev)
{
    if (hdev == 0) {
        return 0;
    }
    return hdev->rx_dma_buffer;
}

void ICM42688_GetDiagnostics(const ICM42688_HandleTypeDef *hdev,
                             ICM42688_Diagnostics_t *output)
{
    if (hdev == 0 || output == 0) {
        return;
    }
    *output = hdev->diagnostics;
}
