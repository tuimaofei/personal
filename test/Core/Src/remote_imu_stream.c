#include "remote_imu_stream.h"

#include <math.h>
#include <string.h>

static const uint8_t s_tail[4] = {0U, 0U, 0x80U, 0x7FU};

static float read_float(const uint8_t *data)
{
    float value;
    memcpy(&value, data, sizeof(value));
    return value;
}

static bool decode(const uint8_t *frame, uint32_t receive_timestamp_us,
                   RemoteImuSample_t *sample)
{
    float values[REMOTE_IMU_FLOAT_COUNT];
    float rounded_sequence;
    unsigned int i;

    if (memcmp(&frame[36], s_tail, sizeof(s_tail)) != 0) return false;
    for (i = 0U; i < REMOTE_IMU_FLOAT_COUNT; ++i) {
        values[i] = read_float(&frame[i * sizeof(float)]);
        if (!isfinite(values[i])) return false;
    }
    rounded_sequence = roundf(values[0]);
    if (values[0] < 0.0f || values[0] > 16777215.0f ||
        fabsf(values[0] - rounded_sequence) > 1.0e-4f ||
        values[1] < 0.0f || values[1] > 65535.0f ||
        values[2] < 0.0f || values[2] > 65535.0f) {
        return false;
    }
    memset(sample, 0, sizeof(*sample));
    sample->sequence = (uint32_t)rounded_sequence;
    sample->sender_timestamp_us = ((uint32_t)values[2] << 16) | (uint32_t)values[1];
    sample->receive_timestamp_us = receive_timestamp_us;
    for (i = 0U; i < 3U; ++i) {
        sample->accel_m_s2[i] = values[3U + i];
        sample->gyro_dps[i] = values[6U + i];
    }
    sample->valid = 1U;
    return true;
}

static void push(RemoteImuStream_t *stream, const RemoteImuSample_t *sample)
{
    uint8_t index;
    if (stream->queue_count >= REMOTE_IMU_QUEUE_SIZE) {
        stream->diagnostics.queue_overflow_count++;
        return;
    }
    index = (uint8_t)((stream->queue_head + stream->queue_count) % REMOTE_IMU_QUEUE_SIZE);
    stream->queue[index] = *sample;
    stream->queue_count++;
}

static void process_window(RemoteImuStream_t *stream, uint32_t receive_timestamp_us)
{
    RemoteImuSample_t sample;
    uint32_t expected;
    if (memcmp(&stream->window[36], s_tail, sizeof(s_tail)) != 0) return;
    if (!decode(stream->window, receive_timestamp_us, &sample)) {
        stream->diagnostics.invalid_frame_count++;
        stream->window_len = 0U;
        return;
    }
    if (stream->sequence_valid) {
        expected = stream->diagnostics.last_sequence + 1U;
        if (sample.sequence != expected && sample.sequence > expected) {
            stream->diagnostics.sequence_gap_count += sample.sequence - expected;
        }
    }
    stream->sequence_valid = 1U;
    stream->diagnostics.last_sequence = sample.sequence;
    stream->diagnostics.valid_frame_count++;
    push(stream, &sample);
    stream->window_len = 0U;
}

static void feed(RemoteImuStream_t *stream, uint8_t byte, uint32_t receive_timestamp_us)
{
    if (stream->window_len < REMOTE_IMU_FRAME_SIZE) {
        stream->window[stream->window_len++] = byte;
    } else {
        memmove(stream->window, &stream->window[1], REMOTE_IMU_FRAME_SIZE - 1U);
        stream->window[REMOTE_IMU_FRAME_SIZE - 1U] = byte;
        stream->diagnostics.resync_byte_count++;
    }
    if (stream->window_len == REMOTE_IMU_FRAME_SIZE) process_window(stream, receive_timestamp_us);
}

RemoteImuStatus_t RemoteImuStream_Init(RemoteImuStream_t *stream,
                                       UART_HandleTypeDef *uart)
{
    if (stream == 0 || uart == 0) return REMOTE_IMU_ERROR_PARAM;
    memset(stream, 0, sizeof(*stream));
    stream->uart = uart;
    return RemoteImuStream_StartReceive(stream);
}

RemoteImuStatus_t RemoteImuStream_StartReceive(RemoteImuStream_t *stream)
{
    if (stream == 0 || stream->uart == 0) return REMOTE_IMU_ERROR_PARAM;
    if (HAL_UARTEx_ReceiveToIdle_DMA(stream->uart, stream->rx_dma_buffer,
                                     REMOTE_IMU_RX_DMA_SIZE) != HAL_OK) {
        stream->diagnostics.rx_restart_error_count++;
        return REMOTE_IMU_ERROR_HAL;
    }
    return REMOTE_IMU_OK;
}

RemoteImuStatus_t RemoteImuStream_RxEvent(RemoteImuStream_t *stream,
                                          const uint8_t *data, uint16_t len,
                                          uint32_t receive_timestamp_us)
{
    uint16_t i;
    if (stream == 0 || data == 0 || len == 0U || len > REMOTE_IMU_RX_DMA_SIZE)
        return REMOTE_IMU_ERROR_PARAM;
    stream->diagnostics.rx_event_count++;
    stream->diagnostics.rx_byte_count += len;
    for (i = 0U; i < len; ++i) feed(stream, data[i], receive_timestamp_us);
    return RemoteImuStream_StartReceive(stream);
}

void RemoteImuStream_OnUartError(RemoteImuStream_t *stream,
                                 UART_HandleTypeDef *uart)
{
    if (!RemoteImuStream_IsUart(stream, uart)) return;
    stream->diagnostics.uart_error_count++;
    (void)RemoteImuStream_StartReceive(stream);
}

bool RemoteImuStream_GetSample(RemoteImuStream_t *stream,
                               RemoteImuSample_t *sample)
{
    if (stream == 0 || sample == 0 || stream->queue_count == 0U) return false;
    *sample = stream->queue[stream->queue_head];
    stream->queue_head = (uint8_t)((stream->queue_head + 1U) % REMOTE_IMU_QUEUE_SIZE);
    stream->queue_count--;
    return true;
}

bool RemoteImuStream_IsUart(const RemoteImuStream_t *stream,
                            const UART_HandleTypeDef *uart)
{
    return stream != 0 && uart != 0 && stream->uart == uart;
}

uint8_t *RemoteImuStream_GetRxBuffer(RemoteImuStream_t *stream)
{
    return stream == 0 ? 0 : stream->rx_dma_buffer;
}

const RemoteImuDiagnostics_t *RemoteImuStream_GetDiagnostics(
    const RemoteImuStream_t *stream)
{
    return stream == 0 ? 0 : &stream->diagnostics;
}
