#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "remote_imu_stream.h"

static unsigned int receive_start_count;

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,
                                               uint8_t *data, uint16_t size)
{
    (void)uart; (void)data; (void)size;
    receive_start_count++;
    return HAL_OK;
}

static void put_float(uint8_t *p, float value) { memcpy(p, &value, sizeof(value)); }

static void make_frame(uint8_t frame[REMOTE_IMU_FRAME_SIZE], float sequence,
                       float time_s, float base)
{
    static const uint8_t tail[4] = {0U, 0U, 0x80U, 0x7FU};
    unsigned int i;
    put_float(&frame[0], sequence);
    {
        uint32_t timestamp_us = (uint32_t)(time_s * 1000000.0f + 0.5f);
        put_float(&frame[4], (float)(timestamp_us & 0xFFFFU));
        put_float(&frame[8], (float)(timestamp_us >> 16));
    }
    for (i = 0U; i < 6U; ++i) put_float(&frame[12U + i * 4U], base + (float)i);
    memcpy(&frame[36], tail, sizeof(tail));
}

int main(void)
{
    UART_HandleTypeDef uart_a = {0}, uart_b = {0};
    RemoteImuStream_t a, b;
    RemoteImuSample_t sample;
    uint8_t frame[REMOTE_IMU_FRAME_SIZE];
    uint8_t fragmented[REMOTE_IMU_FRAME_SIZE + 3U];

    assert(RemoteImuStream_Init(&a, &uart_a) == REMOTE_IMU_OK);
    assert(RemoteImuStream_Init(&b, &uart_b) == REMOTE_IMU_OK);
    assert(receive_start_count == 2U);

    make_frame(frame, 10.0f, 1.25f, 20.0f);
    fragmented[0] = 0x55U; fragmented[1] = 0xAAU; fragmented[2] = 0x01U;
    memcpy(&fragmented[3], frame, sizeof(frame));
    assert(RemoteImuStream_RxEvent(&a, fragmented, 17U, 2000000U) == REMOTE_IMU_OK);
    assert(RemoteImuStream_RxEvent(&a, &fragmented[17],
                                   sizeof(fragmented) - 17U, 2000100U) == REMOTE_IMU_OK);
    assert(RemoteImuStream_GetSample(&a, &sample));
    assert(sample.sequence == 10U);
    assert(sample.sender_timestamp_us == 1250000U);
    assert(sample.receive_timestamp_us == 2000100U);
    assert(sample.accel_m_s2[0] == 20.0f);
    assert(sample.gyro_dps[2] == 25.0f);
    assert(!RemoteImuStream_GetSample(&b, &sample));

    make_frame(frame, 13.0f, 1.265f, 30.0f);
    assert(RemoteImuStream_RxEvent(&a, frame, sizeof(frame), 2015000U) == REMOTE_IMU_OK);
    assert(RemoteImuStream_GetSample(&a, &sample));
    assert(RemoteImuStream_GetDiagnostics(&a)->sequence_gap_count == 2U);
    return 0;
}
