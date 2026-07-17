#include "icm42688.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static uint8_t *last_dma_buffer;
static uint16_t last_dma_len;
static unsigned receive_to_idle_count;
static HAL_StatusTypeDef receive_status = HAL_OK;

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,
                                               uint8_t *p, uint16_t n)
{
    (void)u;
    last_dma_buffer = p;
    last_dma_len = n;
    receive_to_idle_count++;
    return receive_status;
}

static void put_float_le(uint8_t *dst, float value)
{
    memcpy(dst, &value, sizeof(value));
}

static void make_frame(uint8_t frame[ICM42688_VOFA_FRAME_SIZE],
                       float ax, float ay, float az,
                       float gx, float gy, float gz)
{
    put_float_le(&frame[0], ax);
    put_float_le(&frame[4], ay);
    put_float_le(&frame[8], az);
    put_float_le(&frame[12], gx);
    put_float_le(&frame[16], gy);
    put_float_le(&frame[20], gz);
    frame[24] = 0x00U;
    frame[25] = 0x00U;
    frame[26] = 0x80U;
    frame[27] = 0x7FU;
}

int main(void)
{
    UART_HandleTypeDef uart = {0};
    UART_HandleTypeDef other_uart = {0};
    ICM42688_HandleTypeDef h;
    ICM42688_Data_t data;
    ICM42688_Diagnostics_t diag;
    uint8_t frame[ICM42688_VOFA_FRAME_SIZE];
    uint8_t bad[ICM42688_VOFA_FRAME_SIZE];

    memset(&h, 0xA5, sizeof(h));
    assert(ICM42688_Begin(&h, &uart) == ICM42688_OK);
    assert(ICM42688_IsRxUart(&h, &uart));
    assert(!ICM42688_IsRxUart(&h, &other_uart));
    assert(last_dma_buffer == ICM42688_GetRxBuffer(&h));
    assert(last_dma_len == ICM42688_RX_DMA_BUFFER_SIZE);
    assert(receive_to_idle_count == 1U);

    make_frame(frame, 0.0f, 0.0f, 4096.0f, 16.0f, -33.0f, 0.0f);
    memcpy(last_dma_buffer, frame, 10U);
    assert(ICM42688_RxEventCallback(&h, last_dma_buffer, 10U, 1000U) == ICM42688_OK);
    assert(!ICM42688_GetData(&h, &data));

    memcpy(last_dma_buffer, &frame[10], ICM42688_VOFA_FRAME_SIZE - 10U);
    assert(ICM42688_RxEventCallback(&h, last_dma_buffer,
                                    ICM42688_VOFA_FRAME_SIZE - 10U,
                                    2000U) == ICM42688_OK);
    assert(ICM42688_GetData(&h, &data));
    assert(data.valid == 1U);
    assert(data.timestamp_us == 2000U);
    assert(fabsf(data.accel_m_s2_z - 9.80665f) < 1.0e-5f);
    assert(fabsf(data.gyro_dps_x - (16.0f / 16.4f)) < 1.0e-6f);
    assert(fabsf(data.gyro_dps_y - (-33.0f / 16.4f)) < 1.0e-6f);
    assert(data.raw_accel_z == 4096);
    assert(data.raw_gyro_y == -33);
    assert(!ICM42688_GetData(&h, &data));

    make_frame(frame, 1.0f, 2.0f, 4096.0f, 0.0f, 0.0f, 0.0f);
    memcpy(last_dma_buffer, "xx", 2U);
    memcpy(last_dma_buffer + 2U, frame, ICM42688_VOFA_FRAME_SIZE);
    assert(ICM42688_RxEventCallback(&h, last_dma_buffer,
                                    ICM42688_VOFA_FRAME_SIZE + 2U,
                                    3000U) == ICM42688_OK);
    assert(ICM42688_GetData(&h, &data));
    assert(data.raw_accel_x == 1);
    assert(data.raw_accel_y == 2);

    make_frame(frame, 3.0f, 4.0f, 4096.0f, 5.0f, 6.0f, 7.0f);
    make_frame(bad, 3.5f, 4.0f, 4096.0f, 5.0f, 6.0f, 7.0f);
    memcpy(last_dma_buffer, bad, ICM42688_VOFA_FRAME_SIZE);
    memcpy(last_dma_buffer + ICM42688_VOFA_FRAME_SIZE,
           frame, ICM42688_VOFA_FRAME_SIZE);
    assert(ICM42688_RxEventCallback(&h, last_dma_buffer,
                                    ICM42688_VOFA_FRAME_SIZE * 2U,
                                    4000U) == ICM42688_OK);
    assert(ICM42688_GetData(&h, &data));
    assert(data.raw_accel_x == 3);
    assert(data.raw_gyro_z == 7);
    assert(!ICM42688_GetData(&h, &data));

    ICM42688_GetDiagnostics(&h, &diag);
    assert(diag.rx_event_count == 4U);
    assert(diag.valid_frame_count == 3U);
    assert(diag.invalid_frame_count == 1U);
    assert(diag.rx_byte_count == 114U);
    assert(diag.resync_byte_count >= 2U);

    return 0;
}
