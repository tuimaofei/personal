#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "vofa.h"

static uint8_t captured[64];
static uint16_t captured_size;

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart)
{
    (void)huart;
    return HAL_OK;
}

uint32_t HAL_UART_GetState(const UART_HandleTypeDef *huart)
{
    return huart->gState;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart,
                                      const uint8_t *data,
                                      uint16_t size)
{
    (void)huart;
    memcpy(captured, data, size);
    captured_size = size;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                       const uint8_t *data,
                                       uint16_t size)
{
    return HAL_UART_Transmit_IT(huart, data, size);
}

int main(void)
{
    static const float expected[6] = {
        32767.0f, -32768.0f, 1.0f, -1.0f, 4660.0f, -4660.0f
    };
    static const uint8_t expected_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
    UART_HandleTypeDef uart = {{460800U}, HAL_UART_STATE_READY};
    float actual[6];

    assert(VOFA_Init(&uart, 460800U));
    VOFA_SendRaw6(32767, -32768, 1, -1, 4660, -4660);

    assert(captured_size == 28U);
    memcpy(actual, captured, sizeof(actual));
    assert(memcmp(actual, expected, sizeof(expected)) == 0);
    assert(memcmp(&captured[24], expected_tail, sizeof(expected_tail)) == 0);

    return 0;
}
