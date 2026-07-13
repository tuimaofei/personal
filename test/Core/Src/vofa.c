#include "vofa.h"

#include <string.h>

#define VOFA_MAX_FLOAT_COUNT 64U

static const uint8_t vofa_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
static uint8_t vofa_buffer[(VOFA_MAX_FLOAT_COUNT * sizeof(float)) + sizeof(vofa_tail)];

void VOFA_Init(VOFA_Handle_t *vofa, UART_HandleTypeDef *uart, uint32_t period_us)
{
    if (vofa == 0) {
        return;
    }
    vofa->uart = uart;
    vofa->period_us = period_us;
    vofa->last_send_us = 0U;
}

void VOFA_SendFloats(VOFA_Handle_t *vofa, const float *values, uint32_t count)
{
    uint32_t bytes;

    if (vofa == 0 || vofa->uart == 0 || values == 0 ||
        count == 0U || count > VOFA_MAX_FLOAT_COUNT) {
        return;
    }
    bytes = count * (uint32_t)sizeof(float);
    memcpy(vofa_buffer, values, bytes);
    memcpy(&vofa_buffer[bytes], vofa_tail, sizeof(vofa_tail));
    (void)HAL_UART_Transmit(vofa->uart, vofa_buffer,
                            (uint16_t)(bytes + sizeof(vofa_tail)), 20U);
}

uint8_t VOFA_TaskFloats(VOFA_Handle_t *vofa, uint32_t now_us,
                        const float *values, uint32_t count)
{
    if (vofa == 0 || values == 0 || count == 0U) {
        return 0U;
    }
    if (vofa->period_us != 0U &&
        (uint32_t)(now_us - vofa->last_send_us) < vofa->period_us) {
        return 0U;
    }
    vofa->last_send_us = now_us;
    VOFA_SendFloats(vofa, values, count);
    return 1U;
}
