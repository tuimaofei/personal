#ifndef VOFA_H
#define VOFA_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef struct {
    UART_HandleTypeDef *uart;
    uint32_t period_us;
    uint32_t last_send_us;
} VOFA_Handle_t;

void VOFA_Init(VOFA_Handle_t *vofa, UART_HandleTypeDef *uart, uint32_t period_us);
void VOFA_SendFloats(VOFA_Handle_t *vofa, const float *values, uint32_t count);
uint8_t VOFA_TaskFloats(VOFA_Handle_t *vofa, uint32_t now_us,
                        const float *values, uint32_t count);

#endif
