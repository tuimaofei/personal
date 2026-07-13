#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

typedef int HAL_StatusTypeDef;

typedef struct
{
    uint32_t BaudRate;
} UART_InitTypeDef;

typedef struct
{
    UART_InitTypeDef Init;
    uint32_t gState;
} UART_HandleTypeDef;

#define HAL_OK 0
#define HAL_UART_STATE_READY 0U

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
uint32_t HAL_UART_GetState(const UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart,
                                      const uint8_t *data,
                                      uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                       const uint8_t *data,
                                       uint16_t size);

#endif /* TEST_MAIN_H */
