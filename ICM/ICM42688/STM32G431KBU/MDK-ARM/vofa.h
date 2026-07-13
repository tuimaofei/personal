#ifndef __VOFA_H
#define __VOFA_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define VOFA_UART_BAUD 460800U

bool VOFA_Init(UART_HandleTypeDef *huart, uint32_t baudrate);
void VOFA_Data(uint32_t count, ...);
void VOFA_SendRaw6(int16_t accel_x, int16_t accel_y, int16_t accel_z,
                   int16_t gyro_x, int16_t gyro_y, int16_t gyro_z);

#ifdef __cplusplus
}
#endif

#endif
