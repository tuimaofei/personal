#include "vofa.h"

#include <stdarg.h>
#include <string.h>

#define VOFA_MAX_FLOAT_COUNT 64U

static const uint8_t vofa_end_frame[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
static uint8_t vofa_tx_buffer[(VOFA_MAX_FLOAT_COUNT * sizeof(float)) + sizeof(vofa_end_frame)];
static UART_HandleTypeDef *s_vofa_uart;

bool VOFA_Init(UART_HandleTypeDef *huart, uint32_t baudrate)
{
  if (huart == 0 || baudrate == 0U) {
    return false;
  }

  if (huart->Init.BaudRate != baudrate) {
    huart->Init.BaudRate = baudrate;
    if (HAL_UART_Init(huart) != HAL_OK) {
      s_vofa_uart = 0;
      return false;
    }
  }

  s_vofa_uart = huart;
  return true;
}

void VOFA_Data(uint32_t count, ...)
{
  va_list args;
  uint32_t i;
  uint32_t send_count;
  uint16_t offset = 0U;

  if (s_vofa_uart == 0 ||
      HAL_UART_GetState(s_vofa_uart) != HAL_UART_STATE_READY) {
    return;
  }

  send_count = (count > VOFA_MAX_FLOAT_COUNT) ? VOFA_MAX_FLOAT_COUNT : count;

  va_start(args, count);

  for(i = 0U; i < send_count; i++)
  {
    float value = (float)va_arg(args, double);

    memcpy(&vofa_tx_buffer[offset], &value, sizeof(float));
    offset = (uint16_t)(offset + sizeof(float));
  }

  va_end(args);

  memcpy(&vofa_tx_buffer[offset], vofa_end_frame, sizeof(vofa_end_frame));
  offset = (uint16_t)(offset + sizeof(vofa_end_frame));

  (void)HAL_UART_Transmit_IT(s_vofa_uart, vofa_tx_buffer, offset);
}

void VOFA_SendRaw6(int16_t accel_x, int16_t accel_y, int16_t accel_z,
                   int16_t gyro_x, int16_t gyro_y, int16_t gyro_z)
{
  VOFA_Data(6U,
            (float)accel_x, (float)accel_y, (float)accel_z,
            (float)gyro_x, (float)gyro_y, (float)gyro_z);
}
