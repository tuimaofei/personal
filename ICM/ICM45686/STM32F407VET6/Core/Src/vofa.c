#include "vofa.h"

#include <stdarg.h>
#include <string.h>

#define VOFA_MAX_FLOAT_COUNT 96U

static const uint8_t vofa_end_frame[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
static uint8_t vofa_tx_buffer[(VOFA_MAX_FLOAT_COUNT * sizeof(float)) + sizeof(vofa_end_frame)];
static UART_HandleTypeDef *s_vofa_uart;
static VOFA_Diagnostics_t s_vofa_diagnostics;

bool VOFA_Init(UART_HandleTypeDef *huart, uint32_t baudrate)
{
  if (huart == 0 || baudrate == 0U) {
    return false;
  }

  huart->Init.BaudRate = baudrate;
  if (HAL_UART_Init(huart) != HAL_OK) {
    s_vofa_uart = 0;
    return false;
  }

  s_vofa_uart = huart;
  return true;
}

VOFA_Status_t VOFA_Data(uint32_t count, ...)
{
  va_list args;
  uint32_t i;
  float values[VOFA_MAX_FLOAT_COUNT];
  uint32_t send_count = (count > VOFA_MAX_FLOAT_COUNT) ? VOFA_MAX_FLOAT_COUNT : count;

  va_start(args, count);
  for (i = 0U; i < send_count; i++) {
    values[i] = (float)va_arg(args, double);
  }
  va_end(args);
  return VOFA_DataArray(values, send_count);
}

VOFA_Status_t VOFA_DataArray(const float *values, uint32_t count)
{
  uint32_t i;
  uint32_t send_count;
  uint16_t offset = 0U;
  HAL_StatusTypeDef status;

  s_vofa_diagnostics.request_count++;
  if (s_vofa_uart == 0 || values == 0 || count == 0U) {
    s_vofa_diagnostics.error_count++;
    return VOFA_STATUS_NOT_READY;
  }
  if (HAL_UART_GetState(s_vofa_uart) != HAL_UART_STATE_READY) {
    s_vofa_diagnostics.busy_drop_count++;
    return VOFA_STATUS_BUSY;
  }

  send_count = (count > VOFA_MAX_FLOAT_COUNT) ? VOFA_MAX_FLOAT_COUNT : count;

  for(i = 0U; i < send_count; i++) {
    memcpy(&vofa_tx_buffer[offset], &values[i], sizeof(float));
    offset = (uint16_t)(offset + sizeof(float));
  }

  memcpy(&vofa_tx_buffer[offset], vofa_end_frame, sizeof(vofa_end_frame));
  offset = (uint16_t)(offset + sizeof(vofa_end_frame));

  status = HAL_UART_Transmit_DMA(s_vofa_uart, vofa_tx_buffer, offset);
  if (status != HAL_OK) {
    s_vofa_diagnostics.error_count++;
    return VOFA_STATUS_HAL_ERROR;
  }
  s_vofa_diagnostics.started_count++;
  return VOFA_STATUS_OK;
}

const VOFA_Diagnostics_t *VOFA_GetDiagnostics(void)
{
  return &s_vofa_diagnostics;
}
