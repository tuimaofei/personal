#include "vofa.h"

#include "usart.h"

#include <stdarg.h>
#include <string.h>

static const uint8_t vofa_end_frame[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

static void vofa_send_bytes(const uint8_t *data, uint16_t len)
{
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)data, len, 100U);
}

void vofa_data(uint32_t count, ...)
{
  va_list args;
  uint32_t i;

  va_start(args, count);

  for(i = 0U; i < count; i++)
  {
    float value = (float)va_arg(args, double);
    uint8_t bytes[sizeof(float)];

    memcpy(bytes, &value, sizeof(float));
    vofa_send_bytes(bytes, sizeof(bytes));
  }

  va_end(args);

  vofa_send_bytes(vofa_end_frame, sizeof(vofa_end_frame));
}
