#ifndef __VOFA_H
#define __VOFA_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

typedef enum {
  VOFA_STATUS_OK = 0,
  VOFA_STATUS_NOT_READY,
  VOFA_STATUS_BUSY,
  VOFA_STATUS_HAL_ERROR
} VOFA_Status_t;

typedef struct {
  uint32_t request_count;
  uint32_t started_count;
  uint32_t busy_drop_count;
  uint32_t error_count;
} VOFA_Diagnostics_t;

bool VOFA_Init(UART_HandleTypeDef *huart, uint32_t baudrate);
VOFA_Status_t VOFA_Data(uint32_t count, ...);
VOFA_Status_t VOFA_DataArray(const float *values, uint32_t count);
const VOFA_Diagnostics_t *VOFA_GetDiagnostics(void);

#ifdef __cplusplus
}
#endif

#endif
