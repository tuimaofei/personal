#ifndef __BNO086_H
#define __BNO086_H

#ifdef __cplusplus
extern "C" {
#endif

#include "at32m412_416_wk_config.h"

typedef struct
{
  int16_t q0;
  int16_t q1;
  int16_t q2;
  int16_t q3;
  int16_t accuracy;
  uint8_t status;
  uint8_t sequence;
} bno086_rotation_vector_t;

uint8_t bno086_init(void);
uint8_t bno086_read_rotation_vector(bno086_rotation_vector_t *rotation);
uint8_t bno086_set_feature(uint8_t report_id, uint32_t interval_us);
#ifdef __cplusplus
}
#endif

#endif
