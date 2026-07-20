#ifndef __BNO086_H
#define __BNO086_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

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

typedef enum
{
  BNO086_STATUS_OK = 0U,
  BNO086_STATUS_INVALID_ARG,
  BNO086_STATUS_WAIT_BOOT_INT_TIMEOUT,
  BNO086_STATUS_WAKE_TIMEOUT,
  BNO086_STATUS_BAD_HEADER,
  BNO086_STATUS_PACKET_OVERFLOW,
  BNO086_STATUS_BAD_CHANNEL,
  BNO086_STATUS_SET_FEATURE_FAILED,
  BNO086_STATUS_READ_INT_TIMEOUT,
  BNO086_STATUS_PARSE_FAILED,
  BNO086_STATUS_FEATURE_RESPONSE_TIMEOUT,
  BNO086_STATUS_FEATURE_RESPONSE_MISMATCH
} bno086_status_t;

typedef struct
{
  uint32_t read_packet_count;
  uint32_t rotation_count;
  uint16_t last_packet_len;
  uint16_t feature_last_packet_len;
  uint32_t feature_wait_packet_count;
  uint8_t last_channel;
  uint8_t last_report_id;
  uint8_t feature_last_channel;
  uint8_t feature_last_report_id;
  uint8_t last_error;
  uint8_t init_stage;
  uint8_t int_asserted;
  bno086_status_t last_status;
} bno086_debug_t;

extern volatile bno086_debug_t bno_debug;

bno086_status_t bno086_init(void);
bno086_status_t bno086_read_rotation_vector(bno086_rotation_vector_t *rotation);
bno086_status_t bno086_set_feature(uint8_t report_id, uint32_t interval_us);

#ifdef __cplusplus
}
#endif

#endif
