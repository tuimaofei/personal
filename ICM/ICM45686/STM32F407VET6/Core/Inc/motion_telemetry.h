#ifndef __MOTION_TELEMETRY_H
#define __MOTION_TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "motion_tracker.h"
#include "vofa.h"
#include "YIS106.h"

typedef struct
{
  MotionTracker_t *tracker;
  YIS106_HandleTypeDef *yis106;
  YIS106_Data_t yis_data;
  uint32_t start_timestamp_us;
  uint32_t last_send_us;
  uint32_t period_us;
  uint8_t time_started;
  uint8_t yis_quat_valid;
} MotionTelemetry_t;

void MotionTelemetry_Init(MotionTelemetry_t *telemetry,
                          MotionTracker_t *tracker,
                          YIS106_HandleTypeDef *yis106,
                          uint32_t period_us);
void MotionTelemetry_Task(MotionTelemetry_t *telemetry, uint32_t now_us);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_TELEMETRY_H */
