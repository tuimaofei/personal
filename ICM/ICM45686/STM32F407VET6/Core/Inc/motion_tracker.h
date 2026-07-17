#ifndef __MOTION_TRACKER_H
#define __MOTION_TRACKER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "icm45686.h"
#include "imu_attitude.h"

typedef enum
{
  MOTION_TRACKER_STATE_RETRY = 0,
  MOTION_TRACKER_STATE_ALIGN,
  MOTION_TRACKER_STATE_READY
} MotionTracker_State_t;

typedef struct
{
  SPI_HandleTypeDef *spi;
  ICM45686_Data_t imu;
  ICM45686_Diagnostics_t icm_diag;
  IMU_Attitude_t attitude;
  MotionTracker_State_t state;
  ICM45686_Status_t last_status;
  HAL_StatusTypeDef last_hal_status;
  float init_acc_sum_x;
  float init_acc_sum_y;
  float init_acc_sum_z;
  uint32_t next_retry_us;
  uint32_t retry_count;
  uint16_t init_sample_count;
  uint8_t whoami;
  uint8_t whoami_before_reset;
  uint8_t whoami_after_reset;
  uint8_t failed_reg;
} MotionTracker_t;

void MotionTracker_Init(MotionTracker_t *tracker, SPI_HandleTypeDef *spi);
void MotionTracker_Task(MotionTracker_t *tracker, uint32_t now_us);
uint8_t MotionTracker_IsReady(const MotionTracker_t *tracker);
const ICM45686_Data_t *MotionTracker_GetData(const MotionTracker_t *tracker);
const IMU_Attitude_t *MotionTracker_GetAttitude(const MotionTracker_t *tracker);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_TRACKER_H */
