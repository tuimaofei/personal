#include "motion_tracker.h"

#include <math.h>
#include <string.h>

#define MOTION_TRACKER_INIT_SAMPLES              500U
#define MOTION_TRACKER_ACCEL_NORM_MIN_MPS2       7.80f
#define MOTION_TRACKER_ACCEL_NORM_MAX_MPS2       11.80f
#define MOTION_TRACKER_RETRY_PERIOD_US           500000U

static const IMU_Attitude_Config_t tracker_attitude_config = {
  3.0f,
  0.03f,
  0.2f,
  0.08f,
  0.035f,
  0.0008f,
  0.018f,
  0.030f
};

static uint8_t motion_tracker_time_reached(uint32_t now_us, uint32_t due_us)
{
  return ((int32_t)(now_us - due_us) >= 0) ? 1U : 0U;
}

static void motion_tracker_reset_alignment(MotionTracker_t *tracker)
{
  tracker->init_acc_sum_x = 0.0f;
  tracker->init_acc_sum_y = 0.0f;
  tracker->init_acc_sum_z = 0.0f;
  tracker->init_sample_count = 0U;
}

static void motion_tracker_update_icm_diagnostics(MotionTracker_t *tracker)
{
  tracker->last_status = tracker->icm_diag.status;
  tracker->last_hal_status = tracker->icm_diag.hal_status;
  tracker->whoami_before_reset = tracker->icm_diag.whoami_before_reset;
  tracker->whoami_after_reset = tracker->icm_diag.whoami_after_reset;
  tracker->failed_reg = tracker->icm_diag.failed_reg;
}

static void motion_tracker_schedule_retry(MotionTracker_t *tracker, uint32_t now_us)
{
  tracker->state = MOTION_TRACKER_STATE_RETRY;
  tracker->next_retry_us = now_us + MOTION_TRACKER_RETRY_PERIOD_US;
  tracker->retry_count++;
  motion_tracker_reset_alignment(tracker);
}

static void motion_tracker_try_init(MotionTracker_t *tracker, uint32_t now_us)
{
  if (motion_tracker_time_reached(now_us, tracker->next_retry_us) == 0U)
  {
    return;
  }

  IMU_Attitude_Init(&tracker->attitude, &tracker_attitude_config);

  if (ICM45686_Init(tracker->spi, &tracker->icm_diag) != HAL_OK)
  {
    motion_tracker_update_icm_diagnostics(tracker);
    motion_tracker_schedule_retry(tracker, now_us);
    return;
  }

  motion_tracker_update_icm_diagnostics(tracker);
  tracker->whoami = tracker->icm_diag.whoami_after_reset;
  motion_tracker_reset_alignment(tracker);
  tracker->state = MOTION_TRACKER_STATE_ALIGN;
}

static void motion_tracker_align(MotionTracker_t *tracker, uint32_t now_us)
{
  float acc_avg_x;
  float acc_avg_y;
  float acc_avg_z;
  float acc_norm;

  if (ICM45686_ReadData(&tracker->imu) != HAL_OK)
  {
    motion_tracker_schedule_retry(tracker, now_us);
    return;
  }

  tracker->init_acc_sum_x += tracker->imu.accel_m_s2_x;
  tracker->init_acc_sum_y += tracker->imu.accel_m_s2_y;
  tracker->init_acc_sum_z += tracker->imu.accel_m_s2_z;
  tracker->init_sample_count++;

  if (tracker->init_sample_count < MOTION_TRACKER_INIT_SAMPLES)
  {
    return;
  }

  acc_avg_x = tracker->init_acc_sum_x / (float)tracker->init_sample_count;
  acc_avg_y = tracker->init_acc_sum_y / (float)tracker->init_sample_count;
  acc_avg_z = tracker->init_acc_sum_z / (float)tracker->init_sample_count;
  acc_norm = sqrtf((acc_avg_x * acc_avg_x) +
                   (acc_avg_y * acc_avg_y) +
                   (acc_avg_z * acc_avg_z));

  if ((acc_norm < MOTION_TRACKER_ACCEL_NORM_MIN_MPS2) ||
      (acc_norm > MOTION_TRACKER_ACCEL_NORM_MAX_MPS2))
  {
    motion_tracker_schedule_retry(tracker, now_us);
    return;
  }

  if (!IMU_Attitude_InitFromAccel(&tracker->attitude,
                                  acc_avg_x,
                                  acc_avg_y,
                                  acc_avg_z,
                                  now_us))
  {
    motion_tracker_schedule_retry(tracker, now_us);
    return;
  }

  tracker->state = MOTION_TRACKER_STATE_READY;
}

static void motion_tracker_update(MotionTracker_t *tracker, uint32_t now_us)
{
  if (ICM45686_ReadData(&tracker->imu) != HAL_OK)
  {
    motion_tracker_schedule_retry(tracker, now_us);
    return;
  }

  (void)IMU_Attitude_Update(&tracker->attitude,
                            tracker->imu.accel_m_s2_x,
                            tracker->imu.accel_m_s2_y,
                            tracker->imu.accel_m_s2_z,
                            tracker->imu.gyro_dps_x,
                            tracker->imu.gyro_dps_y,
                            tracker->imu.gyro_dps_z,
                            now_us);
}

void MotionTracker_Init(MotionTracker_t *tracker, SPI_HandleTypeDef *spi)
{
  if (tracker == NULL)
  {
    return;
  }

  memset(tracker, 0, sizeof(*tracker));
  tracker->spi = spi;
  tracker->state = MOTION_TRACKER_STATE_RETRY;
  tracker->next_retry_us = 0U;
  IMU_Attitude_Init(&tracker->attitude, &tracker_attitude_config);
}

void MotionTracker_Task(MotionTracker_t *tracker, uint32_t now_us)
{
  if ((tracker == NULL) || (tracker->spi == NULL))
  {
    return;
  }

  switch (tracker->state)
  {
    case MOTION_TRACKER_STATE_READY:
      motion_tracker_update(tracker, now_us);
      break;

    case MOTION_TRACKER_STATE_ALIGN:
      motion_tracker_align(tracker, now_us);
      break;

    case MOTION_TRACKER_STATE_RETRY:
    default:
      motion_tracker_try_init(tracker, now_us);
      break;
  }
}

uint8_t MotionTracker_IsReady(const MotionTracker_t *tracker)
{
  if (tracker == NULL)
  {
    return 0U;
  }

  return (tracker->state == MOTION_TRACKER_STATE_READY) ? 1U : 0U;
}

const ICM45686_Data_t *MotionTracker_GetData(const MotionTracker_t *tracker)
{
  return (tracker != NULL) ? &tracker->imu : NULL;
}

const IMU_Attitude_t *MotionTracker_GetAttitude(const MotionTracker_t *tracker)
{
  return (tracker != NULL) ? &tracker->attitude : NULL;
}
