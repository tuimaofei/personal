#include "motion_telemetry.h"

#include <string.h>

void MotionTelemetry_Init(MotionTelemetry_t *telemetry,
                          MotionTracker_t *tracker,
                          YIS106_HandleTypeDef *yis106,
                          uint32_t period_us)
{
  if (telemetry == NULL)
  {
    return;
  }

  memset(telemetry, 0, sizeof(*telemetry));
  telemetry->tracker = tracker;
  telemetry->yis106 = yis106;
  telemetry->period_us = period_us;
}

void MotionTelemetry_Task(MotionTelemetry_t *telemetry, uint32_t now_us)
{
  const ICM45686_Data_t *imu;
  const IMU_Attitude_t *icm_attitude;
  YIS106_Data_t yis_data;
  float time_s;
  float frame[17];
  VOFA_Status_t sent;

  if ((telemetry == NULL) ||
      (telemetry->tracker == NULL) ||
      (telemetry->yis106 == NULL))
  {
    return;
  }

  while (YIS106_GetData(telemetry->yis106, &yis_data))
  {
    if (yis_data.quaternion_valid)
    {
      telemetry->yis_data = yis_data;
      telemetry->yis_quat_valid = 1U;
    }
  }

  if (MotionTracker_IsReady(telemetry->tracker) == 0U)
  {
    return;
  }

  if (telemetry->yis_quat_valid == 0U)
  {
    return;
  }
  if (telemetry->period_us != 0U &&
      (uint32_t)(now_us - telemetry->last_send_us) < telemetry->period_us)
  {
    return;
  }

  imu = MotionTracker_GetData(telemetry->tracker);
  icm_attitude = MotionTracker_GetAttitude(telemetry->tracker);
  if ((imu == NULL) || (icm_attitude == NULL))
  {
    return;
  }

  if (telemetry->time_started == 0U)
  {
    time_s = 0.0f;
  }
  else
  {
    time_s = (float)(now_us - telemetry->start_timestamp_us) * 0.000001f;
  }

  frame[0] = time_s;
  frame[1] = imu->accel_m_s2_x;
  frame[2] = imu->accel_m_s2_y;
  frame[3] = imu->accel_m_s2_z;
  frame[4] = imu->gyro_dps_x;
  frame[5] = imu->gyro_dps_y;
  frame[6] = imu->gyro_dps_z;
  frame[7] = telemetry->yis_data.q0;
  frame[8] = telemetry->yis_data.q1;
  frame[9] = telemetry->yis_data.q2;
  frame[10] = telemetry->yis_data.q3;
  frame[11] = icm_attitude->q0;
  frame[12] = icm_attitude->q1;
  frame[13] = icm_attitude->q2;
  frame[14] = icm_attitude->q3;
  frame[15] = telemetry->yis_data.yaw;
  frame[16] = icm_attitude->yaw;

  sent = VOFA_DataArray(frame, 17U);
  if (sent == VOFA_STATUS_OK)
  {
    telemetry->last_send_us = now_us;
    if (telemetry->time_started == 0U) {
      telemetry->start_timestamp_us = now_us;
      telemetry->time_started = 1U;
    }
  }
}
