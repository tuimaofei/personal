/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    icm45686.h
  * @brief   ICM-45686 SPI driver interface.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __ICM45686_H__
#define __ICM45686_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

#define ICM45686_WHO_AM_I_VALUE          0xE9U

#define ICM45686_ACCEL_CONFIG_8G_1600HZ  0x25U
#define ICM45686_GYRO_CONFIG_2000_1600HZ 0x15U
#define ICM45686_PWR_MGMT_LN             0x0FU

typedef enum
{
  ICM45686_STATUS_OK = 0,
  ICM45686_STATUS_ERROR_PARAM,
  ICM45686_STATUS_ERROR_HAL,
  ICM45686_STATUS_ERROR_ID,
  ICM45686_STATUS_ERROR_CONFIG
} ICM45686_Status_t;

typedef struct
{
  ICM45686_Status_t status;
  HAL_StatusTypeDef hal_status;
  uint8_t whoami_before_reset;
  uint8_t whoami_after_reset;
  uint8_t failed_reg;
  uint8_t expected_value;
  uint8_t actual_value;
} ICM45686_Diagnostics_t;

typedef struct
{
  int16_t accel_raw_x;
  int16_t accel_raw_y;
  int16_t accel_raw_z;
  int16_t gyro_raw_x;
  int16_t gyro_raw_y;
  int16_t gyro_raw_z;
  int16_t temp_raw;

  float accel_g_x;
  float accel_g_y;
  float accel_g_z;
  float accel_m_s2_x;
  float accel_m_s2_y;
  float accel_m_s2_z;
  float gyro_dps_x;
  float gyro_dps_y;
  float gyro_dps_z;
  float gyro_rad_s_x;
  float gyro_rad_s_y;
  float gyro_rad_s_z;
  float temp_deg_c;
  float dt_s;

  uint32_t timestamp_ms;
  uint8_t valid;
} ICM45686_Data_t;

HAL_StatusTypeDef ICM45686_Init(SPI_HandleTypeDef *hspi, ICM45686_Diagnostics_t *diag);
HAL_StatusTypeDef ICM45686_ReadWhoAmI(uint8_t *whoami);
HAL_StatusTypeDef ICM45686_ReadData(ICM45686_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif /* __ICM45686_H__ */
