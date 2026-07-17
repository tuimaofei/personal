/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    icm45686.c
  * @brief   ICM-45686 SPI driver.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "icm45686.h"
#include "main.h"

#define ICM45686_SPI_TIMEOUT_MS          100U

#define ICM45686_SPI_READ_BIT            0x80U
#define ICM45686_SPI_ADDR_MASK           0x7FU

#define ICM45686_REG_ACCEL_DATA_X1_UI    0x00U
#define ICM45686_REG_PWR_MGMT0           0x10U
#define ICM45686_REG_ACCEL_CONFIG0       0x1BU
#define ICM45686_REG_GYRO_CONFIG0        0x1CU
#define ICM45686_REG_WHO_AM_I            0x72U
#define ICM45686_REG_IREG_ADDR_15_8      0x7CU
#define ICM45686_REG_REG_MISC2           0x7FU

#define ICM45686_REG_MISC2_SOFT_RST      0x02U
#define ICM45686_IPREG_TOP1_SREG_CTRL    0xA267U
#define ICM45686_SREG_CTRL_BIG_ENDIAN    0x02U

#define ICM45686_ACCEL_LSB_PER_G         4096.0f
#define ICM45686_STANDARD_GRAVITY        9.80665f
#define ICM45686_GYRO_LSB_PER_DPS        16.384f
#define ICM45686_DEG_TO_RAD              0.017453292519943295f
#define ICM45686_TEMP_LSB_PER_DEG_C      128.0f
#define ICM45686_TEMP_OFFSET_DEG_C       25.0f

static SPI_HandleTypeDef *icm45686_hspi;
static uint32_t icm45686_last_sample_ms;

static void ICM45686_Select(void)
{
  HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_RESET);
}

static void ICM45686_Deselect(void)
{
  HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET);
}

static int16_t ICM45686_Be16(const uint8_t *buf)
{
  return (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
}

static HAL_StatusTypeDef ICM45686_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len)
{
  HAL_StatusTypeDef status;
  uint8_t addr = (reg & ICM45686_SPI_ADDR_MASK) | ICM45686_SPI_READ_BIT;

  if ((icm45686_hspi == NULL) || (data == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  ICM45686_Select();
  status = HAL_SPI_Transmit(icm45686_hspi, &addr, 1U, ICM45686_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(icm45686_hspi, data, len, ICM45686_SPI_TIMEOUT_MS);
  }
  ICM45686_Deselect();

  return status;
}

static HAL_StatusTypeDef ICM45686_WriteRegs(uint8_t reg, const uint8_t *data, uint16_t len)
{
  HAL_StatusTypeDef status;
  uint8_t addr = reg & ICM45686_SPI_ADDR_MASK;

  if ((icm45686_hspi == NULL) || (data == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  ICM45686_Select();
  status = HAL_SPI_Transmit(icm45686_hspi, &addr, 1U, ICM45686_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Transmit(icm45686_hspi, (uint8_t *)data, len, ICM45686_SPI_TIMEOUT_MS);
  }
  ICM45686_Deselect();

  return status;
}

static HAL_StatusTypeDef ICM45686_WriteReg(uint8_t reg, uint8_t value)
{
  return ICM45686_WriteRegs(reg, &value, 1U);
}

static HAL_StatusTypeDef ICM45686_ReadReg(uint8_t reg, uint8_t *value)
{
  return ICM45686_ReadRegs(reg, value, 1U);
}

static HAL_StatusTypeDef ICM45686_WriteIReg(uint16_t addr, uint8_t value)
{
  uint8_t buf[3];

  buf[0] = (uint8_t)(addr >> 8);
  buf[1] = (uint8_t)(addr & 0xFFU);
  buf[2] = value;

  return ICM45686_WriteRegs(ICM45686_REG_IREG_ADDR_15_8, buf, sizeof(buf));
}

static void ICM45686_DiagnosticsReset(ICM45686_Diagnostics_t *diag)
{
  if (diag != NULL)
  {
    diag->status = ICM45686_STATUS_OK;
    diag->hal_status = HAL_OK;
    diag->whoami_before_reset = 0U;
    diag->whoami_after_reset = 0U;
    diag->failed_reg = 0U;
    diag->expected_value = 0U;
    diag->actual_value = 0U;
  }
}

static HAL_StatusTypeDef ICM45686_SetHalError(ICM45686_Diagnostics_t *diag,
                                              HAL_StatusTypeDef hal_status,
                                              uint8_t failed_reg)
{
  if (diag != NULL)
  {
    diag->status = ICM45686_STATUS_ERROR_HAL;
    diag->hal_status = hal_status;
    diag->failed_reg = failed_reg;
  }

  return HAL_ERROR;
}

static HAL_StatusTypeDef ICM45686_SetIdError(ICM45686_Diagnostics_t *diag,
                                             uint8_t actual_value)
{
  if (diag != NULL)
  {
    diag->status = ICM45686_STATUS_ERROR_ID;
    diag->hal_status = HAL_OK;
    diag->failed_reg = ICM45686_REG_WHO_AM_I;
    diag->expected_value = ICM45686_WHO_AM_I_VALUE;
    diag->actual_value = actual_value;
  }

  return HAL_ERROR;
}

static HAL_StatusTypeDef ICM45686_SetConfigError(ICM45686_Diagnostics_t *diag,
                                                 uint8_t reg,
                                                 uint8_t expected_value,
                                                 uint8_t actual_value)
{
  if (diag != NULL)
  {
    diag->status = ICM45686_STATUS_ERROR_CONFIG;
    diag->hal_status = HAL_OK;
    diag->failed_reg = reg;
    diag->expected_value = expected_value;
    diag->actual_value = actual_value;
  }

  return HAL_ERROR;
}

static HAL_StatusTypeDef ICM45686_ConfigWriteChecked(uint8_t reg,
                                                     uint8_t expected_value,
                                                     ICM45686_Diagnostics_t *diag)
{
  HAL_StatusTypeDef hal_status;
  uint8_t actual_value;

  hal_status = ICM45686_WriteReg(reg, expected_value);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, reg);
  }

  hal_status = ICM45686_ReadReg(reg, &actual_value);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, reg);
  }

  if (actual_value == expected_value)
  {
    return HAL_OK;
  }

  hal_status = ICM45686_WriteReg(reg, expected_value);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, reg);
  }

  hal_status = ICM45686_ReadReg(reg, &actual_value);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, reg);
  }

  if (actual_value != expected_value)
  {
    return ICM45686_SetConfigError(diag, reg, expected_value, actual_value);
  }

  return HAL_OK;
}

HAL_StatusTypeDef ICM45686_ReadWhoAmI(uint8_t *whoami)
{
  return ICM45686_ReadRegs(ICM45686_REG_WHO_AM_I, whoami, 1U);
}

HAL_StatusTypeDef ICM45686_Init(SPI_HandleTypeDef *hspi, ICM45686_Diagnostics_t *diag)
{
  HAL_StatusTypeDef hal_status;

  ICM45686_DiagnosticsReset(diag);
  if ((hspi == NULL) || (diag == NULL))
  {
    if (diag != NULL)
    {
      diag->status = ICM45686_STATUS_ERROR_PARAM;
      diag->hal_status = HAL_ERROR;
    }
    return HAL_ERROR;
  }

  icm45686_hspi = hspi;
  ICM45686_Deselect();
  HAL_Delay(10U);

  hal_status = ICM45686_ReadWhoAmI(&diag->whoami_before_reset);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, ICM45686_REG_WHO_AM_I);
  }

  if (diag->whoami_before_reset != ICM45686_WHO_AM_I_VALUE)
  {
    return ICM45686_SetIdError(diag, diag->whoami_before_reset);
  }

  hal_status = ICM45686_WriteReg(ICM45686_REG_REG_MISC2, ICM45686_REG_MISC2_SOFT_RST);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, ICM45686_REG_REG_MISC2);
  }
  HAL_Delay(20U);
  ICM45686_Deselect();

  hal_status = ICM45686_ReadWhoAmI(&diag->whoami_after_reset);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, ICM45686_REG_WHO_AM_I);
  }

  if (diag->whoami_after_reset != ICM45686_WHO_AM_I_VALUE)
  {
    return ICM45686_SetIdError(diag, diag->whoami_after_reset);
  }

  hal_status = ICM45686_WriteIReg(ICM45686_IPREG_TOP1_SREG_CTRL, ICM45686_SREG_CTRL_BIG_ENDIAN);
  if (hal_status != HAL_OK)
  {
    return ICM45686_SetHalError(diag, hal_status, ICM45686_REG_IREG_ADDR_15_8);
  }
  HAL_Delay(1U);

  if (ICM45686_ConfigWriteChecked(ICM45686_REG_ACCEL_CONFIG0,
                                  ICM45686_ACCEL_CONFIG_8G_1600HZ,
                                  diag) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (ICM45686_ConfigWriteChecked(ICM45686_REG_GYRO_CONFIG0,
                                  ICM45686_GYRO_CONFIG_2000_1600HZ,
                                  diag) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (ICM45686_ConfigWriteChecked(ICM45686_REG_PWR_MGMT0,
                                  ICM45686_PWR_MGMT_LN,
                                  diag) != HAL_OK)
  {
    return HAL_ERROR;
  }

  HAL_Delay(50U);
  if (diag != NULL)
  {
    diag->status = ICM45686_STATUS_OK;
    diag->hal_status = HAL_OK;
    diag->failed_reg = 0U;
    diag->expected_value = 0U;
    diag->actual_value = 0U;
  }
  icm45686_last_sample_ms = HAL_GetTick();
  return HAL_OK;
}

HAL_StatusTypeDef ICM45686_ReadData(ICM45686_Data_t *data)
{
  uint8_t buf[14];
  uint32_t now_ms;

  if (data == NULL)
  {
    return HAL_ERROR;
  }

  if (ICM45686_ReadRegs(ICM45686_REG_ACCEL_DATA_X1_UI, buf, sizeof(buf)) != HAL_OK)
  {
    return HAL_ERROR;
  }

  now_ms = HAL_GetTick();

  data->accel_raw_x = ICM45686_Be16(&buf[0]);
  data->accel_raw_y = ICM45686_Be16(&buf[2]);
  data->accel_raw_z = ICM45686_Be16(&buf[4]);
  data->gyro_raw_x = ICM45686_Be16(&buf[6]);
  data->gyro_raw_y = ICM45686_Be16(&buf[8]);
  data->gyro_raw_z = ICM45686_Be16(&buf[10]);
  data->temp_raw = ICM45686_Be16(&buf[12]);

  data->accel_g_x = (float)data->accel_raw_x / ICM45686_ACCEL_LSB_PER_G;
  data->accel_g_y = (float)data->accel_raw_y / ICM45686_ACCEL_LSB_PER_G;
  data->accel_g_z = (float)data->accel_raw_z / ICM45686_ACCEL_LSB_PER_G;
  data->accel_m_s2_x = data->accel_g_x * ICM45686_STANDARD_GRAVITY;
  data->accel_m_s2_y = data->accel_g_y * ICM45686_STANDARD_GRAVITY;
  data->accel_m_s2_z = data->accel_g_z * ICM45686_STANDARD_GRAVITY;

  data->gyro_dps_x = (float)data->gyro_raw_x / ICM45686_GYRO_LSB_PER_DPS;
  data->gyro_dps_y = (float)data->gyro_raw_y / ICM45686_GYRO_LSB_PER_DPS;
  data->gyro_dps_z = (float)data->gyro_raw_z / ICM45686_GYRO_LSB_PER_DPS;

  data->gyro_rad_s_x = data->gyro_dps_x * ICM45686_DEG_TO_RAD;
  data->gyro_rad_s_y = data->gyro_dps_y * ICM45686_DEG_TO_RAD;
  data->gyro_rad_s_z = data->gyro_dps_z * ICM45686_DEG_TO_RAD;

  data->temp_deg_c = ((float)data->temp_raw / ICM45686_TEMP_LSB_PER_DEG_C) + ICM45686_TEMP_OFFSET_DEG_C;
  data->dt_s = (float)(now_ms - icm45686_last_sample_ms) * 0.001f;
  data->timestamp_ms = now_ms;
  data->valid = 1U;
  icm45686_last_sample_ms = now_ms;

  return HAL_OK;
}
