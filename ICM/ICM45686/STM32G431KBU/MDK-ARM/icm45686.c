#include "icm45686.h"

#include <string.h>

#define ICM45686_SPI_TIMEOUT_MS          20U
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

static void deselect(const ICM45686_Device_t *device)
{
  HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_SET);
}

static void select(const ICM45686_Device_t *device)
{
  HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_RESET);
}

static int16_t be16(const uint8_t *data)
{
  return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static HAL_StatusTypeDef read_regs(ICM45686_Device_t *device, uint8_t reg,
                                   uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef status;
  uint8_t address = (reg & ICM45686_SPI_ADDR_MASK) | ICM45686_SPI_READ_BIT;

  select(device);
  status = HAL_SPI_Transmit(device->spi, &address, 1U, ICM45686_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(device->spi, data, length, ICM45686_SPI_TIMEOUT_MS);
  }
  deselect(device);
  return status;
}

static HAL_StatusTypeDef write_regs(ICM45686_Device_t *device, uint8_t reg,
                                    const uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef status;
  uint8_t address = reg & ICM45686_SPI_ADDR_MASK;

  select(device);
  status = HAL_SPI_Transmit(device->spi, &address, 1U, ICM45686_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Transmit(device->spi, (uint8_t *)data, length,
                              ICM45686_SPI_TIMEOUT_MS);
  }
  deselect(device);
  return status;
}

static HAL_StatusTypeDef write_reg(ICM45686_Device_t *device, uint8_t reg, uint8_t value)
{
  return write_regs(device, reg, &value, 1U);
}

static HAL_StatusTypeDef read_reg(ICM45686_Device_t *device, uint8_t reg, uint8_t *value)
{
  return read_regs(device, reg, value, 1U);
}

static HAL_StatusTypeDef set_hal_error(ICM45686_Device_t *device,
                                       HAL_StatusTypeDef status, uint8_t reg)
{
  device->diagnostics.status = ICM45686_STATUS_ERROR_HAL;
  device->diagnostics.hal_status = status;
  device->diagnostics.failed_reg = reg;
  return status;
}

static HAL_StatusTypeDef write_checked(ICM45686_Device_t *device,
                                       uint8_t reg, uint8_t expected)
{
  uint8_t actual = 0U;
  HAL_StatusTypeDef status = write_reg(device, reg, expected);
  if (status != HAL_OK)
  {
    return set_hal_error(device, status, reg);
  }
  status = read_reg(device, reg, &actual);
  if (status != HAL_OK)
  {
    return set_hal_error(device, status, reg);
  }
  if (actual != expected)
  {
    status = write_reg(device, reg, expected);
    if (status == HAL_OK)
    {
      status = read_reg(device, reg, &actual);
    }
  }
  if ((status != HAL_OK) || (actual != expected))
  {
    device->diagnostics.status = ICM45686_STATUS_ERROR_CONFIG;
    device->diagnostics.hal_status = status;
    device->diagnostics.failed_reg = reg;
    device->diagnostics.expected_value = expected;
    device->diagnostics.actual_value = actual;
    return HAL_ERROR;
  }
  return HAL_OK;
}

static void parse_sample(ICM45686_Data_t *sample, const uint8_t *data)
{
  sample->accel_raw_x = be16(&data[0]);
  sample->accel_raw_y = be16(&data[2]);
  sample->accel_raw_z = be16(&data[4]);
  sample->gyro_raw_x = be16(&data[6]);
  sample->gyro_raw_y = be16(&data[8]);
  sample->gyro_raw_z = be16(&data[10]);
  sample->temp_raw = be16(&data[12]);
  sample->accel_g_x = (float)sample->accel_raw_x / ICM45686_ACCEL_LSB_PER_G;
  sample->accel_g_y = (float)sample->accel_raw_y / ICM45686_ACCEL_LSB_PER_G;
  sample->accel_g_z = (float)sample->accel_raw_z / ICM45686_ACCEL_LSB_PER_G;
  sample->accel_m_s2_x = sample->accel_g_x * ICM45686_STANDARD_GRAVITY;
  sample->accel_m_s2_y = sample->accel_g_y * ICM45686_STANDARD_GRAVITY;
  sample->accel_m_s2_z = sample->accel_g_z * ICM45686_STANDARD_GRAVITY;
  sample->gyro_dps_x = (float)sample->gyro_raw_x / ICM45686_GYRO_LSB_PER_DPS;
  sample->gyro_dps_y = (float)sample->gyro_raw_y / ICM45686_GYRO_LSB_PER_DPS;
  sample->gyro_dps_z = (float)sample->gyro_raw_z / ICM45686_GYRO_LSB_PER_DPS;
  sample->gyro_rad_s_x = sample->gyro_dps_x * ICM45686_DEG_TO_RAD;
  sample->gyro_rad_s_y = sample->gyro_dps_y * ICM45686_DEG_TO_RAD;
  sample->gyro_rad_s_z = sample->gyro_dps_z * ICM45686_DEG_TO_RAD;
  sample->temp_deg_c = ((float)sample->temp_raw / ICM45686_TEMP_LSB_PER_DEG_C) +
                       ICM45686_TEMP_OFFSET_DEG_C;
  sample->timestamp_ms = HAL_GetTick();
  sample->valid = 1U;
}

HAL_StatusTypeDef ICM45686_Init(ICM45686_Device_t *device,
                                SPI_HandleTypeDef *spi,
                                GPIO_TypeDef *cs_port,
                                uint16_t cs_pin)
{
  HAL_StatusTypeDef status;
  uint8_t ireg[3] = {
    (uint8_t)(ICM45686_IPREG_TOP1_SREG_CTRL >> 8),
    (uint8_t)ICM45686_IPREG_TOP1_SREG_CTRL,
    ICM45686_SREG_CTRL_BIG_ENDIAN
  };

  if ((device == NULL) || (spi == NULL) || (cs_port == NULL) || (cs_pin == 0U))
  {
    return HAL_ERROR;
  }
  memset(device, 0, sizeof(*device));
  device->spi = spi;
  device->cs_port = cs_port;
  device->cs_pin = cs_pin;
  deselect(device);
  HAL_Delay(10U);

  status = read_reg(device, ICM45686_REG_WHO_AM_I,
                    &device->diagnostics.whoami_before_reset);
  if (status != HAL_OK)
  {
    return set_hal_error(device, status, ICM45686_REG_WHO_AM_I);
  }
  if (device->diagnostics.whoami_before_reset != ICM45686_WHO_AM_I_VALUE)
  {
    device->diagnostics.status = ICM45686_STATUS_ERROR_ID;
    device->diagnostics.failed_reg = ICM45686_REG_WHO_AM_I;
    device->diagnostics.expected_value = ICM45686_WHO_AM_I_VALUE;
    device->diagnostics.actual_value = device->diagnostics.whoami_before_reset;
    return HAL_ERROR;
  }

  status = write_reg(device, ICM45686_REG_REG_MISC2, ICM45686_REG_MISC2_SOFT_RST);
  if (status != HAL_OK)
  {
    return set_hal_error(device, status, ICM45686_REG_REG_MISC2);
  }
  HAL_Delay(20U);
  deselect(device);
  status = read_reg(device, ICM45686_REG_WHO_AM_I,
                    &device->diagnostics.whoami_after_reset);
  if (status != HAL_OK)
  {
    return set_hal_error(device, status, ICM45686_REG_WHO_AM_I);
  }
  if (device->diagnostics.whoami_after_reset != ICM45686_WHO_AM_I_VALUE)
  {
    device->diagnostics.status = ICM45686_STATUS_ERROR_ID;
    device->diagnostics.failed_reg = ICM45686_REG_WHO_AM_I;
    device->diagnostics.expected_value = ICM45686_WHO_AM_I_VALUE;
    device->diagnostics.actual_value = device->diagnostics.whoami_after_reset;
    return HAL_ERROR;
  }

  status = write_regs(device, ICM45686_REG_IREG_ADDR_15_8, ireg, sizeof(ireg));
  if (status != HAL_OK)
  {
    return set_hal_error(device, status, ICM45686_REG_IREG_ADDR_15_8);
  }
  HAL_Delay(1U);
  if ((write_checked(device, ICM45686_REG_ACCEL_CONFIG0,
                     ICM45686_ACCEL_CONFIG_8G_1600HZ) != HAL_OK) ||
      (write_checked(device, ICM45686_REG_GYRO_CONFIG0,
                     ICM45686_GYRO_CONFIG_2000_1600HZ) != HAL_OK) ||
      (write_checked(device, ICM45686_REG_PWR_MGMT0,
                     ICM45686_PWR_MGMT_LN) != HAL_OK))
  {
    return HAL_ERROR;
  }
  HAL_Delay(50U);
  device->tx_dma[0] = ICM45686_REG_ACCEL_DATA_X1_UI | ICM45686_SPI_READ_BIT;
  device->diagnostics.status = ICM45686_STATUS_OK;
  device->diagnostics.hal_status = HAL_OK;
  return HAL_OK;
}

HAL_StatusTypeDef ICM45686_StartReadDMA(ICM45686_Device_t *device)
{
  HAL_StatusTypeDef status;

  if ((device == NULL) || (device->spi == NULL))
  {
    return HAL_ERROR;
  }
  if (device->dma_busy != 0U)
  {
    device->diagnostics.dma_busy_count++;
    return HAL_BUSY;
  }
  device->dma_busy = 1U;
  select(device);
  status = HAL_SPI_TransmitReceive_DMA(device->spi, device->tx_dma,
                                      device->rx_dma, ICM45686_DMA_FRAME_SIZE);
  if (status != HAL_OK)
  {
    deselect(device);
    device->dma_busy = 0U;
    device->diagnostics.status = ICM45686_STATUS_ERROR_DMA;
    device->diagnostics.hal_status = status;
    device->diagnostics.dma_error_count++;
  }
  return status;
}

void ICM45686_SPICompleteCallback(ICM45686_Device_t *device, SPI_HandleTypeDef *spi)
{
  if ((device == NULL) || (spi != device->spi) || (device->dma_busy == 0U))
  {
    return;
  }
  deselect(device);
  device->sample_ready = 1U;
  device->dma_busy = 0U;
  device->diagnostics.status = ICM45686_STATUS_OK;
  device->diagnostics.hal_status = HAL_OK;
  device->diagnostics.dma_complete_count++;
}

void ICM45686_SPIErrorCallback(ICM45686_Device_t *device, SPI_HandleTypeDef *spi)
{
  if ((device == NULL) || (spi != device->spi))
  {
    return;
  }
  deselect(device);
  device->dma_busy = 0U;
  device->diagnostics.status = ICM45686_STATUS_ERROR_DMA;
  device->diagnostics.hal_status = HAL_ERROR;
  device->diagnostics.dma_error_count++;
}

void ICM45686_AbortDMA(ICM45686_Device_t *device)
{
  if ((device == NULL) || (device->spi == NULL) || (device->dma_busy == 0U))
  {
    return;
  }
  (void)HAL_SPI_Abort(device->spi);
  ICM45686_SPIErrorCallback(device, device->spi);
}

uint8_t ICM45686_TakeSample(ICM45686_Device_t *device, ICM45686_Data_t *data)
{
  uint8_t payload[ICM45686_DMA_FRAME_SIZE - 1U];

  if ((device == NULL) || (data == NULL) || (device->sample_ready == 0U))
  {
    return 0U;
  }
  __disable_irq();
  memcpy(payload, &device->rx_dma[1], sizeof(payload));
  device->sample_ready = 0U;
  __enable_irq();
  parse_sample(&device->sample, payload);
  *data = device->sample;
  return 1U;
}

const ICM45686_Diagnostics_t *ICM45686_GetDiagnostics(const ICM45686_Device_t *device)
{
  return (device != NULL) ? &device->diagnostics : NULL;
}
