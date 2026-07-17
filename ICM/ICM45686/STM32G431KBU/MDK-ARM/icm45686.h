#ifndef ICM45686_H
#define ICM45686_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"

#define ICM45686_WHO_AM_I_VALUE          0xE9U
#define ICM45686_ACCEL_CONFIG_8G_1600HZ  0x25U
#define ICM45686_GYRO_CONFIG_2000_1600HZ 0x15U
#define ICM45686_PWR_MGMT_LN             0x0FU
#define ICM45686_DMA_FRAME_SIZE          15U

typedef enum
{
  ICM45686_STATUS_OK = 0,
  ICM45686_STATUS_ERROR_PARAM,
  ICM45686_STATUS_ERROR_HAL,
  ICM45686_STATUS_ERROR_ID,
  ICM45686_STATUS_ERROR_CONFIG,
  ICM45686_STATUS_ERROR_DMA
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
  uint32_t dma_complete_count;
  uint32_t dma_error_count;
  uint32_t dma_busy_count;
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
  uint32_t timestamp_ms;
  uint8_t valid;
} ICM45686_Data_t;

typedef struct
{
  SPI_HandleTypeDef *spi;
  GPIO_TypeDef *cs_port;
  uint16_t cs_pin;
  volatile uint8_t dma_busy;
  volatile uint8_t sample_ready;
  uint8_t tx_dma[ICM45686_DMA_FRAME_SIZE];
  uint8_t rx_dma[ICM45686_DMA_FRAME_SIZE];
  ICM45686_Data_t sample;
  ICM45686_Diagnostics_t diagnostics;
} ICM45686_Device_t;

HAL_StatusTypeDef ICM45686_Init(ICM45686_Device_t *device,
                                SPI_HandleTypeDef *spi,
                                GPIO_TypeDef *cs_port,
                                uint16_t cs_pin);
HAL_StatusTypeDef ICM45686_StartReadDMA(ICM45686_Device_t *device);
uint8_t ICM45686_TakeSample(ICM45686_Device_t *device, ICM45686_Data_t *data);
void ICM45686_SPICompleteCallback(ICM45686_Device_t *device, SPI_HandleTypeDef *spi);
void ICM45686_SPIErrorCallback(ICM45686_Device_t *device, SPI_HandleTypeDef *spi);
void ICM45686_AbortDMA(ICM45686_Device_t *device);
const ICM45686_Diagnostics_t *ICM45686_GetDiagnostics(const ICM45686_Device_t *device);

#ifdef __cplusplus
}
#endif

#endif
