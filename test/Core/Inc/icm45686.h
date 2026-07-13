#ifndef ICM45686_H
#define ICM45686_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define ICM45686_WHO_AM_I_VALUE 0xE9U
#define ICM45686_REG_INT1_STATUS0 0x19U
#define ICM45686_INT1_STATUS0_DRDY 0x04U

typedef enum {
    ICM45686_SAMPLE_OK = 0,
    ICM45686_SAMPLE_NOT_READY,
    ICM45686_SAMPLE_SPI_ERROR,
    ICM45686_SAMPLE_ALL_ZERO,
    ICM45686_SAMPLE_ALL_FF,
    ICM45686_SAMPLE_SAME_FRAME
} ICM45686_SampleResult_t;

typedef struct {
    uint32_t init_attempt_count, init_failure_count;
    uint32_t sample_count, not_ready_count, spi_error_count;
    uint32_t all_zero_count, all_ff_count, same_frame_count, retry_count;
    uint32_t hal_error_code;
    uint8_t whoami_before_reset, whoami_after_reset;
    uint8_t accel_config_before;
    uint8_t failed_reg, expected_value, actual_value;
} ICM45686_Diagnostics_t;

typedef struct {
    int16_t accel_raw_x, accel_raw_y, accel_raw_z;
    int16_t gyro_raw_x, gyro_raw_y, gyro_raw_z, temp_raw;
    float accel_m_s2_x, accel_m_s2_y, accel_m_s2_z;
    float gyro_dps_x, gyro_dps_y, gyro_dps_z;
    float temp_deg_c;
    float dt_s;
    uint32_t timestamp_us;
    uint8_t valid;
} ICM45686_Data_t;

typedef struct {
    SPI_HandleTypeDef *spi;
    ICM45686_Diagnostics_t diagnostics;
    uint8_t previous_frame[14];
    uint32_t previous_timestamp_us;
    uint8_t previous_frame_valid;
} ICM45686_HandleTypeDef;

void ICM45686_Bind(ICM45686_HandleTypeDef *h, SPI_HandleTypeDef *spi);
HAL_StatusTypeDef ICM45686_Init(ICM45686_HandleTypeDef *h);
ICM45686_SampleResult_t ICM45686_ReadSample(ICM45686_HandleTypeDef *h,
                                             ICM45686_Data_t *data,
                                             uint32_t timestamp_us);
const ICM45686_Diagnostics_t *ICM45686_GetDiagnostics(const ICM45686_HandleTypeDef *h);

#endif
