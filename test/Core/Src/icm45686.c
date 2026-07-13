#include "icm45686.h"
#include "main.h"
#include <string.h>

#define REG_ACCEL_DATA_X1_UI 0x00U
#define REG_PWR_MGMT0 0x10U
#define REG_ACCEL_CONFIG0 0x1BU
#define REG_GYRO_CONFIG0 0x1CU
#define REG_WHO_AM_I 0x72U
#define REG_MISC2 0x7FU
#define ICM45686_SPI_READ_BIT 0x80U
#define SPI_TIMEOUT_MS 5U

static void cs(GPIO_PinState state)
{
    HAL_GPIO_WritePin(ICM45686_CS_GPIO_Port, ICM45686_CS_Pin, state);
}

static HAL_StatusTypeDef transfer_read(ICM45686_HandleTypeDef *h, uint8_t reg,
                                       uint8_t *data, uint16_t length)
{
    uint8_t address = reg | ICM45686_SPI_READ_BIT;
    HAL_StatusTypeDef result;
    cs(GPIO_PIN_RESET);
    result = HAL_SPI_Transmit(h->spi, &address, 1U, SPI_TIMEOUT_MS);
    if (result == HAL_OK) {
        result = HAL_SPI_Receive(h->spi, data, length, SPI_TIMEOUT_MS);
    }
    cs(GPIO_PIN_SET);
    if (result != HAL_OK) {
        h->diagnostics.hal_error_code = HAL_SPI_GetError(h->spi);
    }
    return result;
}

static HAL_StatusTypeDef transfer_write(ICM45686_HandleTypeDef *h, uint8_t reg,
                                        const uint8_t *data, uint16_t length)
{
    uint8_t address = reg & 0x7FU;
    HAL_StatusTypeDef result;
    cs(GPIO_PIN_RESET);
    result = HAL_SPI_Transmit(h->spi, &address, 1U, SPI_TIMEOUT_MS);
    if (result == HAL_OK) {
        result = HAL_SPI_Transmit(h->spi, (uint8_t *)data, length, SPI_TIMEOUT_MS);
    }
    cs(GPIO_PIN_SET);
    if (result != HAL_OK) {
        h->diagnostics.hal_error_code = HAL_SPI_GetError(h->spi);
    }
    return result;
}

static HAL_StatusTypeDef write_checked(ICM45686_HandleTypeDef *h,
                                       uint8_t reg, uint8_t expected)
{
    uint8_t actual = 0U;
    unsigned int attempt;
    for (attempt = 0U; attempt < 2U; ++attempt) {
        if (attempt != 0U) {
            h->diagnostics.retry_count++;
        }
        if (transfer_write(h, reg, &expected, 1U) != HAL_OK ||
            transfer_read(h, reg, &actual, 1U) != HAL_OK) {
            h->diagnostics.failed_reg = reg;
            return HAL_ERROR;
        }
        if (actual == expected) {
            return HAL_OK;
        }
    }
    h->diagnostics.failed_reg = reg;
    h->diagnostics.expected_value = expected;
    h->diagnostics.actual_value = actual;
    return HAL_ERROR;
}

void ICM45686_Bind(ICM45686_HandleTypeDef *h, SPI_HandleTypeDef *spi)
{
    memset(h, 0, sizeof(*h));
    h->spi = spi;
    cs(GPIO_PIN_SET);
}

HAL_StatusTypeDef ICM45686_Init(ICM45686_HandleTypeDef *h)
{
    uint8_t reset = 0x02U;
    if (h == 0 || h->spi == 0) {
        return HAL_ERROR;
    }
    h->diagnostics.init_attempt_count++;
    h->diagnostics.whoami_before_reset = 0U;
    h->diagnostics.whoami_after_reset = 0U;
    h->diagnostics.accel_config_before = 0U;
    h->diagnostics.failed_reg = 0U;
    h->diagnostics.expected_value = 0U;
    h->diagnostics.actual_value = 0U;
    h->diagnostics.hal_error_code = 0U;
    if (transfer_read(h, REG_WHO_AM_I, &h->diagnostics.whoami_before_reset, 1U) != HAL_OK ||
        h->diagnostics.whoami_before_reset != ICM45686_WHO_AM_I_VALUE) {
        h->diagnostics.failed_reg = REG_WHO_AM_I;
        h->diagnostics.expected_value = ICM45686_WHO_AM_I_VALUE;
        h->diagnostics.actual_value = h->diagnostics.whoami_before_reset;
        h->diagnostics.init_failure_count++;
        return HAL_ERROR;
    }
    if (transfer_write(h, REG_MISC2, &reset, 1U) != HAL_OK) {
        h->diagnostics.failed_reg = REG_MISC2;
        h->diagnostics.init_failure_count++;
        return HAL_ERROR;
    }
    HAL_Delay(20U);
    cs(GPIO_PIN_SET);
    if (transfer_read(h, REG_WHO_AM_I, &h->diagnostics.whoami_after_reset, 1U) != HAL_OK ||
        h->diagnostics.whoami_after_reset != ICM45686_WHO_AM_I_VALUE) {
        h->diagnostics.failed_reg = REG_WHO_AM_I;
        h->diagnostics.expected_value = ICM45686_WHO_AM_I_VALUE;
        h->diagnostics.actual_value = h->diagnostics.whoami_after_reset;
        h->diagnostics.init_failure_count++;
        return HAL_ERROR;
    }
    if (transfer_read(h, REG_ACCEL_CONFIG0, &h->diagnostics.accel_config_before, 1U) != HAL_OK) {
        h->diagnostics.failed_reg = REG_ACCEL_CONFIG0;
        h->diagnostics.init_failure_count++;
        return HAL_ERROR;
    }
    if (h->diagnostics.accel_config_before != 0x06U) {
        h->diagnostics.failed_reg = REG_ACCEL_CONFIG0;
        h->diagnostics.expected_value = 0x06U;
        h->diagnostics.actual_value = h->diagnostics.accel_config_before;
        h->diagnostics.init_failure_count++;
        return HAL_ERROR;
    }
    if (write_checked(h, REG_ACCEL_CONFIG0, 0x25U) != HAL_OK ||
        write_checked(h, REG_GYRO_CONFIG0, 0x15U) != HAL_OK ||
        write_checked(h, REG_PWR_MGMT0, 0x0FU) != HAL_OK) {
        h->diagnostics.init_failure_count++;
        return HAL_ERROR;
    }
    HAL_Delay(50U);
    return HAL_OK;
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

ICM45686_SampleResult_t ICM45686_ReadSample(ICM45686_HandleTypeDef *h,
                                             ICM45686_Data_t *data,
                                             uint32_t timestamp_us)
{
    uint8_t status;
    uint8_t frame[14];
    unsigned int i;
    uint8_t all_zero = 1U, all_ff = 1U;
    if (h == 0 || data == 0 || h->spi == 0) {
        return ICM45686_SAMPLE_SPI_ERROR;
    }
    data->valid = 0U;
    if (transfer_read(h, ICM45686_REG_INT1_STATUS0, &status, 1U) != HAL_OK) {
        h->diagnostics.spi_error_count++;
        return ICM45686_SAMPLE_SPI_ERROR;
    }
    if ((status & ICM45686_INT1_STATUS0_DRDY) == 0U) {
        h->diagnostics.not_ready_count++;
        return ICM45686_SAMPLE_NOT_READY;
    }
    if (transfer_read(h, REG_ACCEL_DATA_X1_UI, frame, sizeof(frame)) != HAL_OK) {
        h->diagnostics.spi_error_count++;
        return ICM45686_SAMPLE_SPI_ERROR;
    }
    for (i = 0U; i < sizeof(frame); ++i) {
        all_zero = (uint8_t)(all_zero && frame[i] == 0U);
        all_ff = (uint8_t)(all_ff && frame[i] == 0xFFU);
    }
    if (all_zero != 0U) {
        h->diagnostics.all_zero_count++;
        return ICM45686_SAMPLE_ALL_ZERO;
    }
    if (all_ff != 0U) {
        h->diagnostics.all_ff_count++;
        return ICM45686_SAMPLE_ALL_FF;
    }

    data->accel_raw_x = le16(&frame[0]); data->accel_raw_y = le16(&frame[2]);
    data->accel_raw_z = le16(&frame[4]); data->gyro_raw_x = le16(&frame[6]);
    data->gyro_raw_y = le16(&frame[8]); data->gyro_raw_z = le16(&frame[10]);
    data->temp_raw = le16(&frame[12]);
    data->accel_m_s2_x = ((float)data->accel_raw_x / 4096.0f) * 9.80665f;
    data->accel_m_s2_y = ((float)data->accel_raw_y / 4096.0f) * 9.80665f;
    data->accel_m_s2_z = ((float)data->accel_raw_z / 4096.0f) * 9.80665f;
    data->gyro_dps_x = (float)data->gyro_raw_x / 16.384f;
    data->gyro_dps_y = (float)data->gyro_raw_y / 16.384f;
    data->gyro_dps_z = (float)data->gyro_raw_z / 16.384f;
    data->temp_deg_c = (float)data->temp_raw / 128.0f + 25.0f;
    data->dt_s = h->previous_timestamp_us == 0U ? 0.0f :
                 (float)(timestamp_us - h->previous_timestamp_us) * 1.0e-6f;
    data->timestamp_us = timestamp_us;
    data->valid = 1U;
    h->diagnostics.sample_count++;
    h->previous_timestamp_us = timestamp_us;
    if (h->previous_frame_valid != 0U &&
        memcmp(frame, h->previous_frame, sizeof(frame)) == 0) {
        h->diagnostics.same_frame_count++;
        return ICM45686_SAMPLE_SAME_FRAME;
    }
    memcpy(h->previous_frame, frame, sizeof(frame));
    h->previous_frame_valid = 1U;
    return ICM45686_SAMPLE_OK;
}

const ICM45686_Diagnostics_t *ICM45686_GetDiagnostics(const ICM45686_HandleTypeDef *h)
{
    return &h->diagnostics;
}
