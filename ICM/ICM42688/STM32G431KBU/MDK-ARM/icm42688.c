#include "icm42688.h"
#include <math.h>
#include <string.h>

#define READ_LEN 14U

static uint8_t tx_buf[READ_LEN + 1U] = {0};
static uint8_t rx_buf[READ_LEN + 1U] = {0};

volatile uint8_t icm_dma_done = 0U;
volatile uint32_t icm_dbg_dma_request_count = 0U;
volatile uint32_t icm_dbg_dma_start_count = 0U;
volatile uint32_t icm_dbg_dma_done_count = 0U;
volatile uint32_t icm_dbg_dma_busy_count = 0U;
volatile uint32_t icm_dbg_dma_fail_count = 0U;
volatile uint32_t icm_dbg_dma_overrun_count = 0U;
volatile uint32_t icm_dbg_last_hal_status = 0U;
ICM42688_Data_t icm_data = {0};
static uint8_t icm_raw_valid = 0U;

static inline void ICM42688_CS_Control(GPIO_PinState state)
{
    HAL_GPIO_WritePin(ICM42688_CS_GPIO_PORT, ICM42688_CS_PIN, state);
}

static inline float ICM42688_GyroRawToRad(int16_t raw)
{
    return ((float)raw / ICM42688_GYRO_SCALE) * DEG_TO_RAD;
}

static inline float ICM42688_AccRawToG(int16_t raw)
{
    return (float)raw / ICM42688_ACC_SCALE;
}

ICM42688_Status_t ICM42688_SPI_RW(uint8_t addr, uint8_t tx_data, uint8_t *rx_data, uint16_t data_len)
{
    uint8_t tx_buffer[20] = {0};
    uint8_t rx_buffer[20] = {0};
    HAL_StatusTypeDef spi_status;

    if (data_len > 19U) {
        return ICM42688_ERR_SPI_TRANS;
    }

    tx_buffer[0] = (rx_data != 0) ? (uint8_t)(addr | 0x80U) : (uint8_t)(addr & 0x7FU);
    if (rx_data != 0) {
        memset(&tx_buffer[1], 0xFF, data_len);
    } else {
        tx_buffer[1] = tx_data;
    }

    ICM42688_CS_Control(GPIO_PIN_RESET);
    spi_status = HAL_SPI_TransmitReceive(ICM42688_SPI_HANDLE,
                                         tx_buffer,
                                         rx_buffer,
                                         (uint16_t)(data_len + 1U),
                                         ICM42688_SPI_TIMEOUT_MS);
    ICM42688_CS_Control(GPIO_PIN_SET);

    if (spi_status != HAL_OK) {
        return ICM42688_ERR_SPI_TRANS;
    }

    if (rx_data != 0) {
        memcpy(rx_data, &rx_buffer[1], data_len);
    }

    return ICM42688_OK;
}

uint8_t ICM42688_ReadID(void)
{
    uint8_t dev_id = 0U;

    if (ICM42688_SPI_RW(ICM42688_REG_WHO_AM_I, 0U, &dev_id, 1U) != ICM42688_OK) {
        return 0U;
    }

    return dev_id;
}

ICM42688_Status_t ICM42688_Init(void)
{
    ICM42688_Status_t status;

    if (ICM42688_ReadID() != ICM42688_WHO_AM_I_VALUE) {
        return ICM42688_ERR_DEV_ID;
    }
    status = ICM42688_HW_Init();
    if (status != ICM42688_OK) {
        return status;
    }
    if (ICM42688_ReadID() != ICM42688_WHO_AM_I_VALUE) {
        return ICM42688_ERR_DEV_ID;
    }
    return ICM42688_GyroCalib();
}

ICM42688_Status_t ICM42688_HW_Init(void)
{
    ICM42688_Status_t status;

    status = ICM42688_SPI_RW(ICM42688_REG_DEVICE_CONFIG, ICM42688_SOFT_RESET_VAL, 0, 1U);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(ICM42688_INIT_DELAY_MS);

    status = ICM42688_SPI_RW(ICM42688_REG_PWR_MGMT0, ICM42688_ACC_GYRO_EN_VAL, 0, 1U);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(ICM42688_INIT_DELAY_MS);

    status = ICM42688_SPI_RW(ICM42688_REG_ACCEL_CONFIG0, ICM42688_ACCEL_CONFIG0_VAL, 0, 1U);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(ICM42688_CONFIG_DELAY_MS);

    status = ICM42688_SPI_RW(ICM42688_REG_GYRO_CONFIG0, ICM42688_GYRO_CONFIG0_VAL, 0, 1U);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(ICM42688_CONFIG_DELAY_MS);

    status = ICM42688_SPI_RW(ICM42688_REG_GYRO_CONFIG1, ICM42688_GYRO_CONFIG1_VAL, 0, 1U);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(ICM42688_CONFIG_DELAY_MS);

    status = ICM42688_SPI_RW(ICM42688_REG_ACCEL_CONFIG1,
                             ICM42688_ACCEL_CONFIG1_VAL,
                             0,
                             1U);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(ICM42688_CONFIG_DELAY_MS);

    status = ICM42688_SPI_RW(ICM42688_REG_GYRO_ACCEL_CONFIG0,
                             ICM42688_GYRO_ACCEL_CONFIG0_VAL,
                             0,
                             1U);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(ICM42688_CONFIG_DELAY_MS);

    if (ICM42688_ReadID() != ICM42688_WHO_AM_I_VALUE) {
        return ICM42688_ERR_DEV_ID;
    }

    return ICM42688_OK;
}

ICM42688_Status_t ICM42688_StartRead_DMA(void)
{
    HAL_StatusTypeDef status;

    icm_dbg_dma_request_count++;

    if (icm_dma_done || ICM42688_SPI_HANDLE == 0) {
        icm_dbg_dma_busy_count++;
        return ICM42688_ERR_SPI_TRANS;
    }

    if (HAL_SPI_GetState(ICM42688_SPI_HANDLE) != HAL_SPI_STATE_READY) {
        icm_dbg_dma_busy_count++;
        return ICM42688_ERR_SPI_TRANS;
    }

    tx_buf[0] = (uint8_t)(ICM42688_REG_DATA_START | 0x80U);
    memset(&tx_buf[1], 0xFF, READ_LEN);

    ICM42688_CS_Control(GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive_DMA(ICM42688_SPI_HANDLE,
                                          tx_buf,
                                          rx_buf,
                                          (uint16_t)(READ_LEN + 1U));
    if (status != HAL_OK) {
        ICM42688_CS_Control(GPIO_PIN_SET);
        icm_dbg_last_hal_status = (uint32_t)status;
        icm_dbg_dma_fail_count++;
        return ICM42688_ERR_SPI_TRANS;
    }

    icm_dbg_last_hal_status = (uint32_t)status;
    icm_dbg_dma_start_count++;
    return ICM42688_OK;
}

ICM42688_Status_t ICM42688_GyroCalib(void)
{
    float gyro_x_sum = 0.0f;
    float gyro_y_sum = 0.0f;
    float gyro_z_sum = 0.0f;
    uint32_t valid_sample_cnt = 0U;
    const uint32_t min_valid_cnt = (uint32_t)(GYRO_CALIB_SAMPLE_CNT * GYRO_CALIB_MIN_VALID_RATIO);

    for (int i = 0; i < GYRO_CALIB_PRE_SAMPLE_CNT; i++) {
        uint32_t timeout_tick;

        ICM42688_StartRead_DMA();
        timeout_tick = HAL_GetTick();
        while (!icm_dma_done) {
            if ((HAL_GetTick() - timeout_tick) > ICM42688_DMA_TIMEOUT_MS) {
                return ICM42688_ERR_TIMEOUT;
            }
        }
        icm_dma_done = 0U;
    }

    for (int i = 0; i < GYRO_CALIB_SAMPLE_CNT; i++) {
        int16_t gyro_x_raw;
        int16_t gyro_y_raw;
        int16_t gyro_z_raw;
        float gyro_x_rad;
        float gyro_y_rad;
        float gyro_z_rad;
        uint32_t timeout_tick;

        ICM42688_StartRead_DMA();
        timeout_tick = HAL_GetTick();
        while (!icm_dma_done) {
            if ((HAL_GetTick() - timeout_tick) > ICM42688_DMA_TIMEOUT_MS) {
                return ICM42688_ERR_TIMEOUT;
            }
        }

        gyro_x_raw = (int16_t)(((uint16_t)rx_buf[9] << 8) | rx_buf[10]);
        gyro_y_raw = (int16_t)(((uint16_t)rx_buf[11] << 8) | rx_buf[12]);
        gyro_z_raw = (int16_t)(((uint16_t)rx_buf[13] << 8) | rx_buf[14]);
        gyro_x_rad = ICM42688_GyroRawToRad(gyro_x_raw);
        gyro_y_rad = ICM42688_GyroRawToRad(gyro_y_raw);
        gyro_z_rad = ICM42688_GyroRawToRad(gyro_z_raw);

        if (fabsf(gyro_x_rad) < GYRO_CALIB_THRESHOLD_RAD &&
            fabsf(gyro_y_rad) < GYRO_CALIB_THRESHOLD_RAD &&
            fabsf(gyro_z_rad) < GYRO_CALIB_THRESHOLD_RAD) {
            gyro_x_sum += gyro_x_rad;
            gyro_y_sum += gyro_y_rad;
            gyro_z_sum += gyro_z_rad;
            valid_sample_cnt++;
        }

        icm_dma_done = 0U;
    }

    if (valid_sample_cnt < min_valid_cnt) {
        return ICM42688_ERR_VALID_CNT;
    }

    icm_data.gyro_offset_gx = gyro_x_sum / valid_sample_cnt;
    icm_data.gyro_offset_gy = gyro_y_sum / valid_sample_cnt;
    icm_data.gyro_offset_gz = gyro_z_sum / valid_sample_cnt;

    icm_data.acc_offset_ax = 0.0f;
    icm_data.acc_offset_ay = 0.0f;
    icm_data.acc_offset_az = 0.0f;

    icm_data.ax = 0.0f;
    icm_data.ay = 0.0f;
    icm_data.az = -1.0f;
    icm_data.gx = 0.0f;
    icm_data.gy = 0.0f;
    icm_data.gz = 0.0f;

    return ICM42688_OK;
}

void ICM42688_SPI_Callback(SPI_HandleTypeDef *hspi)
{
    int16_t temp_raw;
    ICM42688_RawData_t raw;
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_rad;
    float gyro_y_rad;
    float gyro_z_rad;

    if (hspi != ICM42688_SPI_HANDLE || icm_dma_done == 1U) {
        if (hspi == ICM42688_SPI_HANDLE && icm_dma_done == 1U) {
            icm_dbg_dma_overrun_count++;
        }
        ICM42688_CS_Control(GPIO_PIN_SET);
        return;
    }

    ICM42688_CS_Control(GPIO_PIN_SET);

    temp_raw = (int16_t)(((uint16_t)rx_buf[1] << 8) | rx_buf[2]);
    ICM42688_DecodeRaw14(&rx_buf[1], &raw);

    accel_x_g = ICM42688_AccRawToG(raw.accel_x) - icm_data.acc_offset_ax;
    accel_y_g = ICM42688_AccRawToG(raw.accel_y) - icm_data.acc_offset_ay;
    accel_z_g = ICM42688_AccRawToG(raw.accel_z) - icm_data.acc_offset_az;
    gyro_x_rad = ICM42688_GyroRawToRad(raw.gyro_x) - icm_data.gyro_offset_gx;
    gyro_y_rad = ICM42688_GyroRawToRad(raw.gyro_y) - icm_data.gyro_offset_gy;
    gyro_z_rad = ICM42688_GyroRawToRad(raw.gyro_z) - icm_data.gyro_offset_gz;

    icm_data.gx = gyro_x_rad;
    icm_data.gy = gyro_y_rad;
    icm_data.gz = gyro_z_rad;

    icm_data.ax = accel_x_g;
    icm_data.ay = accel_y_g;
    icm_data.az = accel_z_g;

    icm_data.temperature = ((float)temp_raw / 132.48f) + 25.0f;
    icm_data.raw = raw;
    icm_raw_valid = 1U;
    icm_dma_done = 1U;
    icm_dbg_dma_done_count++;
}

bool ICM42688_CopyRawData(ICM42688_RawData_t *raw)
{
    if (raw == 0 || !icm_raw_valid) {
        return false;
    }

    *raw = icm_data.raw;
    return true;
}

void ICM42688_AbortDMA(void)
{
    (void)HAL_SPI_Abort(ICM42688_SPI_HANDLE);
    ICM42688_CS_Control(GPIO_PIN_SET);
    icm_dma_done = 0U;
}

void ICM_To_FRD(IMU_Data_t *imu_data)
{
    if (imu_data == 0) {
        return;
    }

    imu_data->ax = icm_data.ax;
    imu_data->ay = icm_data.ay;
    imu_data->az = icm_data.az;

    imu_data->gx = icm_data.gx;
    imu_data->gy = icm_data.gy;
    imu_data->gz = icm_data.gz;

    imu_data->temperature = icm_data.temperature;
}
