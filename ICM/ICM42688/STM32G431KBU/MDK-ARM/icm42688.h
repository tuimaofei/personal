#ifndef __ICM42688_H
#define __ICM42688_H

#include "main.h"
#include "icm42688_raw.h"
#include "imu_attitude.h"
#include <stdbool.h>
#include <stdint.h>

/************************* Hardware config *************************/
#define ICM42688_SPI_HANDLE        (&hspi1)
#define ICM42688_CS_GPIO_PORT      GPIOA
#define ICM42688_CS_PIN            GPIO_PIN_4
#define ICM42688_SPI_TIMEOUT_MS    100U

/************************* Register addresses *************************/
#define ICM42688_REG_WHO_AM_I      0x75
#define ICM42688_REG_DEVICE_CONFIG 0x11
#define ICM42688_REG_PWR_MGMT0     0x4E
#define ICM42688_REG_GYRO_CONFIG0  0x4F
#define ICM42688_REG_ACCEL_CONFIG0 0x50
#define ICM42688_REG_GYRO_CONFIG1  0x51
#define ICM42688_REG_GYRO_ACCEL_CONFIG0 0x52
#define ICM42688_REG_ACCEL_CONFIG1 0x53
#define ICM42688_REG_ACCEL_XOUT_H  0x1F
#define ICM42688_REG_GYRO_XOUT_H   0x25
#define ICM42688_REG_DATA_START    0x1D

/************************* Register values *************************/
#define ICM42688_WHO_AM_I_VALUE    0x47
#define ICM42688_SOFT_RESET_VAL    0x01
#define ICM42688_ACC_GYRO_EN_VAL   0x0F
#define ICM42688_GYRO_CONFIG0_VAL  0x06
#define ICM42688_ACCEL_CONFIG0_VAL 0x26
#define ICM42688_GYRO_CONFIG1_VAL  0x06
#define ICM42688_GYRO_ACCEL_CONFIG0_VAL 0x66
#define ICM42688_ACCEL_CONFIG1_VAL 0x0D

/************************* Calibration config *************************/
#define DEG_TO_RAD                 (3.1415926f / 180.0f)
#define ICM42688_ACC_SCALE         4096.0f
#define ICM42688_GYRO_SCALE        16.4f
#define GYRO_CALIB_SAMPLE_CNT      2000
#define GYRO_CALIB_THRESHOLD_RAD   0.1f
#define GYRO_CALIB_MIN_VALID_RATIO 0.5f
#define GYRO_CALIB_PRE_SAMPLE_CNT  100
#define ICM42688_INIT_DELAY_MS     50
#define ICM42688_CONFIG_DELAY_MS   10
#define ICM42688_DMA_TIMEOUT_MS    10

typedef enum {
    ICM42688_OK           = 0,
    ICM42688_ERR_TIMEOUT  = 2,
    ICM42688_ERR_GYRO_UNSTABLE = 3,
    ICM42688_ERR_VALID_CNT = 4,
    ICM42688_ERR_SPI_TRANS = 5,
    ICM42688_ERR_DEV_ID   = 6
} ICM42688_Status_t;

typedef struct
{
    ICM42688_RawData_t raw;

    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

    float gyro_offset_gx;
    float gyro_offset_gy;
    float gyro_offset_gz;

    float acc_offset_ax;
    float acc_offset_ay;
    float acc_offset_az;

    float temperature;
} ICM42688_Data_t;

extern volatile uint8_t icm_dma_done;
extern volatile uint32_t icm_dbg_dma_request_count;
extern volatile uint32_t icm_dbg_dma_start_count;
extern volatile uint32_t icm_dbg_dma_done_count;
extern volatile uint32_t icm_dbg_dma_busy_count;
extern volatile uint32_t icm_dbg_dma_fail_count;
extern volatile uint32_t icm_dbg_dma_overrun_count;
extern volatile uint32_t icm_dbg_last_hal_status;

uint8_t ICM42688_ReadID(void);
ICM42688_Status_t ICM42688_HW_Init(void);
ICM42688_Status_t ICM42688_Init(void);
ICM42688_Status_t ICM42688_GyroCalib(void);
ICM42688_Status_t ICM42688_StartRead_DMA(void);
ICM42688_Status_t ICM42688_SPI_RW(uint8_t addr, uint8_t tx_data, uint8_t *rx_data, uint16_t data_len);
void ICM42688_SPI_Callback(SPI_HandleTypeDef *hspi);
bool ICM42688_CopyRawData(ICM42688_RawData_t *raw);
void ICM_To_FRD(IMU_Data_t *imu_data);
void ICM42688_AbortDMA(void);

#endif /* __ICM42688_H */
