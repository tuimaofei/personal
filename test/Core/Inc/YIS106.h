#ifndef __YIS106_H
#define __YIS106_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32f4xx_hal.h"

#define YIS106_RX_DMA_BUF_SIZE 512

#define YIS106_AXIS_MODE_6AXIS 6
#define YIS106_AXIS_MODE_9AXIS 9


#define YIS106_USE_MAG 0


#if (YIS106_USE_MAG != 0) && (YIS106_USE_MAG != 1)
#error "YIS106_USE_MAG must be 0 or 1"
#endif

#ifndef YIS106_AXIS_MODE
#if (YIS106_USE_MAG != 0)
#define YIS106_AXIS_MODE YIS106_AXIS_MODE_9AXIS
#else
#define YIS106_AXIS_MODE YIS106_AXIS_MODE_6AXIS
#endif
#endif

#ifndef YIS106_CONFIG_SAVE_TO_FLASH
#define YIS106_CONFIG_SAVE_TO_FLASH 0
#endif

#ifndef YIS106_CONFIG_MAG_REFERENCE_HEADING
#define YIS106_CONFIG_MAG_REFERENCE_HEADING 1
#endif

typedef enum {
    YIS106_OUTPUT_RATE_1HZ = 0x01,
    YIS106_OUTPUT_RATE_2HZ = 0x02,
    YIS106_OUTPUT_RATE_5HZ = 0x03,
    YIS106_OUTPUT_RATE_10HZ = 0x04,
    YIS106_OUTPUT_RATE_20HZ = 0x05,
    YIS106_OUTPUT_RATE_25HZ = 0x06,
    YIS106_OUTPUT_RATE_50HZ = 0x07,
    YIS106_OUTPUT_RATE_100HZ = 0x08,
    YIS106_OUTPUT_RATE_200HZ = 0x09,
    YIS106_OUTPUT_RATE_250HZ = 0x0A,
    YIS106_OUTPUT_RATE_400HZ = 0x0B,
    YIS106_OUTPUT_RATE_500HZ = 0x0E
} YIS106_OutputRate_t;

#ifndef YIS106_CONFIG_OUTPUT_RATE
#define YIS106_CONFIG_OUTPUT_RATE YIS106_OUTPUT_RATE_200HZ
#endif

#ifndef YIS106_UART_DEFAULT_BAUD
#define YIS106_UART_DEFAULT_BAUD 460800U
#endif

#ifndef YIS106_UART_TARGET_BAUD
#define YIS106_UART_TARGET_BAUD 460800U
#endif

#ifndef YIS106_UART_SYNC_TO_TARGET_BAUD
#define YIS106_UART_SYNC_TO_TARGET_BAUD 1
#endif

#ifndef YIS106_UART_BAUD_SAVE_TO_FLASH
#define YIS106_UART_BAUD_SAVE_TO_FLASH YIS106_CONFIG_SAVE_TO_FLASH
#endif

#ifndef YIS106_UART_DETECT_TIMEOUT_MS
#define YIS106_UART_DETECT_TIMEOUT_MS 200U
#endif

#define YIS106_OUTPUT_MASK_VELOCITY       0x0001U
#define YIS106_OUTPUT_MASK_POSITION       0x0002U
#define YIS106_OUTPUT_MASK_UTC            0x0004U
#define YIS106_OUTPUT_MASK_QUATERNION     0x0008U
#define YIS106_OUTPUT_MASK_EULER          0x0010U
#define YIS106_OUTPUT_MASK_MAG            0x0020U
#define YIS106_OUTPUT_MASK_GYRO           0x0040U
#define YIS106_OUTPUT_MASK_ACCEL          0x0080U
#define YIS106_OUTPUT_MASK_IMU_TEMP       0x0400U
#define YIS106_OUTPUT_MASK_NAV_STATUS     0x0800U
#define YIS106_OUTPUT_MASK_TIMESTAMP      0x8000U

#define YIS106_OUTPUT_MASK_6AXIS_ALL \
    (YIS106_OUTPUT_MASK_TIMESTAMP | YIS106_OUTPUT_MASK_IMU_TEMP | \
     YIS106_OUTPUT_MASK_ACCEL | YIS106_OUTPUT_MASK_GYRO | \
     YIS106_OUTPUT_MASK_EULER | YIS106_OUTPUT_MASK_QUATERNION)

#define YIS106_OUTPUT_MASK_9AXIS_ALL \
    (YIS106_OUTPUT_MASK_6AXIS_ALL | YIS106_OUTPUT_MASK_MAG)

typedef enum {
    YIS106_OK = 0,
    YIS106_ERROR_PARAM = -1,
    YIS106_ERROR_FRAME_LEN = -2,
    YIS106_ERROR_CRC = -3,
    YIS106_ERROR_DATA_ID = -4,
    YIS106_ERROR_DATA_LEN = -5,
    YIS106_ERROR_HAL = -6,
    YIS106_ERROR_INSTANCE = -7,
    YIS106_ERROR_TIMEOUT = -8
} YIS106_StatusTypeDef;

typedef enum {
    YIS106_ALGORITHM_AHRS_9AXIS = 0x01,
    YIS106_ALGORITHM_VRU_6AXIS = 0x02,
    YIS106_ALGORITHM_IMU = 0x03
} YIS106_AlgorithmMode_t;

typedef enum {
    YIS106_UART_BAUD_9600 = 0x01,
    YIS106_UART_BAUD_38400 = 0x02,
    YIS106_UART_BAUD_115200 = 0x03,
    YIS106_UART_BAUD_460800 = 0x04,
    YIS106_UART_BAUD_921600 = 0x05,
    YIS106_UART_BAUD_19200 = 0x06,
    YIS106_UART_BAUD_57600 = 0x07,
    YIS106_UART_BAUD_76800 = 0x08,
    YIS106_UART_BAUD_230400 = 0x09
} YIS106_UartBaud_t;

typedef struct {
    uint8_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint32_t msecond;
} YIS106_UtcTime_t;

typedef struct {
    float imu_temp;
    float accel_x;
    float accel_y;
    float accel_z;
    float angle_x;
    float angle_y;
    float angle_z;
    float mag_norm_x;
    float mag_norm_y;
    float mag_norm_z;
    float mag_cal_x;
    float mag_cal_y;
    float mag_cal_z;
    float mag_cal_norm;
    float mag_x;
    float mag_y;
    float mag_z;
    float pitch;
    float roll;
    float yaw;
    float q0;
    float q1;
    float q2;
    float q3;
    YIS106_UtcTime_t utc;
    uint32_t sample_timestamp;
    uint32_t data_ready_timestamp;
    uint32_t host_receive_timestamp_us;
    bool imu_temp_valid;
    bool accel_valid;
    bool angle_valid;
    bool mag_norm_valid;
    bool mag_cal_valid;
    bool mag_valid;
    bool euler_valid;
    bool quaternion_valid;
    bool utc_valid;
    bool timestamp_valid;
    bool sample_timestamp_valid;
    bool data_ready_timestamp_valid;
} YIS106_Data_t;

typedef struct {
    uint32_t valid_sample_count;
    uint32_t crc_error_count;
    uint32_t length_error_count;
    uint32_t queue_overflow_count;
    uint32_t rx_restart_error_count;
} YIS106_Diagnostics_t;

typedef struct {
    uintptr_t _private[(12288U + sizeof(uintptr_t) - 1U) / sizeof(uintptr_t)];
} YIS106_HandleTypeDef;

YIS106_StatusTypeDef YIS106_Begin(YIS106_HandleTypeDef *hdev,
                                  UART_HandleTypeDef *imu_uart);
void YIS106_Task(YIS106_HandleTypeDef *hdev);
bool YIS106_IsReady(YIS106_HandleTypeDef *hdev);
bool YIS106_IsRxUart(YIS106_HandleTypeDef *hdev, UART_HandleTypeDef *huart);
YIS106_StatusTypeDef YIS106_Configure(YIS106_HandleTypeDef *hdev);
YIS106_StatusTypeDef YIS106_SetOutputRate(YIS106_HandleTypeDef *hdev, YIS106_OutputRate_t rate, bool save_to_flash);
YIS106_StatusTypeDef YIS106_SetOutputContent(YIS106_HandleTypeDef *hdev, uint16_t output_mask, bool save_to_flash);
YIS106_StatusTypeDef YIS106_SetAlgorithmMode(YIS106_HandleTypeDef *hdev, YIS106_AlgorithmMode_t mode, bool save_to_flash);
YIS106_StatusTypeDef YIS106_SetMagReferenceHeading(YIS106_HandleTypeDef *hdev, bool enable, bool save_to_flash);
YIS106_StatusTypeDef YIS106_SetUartBaudRate(YIS106_HandleTypeDef *hdev, YIS106_UartBaud_t baud, bool save_to_flash);
bool YIS106_GetUartBaudCode(uint32_t baud, YIS106_UartBaud_t *baud_code);
YIS106_StatusTypeDef YIS106_StartReceive(YIS106_HandleTypeDef *hdev);
YIS106_StatusTypeDef YIS106_RxEventCallback(YIS106_HandleTypeDef *hdev, const uint8_t *data,
                                            uint16_t len, uint32_t receive_time_us);
bool YIS106_GetData(YIS106_HandleTypeDef *hdev, YIS106_Data_t *output);
bool YIS106_TakeValidFrame(YIS106_HandleTypeDef *hdev);
const uint8_t *YIS106_GetRxBuffer(YIS106_HandleTypeDef *hdev);
bool YIS106_GetDiagnostics(YIS106_HandleTypeDef *hdev, YIS106_Diagnostics_t *output);

#ifdef __cplusplus
}
#endif

#endif
