#ifndef __YIS106_H
#define __YIS106_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/************************** 用户可配置宏 **************************/
#define YIS106_RX_DMA_BUF_SIZE   256

/************************** 错误码定义 **************************/
typedef enum {
    YIS106_OK = 0,
    YIS106_ERROR_PARAM = -1,
    YIS106_ERROR_FRAME_LEN = -2,
    YIS106_ERROR_CRC = -3,
    YIS106_ERROR_DATA_ID = -4,
    YIS106_ERROR_DATA_LEN = -5,
    YIS106_ERROR_HAL = -6,
    YIS106_ERROR_INSTANCE = -7
} YIS106_StatusTypeDef;

/************************** 输出数据结构体 **************************/
typedef struct {
    // 加速度 (m/s2)
    float accel_x;
    float accel_y;
    float accel_z;
    
    // 角速度 (deg/s)
    float angle_x;
    float angle_y;
    float angle_z;
    
    // 归一化磁力计 (无量纲)
    float mag_x;
    float mag_y;
    float mag_z;
    
    // 原始磁力计 (mGauss)
    float raw_mag_x;
    float raw_mag_y;
    float raw_mag_z;
    
    // 欧拉角 (度)
    float pitch;
    float roll;
    float yaw;
    
    // 四元数 (w,x,y,z，已归一化)
    float quat_w;
    float quat_x;
    float quat_y;
    float quat_z;
    
    // 时间戳 (毫秒 ms)
    uint32_t sample_timestamp;
    uint32_t data_ready_timestamp;
    
    // 数据有效性标志
    bool accel_valid;
    bool angle_valid;
    bool mag_valid;
    bool raw_mag_valid;
    bool euler_valid;
    bool quat_valid;
    bool timestamp_valid;
} YIS106_Data_t;

/************************** 不透明句柄 **************************/
typedef struct {
    uint8_t _private[512];
} YIS106_HandleTypeDef;

/************************** 对外API **************************/
/**
 * @brief  初始化YIS106驱动（STM32 HAL专用）
 * @param  hdev: YIS106句柄指针
 * @param  huart: STM32 HAL串口句柄指针（如&huart1, &huart2）
 * @retval YIS106状态
 */
YIS106_StatusTypeDef YIS106_Init(YIS106_HandleTypeDef* hdev, void* huart);

/**
 * @brief  启动数据接收
 * @param  hdev: YIS106句柄指针
 * @retval YIS106状态
 */
YIS106_StatusTypeDef YIS106_StartReceive(YIS106_HandleTypeDef* hdev);

/**
 * @brief  串口接收事件回调函数
 * @param  hdev: YIS106句柄指针
 * @param  data: 接收到的数据缓冲区
 * @param  len: 本次接收字节数
 * @retval YIS106状态
 * @note   在HAL_UARTEx_RxEventCallback中调用此函数
 */
YIS106_StatusTypeDef YIS106_RxEventCallback(YIS106_HandleTypeDef* hdev, const uint8_t* data, uint16_t len);

/**
 * @brief  获取最新的解析数据
 * @param  hdev: YIS106句柄指针
 * @param  output: 输出数据结构体指针
 * @retval true: 有新数据 false: 无新数据
 */
bool YIS106_GetData(YIS106_HandleTypeDef* hdev, YIS106_Data_t* output);

#ifdef __cplusplus
}
#endif

#endif /* __YIS106_H */
