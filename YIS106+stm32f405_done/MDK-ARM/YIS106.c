#include "yis106.h"
#include <string.h>
#include <math.h>
#include "stm32f4xx_hal.h"

/************************** 内部宏定义 **************************/
#define GET_INTERNAL(hdev) ((struct YIS106_Internal*)(hdev))
#define MAX_YIS106_INSTANCES 4

// 协议常量（官方手册V2.1）
#define YIS106_FRAME_HEADER1     0x59
#define YIS106_FRAME_HEADER2     0x53
#define YIS106_FRAME_MIN_LEN     7
#define YIS106_FRAME_MAX_LEN     130
#define YIS106_CRC_START_POS     2
#define YIS106_PARSE_BUF_SIZE    130

// 数据ID定义
#define YIS106_ACCEL_ID          0x10
#define YIS106_ANGLE_ID          0x20
#define YIS106_MAGNETIC_ID       0x30
#define YIS106_RAW_MAGNETIC_ID   0x31
#define YIS106_EULER_ID          0x40
#define YIS106_QUATERNION_ID     0x41
#define YIS106_SAMPLE_TS_ID      0x51
#define YIS106_DATA_READY_TS_ID  0x52

// 物理量转换因子
#define YIS106_NOT_MAG_FACTOR    0.000001f
#define YIS106_MAG_RAW_FACTOR    0.001f
#define YIS106_US_TO_MS_FACTOR   0.001f

/************************** 内部数据结构 **************************/
struct YIS106_Internal {
    UART_HandleTypeDef* huart;
    uint8_t rx_dma_buf[YIS106_RX_DMA_BUF_SIZE];
    uint8_t rx_parse_buf[YIS106_PARSE_BUF_SIZE];
    YIS106_Data_t data;
    bool data_updated;
    uint16_t rx_pos;
};

/************************** 内部函数声明 **************************/
static int32_t YIS106_GetSignedInt(const uint8_t* data);
static uint16_t YIS106_CalcChecksum(const uint8_t* data, uint16_t len);
static YIS106_StatusTypeDef YIS106_ParseFrame(struct YIS106_Internal* internal, const uint8_t* frame, uint16_t len);
static YIS106_StatusTypeDef YIS106_ParsePayload(struct YIS106_Internal* internal, const uint8_t* payload, uint16_t payload_len);

/************************** 对外API实现 **************************/
YIS106_StatusTypeDef YIS106_Init(YIS106_HandleTypeDef* hdev, void* huart)
{
    if (hdev == NULL || huart == NULL) {
        return YIS106_ERROR_PARAM;
    }
    
    struct YIS106_Internal* internal = GET_INTERNAL(hdev);
    memset(internal, 0, sizeof(struct YIS106_Internal));
    
    // 保存串口句柄
    internal->huart = (UART_HandleTypeDef*)huart;
    
    // 初始化数据有效性标志
    internal->data.accel_valid = false;
    internal->data.angle_valid = false;
    internal->data.mag_valid = false;
    internal->data.raw_mag_valid = false;
    internal->data.euler_valid = false;
    internal->data.quat_valid = false;
    internal->data.timestamp_valid = false;
    internal->data_updated = false;
    
    internal->rx_pos = 0;
    
    return YIS106_OK;
}

YIS106_StatusTypeDef YIS106_StartReceive(YIS106_HandleTypeDef* hdev)
{
    if (hdev == NULL) {
        return YIS106_ERROR_PARAM;
    }
    
    struct YIS106_Internal* internal = GET_INTERNAL(hdev);
    
    // 启动DMA空闲接收
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(
        internal->huart,
        internal->rx_dma_buf,
        YIS106_RX_DMA_BUF_SIZE
    );
    
    return (status == HAL_OK) ? YIS106_OK : YIS106_ERROR_HAL;
}

YIS106_StatusTypeDef YIS106_RxEventCallback(YIS106_HandleTypeDef* hdev, const uint8_t* data, uint16_t len)
{
    if (hdev == NULL || data == NULL || len == 0) {
        return YIS106_ERROR_PARAM;
    }
    
    struct YIS106_Internal* internal = GET_INTERNAL(hdev);
    YIS106_StatusTypeDef status = YIS106_OK;
    uint16_t pos = 0;
    
    // 遍历所有接收数据查找完整帧
    while (pos < len) {
        if (data[pos] == YIS106_FRAME_HEADER1 && 
            pos + 1 < len && 
            data[pos + 1] == YIS106_FRAME_HEADER2) {
            
            if (pos + 4 >= len) {
                break;
            }
            
            uint8_t payload_len = data[pos + 4];
            uint16_t total_frame_len = payload_len + YIS106_FRAME_MIN_LEN;
            
            if (pos + total_frame_len > len || total_frame_len > YIS106_FRAME_MAX_LEN) {
                break;
            }
            
            memcpy(internal->rx_parse_buf, &data[pos], total_frame_len);
            status = YIS106_ParseFrame(internal, internal->rx_parse_buf, total_frame_len);
            
            pos += total_frame_len;
        } else {
            pos++;
        }
    }
    
    // 自动重新启动接收
    YIS106_StartReceive(hdev);
    
    return status;
}

bool YIS106_GetData(YIS106_HandleTypeDef* hdev, YIS106_Data_t* output)
{
    if (hdev == NULL || output == NULL) {
        return false;
    }
    
    struct YIS106_Internal* internal = GET_INTERNAL(hdev);
    
    if (!internal->data_updated) {
        return false;
    }
    
    // 原子复制数据
    memcpy(output, &internal->data, sizeof(YIS106_Data_t));
    internal->data_updated = false;
    
    return true;
}

/************************** 内部函数实现 **************************/
static int32_t YIS106_GetSignedInt(const uint8_t* data)
{
    return (int32_t)((data[3] << 24) | (data[2] << 16) | (data[1] << 8) | data[0]);
}

static uint16_t YIS106_CalcChecksum(const uint8_t* data, uint16_t len)
{
    uint8_t check_a = 0;
    uint8_t check_b = 0;
    
    for (uint16_t i = 0; i < len; i++) {
        check_a += data[i];
        check_b += check_a;
    }
    
    return (uint16_t)((check_b << 8) | check_a);
}

static YIS106_StatusTypeDef YIS106_ParseFrame(struct YIS106_Internal* internal, const uint8_t* frame, uint16_t len)
{
    if (frame[0] != YIS106_FRAME_HEADER1 || frame[1] != YIS106_FRAME_HEADER2) {
        return YIS106_ERROR_PARAM;
    }
    
    uint8_t payload_len = frame[4];
    if (len != payload_len + YIS106_FRAME_MIN_LEN) {
        return YIS106_ERROR_FRAME_LEN;
    }
    
    uint16_t calc_crc = YIS106_CalcChecksum(&frame[YIS106_CRC_START_POS], payload_len + 3);
    uint16_t recv_crc = (uint16_t)((frame[len - 1] << 8) | frame[len - 2]);
    
    if (calc_crc != recv_crc) {
        return YIS106_ERROR_CRC;
    }
    
    return YIS106_ParsePayload(internal, &frame[5], payload_len);
}

static YIS106_StatusTypeDef YIS106_ParsePayload(struct YIS106_Internal* internal, const uint8_t* payload, uint16_t payload_len)
{
    uint16_t pos = 0;
    YIS106_Data_t* data = &internal->data;
    
    data->accel_valid = false;
    data->angle_valid = false;
    data->mag_valid = false;
    data->raw_mag_valid = false;
    data->euler_valid = false;
    data->quat_valid = false;
    data->timestamp_valid = false;
    
    while (pos < payload_len) {
        if (pos + 2 > payload_len) {
            break;
        }
        
        uint8_t data_id = payload[pos];
        uint8_t data_len = payload[pos + 1];
        const uint8_t* data_ptr = &payload[pos + 2];
        
        if (pos + 2 + data_len > payload_len) {
            pos++;
            continue;
        }
        
        switch (data_id) {
            case YIS106_ACCEL_ID:
                if (data_len == 12) {
                    data->accel_x = YIS106_GetSignedInt(data_ptr) * YIS106_NOT_MAG_FACTOR;
                    data->accel_y = YIS106_GetSignedInt(data_ptr + 4) * YIS106_NOT_MAG_FACTOR;
                    data->accel_z = YIS106_GetSignedInt(data_ptr + 8) * YIS106_NOT_MAG_FACTOR;
                    data->accel_valid = true;
                }
                break;
                
            case YIS106_ANGLE_ID:
                if (data_len == 12) {
                    data->angle_x = YIS106_GetSignedInt(data_ptr) * YIS106_NOT_MAG_FACTOR;
                    data->angle_y = YIS106_GetSignedInt(data_ptr + 4) * YIS106_NOT_MAG_FACTOR;
                    data->angle_z = YIS106_GetSignedInt(data_ptr + 8) * YIS106_NOT_MAG_FACTOR;
                    data->angle_valid = true;
                }
                break;
                
            case YIS106_MAGNETIC_ID:
                if (data_len == 12) {
                    data->mag_x = YIS106_GetSignedInt(data_ptr) * YIS106_NOT_MAG_FACTOR;
                    data->mag_y = YIS106_GetSignedInt(data_ptr + 4) * YIS106_NOT_MAG_FACTOR;
                    data->mag_z = YIS106_GetSignedInt(data_ptr + 8) * YIS106_NOT_MAG_FACTOR;
                    data->mag_valid = true;
                }
                break;
                
            case YIS106_RAW_MAGNETIC_ID:
                if (data_len == 12) {
                    data->raw_mag_x = YIS106_GetSignedInt(data_ptr) * YIS106_MAG_RAW_FACTOR;
                    data->raw_mag_y = YIS106_GetSignedInt(data_ptr + 4) * YIS106_MAG_RAW_FACTOR;
                    data->raw_mag_z = YIS106_GetSignedInt(data_ptr + 8) * YIS106_MAG_RAW_FACTOR;
                    data->raw_mag_valid = true;
                }
                break;
                
            case YIS106_EULER_ID:
                if (data_len == 12) {
                    data->pitch = YIS106_GetSignedInt(data_ptr) * YIS106_NOT_MAG_FACTOR;
                    data->roll = YIS106_GetSignedInt(data_ptr + 4) * YIS106_NOT_MAG_FACTOR;
                    data->yaw = YIS106_GetSignedInt(data_ptr + 8) * YIS106_NOT_MAG_FACTOR;
                    data->euler_valid = true;
                }
                break;
                
            case YIS106_QUATERNION_ID:
                if (data_len == 16) {
                    data->quat_w = YIS106_GetSignedInt(data_ptr) * YIS106_NOT_MAG_FACTOR;
                    data->quat_x = YIS106_GetSignedInt(data_ptr + 4) * YIS106_NOT_MAG_FACTOR;
                    data->quat_y = YIS106_GetSignedInt(data_ptr + 8) * YIS106_NOT_MAG_FACTOR;
                    data->quat_z = YIS106_GetSignedInt(data_ptr + 12) * YIS106_NOT_MAG_FACTOR;
                    
                    // 强制归一化
                    float q_norm_sq = data->quat_w*data->quat_w + data->quat_x*data->quat_x +
                                     data->quat_y*data->quat_y + data->quat_z*data->quat_z;
                    if (q_norm_sq > 1e-12f) {
                        float q_norm = 1.0f / sqrtf(q_norm_sq);
                        data->quat_w *= q_norm;
                        data->quat_x *= q_norm;
                        data->quat_y *= q_norm;
                        data->quat_z *= q_norm;
                    }
                    
                    data->quat_valid = true;
                }
                break;
                
            case YIS106_SAMPLE_TS_ID:
                if (data_len == 4) {
                    data->sample_timestamp = *(const uint32_t *)data_ptr / 1000;
                    data->timestamp_valid = true;
                }
                break;
                
            case YIS106_DATA_READY_TS_ID:
                if (data_len == 4) {
                    data->data_ready_timestamp = *(const uint32_t *)data_ptr / 1000;
                    data->timestamp_valid = true;
                }
                break;
                
            default:
                break;
        }
        
        pos += 2 + data_len;
    }
    
    internal->data_updated = true;
    
    return YIS106_OK;
}
