#ifndef __MMC5983MA_H
#define __MMC5983MA_H

#ifdef __cplusplus
extern "C" {
#endif

#include "imu_attitude.h"
#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* 寄存器地址宏定义 - 提高可读性 */
#define MMC5983MA_REG_ID              0x2F    // ID寄存器
#define MMC5983MA_REG_CONTROL0        0x09    // 控制寄存器0
#define MMC5983MA_REG_CONTROL1        0x0A    // 控制寄存器1
#define MMC5983MA_REG_CONTROL2        0x0B    // 控制寄存器2

/* 寄存器配置宏定义 */
#define MMC5983MA_ID_DEFAULT          0x30    // 默认设备ID
#define MMC5983MA_CTRL1_RESET         0x80    // 复位配置值
#define MMC5983MA_CTRL0_AUTO_SR_EN    0x20    // 自动SET/RESET使能
#define MMC5983MA_CTRL1_BW_100HZ      0x00    // 带宽100Hz
#define MMC5983MA_CTRL2_CMM_CONFIG    0x0B    // 连续测量配置(20Hz + 使能)

/* 硬件相关宏定义 */
#define MMC5983MA_CS_PORT             GPIOB
#define MMC5983MA_CS_PIN              GPIO_PIN_6
#define MAG_CS(x)                     HAL_GPIO_WritePin(MMC5983MA_CS_PORT, MMC5983MA_CS_PIN, (GPIO_PinState)(x))

/* 滤波参数宏定义 - 类型安全优化 */
#define MAG_LPF_ALPHA  0.2f
#define MAG_LPF(current, last)  ((float)(MAG_LPF_ALPHA * (current) + (1.0f - MAG_LPF_ALPHA) * (last)))

/* 数据结构定义 */
typedef struct
{
    float mag_x;          // 当前X轴磁力计数据
    float mag_y;          // 当前Y轴磁力计数据
    float mag_z;          // 当前Z轴磁力计数据
} Mag_Data_t;

/* 全局变量声明 */
extern uint8_t mag_dma_done;
extern uint8_t mmc_do_remanence_clear;

/* 函数声明 */
uint8_t MMC5983MA_Init_HW(void);
uint8_t MMC5983MA_ReadID(void);
void MMC5983MA_StartRead_DMA(void);
void HAL_SPI_MMC5983MA_Callback(SPI_HandleTypeDef *hspi);
void MMC5983MA_Clear_Remanence_Task(void);
void MMC_To_FRD(IMU_Data_t *imu_data);
#ifdef __cplusplus
}
#endif

#endif /* __MMC5983MA_H */
