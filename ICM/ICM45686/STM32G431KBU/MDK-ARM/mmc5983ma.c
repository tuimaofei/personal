#include "mmc5983ma.h"
#include "string.h"

/* 外部SPI句柄声明（需在工程中定义） */
extern SPI_HandleTypeDef hspi3;

/* 全局变量定义 */
Mag_Data_t mag_data = {0};
uint8_t mag_dma_done = 0;
uint8_t mmc_do_remanence_clear = 0;

/* 静态变量 - 私有化，减少全局暴露 */
static const uint8_t MAG_READ_LEN = 6;    // 固定读取字节数
static uint8_t mag_tx_buf[7] = {0};       // TX缓存(1字节地址+6字节数据)
static uint8_t mag_rx_buf[7] = {0};       // RX缓存(1字节地址+6字节数据)
static uint8_t remanence_step = 0;        // 剩磁清除步骤
static uint32_t remanence_tick = 0;       // 剩磁清除计时

/**
 * @brief  SPI3读写字节封装
 * @param  addr: 寄存器地址
 * @param  tx_data: 写入的数据(写操作时有效)
 * @param  rx_data: 读取的数据缓存(读操作时有效)
 * @param  data_size: 读写数据长度
 * @retval 0:成功, 非0:失败
 */
static uint8_t SPI3_ReadWriteBytes(uint8_t addr, uint8_t tx_data, uint8_t *rx_data, uint16_t data_size)
{
    if (data_size > 19) return 1; // 限制最大传输长度，避免缓存溢出
    
    uint8_t tx_buf[20] = {0};
    uint8_t rx_buf[20] = {0};
    
    // 读操作：地址最高位置1；写操作：地址最高位清0
    tx_buf[0] = (rx_data != NULL) ? (addr | 0x80) : (addr & 0x7F);

    if (rx_data != NULL)
    {
        memset(&tx_buf[1], 0xFF, data_size); // 读操作填充0xFF
    }
    else
    {
        tx_buf[1] = tx_data; // 写操作填充数据
    }

    // SPI传输核心逻辑
    MAG_CS(0);
    HAL_StatusTypeDef ret = HAL_SPI_TransmitReceive(&hspi3, tx_buf, rx_buf, data_size + 1, 100);
    MAG_CS(1);

    // 错误处理
    if (ret != HAL_OK)
    {
        return 2;
    }

    // 读取数据拷贝
    if (rx_data != NULL)
    {
        memcpy(rx_data, &rx_buf[1], data_size);
    }

    return 0;
}

/**
 * @brief  读取MMC5983MA设备ID
 * @retval 设备ID值
 */
uint8_t MMC5983MA_ReadID(void)
{
    uint8_t id = 0;
    SPI3_ReadWriteBytes(MMC5983MA_REG_ID, 0, &id, 1);
    return id;
}

/**
 * @brief  MMC5983MA硬件初始化
 * @retval 0:成功, 1:失败(ID校验错误), 2:SPI通信错误
 */
uint8_t MMC5983MA_Init_HW(void)
{
    // 1. 复位传感器
    if (SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL1, MMC5983MA_CTRL1_RESET, NULL, 1) != 0)
    {
        return 2;
    }
    HAL_Delay(10); // 手册要求复位后至少等待10ms

    // 2. 使能自动SET/RESET
    if (SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL0, MMC5983MA_CTRL0_AUTO_SR_EN, NULL, 1) != 0)
    {
        return 2;
    }
    HAL_Delay(10);
    
    // 3. 配置带宽为100Hz，关闭连续置位
    if (SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL1, MMC5983MA_CTRL1_BW_100HZ, NULL, 1) != 0)
    {
        return 2;
    }
    HAL_Delay(10);
    
    // 4. 配置连续测量模式(20Hz + 使能)
    if (SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL2, MMC5983MA_CTRL2_CMM_CONFIG, NULL, 1) != 0)
    {
        return 2;
    }
    HAL_Delay(10);

    // 校验设备ID
    if (MMC5983MA_ReadID() != MMC5983MA_ID_DEFAULT)
    {
        return 1;
    }

    mag_dma_done = 0;
    return 0;
}

/**
 * @brief  启动DMA方式读取磁力计数据
 * @note   避免重复触发DMA传输
 */
void MMC5983MA_StartRead_DMA(void)
{
    if (mag_dma_done || HAL_SPI_GetState(&hspi3) != HAL_SPI_STATE_READY)
    {
        return; // DMA未完成或SPI忙，直接返回
    }

    // 配置读地址和填充TX缓存
    mag_tx_buf[0] = 0x00 | 0x80; // 读0x00寄存器
    memset(&mag_tx_buf[1], 0xFF, MAG_READ_LEN);

    // 启动SPI DMA传输
    MAG_CS(0);
    HAL_SPI_TransmitReceive_DMA(&hspi3, mag_tx_buf, mag_rx_buf, sizeof(mag_tx_buf));
}

/**
 * @brief  剩磁清除任务（需在主循环中调用）
 * @note   状态机实现，非阻塞式处理
 */
void MMC5983MA_Clear_Remanence_Task(void)
{
    if (mmc_do_remanence_clear == 0)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    switch (remanence_step)
    {
        case 0: // 步骤0：初始化，关闭DMA
            MAG_CS(1); // 强制拉高CS，确保SPI总线空闲
            remanence_step = 1;
            remanence_tick = now;
            break;

        case 1: // 步骤1：等待稳定后执行SET操作
            if (now - remanence_tick > 5)
            {
                SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL1, 0x80, NULL, 1);
                remanence_step = 2;
                remanence_tick = now;
            }
            break;

        case 2: // 步骤2：等待SET完成后执行RESET操作
            if (now - remanence_tick > 20)
            {
                SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL0, 0x20, NULL, 1);
                remanence_step = 3;
                remanence_tick = now;
            }
            break;

        case 3: // 步骤3：复位控制寄存器1
            if (now - remanence_tick > 5)
            {
                SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL1, 0x00, NULL, 1);
                remanence_step = 4;
                remanence_tick = now;
            }
            break;

        case 4: // 步骤4：恢复连续测量配置，完成清除
            if (now - remanence_tick > 20)
            {
                SPI3_ReadWriteBytes(MMC5983MA_REG_CONTROL2, 0x0B, NULL, 1);
                remanence_step = 5;
                remanence_tick = now;
                MMC5983MA_StartRead_DMA(); // 重新启动DMA读取
            }
            break;
				case 5:
						if (now - remanence_tick > 200)
            {
                mmc_do_remanence_clear = 0;
                remanence_step = 0;
            }
						break;
        default: // 异常处理：重置状态
            remanence_step = 0;
            mmc_do_remanence_clear = 0;
            break;
    }
}

void MMC_To_FRD(IMU_Data_t *imu_data)
{
	// 低通滤波处理
	imu_data->mx = -mag_data.mag_y;
	imu_data->my = -mag_data.mag_x;
	imu_data->mz =  mag_data.mag_z;
}

/**
 * @brief  SPI DMA传输完成回调函数
 * @param  hspi: SPI句柄
 */
void HAL_SPI_MMC5983MA_Callback(SPI_HandleTypeDef *hspi)
{
    // 校验SPI句柄和DMA状态
    if (hspi != &hspi3 || mag_dma_done == 1)
    {
        MAG_CS(1);
        return;
    }

    // 拉高CS，结束传输
    MAG_CS(1);

    // 解析原始数据(16位无符号数)
    uint16_t raw_x = ((uint16_t)mag_rx_buf[1] << 8) | mag_rx_buf[2];
    uint16_t raw_y = ((uint16_t)mag_rx_buf[3] << 8) | mag_rx_buf[4];
    uint16_t raw_z = ((uint16_t)mag_rx_buf[5] << 8) | mag_rx_buf[6];

    // 转换为实际磁力计值(偏移校准 + 灵敏度缩放)
    float mag_x = ((float)raw_x - 32768.0f) * 0.25f;
    float mag_y = ((float)raw_y - 32768.0f) * 0.25f;
    float mag_z = ((float)raw_z - 32768.0f) * 0.25f;
		
		
		mag_data.mag_x = MAG_LPF(mag_x, mag_data.mag_x);
		mag_data.mag_y = MAG_LPF(mag_y, mag_data.mag_y);
		mag_data.mag_z = MAG_LPF(mag_z, mag_data.mag_z);

    // 标记DMA传输完成
    mag_dma_done = 1;
}
