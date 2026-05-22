#ifndef __ODOMETRY_H
#define __ODOMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

/************************** 标准头文件（唯一依赖） **************************/
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/************************** 配置宏（外部可修改） **************************/
// 低通滤波系数（0~1，值越小滤波越强）
#define ODOMETRY_Q_LPF_ALPHA          0.4f    // 四元数滤波系数
#define ODOMETRY_ACC_LPF_ALPHA        0.15f   // 加速度滤波系数

// 运动检测阈值
#define ODOMETRY_STATIC_ACC_THRESH     0.3f
#define ODOMETRY_CONTINUOUS_STATIC_CNT 25
#define ODOMETRY_CONTINUOUS_MOTION_CNT 7

// 物理常数
#define ODOMETRY_GRAVITY              9.711f  // 当地重力加速度（m/s2）
#define ODOMETRY_M_S2_TO_CM_S2        100.0f  // 单位转换系数

/************************** 不透明句柄（静态分配版） **************************/
/**
 * @brief  IMU里程计句柄
 * @note   内部结构完全隐藏，外部只能通过API访问
 * @warning 不要直接修改此结构体的任何内容
 */
typedef struct {
    uint8_t _private[256]; // 预留足够空间容纳内部状态（编译时会自动检查大小）
} IMU_Odometry;

/************************** 输出数据结构体 **************************/
/**
 * @brief  IMU里程计输出数据
 * @note   只包含外部真正需要的最终结果
 */
typedef struct {
    // 导航坐标系(ENU)位置（单位：cm）
    float position[3];   // [东, 北, 天]
    
    // 导航坐标系(ENU)速度（单位：cm/s）
    float velocity[3];   // [东, 北, 天]
    
    // 欧拉角（单位：rad）
    float pitch;         // 俯仰角（绕Y轴）
    float roll;          // 横滚角（绕X轴）
    float yaw;           // 航向角（绕Z轴）
    
    // 状态标志
    bool is_stationary;  // 是否完全静止（三轴都静止）
    bool init_done;      // 是否初始化完成
} IMU_Odometry_Output;

/************************** 对外API **************************/
/**
 * @brief  初始化IMU里程计
 * @param  odo: 里程计句柄指针（由用户分配内存）
 */
void IMU_Odometry_Init(IMU_Odometry* odo);

/**
 * @brief  重置里程计（位置和速度清零，保留滤波状态）
 * @param  odo: 里程计句柄指针
 */
void IMU_Odometry_Reset(IMU_Odometry* odo);

/**
 * @brief  更新IMU原始数据并执行里程计算法
 * @param  odo: 里程计句柄指针
 * @param  accel: 加速度 (g, x,y,z)
 * @param  gyro: 角速度 (deg/s, x,y,z)
 * @param  quat: 四元数 (w,x,y,z)
 * @param  timestamp: 时间戳 (ms)
 */
void IMU_Odometry_Update(IMU_Odometry* odo, 
                         const float accel[3], 
                         const float gyro[3], 
                         const float quat[4], 
                         uint32_t timestamp);

/**
 * @brief  获取最新的里程计输出数据
 * @param  odo: 里程计句柄指针
 * @param  output: 输出数据结构体指针
 * @retval true: 有新数据 false: 无新数据
 */
bool IMU_Odometry_GetOutput(IMU_Odometry* odo, IMU_Odometry_Output* output);

#ifdef __cplusplus
}
#endif

#endif /* __ODOMETRY_H */
