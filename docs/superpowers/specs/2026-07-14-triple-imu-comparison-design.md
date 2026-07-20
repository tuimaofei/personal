# 三路 IMU 同算法对比设计

## 目标

`test`（STM32F405）同时接收三路数据：USART2 接 ICM45686 G431、UART4 接 ICM42688 G431、USART1 接 YIS106；三路原始惯性数据分别进入独立的 `IMU_Attitude_t`，但使用完全相同的算法源码和参数。USART3 向 PC 输出带时间戳、原始输入、算法状态和参考姿态的统一帧，用于离线比较与调参。

## 已确认的硬件与数据契约

- USART1：YIS106，460800 baud，保留厂商协议、传感器时间戳和厂商四元数。
- USART2：ICM45686 G431，460800 baud。
- UART4：ICM42688 G431，RX 使用 PA1，DMA1 Stream2 / Channel4，460800 baud。
- USART3：VOFA 输出，921600 baud，DMA1 Stream3 / Channel4。
- 两个 G431 的 PB0 每秒翻转功能保持不变。
- 坐标统一为右手系 `+X` 向右、`+Y` 向前、`+Z` 向上；每个来源只在接收边界做一次明确轴映射。

## 发送协议

两个 G431 使用相同的 9-float JustFloat 帧：

```text
[sequence, sender_timestamp_low16, sender_timestamp_high16,
 accel_x_m_s2, accel_y_m_s2, accel_z_m_s2,
 gyro_x_dps, gyro_y_dps, gyro_z_dps, 0x00 0x00 0x80 0x7F]
```

每帧 40 字节，200 Hz 时约 80 kbit/s，低于 460800 baud。时间戳拆成两个精确整数 float，接收端无损重建 uint32 微秒值；`sequence` 用于检测丢帧。`test` 另记 `receive_time_us`，因为三个 MCU 的时钟没有同步，不能直接相减得到绝对延迟。

ICM42688 和 ICM45686 在发送端完成各自量程换算，线上统一使用 m/s² 和 deg/s，避免 `test` 错用另一型号的灵敏度。

## test 软件结构

- 新建通用 `remote_imu_stream`：每个 UART 一个独立实例，负责 DMA Receive-to-Idle、JustFloat 滑窗解析、序号/时间戳和诊断。
- `TripleImuApp` 拥有 ICM45686、ICM42688、YIS106 三个输入状态和三份独立姿态状态。
- 三份姿态使用同一默认配置；不在第一阶段调整 `kp/ki/deadband/acc_trust`。
- 每路只在收到新样本时更新，使用该路自己的连续时间戳；发送端时间异常时回退到接收端时间，并记录计数。
- YIS106 厂商四元数只作为参考输出，不反馈到三份算法，也不用于自动修正参数。

## 输出与分析

USART3 的统一 VOFA 帧至少包含：

- MCU 会话时间；
- 三路发送/传感器时间、接收时间、序号和有效标志；
- 三路 accel/gyro；
- 三路算法四元数、Euler、gyro bias、acc trust、dt、更新率和不可靠标志；
- YIS106 厂商四元数/Euler；
- 三路有效帧、错误、丢帧和回退时间戳计数。

PC 端固定 CSV 表头随帧格式同步更新。原始 CSV 不覆盖；分析结果写派生 JSON。比较时先按时间插值配对，再分别报告静止、一般运动和高动态区间的四元数角误差、roll/pitch/yaw p50/p95/max、漂移、丢帧和饱和情况。

## 调参规则

先确认单位、轴向、时间连续性、丢帧和饱和，再比较算法。基线保持 `kp=3.0`、`ki=0.03`、`gyro_deadband_dps=0.08`。一次只试一个有证据支持的候选，并在相同 CSV 上比较；改善 yaw 但损害 roll/pitch 或静止性能的候选拒绝。开发数据上胜出的参数还必须在一次独立新采集中复验，才移植为默认值。

## 方案取舍

1. 统一 JustFloat 物理量帧（采用）：复用现有代码、带序号和双时间，最短硬件可见路径。
2. 自定义 magic/length/CRC 二进制协议：抗误帧更强，但需要同时重写两端协议，第一阶段成本较高。
3. 两个 G431 直接发送姿态：实现简单，但算法不是在同一 MCU、同一源码状态下运行，不能满足公平对比目标。

## 验收

- 三路在静止和动作中持续产生独立样本，序号和时间戳可检查。
- 三份算法源码与配置相同，状态对象不共享。
- UART/DMA/IRQ 与 `.ioc`、生成代码和 Keil 工程一致。
- 主机协议、调度、姿态独立性、遥测字段和项目契约测试通过。
- Keil 可用时所有三个工程 0 error；最终由上板连续采集确认。
