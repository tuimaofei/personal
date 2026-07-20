# ICM42688 UART2 移植计划

## 目标

- `test` 工程同时保留 YIS106 接收和姿态解算。
- 暂时忽略 ICM45686 的 SPI 采集路径。
- 新增 `icm42688.c/.h`，通过 USART2 接收 ICM42688 测试板发出的 VOFA 原始数据。
- ICM42688 和 YIS106 都走 `test/Core/Src/imu_attitude.c` 里的同一套 6 轴算法，各自独立保存姿态状态。
- USART3 继续输出合并后的 VOFA 调试帧。

## 输入协议

ICM42688 测试板当前通过 USART1 以 460800 baud 输出：

- 每帧 28 字节。
- 前 24 字节是 6 个 little-endian IEEE754 float。
- 顺序为 `accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z`。
- 6 个 float 的数值是 int16 原始计数转成的 float。
- 末尾 4 字节为 VOFA tail：`00 00 80 7F`。
- 发送周期约 5 ms。

接收端换算：

- 加速度：`raw / 4096.0 * 9.80665`，单位 `m/s^2`。
- 角速度：`raw / 16.4`，单位 `deg/s`。
- 轴映射先按物理同向处理，使用 identity map。

## 修改范围

- 新增 `Core/Inc/icm42688.h`、`Core/Src/icm42688.c`。
- 修改 `DualImuApp`：ICM 输入从 SPI 轮询改成 USART2 队列取样，YIS106 路径不变。
- 修改 USART2 的 CubeMX/生成代码：PA2/PA3，USART2 460800，USART2 RX DMA，USART2 IRQ。
- 修改中断回调：USART1 仍转给 YIS106，USART2 转给 ICM42688。
- 修改 VOFA 诊断字段：原 ICM45686 SPI/WHO_AM_I 诊断替换为 ICM42688 UART/解析诊断，保持 60 float 帧长。
- Keil 工程加入 `icm42688.c`。

## 验证

- 先新增 ICM42688 host 测试，验证半帧、粘包、错位重同步、raw 换算。
- 再实现 `icm42688.c/.h` 让测试通过。
- 更新 `DualImuApp` 和 telemetry host 测试。
- 运行 `test/tests/run_host_tests.ps1`。
- 检查 `.ioc`、USART2 DMA/IRQ、Keil `.uvprojx` 源文件引用。
