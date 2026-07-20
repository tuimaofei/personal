# 三路 IMU 同算法对比 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让 `test` 同时接收 ICM45686、ICM42688、YIS106 三路带时间戳的惯性数据，在同一 MCU 上运行相同算法并输出可离线调参的统一记录。

**Architecture:** 两个 G431 统一发送 9-float 物理量帧（uint32 微秒时间拆为高低16位）；`test` 用两个 `RemoteImuStream_t` 接 USART2/UART4，用现有 YIS106 接 USART1。应用层拥有三份独立 `IMU_Attitude_t`，遥测层输出固定 schema，PC 工具只处理派生结果。

**Tech Stack:** STM32 HAL、DMA Receive-to-Idle、C99、JustFloat、Python unittest、Keil/CubeMX 工程。

---

### Task 1: 固化协议和项目契约

**Files:**
- Create: `tests/test_triple_imu_contract.py`
- Modify: `ICM/ICM42688/tests/test_main_raw_vofa.ps1`

- [ ] 写失败测试，要求两个 G431 都发送 8 个字段、包含 `sequence`/`sender_time_s`/SI 加速度/deg/s 陀螺仪，并要求 `test` 存在 UART4 RX DMA、三份算法状态和三路时间戳。
- [ ] 运行 `python -m unittest tests.test_triple_imu_contract -v`，确认因功能缺失失败。

### Task 2: 修改两个 G431 发送端

**Files:**
- Modify: `ICM/ICM42688/STM32G431KBU/Core/Src/main.c`
- Modify: `ICM/ICM45686/STM32G431KBU/Core/Src/main.c`

- [ ] 增加每路 `uint32_t sample_sequence`，将时间转换为秒并发送 8-float 帧。
- [ ] ICM42688 输出 `ax/ay/az * 9.80665f` 和 `gx/gy/gz * RAD2DEG`；ICM45686 输出 `accel_g_* * 9.80665f` 和 `gyro_dps_*`。
- [ ] 保持 200 Hz 和 PB0 每秒翻转不变。
- [ ] 运行 G431 聚焦契约测试至通过。

### Task 3: 为 test 增加 UART4 RX DMA

**Files:**
- Modify: `test/test.ioc`
- Modify: `test/Core/Inc/usart.h`
- Modify: `test/Core/Src/usart.c`
- Modify: `test/Core/Src/dma.c`
- Modify: `test/Core/Inc/stm32f4xx_it.h`
- Modify: `test/Core/Src/stm32f4xx_it.c`
- Modify: `test/Core/Src/main.c`

- [ ] 配置 UART4 RX=PA1、460800 baud、DMA1 Stream2 Channel4、UART4/DMA IRQ。
- [ ] 在 `main` 中按 DMA→UART 外设顺序初始化 UART4。
- [ ] 运行项目契约，确认 `.ioc`、生成代码、IRQ 和句柄一致。

### Task 4: 实现通用远端 IMU 帧接收器

**Files:**
- Create: `test/Core/Inc/remote_imu_stream.h`
- Create: `test/Core/Src/remote_imu_stream.c`
- Create: `test/tests/host/test_remote_imu_stream.c`
- Modify: `test/tests/run_host_tests.ps1`
- Modify: `test/MDK-ARM/test.uvprojx`

- [ ] 主机测试覆盖碎片帧、粘包、垃圾字节、序号丢失、发送时间回退和两个实例状态隔离。
- [ ] 实现 36 字节滑窗解析、Receive-to-Idle 重启、队列和诊断。
- [ ] 主机测试通过，Keil 工程仅引用一次新源文件。

### Task 5: 将应用升级为三路独立算法

**Files:**
- Modify: `test/Core/Inc/dual_imu_app.h`
- Modify: `test/Core/Src/dual_imu_app.c`
- Modify: `test/Core/Src/main.c`
- Modify: `test/Core/Src/stm32f4xx_it.c`
- Modify: `test/tests/host/test_dual_imu_app.c`

- [ ] 先写失败测试，验证 ICM45686、ICM42688、YIS106 三份状态和偏置互不共享。
- [ ] USART2/UART4 回调分别进入两个 `RemoteImuStream_t`，USART1 进入 YIS106。
- [ ] 三路完成相同的 1 秒静止初始化和同配置更新；保存 sender/sensor/receive/filter 时间。
- [ ] 运行应用主机测试。

### Task 6: 扩展统一遥测和 PC schema

**Files:**
- Modify: `test/Core/Inc/dual_imu_telemetry.h`
- Modify: `test/Core/Src/dual_imu_telemetry.c`
- Modify: `test/Core/Inc/vofa.h`
- Modify: `test/Core/Src/vofa.c`
- Modify: `YIS/YIS106+stm32f405_imu/MDK-ARM/vofa.h`
- Modify: `YIS/YIS106+stm32f405_imu/MDK-ARM/vofa.c`
- Synchronize: all non-BNO VOFA copies
- Modify: `test/tools/dual_imu_schema.py`
- Modify: `test/tests/host/test_dual_imu_telemetry.c`
- Modify: `test/tests/test_dual_imu_tools.py`

- [ ] 定义不超过 96 float 的固定三路 schema，先写字段数、顺序和时间戳失败测试。
- [ ] 将 VOFA 最大字段数统一提高到 96，并保持所有非 BNO 副本逐字节一致。
- [ ] 遥测打包三路原始量、三路算法状态、YIS 厂商参考和诊断。
- [ ] 更新 CSV/JSON 工具并运行遥测与工具测试。

### Task 7: 全量验证和交付

**Files:**
- Verify only: all modified projects and tests

- [ ] 运行 `python -m unittest discover -s tests -p 'test_*.py' -v`。
- [ ] 运行 `python -m unittest discover -s test/tests -p 'test_*.py' -v`。
- [ ] 运行 `powershell -ExecutionPolicy Bypass -File test/tests/run_host_tests.ps1`。
- [ ] 解析三个 `.uvprojx`，运行 `git diff --check`，确认 BNO086 无本轮修改。
- [ ] 若 `UV4.exe` 可用，编译三个工程并要求 0 error；否则明确记录上板验证边界。
