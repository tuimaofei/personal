# IMU Non-BNO Fixes Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 修复除 BNO086 外五个 IMU 固件工程的算法分叉、多实例共享配置、ICM42688 阻塞初始化与错误输出、初始化错误忽略和 VOFA 静默丢帧问题。

**Architecture:** 每个 Keil 工程继续保存本地算法副本，但通过契约测试保持同一算法行为。算法配置进入实例；传感器初始化变成一次性驱动操作和应用级定时重试；VOFA 模块拥有帧格式、发送结果和诊断计数。

**Tech Stack:** C99、STM32 HAL、Keil µVision 工程、PowerShell 主机测试、Python `unittest`/契约测试。

---

### Task 1: 建立完整工程备份

**Files:**
- Backup: `YIS/YIS106+stm32f405_imu`
- Backup: `test`
- Backup: `ICM/ICM42688/STM32G431KBU`
- Backup: `ICM/ICM45686/STM32G431KBU`
- Backup: `ICM/ICM45686/STM32F407VET6`

- [ ] **Step 1: 记录当前状态**

运行 `git status --short`，保存现有用户修改清单，不清理、不还原任何文件。

- [ ] **Step 2: 创建时间戳完整副本**

在 `.codex_backups/imu_non_bno_fix_<timestamp>/` 下完整复制上述五个工程根目录。

- [ ] **Step 3: 验证备份可独立打开**

检查每个副本含 `.ioc`、`Core`、`Drivers`、`MDK-ARM` 和 `.uvprojx`；解析每个 `.uvprojx` 的 `<FilePath>`，确认相对路径在副本内存在。记录用户原本就缺失的引用，不将其误归因于本轮修改。

### Task 2: 让姿态配置真正属于实例

**Files:**
- Modify: `YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.h`
- Modify: `YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.c`
- Modify: `test/Core/Inc/imu_attitude.h`
- Modify: `test/Core/Src/imu_attitude.c`
- Test: `test/tests/host/test_dual_attitude.c`

- [ ] **Step 1: 写多实例失败测试**

在 `test_dual_attitude.c` 创建两个不同 `kp` 的配置，分别初始化两个实例，再重新初始化第二实例；断言第一实例的校正结果不变化，并断言两个实例保存各自配置。

- [ ] **Step 2: 验证测试按预期失败**

运行主机测试中的 `dual_attitude`，期望因 `IMU_Attitude_t` 没有实例配置或第二次初始化覆盖全局配置而失败。

- [ ] **Step 3: 最小实现实例配置**

给 `IMU_Attitude_t` 增加 `IMU_Attitude_Config_t config`；删除 `static s_config`；初始化时写入 `att->config`，把所有参数读取替换为当前实例配置。

- [ ] **Step 4: 验证红灯转绿**

运行 `dual_attitude` 和全部姿态 C 测试，期望全部通过。

### Task 3: 同步姿态算法副本并防止再次分叉

**Files:**
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/imu_attitude.c`
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/imu_attitude.h`
- Modify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/imu_attitude.c`
- Modify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/imu_attitude.h`
- Modify: `ICM/ICM45686/STM32F407VET6/Core/Src/imu_attitude.c`
- Modify: `ICM/ICM45686/STM32F407VET6/Core/Inc/imu_attitude.h`
- Create: `tests/test_attitude_copy_contract.py`

- [ ] **Step 1: 写算法能力契约测试**

测试五套 `imu_attitude.c/.h` 均具有实例配置、`output_q0..q3`、bias 修正的 gyro-yaw、`attitude_unreliable`、饱和检测和 `IMU_Attitude_Update9Axis()`。

- [ ] **Step 2: 验证旧副本失败**

运行 `python -m unittest tests.test_attitude_copy_contract -v`，期望 ICM42688、ICM45686 G431 和 F407 的缺失能力被报告。

- [ ] **Step 3: 同步已验证算法**

以完成 Task 2 后的 YIS 文件为基准复制算法逻辑和结构；仅保留 MCU HAL 头文件名等必要工程差异，不改变默认参数。

- [ ] **Step 4: 运行契约和算法回归**

运行契约测试、`test/tests/run_host_tests.ps1` 及 YIS 姿态 C 测试，期望全部通过。

### Task 4: 修复 ICM42688 初始化顺序和永久阻塞

**Files:**
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/icm42688.h`
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/icm42688.c`
- Modify: `ICM/ICM42688/STM32G431KBU/Core/Src/main.c`
- Extend: `ICM/ICM42688/tests/test_icm42688_raw.c`
- Create: `ICM/ICM42688/tests/test_init_contract.py`

- [ ] **Step 1: 写初始化失败返回测试**

用 HAL stub 模拟错误 ID，断言单次初始化返回 `ICM42688_ERR_DEV_ID`，不会循环；记录首次 ID、最后 HAL 状态、失败寄存器和尝试次数。

- [ ] **Step 2: 写初始化顺序契约测试**

记录 SPI 操作序列，断言第一次寄存器访问是读取 WHO_AM_I，确认正确后才允许写 `DEVICE_CONFIG`。

- [ ] **Step 3: 验证测试失败**

运行两个定向测试，期望当前 `InitUntilReady()` 无限策略和先写复位的顺序触发失败。

- [ ] **Step 4: 实现一次性初始化**

用 `ICM42688_Init()` 替代无限等待接口：探测 ID、复位、再次探测、写配置、读回校验、校准，任一步失败立即返回并更新诊断。

- [ ] **Step 5: 在应用层实现定时重试**

`main.c` 保存 `icm_ready`、`icm_next_retry_us` 和重试计数；未就绪时按周期调用一次初始化，主循环保持运行。

- [ ] **Step 6: 验证初始化测试转绿**

重跑定向测试和 ICM42688 全部主机测试。

### Task 5: 缩短 ICM42688 DMA 临界区并提供超时恢复

**Files:**
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/icm42688.c`
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/icm42688.h`
- Modify: `ICM/ICM42688/STM32G431KBU/Core/Src/main.c`
- Extend: `ICM/ICM42688/tests/test_icm42688_raw.c`

- [ ] **Step 1: 写 DMA 快照测试**

测试一个原子 `ICM42688_TakeRawSample()` 接口只复制完成帧并清完成标志，转换函数在快照之后单独调用。

- [ ] **Step 2: 验证接口缺失导致失败**

编译运行定向主机测试，期望缺少接口或旧共享状态处理导致失败。

- [ ] **Step 3: 实现快照和 Abort**

驱动提供快照/清标志和 DMA abort 状态恢复；`main` 的全局关中断区只包围快照操作，所有浮点转换移到临界区外。

- [ ] **Step 4: 增加应用超时状态**

记录 DMA 开始时间，超过阈值调用 abort、增加超时计数并安排下一次读取，不永久忙等。

- [ ] **Step 5: 运行 DMA 与采样回归**

运行 ICM42688 C 测试，确认完整帧、拆分帧、错误帧、超时恢复均通过。

### Task 6: 恢复 ICM42688 姿态输出

**Files:**
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/vofa.h`
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/vofa.c`
- Modify: `ICM/ICM42688/STM32G431KBU/Core/Src/main.c`
- Test: `ICM/tests/test_icm42688_vofa_euler.py`
- Extend: `ICM/ICM42688/tests/test_vofa_raw6.c`

- [ ] **Step 1: 运行现有姿态输出测试确认红灯**

运行 `python -m unittest ICM.tests.test_icm42688_vofa_euler -v`，确认缺少 `VOFA_SendEuler()` 的三个失败。

- [ ] **Step 2: 实现模块拥有的 Euler 帧**

在 VOFA 模块增加 `VOFA_SendEuler(float roll, float pitch, float yaw)`，按 FireWater float 帧格式发送三个值和尾标记。

- [ ] **Step 3: 切换默认主循环输出**

姿态更新成功后缓存最新 Euler；输出周期到达时调用 `VOFA_SendEuler()`。保留 `VOFA_SendRaw6()`，但默认路径不再调用它。

- [ ] **Step 4: 验证姿态输出测试通过**

重跑 Python 契约和 C 帧格式测试。

### Task 7: 为 VOFA 增加发送结果与诊断计数

**Files:**
- Modify: `YIS/YIS106+stm32f405_imu/MDK-ARM/vofa.c`
- Modify: `YIS/YIS106+stm32f405_imu/MDK-ARM/vofa.h`
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/vofa.c`
- Modify: `ICM/ICM42688/STM32G431KBU/MDK-ARM/vofa.h`
- Modify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/vofa.c`
- Modify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/vofa.h`
- Modify: `ICM/ICM45686/STM32F407VET6/Core/Src/vofa.c`
- Modify: `ICM/ICM45686/STM32F407VET6/Core/Inc/vofa.h`
- Extend: `ICM/ICM42688/tests/test_vofa_raw6.c`
- Create: `YIS/tests/yis106_api/test_vofa_diagnostics.c`

- [ ] **Step 1: 写 ready/busy/error 失败测试**

使用 HAL stub 分别返回 READY、BUSY 和 HAL_ERROR，断言请求数、成功数、busy 丢帧数和错误数准确变化，发送函数返回明确枚举。

- [ ] **Step 2: 验证当前静默接口失败**

编译运行定向测试，期望因返回 `void` 和无诊断结构而失败。

- [ ] **Step 3: 最小实现诊断接口**

增加 `VOFA_Status_t`、`VOFA_Diagnostics_t` 和只读诊断访问器；发送前检查 UART 状态，HAL 启动失败增加错误计数，禁止覆盖活跃静态缓冲区。

- [ ] **Step 4: 同步各工程 VOFA 行为**

保留各工程现有 DMA/IT/阻塞传输方式，只统一返回值和计数语义，不引入队列。

- [ ] **Step 5: 运行 VOFA 定向测试**

确认 ready、busy、error 三条路径全部通过。

### Task 8: 处理 YIS 和 ICM45686 F407 初始化失败

**Files:**
- Modify: `YIS/YIS106+stm32f405_imu/Core/Src/main.c`
- Modify: `ICM/ICM45686/STM32F407VET6/Core/Src/main.c`
- Extend: `test/tests/test_project_contract.py`

- [ ] **Step 1: 写禁止忽略初始化结果的契约测试**

断言两个 `main.c` 不再把 `YIS106_Begin()` 和 `VOFA_Init()` 强制转为 `void`，并存在就绪状态、最后错误和下一次重试时间。

- [ ] **Step 2: 验证当前代码失败**

运行项目契约测试，期望定位现有 `(void)YIS106_Begin` 和忽略 VOFA 初始化状态。

- [ ] **Step 3: 实现应用级定时重试**

启动时尝试一次；失败则保存状态并安排重试。只有模块 ready 后才执行相应 task/输出；基础主循环和其他模块继续运行。

- [ ] **Step 4: 验证契约测试转绿**

运行项目契约测试和双 IMU/YIS 主机测试。

### Task 9: 全量验证与残留审查

**Files:**
- Verify only: all non-BNO modified files

- [ ] **Step 1: 运行全部 C 主机测试**

运行 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File test/tests/run_host_tests.ps1`，要求全部 PASS。

- [ ] **Step 2: 运行全部可用 Python 测试**

使用 `python -m unittest` 运行 `tests`、`ICM/tests` 和 `test/tests`；若环境具有 pytest，再运行 YIS pytest 测试。

- [ ] **Step 3: 运行算法回放/回归测试**

运行现有 YIS 姿态 C 测试，确认基准指标和行为未因配置归属调整而回退。

- [ ] **Step 4: 搜索禁止残留**

确认非 BNO 工程中没有 `static IMU_Attitude_Config_t s_config`、`ICM42688_InitUntilReady()`、被忽略的关键初始化返回值和 ICM42688 默认 raw6 输出调用。

- [ ] **Step 5: 检查工程引用和差异**

解析所有五个 `.uvprojx` 的文件路径，运行 `git diff --check`，并审查 diff 未触及 `BNO086`、HAL/CMSIS 驱动或无关用户修改。

- [ ] **Step 6: 尝试真实 ARM 构建**

若检测到 Keil 命令行工具，逐个构建五个目标并要求 `0 Error(s)`；否则在交付中明确真实 ARM 构建和板上验证未执行。
