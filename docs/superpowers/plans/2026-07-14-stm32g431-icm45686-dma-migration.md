# STM32G431 ICM45686 DMA Migration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将 STM32G431KBU 工程完整迁移为基于 ICM45686 的 SPI1 DMA 姿态采集工程，并删除全部 ICM42688 遗留。

**Architecture:** `icm45686.c/.h` 独占设备初始化、DMA事务、样本发布和诊断；`main.c` 仅调度 1 ms采样、消费样本、运行既有姿态算法和输出 VOFA。HAL中断文件只将 SPI完成/错误事件转交驱动。

**Tech Stack:** STM32G4 HAL、SPI1 DMA、Keil MDK-ARM、CubeMX `.ioc`、C11兼容嵌入式C。

---

### Task 1: 建立回滚基线与失败检查

**Files:**
- Backup: `ICM/ICM45686/STM32G431KBU`
- Create: `runtime/file_operation_backups/<timestamp>/STM32G431KBU`

- [ ] **Step 1:** 完整复制工程目录，比较源/备份递归文件数与总字节数。
- [ ] **Step 2:** 验证备份中的 `.ioc`、`.uvprojx`、`.uvoptx`、启动文件及输出目录存在。
- [ ] **Step 3:** 解析备份 `.uvprojx`，记录当前 `icm42688.c/h` 路径缺失，证明旧工程引用检查失败。
- [ ] **Step 4:** 全局搜索活动文件中的 `ICM42688|icm42688|42688`，保存待清理位置清单。

### Task 2: 定义并验证 ICM45686 DMA 接口

**Files:**
- Modify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/icm45686.h`
- Modify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/icm45686.c`
- Create: `tests/icm45686/test_g431_icm45686_contract.ps1`

- [ ] **Step 1:** 写结构测试，要求头文件包含 `ICM45686_StartReadDMA`、`ICM45686_TakeSample`、`ICM45686_SPICompleteCallback`、`ICM45686_SPIErrorCallback`，运行并确认因接口缺失而失败。
- [ ] **Step 2:** 将驱动改成显式实例状态，状态保存 SPI句柄、CS端口/引脚、DMA缓冲区、busy/sample_ready、诊断计数和最新样本。
- [ ] **Step 3:** 保留先探测 `WHO_AM_I=0xE9` 再复位配置的顺序；配置 ±8 g、±2000 dps，并回读稳定寄存器。
- [ ] **Step 4:** DMA读取从 `ACCEL_DATA_X1_UI` 开始，事务长度为地址字节加14字节载荷；完成回调拉高CS、解析大端三轴加速度/三轴陀螺仪/温度并发布完整样本。
- [ ] **Step 5:** 错误回调和超时恢复路径拉高CS、清除busy并累计错误，不发布半帧。
- [ ] **Step 6:** 运行结构测试并确认接口、常量和错误恢复契约通过。

### Task 3: 将应用和中断接入 ICM45686

**Files:**
- Modify: `ICM/ICM45686/STM32G431KBU/Core/Src/main.c`
- Modify: `ICM/ICM45686/STM32G431KBU/Core/Src/stm32g4xx_it.c`
- Modify: `ICM/ICM45686/STM32G431KBU/Core/Inc/main.h`（仅当CS宏命名需要同步）

- [ ] **Step 1:** 扩展结构测试，要求活动的 `main.c` 和中断文件不含 `ICM42688`，运行并确认失败。
- [ ] **Step 2:** `main.c` 使用 `ICM45686_Device_t`、`ICM45686_Data_t` 和诊断结构，初始化失败进入非阻塞重试状态。
- [ ] **Step 3:** 保留现有 1 ms调度、采样间隔/丢帧统计、姿态启动条件、姿态参数及 VOFA 六轴字段顺序。
- [ ] **Step 4:** HAL SPI完成与错误回调按 `hspi1` 转发至 ICM45686 驱动；移除对旧DMA标志的直接访问。
- [ ] **Step 5:** 运行结构测试，确认应用调用与驱动声明一致且活动源码无旧符号。

### Task 4: 清理并重命名 Keil/CubeMX 工程

**Files:**
- Rename: `MDK-ARM/icm_42688.uvprojx` -> `MDK-ARM/icm45686.uvprojx`
- Rename: `MDK-ARM/icm_42688.uvoptx` -> `MDK-ARM/icm45686.uvoptx`
- Rename: `icm_42688.ioc` -> `icm45686.ioc`
- Delete: `MDK-ARM/icm42688.c.legacy`
- Delete/Rename: 其余名称含 `42688` 的工程专属配置和输出目录
- Modify: 新 `.uvprojx`、`.uvoptx`、`.ioc` 中的工程名称及源文件引用

- [ ] **Step 1:** 扩展结构测试，要求工程目录内路径名和活动文本均不含 `42688`，运行并确认失败。
- [ ] **Step 2:** 从 `.uvprojx` 删除缺失的 `icm42688.c/h` 项并加入现有 `icm45686.c/h`。
- [ ] **Step 3:** 将工程、目标、配置和输出目录统一命名为 `icm45686`，保留 MCU、链接器、下载器和外设设置。
- [ ] **Step 4:** 删除已备份的旧文件，更新 `.ioc` 的 `ProjectManager.ProjectName` 和 `ProjectManager.TargetToolchain` 相关路径元数据。
- [ ] **Step 5:** 解析 `.uvprojx` 并确认每个 `FilePath` 都存在；运行全局残留检查并确认通过。

### Task 5: 构建与最终核验

**Files:**
- Verify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/icm45686.uvprojx`
- Verify: `ICM/ICM45686/STM32G431KBU/MDK-ARM/icm45686/*.build_log.htm`

- [ ] **Step 1:** 查找本机 `UV4.exe`/`UV4.com`，使用新工程路径执行完整构建。
- [ ] **Step 2:** 确认构建日志为 `0 Error(s), 0 Warning(s)`；若工具不可用，运行可用的C语法/工程结构检查并明确构建边界。
- [ ] **Step 3:** 重新运行全部结构测试、`.uvprojx` 路径检查和 `42688` 残留检查。
- [ ] **Step 4:** 检查 Git diff/未跟踪文件，只报告本任务涉及的文件，并给出上板验收步骤：ID `0xE9`、DMA计数递增、静止模长约1 g、VOFA连续更新。
