# test 三 IMU 静止安装校准 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 `test` 中用上电静止重力方向消除两颗 ICM 相对 YIS106 的安装倾斜误差。

**Architecture:** 独立校准模块负责静止判定、平均重力和旋转矩阵；应用层只负责送样和应用矩阵。校准只确定倾斜，不估计航向，也不修改姿态滤波参数。

**Tech Stack:** STM32F405 HAL、C99、Keil 工程、GCC 主机单元测试、JustFloat/VOFA。

---

### Task 1: 备份与基线

**Files:** `test/**`

- [ ] 完整复制 `test` 到带时间戳的备份目录，核验 `.ioc`、`.uvprojx`、启动文件和全部工程文件引用。
- [ ] 运行 `powershell -ExecutionPolicy Bypass -File test/tests/run_host_tests.ps1`，记录基线。

### Task 2: 校准数学与状态机（TDD）

**Files:**
- Create: `test/Core/Inc/installation_calibration.h`
- Create: `test/Core/Src/installation_calibration.c`
- Create: `test/tests/host/test_installation_calibration.c`
- Modify: `test/tests/run_host_tests.ps1`

- [ ] 先写恒等、已知倾斜、模长保持、运动重置和三路门控测试。
- [ ] 运行聚焦测试，确认因接口缺失而失败。
- [ ] 实现最短旋转矩阵、静止累计和诊断访问接口。
- [ ] 运行聚焦测试，确认通过。

### Task 3: 应用层集成（TDD）

**Files:**
- Modify: `test/Core/Inc/dual_imu_app.h`
- Modify: `test/Core/Src/dual_imu_app.c`
- Modify: `test/tests/host/test_dual_imu_app.c`

- [ ] 先写校准完成前不初始化、完成后两颗 ICM 的 accel/gyro 均被旋转的测试并确认失败。
- [ ] 将校准状态放入 `DualImuApp_t`，校准完成后再走原初始化/更新路径。
- [ ] 运行应用层聚焦测试并确认通过。

### Task 4: 遥测与工程引用（TDD）

**Files:**
- Modify: `test/Core/Inc/dual_imu_telemetry.h`
- Modify: `test/Core/Src/dual_imu_telemetry.c`
- Modify: `test/tests/host/test_dual_imu_telemetry.c`
- Modify: `test/tools/dual_imu_schema.py`
- Modify: `test/tests/test_dual_imu_tools.py`
- Modify: `test/MDK-ARM/test.uvprojx`

- [ ] 先写新增字段、列数上限和工程单一引用测试并确认失败。
- [ ] 加入校准状态、倾斜角和残余重力夹角字段，更新 schema 与 Keil 引用。
- [ ] 运行聚焦测试并确认通过。

### Task 5: 完整验证

- [ ] 运行 test 主机 C 套件、test Python 套件和仓库契约测试。
- [ ] 解析 `.uvprojx` 并核验全部文件引用，运行 `git diff --check`。
- [ ] 若本机没有 Keil/ARM 编译器，明确标记真实 ARM 构建和上板静止校准仍待验证。
