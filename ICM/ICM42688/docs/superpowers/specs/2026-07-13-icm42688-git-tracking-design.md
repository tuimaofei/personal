# ICM42688 工程 Git 纳管设计

## 目标

将 `ICM/ICM42688` 作为可复现的 STM32 固件工程纳入现有 `imu` Git 仓库。

## 跟踪范围

- STM32CubeMX `.ioc` 配置。
- `Core/`、`Drivers/` 和 Keil 工程所需的启动、链接、RTE、调试配置文件。
- `MDK-ARM` 下的项目文件及手写 C/H 源码。
- 主机侧测试、设计文档和实施计划。
- ICM42688 PDF 数据手册。

## 排除范围

- Keil 构建输出目录 `STM32G431KBU/MDK-ARM/icm_42688/`。
- Keil 用户界面状态 `.uvguix.*` 和生成的 `.lst` 文件。
- 明确标记为旧副本的 `*.legacy`。
- `runtime/` 临时备份及测试生成的 `*.exe`。

共享的 `.uvprojx`、`.uvoptx`、启动汇编、RTE 和 DebugConfig 保留，以便其他开发环境直接打开并构建工程。

## 验证

提交前使用 `git check-ignore` 验证排除样例，使用 `git diff --cached --stat` 和暂存文件列表检查范围。提交后确认工程关键源码、测试、`.ioc`、Keil 工程文件和 PDF 均已被跟踪，同时不存在构建产物、个人 `.uvguix`、`.legacy`、运行时备份或测试可执行文件。
