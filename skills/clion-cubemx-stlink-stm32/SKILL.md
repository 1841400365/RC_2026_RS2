---
name: clion-cubemx-stlink-stm32
description: 用于 CLion + CubeMX + ST-Link(OpenOCD) 的 STM32 项目构建、烧录与调试。用户提到 configure/build/flash/debug_server/gdb_attach 或要求按本机固定路径执行 OpenOCD/GDB 时触发。
---

# CLion + CubeMX + ST-Link 技能

## 适用场景
- 需要在当前 STM32 项目里执行配置、编译、烧录。
- 需要启动 OpenOCD 调试服务并用 GDB 附加。
- 需要避免手打超长命令（路径、引号、参数）导致错误。

## 使用方式
1. 先读取 [`references/commands.json`](references/commands.json)。
2. 根据用户请求选择 `commands` 下的命令键（例如 `build`、`flash`、`debug_server`）。
3. 将 `${workspaceRoot}` 替换为当前项目根目录后执行。
4. 执行后汇报关键结果和下一步建议。

## 常用命令键
- `configure`
- `build`
- `clean_build`
- `flash`
- `flash_erase_first`
- `debug_server`
- `gdb_attach`
- `status`
- `reset_halt`
- `rebuild_and_flash`

## 注意事项
- 不要同时让 CLion 内置调试器和外部 OpenOCD/GDB 抢占 ST-Link。
- 遇到连接失败，优先检查供电、共地、SWD 连线和 `config/F4.cfg`。
