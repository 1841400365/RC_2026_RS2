---
name: stlink-only-openocd-stm32
description: 用于仅依赖 ST-Link + OpenOCD 的 STM32 烧录与恢复流程（不走 GDB）。用户要求 connect_check/reset_halt/mass_erase/flash/erase_and_flash 时触发。
---

# ST-Link Only OpenOCD 技能

## 适用场景
- 只想快速烧录，不需要进入调试会话。
- 需要故障恢复（mass erase 后重新烧录）。
- GDB 不稳定或不希望引入额外调试链路。

## 使用方式
1. 读取 [`references/commands.json`](references/commands.json)。
2. 选择对应命令键并执行（如 `connect_check`、`flash`、`mass_erase`）。
3. 输出关键日志结论（连接是否成功、是否烧录成功、是否完成复位）。

## 常用命令键
- `connect_check`
- `reset_halt`
- `flash`
- `mass_erase`
- `erase_and_flash`
- `run_no_debug`

## 注意事项
- 本技能不启动 GDB，会更稳更快，但不提供变量级单步调试。
- 若 `init` 失败，优先检查 ST-Link 占用、供电、共地、线序、适配器速度。
