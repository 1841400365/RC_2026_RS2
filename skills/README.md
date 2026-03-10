# CLion + CubeMX + ST-Link 技能（STM32）

## 概览
本目录提供两套技能配置：

1. `clion-cubemx-stlink-stm32`
- 完整流程：配置、编译、烧录、OpenOCD 调试服务、GDB 连接。

2. `stlink-only-openocd-stm32`
- 轻量流程：只用 ST-Link + OpenOCD，做连接检查、复位、擦除、烧录，不走 GDB。

---

## 为什么增加 stlink-only 版本
1. 不依赖 GDB，链路更短，排障更快。
2. 避免和 CLion 调试会话抢占 ST-Link。
3. 适合频繁烧录验证。
4. 适合“先恢复再调试”（mass erase -> flash）。

---

## 关键路径（当前机器）
- OpenOCD:
`D:/APP/STM32/stm32cubeclt/openocd-20260121/OpenOCD-20260121-0.12.0/bin/openocd.exe`

- OpenOCD scripts:
`D:/APP/STM32/stm32cubeclt/openocd-20260121/OpenOCD-20260121-0.12.0/share/openocd/scripts`

- GDB:
`D:/APP/STM32/stm32cubeclt/GNU-tools-for-STM32/bin/arm-none-eabi-gdb.exe`

- ELF:
`${workspaceRoot}/build/Debug/RC_2026_RS2.elf`

- OpenOCD config:
`${workspaceRoot}/config/F4.cfg`

---

## 说明
- 这些是项目内参考配置，便于 Gemini/Codex/人工协作时统一命令。
- 如果本机工具安装路径变化，需要同步更新 `references/commands.json`。
