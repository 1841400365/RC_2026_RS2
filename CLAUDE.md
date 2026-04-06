# CLAUDE.md

本文件为 Claude Code（claude.ai/code）在此仓库中工作时提供指导。

## 项目概述

**RC_2026_RS2** — 基于 STM32F407IGHx 的 Robocon 体感四足机器人固件。
执行器：RoboStride02，通过 CAN1 以 1 Mbps 通信。
当前阶段：第一阶段基础设施 —— CAN 外设已初始化，电机驱动类已创建，控制循环尚未实现。

## 构建系统

CMake + CLion，使用 ARM GCC 交叉编译。

```bash
# 配置
cmake --preset Debug

# 构建
cmake --build --preset Debug

# 清理后重新构建
cmake --build --preset Debug --clean-first
```

通过 OpenOCD + ST-Link 烧录。源文件列表和链接器设置参见 `cmake/stm32cubemx/CMakeLists.txt`。

## IOC / CubeMX 规则（关键）

**`.ioc` 是硬件配置的唯一真相来源。** 任何对 GPIO、CAN、UART、SPI、I2C、定时器、DMA、时钟或中断的修改，**必须**同步到 `RC_2026_RS2.ioc`。`Core/Src` 和 `Core/Inc` 下的代码是生成产物 —— 只能在 `/* USER CODE BEGIN */` / `/* USER CODE END */` 块内编辑。从 CubeMX 重新生成会覆盖这些块以外的所有内容。

若无法更新 `.ioc`，必须明确记录不同步的原因。禁止无声地偏离。

## 硬件配置

| 外设 | 配置 |
|------|------|
| MCU | STM32F407IGHx，168 MHz（HSE 25 MHz → PLL） |
| CAN1 | 1 Mbps，PA11 RX / PA12 TX，CAN1_RX0 中断优先级 0 |
| 堆 / 栈 | 堆 512 B，栈 1 KB —— 避免动态内存分配和深层递归 |

## 代码架构

```
Core/Src/main.c          入口：HAL_Init → SystemClock_Config → MX_GPIO_Init → MX_CAN1_Init → 主循环
Core/Src/can.c           CAN 外设初始化 + MSP 回调（CubeMX 生成）
Core/Src/stm32f4xx_it.c  中断向量表 —— CAN RX 处理函数在此实现
RS/Robstride.h           RobStride_Motor 类声明
RS/Robstride01.cpp       RobStride_Motor 实现：MIT 模式 + 扩展 CAN 协议
```

**电机控制协议（RS/）：**
- *MIT 模式* —— 8 字节标准 CAN 帧，位压缩：位置(16b) | 速度(12b) | Kp(12b) | Kd(12b) | 力矩(12b)
- *扩展协议* —— 24 位扩展 CAN ID 编码 `[命令类型 << 24 | 参数 | 电机ID]`，用于参数读写
- 关键参数索引：`0x7005` 运行模式，`0x7006` Iq 给定，`0x700A` 速度给定，`0x700B` 力矩限制

## 工作流规则

1. **每次开始前：** 检查 `docs/项目待办.md` 的当前 TODO 状态。
2. **每次硬件修改后：** 更新 `.ioc` 并在交付报告中注明 IOC 同步状态。
3. **每项任务的交付清单：**
   - 修改了什么
   - IOC 同步状态（已同步 / 无需同步 / 有意推迟+原因）
   - 所属区域：CubeMX 生成区 / USER CODE 块 / 独立用户模块
   - CubeMX 重新生成的覆盖风险（是/否）
   - 已更新的 TODO 项
   - 未解决的风险
4. **任何破坏性操作前：** 先提交或备份，无例外。
5. **电机/执行器相关修改：** 必须包含使能/失能逻辑、参数限位和紧急停止考量。

## 开发阶段（来自 GEMINI.md）

1. **基础设施** —— CAN RX 中断 + 帧解析、单电机 MIT 模式端到端、IMU、串口调试、1 ms 调度器 ← *当前阶段*
2. **运动学** —— 单腿正/逆运动学，VMC 弹簧模型
3. **步态** —— Bezier 摆腿轨迹，Trot 步态状态机
4. **动力学** —— 平衡控制（Jacobian），跳跃序列，遥控接收（SBUS/PS2）
5. **导航** —— ROS2 接口，路径规划

第 N 阶段未在硬件上验证前，不得推进第 N+1 阶段。
