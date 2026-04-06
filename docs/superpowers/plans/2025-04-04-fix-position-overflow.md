# 电机位置溢出修复实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 修复电机位置值在1400左右溢出变为负值的问题，实现多圈位置连续累积

**Architecture:** 通过"位置解卷绕"(unwrap)算法，检测电机编码器回零瞬间，累加圈数到64位整数，实现无限制位置范围。使用int64_t存储总位置 = 圈数 × 65536 + 当前角度。

**Tech Stack:** STM32F407, C/C++, int64_t位置计算, RoboStride电机驱动

---

## 问题分析

### 根本原因
- 电机反馈的`Pos_Info.Angle`是**16位单圈值**（0-65535）
- 通过`uint16_to_float()`映射到角度范围（约±4π，即±12.56弧度）
- 转动超过一圈后，值会回零（如65535→0）
- 软件层没有做"解卷绕"处理，导致：
  - 位置从65535突变到0，变成负值
  - PID控制器看到巨大误差，电机失控

### 不是float/int64_t的问题
- float本身范围巨大（±1e38），不会溢出
- 问题是**编码器值回零**，不是类型溢出
- int64_t只是用来存储"圈数 × 65536 + 角度"

---

## 解决方案: 位置解卷绕 (Position Unwrap)

### 核心算法
```c
// 每次收到新的编码器值
delta = new_raw - last_raw;

// 检测回零跳变
if (delta > 30000) {
    // 从65535跳到0（正向转一圈）
    delta -= 65536;
    wrap_count++;
} else if (delta < -30000) {
    // 从0跳到65535（反向转一圈）
    delta += 65536;
    wrap_count--;
}

// 累计总位置（64位）
total_position += delta;
```

---

## 文件结构

| 文件 | 责任 | 操作 |
|------|------|------|
| `RC/inc/motor_position.h` | 多圈位置管理模块头文件 | 创建 |
| `RC/src/motor_position.cpp` | 位置解卷绕算法实现 | 创建 |
| `RC/inc/motor_ctrl.h` | 添加多圈位置接口声明 | 修改 |
| `RC/src/motor_ctrl.cpp` | 在CAN回调中调用解卷绕 | 修改 |
| `Core/Src/main.c` | 使用多圈位置替代单圈 | 修改 |
| `CMakeLists.txt` | 添加新源文件 | 修改 |

---

## Task 1: 创建多圈位置管理模块头文件

**Files:**
- Create: `RC/inc/motor_position.h`

- [ ] **Step 1.1: 创建头文件**

```c
#ifndef MOTOR_POSITION_H
#define MOTOR_POSITION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/* 多圈位置状态结构体 */
typedef struct {
    int64_t total_position;     /* 总位置（编码器计数，64位） */
    int32_t wrap_count;         /* 圈数（正/负） */
    uint16_t last_raw;          /* 上次原始值 */
    uint8_t initialized;        /* 初始化标志 */
    float position_rad;         /* 转换为弧度的位置 */
} MotorPosition_Unwrap;

/* 初始化多圈位置管理器 */
void motor_position_init(MotorPosition_Unwrap *pos);

/* 更新位置（在每次收到电机反馈时调用） */
void motor_position_update(MotorPosition_Unwrap *pos, uint16_t raw_angle);

/* 获取总位置（弧度） */
float motor_position_get_rad(const MotorPosition_Unwrap *pos);

/* 获取总位置（编码器计数） */
int64_t motor_position_get_counts(const MotorPosition_Unwrap *pos);

/* 重置位置为零 */
void motor_position_reset(MotorPosition_Unwrap *pos);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_POSITION_H */
```

---

## Task 2: 实现位置解卷绕算法

**Files:**
- Create: `RC/src/motor_position.cpp`

- [ ] **Step 2.1: 创建源文件框架**

```cpp
#include "motor_position.h"
#include <string.h>

/* 编码器一圈的计数 */
#define ENCODER_COUNTS_PER_REV  65536LL  /* 2^16 */
#define ENCODER_WRAP_THRESHOLD  32768    /* 检测跳变的阈值 */

/* 角度转换参数（从Robstride） */
#define P_MIN                   -12.5f   /* 约-4π */
#define P_MAX                   12.5f    /* 约+4π */

extern "C" void motor_position_init(MotorPosition_Unwrap *pos)
{
    if (pos == nullptr) return;
    
    pos->total_position = 0;
    pos->wrap_count = 0;
    pos->last_raw = 0;
    pos->initialized = 0;
    pos->position_rad = 0.0f;
}

extern "C" void motor_position_update(MotorPosition_Unwrap *pos, uint16_t raw_angle)
{
    if (pos == nullptr) return;
    
    if (!pos->initialized) {
        /* 第一次更新，只记录初始值 */
        pos->last_raw = raw_angle;
        pos->initialized = 1;
        return;
    }
    
    /* 计算差值（带符号） */
    int32_t delta = (int32_t)raw_angle - (int32_t)pos->last_raw;
    
    /* 检测正向回零（从65535附近跳到0附近） */
    if (delta > ENCODER_WRAP_THRESHOLD) {
        delta -= ENCODER_COUNTS_PER_REV;  /* delta变成负数 */
        pos->wrap_count--;
    }
    /* 检测反向回零（从0附近跳到65535附近） */
    else if (delta < -ENCODER_WRAP_THRESHOLD) {
        delta += ENCODER_COUNTS_PER_REV;  /* delta变成正数 */
        pos->wrap_count++;
    }
    
    /* 累加总位置 */
    pos->total_position += delta;
    pos->last_raw = raw_angle;
    
    /* 转换为弧度 */
    /* 公式: rad = (counts / 65536) * 2π * (P_MAX - P_MIN) / (2π) + P_MIN */
    /* 简化: 直接用比例 */
    float normalized = (float)raw_angle / 65535.0f;
    float single_turn_rad = P_MIN + normalized * (P_MAX - P_MIN);
    
    /* 总弧度 = 圈数 × 一圈弧度 + 当前弧度 */
    /* 一圈 = P_MAX - P_MIN = 25弧度（约8π） */
    pos->position_rad = (float)pos->wrap_count * (P_MAX - P_MIN) + single_turn_rad;
}

extern "C" float motor_position_get_rad(const MotorPosition_Unwrap *pos)
{
    if (pos == nullptr) return 0.0f;
    return pos->position_rad;
}

extern "C" int64_t motor_position_get_counts(const MotorPosition_Unwrap *pos)
{
    if (pos == nullptr) return 0;
    return pos->total_position;
}

extern "C" void motor_position_reset(MotorPosition_Unwrap *pos)
{
    motor_position_init(pos);
}
```

---

## Task 3: 在motor_ctrl中集成多圈位置

**Files:**
- Modify: `RC/inc/motor_ctrl.h`
- Modify: `RC/src/motor_ctrl.cpp`

- [ ] **Step 3.1: 添加多圈位置变量声明（头文件）**

在 `RC/inc/motor_ctrl.h` 中添加：
```c
#include "motor_position.h"

/* 多圈位置管理器（全局可访问） */
extern MotorPosition_Unwrap g_motor_position_unwrap;

/* 获取多圈位置（弧度）- 替代g_motor_feedback_position_rad */
float motor_ctrl_get_position_multiturn(void);
```

- [ ] **Step 3.2: 定义和初始化（源文件）**

在 `RC/src/motor_ctrl.cpp` 中添加：
```cpp
#include "motor_position.h"

/* 多圈位置管理器 */
MotorPosition_Unwrap g_motor_position_unwrap;

/* 初始化时调用 */
static void motor_position_init_wrapper(void)
{
    motor_position_init(&g_motor_position_unwrap);
}

/* CAN接收时更新 */
void motor_ctrl_update_position(uint16_t raw_angle)
{
    motor_position_update(&g_motor_position_unwrap, raw_angle);
}

/* 获取多圈位置 */
extern "C" float motor_ctrl_get_position_multiturn(void)
{
    return motor_position_get_rad(&g_motor_position_unwrap);
}
```

- [ ] **Step 3.3: 在CAN回调中更新位置**

在 `motor_ctrl_on_can_rx()` 函数中，解析出原始角度后调用：
```cpp
/* 原始角度（16位）从DataFrame解析 */
uint16_t raw_angle = (DataFrame[1]<<8) | DataFrame[2];
motor_ctrl_update_position(raw_angle);

/* 同时更新原来的单圈位置（兼容旧代码） */
g_motor_feedback_position_rad = motor_position_get_rad(&g_motor_position_unwrap);
```

---

## Task 4: main.c使用多圈位置

**Files:**
- Modify: `Core/Src/main.c`

- [ ] **Step 4.1: 替换位置反馈源**

将所有使用 `g_motor_feedback_position_rad` 的地方，改为使用多圈位置：

```c
/* 原来的（单圈，会溢出） */
position_ctrl_update_feedback(&pos_ctrl, g_motor_feedback_position_rad);

/* 新的（多圈，不会溢出） */
position_ctrl_update_feedback(&pos_ctrl, motor_ctrl_get_position_multiturn());
```

- [ ] **Step 4.2: 调试输出显示多圈信息**

```c
int64_t total_counts = motor_position_get_counts(&g_motor_position_unwrap);
float multi_turn_pos = motor_ctrl_get_position_multiturn();
snprintf(buf, sizeof(buf), "CNT:%lld,POS:%d\n", 
         total_counts, (int)(multi_turn_pos * 100));
```

---

## Task 5: 更新CMakeLists.txt

**Files:**
- Modify: `CMakeLists.txt`

- [ ] **Step 5.1: 添加新源文件**

```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    RS/Robstride01.cpp
    RC/src/motor_ctrl.cpp
    RC/src/motor_position.cpp  /* 添加 */
    RC/src/ax_sbus_c.c
    RC/src/position_ctrl.cpp
    RC/src/debug_uart.c
)
```

---

## Task 6: 编译验证

- [ ] **Step 6.1: 编译项目**

```bash
cmake --build --preset Debug --target RC_2026_RS2 -j 12
```

Expected: 编译成功，无错误

---

## Task 7: 硬件测试

- [ ] **Step 7.1: 测试多圈累积**

1. 电机转1圈 → 位置值应增加约25弧度（不是回零）
2. 电机转5圈 → 位置值应增加约125弧度
3. 电机反转 → 位置值应减小
4. 连续转动10圈 → 位置值应累积到250弧度（不会溢出）

- [ ] **Step 7.2: 验证VOFA+波形**

波形应显示连续增长/下降，没有突变回零。

---

## Self-Review

**1. Spec coverage:**
- [x] 位置解卷绕算法
- [x] int64_t存储
- [x] 多圈累积
- [x] 调试输出

**2. Placeholder scan:** 无TBD/TODO

**3. Type consistency:** int64_t用于总位置，float用于弧度

---

## 执行选项

**Plan saved to:** `docs/superpowers/plans/2025-04-04-fix-position-overflow.md`

Two execution options:

1. **Subagent-Driven** - 我为每个Task dispatch子代理执行
2. **Inline Execution** - 当前会话直接执行（更快，适合紧急修复）

**你选哪个？** 或者你想先看一下位置解卷绕的核心代码是否正确？
