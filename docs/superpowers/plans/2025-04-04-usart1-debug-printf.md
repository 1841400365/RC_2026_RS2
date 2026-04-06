# USART1调试串口printf实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development

**Goal:** 配置USART1（PA9/TX, PB7/RX）作为调试串口，实现printf重定向输出

**Architecture:** 使用HAL_UART_Transmit实现阻塞式发送，重定向__io_putchar支持printf

**Tech Stack:** STM32F407 + HAL库 + USART1(115200 8N1)

---

## 依赖检查

- [x] CubeMX已配置USART1（PA9_TX, PB7_RX, 115200波特率）
- [x] Core/Src/usart.c已生成MX_USART1_UART_Init()
- [x] NVIC中断已配置（本任务不使用中断发送，但保留）

---

## Task 1: 在main.c中初始化USART1

**Files:**
- Modify: `Core/Src/main.c`

- [ ] **Step 1.1: 添加USART1初始化调用**

在main()函数中，其他外设初始化之后添加：

```c
/* USER CODE BEGIN 2 */
/* 初始化USART1调试串口 */
MX_USART1_UART_Init();

/* 原有代码... */
```

---

## Task 2: 实现printf重定向

**Files:**
- Modify: `Core/Src/main.c`
- 或 Create: `RC/src/debug_uart.c` (推荐单独文件)

- [ ] **Step 2.1: 创建调试串口模块**

创建 `RC/inc/debug_uart.h`:

```c
#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include "usart.h"
#include <stdio.h>

/* 初始化调试串口（已由CubeMX完成，此函数可选） */
void debug_uart_init(void);

/* 发送字符串 */
void debug_uart_print(const char *str);

/* 发送格式化字符串（简化版printf） */
void debug_uart_printf(const char *fmt, ...);

/* 重定向printf使用HAL_UART_Transmit */
int __io_putchar(int ch);

#ifdef __cplusplus
}
#endif

#endif /* DEBUG_UART_H */
```

- [ ] **Step 2.2: 实现调试串口功能**

创建 `RC/src/debug_uart.c`:

```c
#include "debug_uart.h"
#include <stdarg.h>
#include <string.h>

/* 发送缓冲区 */
static char tx_buffer[256];

void debug_uart_init(void)
{
    /* USART1已由CubeMX初始化，此函数留空或添加自定义配置 */
}

/* 重定向printf的核心函数 */
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
    return ch;
}

/* 发送字符串 */
void debug_uart_print(const char *str)
{
    HAL_UART_Transmit(&huart1, (uint8_t*)str, strlen(str), HAL_MAX_DELAY);
}

/* 简化版printf */
void debug_uart_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    vsnprintf(tx_buffer, sizeof(tx_buffer), fmt, args);
    va_end(args);
    debug_uart_print(tx_buffer);
}
```

- [ ] **Step 2.3: 更新CMakeLists.txt**

添加新源文件：

```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    RS/Robstride01.cpp
    RC/src/motor_ctrl.cpp
    RC/src/ax_sbus_c.c
    RC/src/position_ctrl.cpp
    RC/src/debug_uart.c  # ← 添加
)
```

---

## Task 3: 在main.c中使用调试输出

**Files:**
- Modify: `Core/Src/main.c`

- [ ] **Step 3.1: 添加头文件包含**

```c
/* USER CODE BEGIN Includes */
#include "motor_ctrl.h"
#include "position_ctrl.h"
#include "debug_uart.h"  /* ← 添加 */
/* USER CODE END Includes */
```

- [ ] **Step 3.2: 在主循环中添加调试输出**

示例用法（可选）：

```c
/* 在位置控制循环中添加调试输出 */
if (now - last_print_tick >= 100) {  /* 100ms打印一次 */
    last_print_tick = now;
    debug_uart_printf("POS: target=%.2f, actual=%.2f, speed=%.2f\r\n",
                      position_ctrl_get_target(&pos_ctrl),
                      position_ctrl_get_actual(&pos_ctrl),
                      target_speed);
}
```

---

## Task 4: 编译验证

- [ ] **Step 4.1: 编译项目**

```bash
cmake --build --preset Debug --target RC_2026_RS2 -j 12
```

Expected: 编译成功，无错误

- [ ] **Step 4.2: 检查链接**

确认__io_putchar被正确链接到printf

---

## Task 5: 硬件测试

- [ ] **Step 5.1: 连接USB转串口模块**

```
STM32F407 (C板)          USB转串口模块
PA9 (USART1_TX)  ───────▶ RX
PA10(USART1_RX)  ◀─────── TX (可选)
GND              ──────── GND
```

- [ ] **Step 5.2: 串口助手设置**

- 波特率: 115200
- 数据位: 8
- 停止位: 1
- 校验: None
- 流控: None

- [ ] **Step 5.3: 验证输出**

烧录后应看到位置数据输出：
```
POS: target=5.00, actual=4.85, speed=0.50
POS: target=5.00, actual=4.92, speed=0.30
...
```

---

## 执行选项

**Plan saved to:** `docs/superpowers/plans/2025-04-04-usart1-debug-printf.md`

Two execution options:

1. **Subagent-Driven** - Dispatch subagent per task
2. **Inline Execution** - Execute in this session

**Which approach?**
