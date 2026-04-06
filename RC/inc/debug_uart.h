#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include "usart.h"
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

/* 发送字符串（非阻塞） */
void debug_uart_print(const char *str);

/* 发送格式化字符串（非阻塞） */
void debug_uart_printf(const char *fmt, ...);

/* 重定向printf（非阻塞） */
int __io_putchar(int ch);

/* 检查发送是否空闲 */
bool debug_uart_is_idle(void);

/* 等待发送完成（调试用，100ms超时） */
void debug_uart_flush(void);

/* 获取并清除溢出标志 */
bool debug_uart_get_overflow(void);

/* 获取DMA错误计数 */
uint32_t debug_uart_get_error_count(void);

/* 获取缓冲区使用率（0-100%） */
uint8_t debug_uart_get_usage(void);

#ifdef __cplusplus
}
#endif

#endif
