#include "debug_uart.h"
#include "comm/rc_host_cmd.h"
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include <stdio.h>  /* for vsnprintf */

/* 环形发送缓冲区配置 */
#define TX_BUF_SIZE 512
static uint8_t tx_ring_buffer[TX_BUF_SIZE];
static volatile uint16_t tx_head = 0;
static volatile uint16_t tx_tail = 0;
static volatile bool tx_dma_busy = false;
static volatile uint16_t tx_dma_len = 0;  /* 保存本次DMA传输长度 */

/* 状态标志 */
static volatile bool tx_overflow = false;
static volatile uint32_t tx_error_count = 0;

/* 格式化缓冲区 */
static char fmt_buffer[256];

/* 临界区保护宏 */
#define CRITICAL_ENTER()  __disable_irq()
#define CRITICAL_EXIT()   __enable_irq()

/* 前向声明 */
static void start_dma_tx(void);
static void start_dma_tx_isr(void);

/* 获取缓冲区已用空间 */
static uint16_t buf_used(void)
{
    return (tx_head >= tx_tail) ? (tx_head - tx_tail) : (TX_BUF_SIZE - tx_tail + tx_head);
}

/* 获取缓冲区剩余空间 */
static uint16_t buf_free(void)
{
    return TX_BUF_SIZE - 1 - buf_used();
}

/* 向环形缓冲区写入数据（内部带临界区保护） */
static bool buf_write(const uint8_t *data, uint16_t len)
{
    CRITICAL_ENTER();
    
    if (len > buf_free()) {
        tx_overflow = true;
        CRITICAL_EXIT();
        return false;
    }
    
    for (uint16_t i = 0; i < len; i++) {
        tx_ring_buffer[tx_head] = data[i];
        tx_head = (tx_head + 1) % TX_BUF_SIZE;
    }
    
    CRITICAL_EXIT();
    return true;
}

/* 启动 DMA 发送 - 任务级调用（带临界区保护） */
static void start_dma_tx(void)
{
    CRITICAL_ENTER();
    
    if (tx_dma_busy || tx_head == tx_tail) {
        CRITICAL_EXIT();
        return;
    }
    
    /* 计算连续数据长度 */
    uint16_t len = (tx_head > tx_tail) ? (tx_head - tx_tail) : (TX_BUF_SIZE - tx_tail);
    
    if (len > 0) {
        tx_dma_busy = true;
        tx_dma_len = len;
        HAL_UART_Transmit_DMA(&huart1, &tx_ring_buffer[tx_tail], len);
    }
    
    CRITICAL_EXIT();
}

/* 启动 DMA 发送 - 中断级调用（无临界区保护） */
static void start_dma_tx_isr(void)
{
    /* 中断上下文中无需开关全局中断，直接访问 */
    if (tx_dma_busy || tx_head == tx_tail) {
        return;
    }
    
    uint16_t len = (tx_head > tx_tail) ? (tx_head - tx_tail) : (TX_BUF_SIZE - tx_tail);
    
    if (len > 0) {
        tx_dma_busy = true;
        tx_dma_len = len;
        HAL_UART_Transmit_DMA(&huart1, &tx_ring_buffer[tx_tail], len);
    }
}

/* DMA发送完成回调 - HAL自动调用（中断上下文） */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        tx_tail = (tx_tail + tx_dma_len) % TX_BUF_SIZE;
        tx_dma_busy = false;
        start_dma_tx_isr();  /* 使用ISR版本，不操作全局中断 */
    }
}

/* DMA错误回调 - HAL自动调用（中断上下文） */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        rc_host_cmd_process_uart_error(huart);
        tx_error_count++;
        HAL_UART_DMAStop(&huart1);
        tx_dma_busy = false;
        start_dma_tx_isr();  /* 使用ISR版本，不操作全局中断 */
    }
}

/* printf重定向 - 非阻塞 */
int __io_putchar(int ch)
{
    if (huart1.Instance == NULL) {
        return ch;
    }
    
    uint8_t c = (uint8_t)ch;
    buf_write(&c, 1);
    start_dma_tx();  /* 任务级版本 */
    return ch;
}

/* 发送字符串 - 非阻塞 */
void debug_uart_print(const char *str)
{
    if (huart1.Instance == NULL || str == NULL) {
        return;
    }
    
    uint16_t len = strlen(str);
    if (len == 0) {
        return;
    }
    
    /* 处理超长字符串：截断 */
    bool need_truncation = false;
    if (len > buf_free()) {
        len = buf_free();
        need_truncation = true;
    }
    
    if (len > 0) {
        buf_write((const uint8_t *)str, len);
    }
    
    /* 如果发生截断，添加提示 */
    if (need_truncation && buf_free() >= 4) {
        buf_write((const uint8_t *)"..\n", 3);
    }
    
    start_dma_tx();  /* 任务级版本 */
}

/* 格式化打印 - 非阻塞 */
void debug_uart_printf(const char *fmt, ...)
{
    if (huart1.Instance == NULL || fmt == NULL) {
        return;
    }
    
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(fmt_buffer, sizeof(fmt_buffer), fmt, args);
    va_end(args);
    
    if (len > 0) {
        debug_uart_print(fmt_buffer);
    }
}

/* 检查发送是否空闲 */
bool debug_uart_is_idle(void)
{
    bool idle;
    CRITICAL_ENTER();
    idle = !tx_dma_busy && (tx_head == tx_tail);
    CRITICAL_EXIT();
    return idle;
}

/* 等待发送完成 - 调试用（防溢出写法） */
void debug_uart_flush(void)
{
    uint32_t start_tick = HAL_GetTick();
    while (!debug_uart_is_idle()) {
        int32_t elapsed = (int32_t)(HAL_GetTick() - start_tick);
        if (elapsed > 100) {  /* 100ms超时 */
            break;
        }
    }
}

/* 获取并清除溢出标志 */
bool debug_uart_get_overflow(void)
{
    bool overflow;
    CRITICAL_ENTER();
    overflow = tx_overflow;
    tx_overflow = false;
    CRITICAL_EXIT();
    return overflow;
}

/* 获取DMA错误计数 */
uint32_t debug_uart_get_error_count(void)
{
    return tx_error_count;
}

/* 获取缓冲区使用率（调试用） */
uint8_t debug_uart_get_usage(void)
{
    uint8_t usage;
    CRITICAL_ENTER();
    uint32_t used = buf_used();
    usage = (uint8_t)((used * 100U) / (TX_BUF_SIZE - 1));
    CRITICAL_EXIT();
    return usage;
}
