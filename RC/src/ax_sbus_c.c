/**
 *
 *
 * @file    ax_sbus_c.c
 * @brief   SBUS/DBUS接收驱动 - 双缓冲版本
 * @note    适配RoboMaster C型开发板DBUS接口
 *          - UART: USART3 (由CubeMX配置生成)
 *          - RX引脚: PC11
 *          - 双缓冲设计：中断写入一个缓冲，主循环读取另一个，互不阻塞
 */

#include "ax_sbus_c.h"
#include <string.h>

/* SBUS帧格式定义 */
#define SBUS_START_BYTE     0x0F    /* 帧头 */
#define SBUS_END_BYTE       0x00    /* 帧尾 */

/* 双缓冲结构 */
typedef struct {
    uint8_t  buf[SBUS_BUF_NUM][SBUS_RECV_MAX];  /* 两个接收缓冲区 */
    volatile uint8_t  write_idx;                 /* 当前写入的缓冲区索引(0或1) */
    volatile uint8_t  read_idx;                  /* 当前可读的缓冲区索引(0或1) */
    volatile uint8_t  ready[SBUS_BUF_NUM];       /* 缓冲区就绪标志(1=有有效数据) */
    volatile uint8_t  rx_index;                  /* 当前缓冲区接收索引 */
    volatile uint32_t overflow_cnt;              /* 覆盖计数(主循环处理慢导致) */
} SbusDoubleBuffer;

/* 静态变量 */
static SbusDoubleBuffer sbus_db = {0};           /* 双缓冲实例 */
static volatile uint8_t  sbus_new_data = 0;      /* 新数据通知标志 */

/**
 * @brief  使能USART3接收中断
 * @param  无
 * @retval 无
 * @note   在MX_USART3_UART_Init()之后调用
 */
void AX_SBUS_EnableRxIT(void)
{
    /* 初始化双缓冲状态 */
    sbus_db.write_idx = 0;
    sbus_db.read_idx = 0;
    sbus_db.rx_index = 0;
    sbus_db.ready[0] = 0;
    sbus_db.ready[1] = 0;
    sbus_db.overflow_cnt = 0;
    sbus_new_data = 0;
    
    /* 使能接收中断(RXNE)和空闲中断(IDLE) */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
}

/**
 * @brief  USART3中断服务函数中的SBUS处理（双缓冲版本）
 * @param  无
 * @retval 无
 */
void AX_SBUS_IRQHandler(void)
{
    uint32_t isrflags = READ_REG(USART3->SR);
    uint32_t cr1its = READ_REG(USART3->CR1);
    uint32_t cr3its = READ_REG(USART3->CR3);
    uint8_t data;
    uint8_t current_buf = sbus_db.write_idx;  /* 当前写入的缓冲区 */

    /* 处理接收中断 (RXNE) */
    if ((isrflags & USART_SR_RXNE) && (cr1its & USART_CR1_RXNEIE)) {
        /* 读取数据 */
        data = (uint8_t)(USART3->DR & 0xFF);
        
        /* SBUS帧解析状态机 */
        if (sbus_db.rx_index == 0) {
            /* 等待帧头 */
            if (data == SBUS_START_BYTE) {
                sbus_db.buf[current_buf][sbus_db.rx_index++] = data;
            }
        } else {
            /* 接收数据字节 */
            if (sbus_db.rx_index < SBUS_RECV_MAX - 1) {
                sbus_db.buf[current_buf][sbus_db.rx_index++] = data;
            } else {
                /* 接收最后一个字节 */
                sbus_db.buf[current_buf][sbus_db.rx_index] = data;
                
                if (data == SBUS_END_BYTE) {
                    /* 完整帧接收完成 */
                    sbus_db.ready[current_buf] = 1;  /* 标记当前缓冲区就绪 */
                    sbus_new_data = 1;
                    
                    /* 双缓冲切换逻辑 */
                    uint8_t next_buf = (current_buf + 1) % SBUS_BUF_NUM;
                    
                    if (sbus_db.ready[next_buf] == 0) {
                        /* 另一个缓冲区空闲，切换到它写入 */
                        sbus_db.write_idx = next_buf;
                        sbus_db.read_idx = current_buf;  /* 可读的是当前完成的 */
                    } else {
                        /* 另一个缓冲区还没被读走（主循环处理慢） */
                        /* 策略：覆盖当前缓冲区（保持最新数据） */
                        sbus_db.overflow_cnt++;  /* 记录丢帧 */
                        /* write_idx不变，继续写同一个缓冲区 */
                    }
                    
                    /* 重置接收索引准备接收下一帧 */
                    sbus_db.rx_index = 0;
                } else {
                    /* 帧尾错误，重置 */
                    sbus_db.rx_index = 0;
                }
            }
        }
    }

    /* 处理空闲中断 (IDLE) - 帧错误恢复 */
    if ((isrflags & USART_SR_IDLE) && (cr1its & USART_CR1_IDLEIE)) {
        (void)USART3->SR;
        (void)USART3->DR;
        
        if (sbus_db.rx_index > 0 && sbus_db.rx_index < SBUS_RECV_MAX - 1) {
            sbus_db.rx_index = 0;  /* 接收未完成，重置 */
        }
    }

    /* 处理错误标志 */
    if ((isrflags & USART_SR_ORE) && ((cr1its & USART_CR1_RXNEIE) || (cr3its & USART_CR3_EIE))) {
        (void)USART3->SR;
        (void)USART3->DR;
    }
    if ((isrflags & USART_SR_FE) && ((cr1its & USART_CR1_RXNEIE) || (cr3its & USART_CR3_EIE))) {
        (void)USART3->SR;
        (void)USART3->DR;
        sbus_db.rx_index = 0;
    }
    if ((isrflags & USART_SR_NE) && ((cr1its & USART_CR1_RXNEIE) || (cr3its & USART_CR3_EIE))) {
        (void)USART3->SR;
        (void)USART3->DR;
    }
}

/**
 * @brief  获取接收到的遥控器通道数据（双缓冲版本）
 * @param  pbuf: 通道数据缓冲区 (16个通道)
 * @retval 0-无新数据, 1-成功读取
 * @note   读取后会清除对应缓冲区的就绪标志，允许中断继续写入
 */
uint8_t AX_SBUS_GetRxData(uint16_t *pbuf)
{
    uint8_t read_buf;
    
    /* 检查是否有就绪的缓冲区 */
    if (sbus_db.ready[0] == 0 && sbus_db.ready[1] == 0) {
        return 0;  /* 没有新数据 */
    }
    
    /* 确定从哪个缓冲区读（优先读read_idx指定的，否则读就绪的） */
    if (sbus_db.ready[sbus_db.read_idx]) {
        read_buf = sbus_db.read_idx;
    } else {
        /* read_idx指定的还没就绪，读另一个 */
        read_buf = (sbus_db.read_idx + 1) % SBUS_BUF_NUM;
        if (!sbus_db.ready[read_buf]) {
            return 0;  /* 都没有 */
        }
    }
    
    /* 关中断保护，防止和ISR竞争 */
    __disable_irq();
    
    /* 解析16个通道数据 */
    uint8_t *rx_buf = (uint8_t *)sbus_db.buf[read_buf];
    
    /* 通道1-8 */
    pbuf[0]  = (((uint16_t)rx_buf[1]  >> 0) | ((uint16_t)rx_buf[2]  << 8)) & 0x07FF;
    pbuf[1]  = (((uint16_t)rx_buf[2]  >> 3) | ((uint16_t)rx_buf[3]  << 5)) & 0x07FF;
    pbuf[2]  = (((uint16_t)rx_buf[3]  >> 6) | ((uint16_t)rx_buf[4]  << 2) | ((uint16_t)rx_buf[5]  << 10)) & 0x07FF;
    pbuf[3]  = (((uint16_t)rx_buf[5]  >> 1) | ((uint16_t)rx_buf[6]  << 7)) & 0x07FF;
    pbuf[4]  = (((uint16_t)rx_buf[6]  >> 4) | ((uint16_t)rx_buf[7]  << 4)) & 0x07FF;
    pbuf[5]  = (((uint16_t)rx_buf[7]  >> 7) | ((uint16_t)rx_buf[8]  << 1) | ((uint16_t)rx_buf[9]  << 9))  & 0x07FF;
    pbuf[6]  = (((uint16_t)rx_buf[9]  >> 2) | ((uint16_t)rx_buf[10] << 6)) & 0x07FF;
    pbuf[7]  = (((uint16_t)rx_buf[10] >> 5) | ((uint16_t)rx_buf[11] << 3)) & 0x07FF;
    
    /* 通道9-16 */
    pbuf[8]  = (((uint16_t)rx_buf[12] >> 0) | ((uint16_t)rx_buf[13] << 8)) & 0x07FF;
    pbuf[9]  = (((uint16_t)rx_buf[13] >> 3) | ((uint16_t)rx_buf[14] << 5)) & 0x07FF;
    pbuf[10] = (((uint16_t)rx_buf[14] >> 6) | ((uint16_t)rx_buf[15] << 2) | ((uint16_t)rx_buf[16] << 10)) & 0x07FF;
    pbuf[11] = (((uint16_t)rx_buf[16] >> 1) | ((uint16_t)rx_buf[17] << 7)) & 0x07FF;
    pbuf[12] = (((uint16_t)rx_buf[17] >> 4) | ((uint16_t)rx_buf[18] << 4)) & 0x07FF;
    pbuf[13] = (((uint16_t)rx_buf[18] >> 7) | ((uint16_t)rx_buf[19] << 1) | ((uint16_t)rx_buf[20] << 9))  & 0x07FF;
    pbuf[14] = (((uint16_t)rx_buf[20] >> 2) | ((uint16_t)rx_buf[21] << 6)) & 0x07FF;
    pbuf[15] = (((uint16_t)rx_buf[21] >> 5) | ((uint16_t)rx_buf[22] << 3)) & 0x07FF;
    
    /* 清除就绪标志，允许中断覆盖此缓冲区 */
    sbus_db.ready[read_buf] = 0;
    
    /* 更新read_idx指向另一个缓冲区（预期下一次读的） */
    sbus_db.read_idx = (read_buf + 1) % SBUS_BUF_NUM;
    
    /* 检查是否还有未读的缓冲区 */
    if (sbus_db.ready[0] == 0 && sbus_db.ready[1] == 0) {
        sbus_new_data = 0;
    }
    
    __enable_irq();
    
    return 1;
}

/**
 * @brief  获取SBUS标志位状态
 */
uint8_t AX_SBUS_GetFlags(uint8_t *failsafe, uint8_t *frame_lost)
{
    uint8_t flags = 0;
    uint8_t i;
    
    __disable_irq();
    /* 找最新的有效缓冲区读取标志 */
    for (i = 0; i < SBUS_BUF_NUM; i++) {
        if (sbus_db.ready[i]) {
            flags = sbus_db.buf[i][23];
            break;
        }
    }
    __enable_irq();
    
    if (failsafe != NULL) {
        *failsafe = (flags >> 3) & 0x01;
    }
    if (frame_lost != NULL) {
        *frame_lost = (flags >> 2) & 0x01;
    }
    
    return flags;
}

/**
 * @brief  获取原始SBUS帧数据
 */
uint8_t AX_SBUS_GetRawData(uint8_t *pbuf, uint8_t len)
{
    uint8_t copy_len = (len < SBUS_RECV_MAX) ? len : SBUS_RECV_MAX;
    uint8_t read_buf = sbus_db.read_idx;
    
    __disable_irq();
    if (sbus_db.ready[read_buf] || sbus_db.ready[(read_buf+1)%SBUS_BUF_NUM]) {
        /* 优先读read_idx，如果没就绪就读另一个 */
        if (!sbus_db.ready[read_buf]) {
            read_buf = (read_buf + 1) % SBUS_BUF_NUM;
        }
        memcpy(pbuf, (void*)sbus_db.buf[read_buf], copy_len);
    } else {
        copy_len = 0;
    }
    __enable_irq();
    
    return copy_len;
}

/**
 * @brief  检查是否有新数据到来
 */
uint8_t AX_SBUS_IsNewData(void)
{
    return (sbus_db.ready[0] || sbus_db.ready[1]) ? 1 : 0;
}

/**
 * @brief  获取双缓冲状态（调试用）
 * @retval 覆盖计数（主循环处理慢导致的丢帧次数）
 */
uint32_t AX_SBUS_GetBufStatus(uint8_t *write_idx, uint8_t *read_idx, uint8_t *ready_flag)
{
    if (write_idx != NULL) {
        *write_idx = sbus_db.write_idx;
    }
    if (read_idx != NULL) {
        *read_idx = sbus_db.read_idx;
    }
    if (ready_flag != NULL) {
        *ready_flag = (sbus_db.ready[1] << 1) | sbus_db.ready[0];
    }
    return sbus_db.overflow_cnt;
}
