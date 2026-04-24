/**
 * @file    ax_sbus_c.h
 * @brief   SBUS/DBUS接收驱动头文件 - 双缓冲版本
 * @note    适配RoboMaster C型开发板DBUS接口 (USART3_PC11)
 * @usage   1. CubeMX配置USART3为Asynchronous模式，参数：100000/9位/2停止位/偶校验
 *         2. 使能USART3全局中断
 *         3. 在main.c中包含本头文件
 *         4. 在stm32f4xx_it.c的USART3_IRQHandler中调用 AX_SBUS_IRQHandler()
 */

#ifndef __AX_SBUS_H
#define __AX_SBUS_H

#include "stm32f4xx_hal.h"
#include "usart.h"

#ifdef __cplusplus
extern "C" {
#endif

/* SBUS数据定义 */
#define SBUS_RECV_MAX       25      /* SBUS帧长度: 25字节 */
#define SBUS_CHANNEL_NUM    16      /* 通道数量: 16个 */
#define SBUS_BUF_NUM        2       /* 双缓冲数量 */

/**
 * @brief  USART3中断服务函数中的SBUS处理（在stm32f4xx_it.c的USART3_IRQHandler中调用）
 * @param  无
 * @retval 无
 * @note   必须在HAL_UART_IRQHandler(&huart3)之前调用
 */
void AX_SBUS_IRQHandler(void);

/**
 * @brief  获取接收到的遥控器通道数据（双缓冲版本）
 * @param  pbuf: 通道数据缓冲区 (16个通道，每个11位，范围0~2047)
 * @retval 0-无新数据, 1-成功读取
 * @note   读取后会切换到另一个缓冲区，不会阻塞中断
 */
uint8_t AX_SBUS_GetRxData(uint16_t *pbuf);

/**
 * @brief  获取SBUS标志位状态
 * @param  failsafe: 故障保护标志指针 (可为NULL)
 * @param  frame_lost: 帧丢失标志指针 (可为NULL)
 * @retval 标志字节值 (bit0=ch17, bit1=ch18, bit2=frame_lost, bit3=failsafe)
 */
uint8_t AX_SBUS_GetFlags(uint8_t *failsafe, uint8_t *frame_lost);

/**
 * @brief  获取原始SBUS帧数据（双缓冲版本）
 * @param  pbuf: 缓冲区指针
 * @param  len: 缓冲区长度
 * @retval 复制的字节数
 */
uint8_t AX_SBUS_GetRawData(uint8_t *pbuf, uint8_t len);

/**
 * @brief  检查是否有新数据到来
 * @param  无
 * @retval 0-无新数据, 1-有新数据
 */
uint8_t AX_SBUS_IsNewData(void);

/**
 * @brief  使能USART3接收中断（在MX_USART3_UART_Init后调用）
 * @param  无
 * @retval 无
 * @note   CubeMX默认不开启具体的中断类型，需要手动使能RXNE和IDLE
 */
void AX_SBUS_EnableRxIT(void);

/**
 * @brief  获取双缓冲状态（调试用）
 * @param  write_idx: 当前写入缓冲区索引指针
 * @param  read_idx: 当前读取缓冲区索引指针
 * @param  ready_flag: 就绪标志指针
 * @retval 覆盖计数（表示丢了多少帧）
 */
uint32_t AX_SBUS_GetBufStatus(uint8_t *write_idx, uint8_t *read_idx, uint8_t *ready_flag);

#ifdef __cplusplus
}
#endif

#endif /* __AX_SBUS_H */
