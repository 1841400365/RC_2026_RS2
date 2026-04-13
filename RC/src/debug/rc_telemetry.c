#include "debug/rc_telemetry.h"

#include "debug_uart.h"

/**
 * @brief 发送应用层启动文本
 */
void rc_telemetry_send_boot_text(void)
{
    debug_uart_print("\n=== Position Control App ===\n");
    debug_uart_print("SBUS Ready\n");
    debug_uart_print("Motor Position Init OK\n");
    debug_uart_print("Position Ctrl Init OK\n");
    debug_uart_print("Motor Init OK\n");
    debug_uart_print("Host Cmd: ZS | ZG | ZC | ZR=0.1234\n");
    debug_uart_print("Host Cmd: space/lowercase also accepted\n");
    debug_uart_print("CH5 High: Start Zero Test to saved ref\n");
    debug_uart_print("CH5 Low : Stop Zero Test\n");
    debug_uart_print("System Ready!\n\n");
}

/**
 * @brief 发送位置控制调试帧
 * @param target_rad 目标位置，单位 rad
 * @param actual_rad 实际位置，单位 rad
 * @param output_vel_rad_per_sec 位置环输出速度，单位 rad/s
 * @param motor_setup_done 电机初始化完成标志
 * @param motor_rx_seen 是否收到过反馈
 * @param can_tx_stalled CAN 发送是否卡住
 * @param raw_encoder_signed 居中有符号原始编码器值
 */
void rc_telemetry_send_position_status(float target_rad,
                                       float actual_rad,
                                       float output_vel_rad_per_sec,
                                       uint8_t motor_setup_done,
                                       uint8_t motor_rx_seen,
                                       uint8_t can_tx_stalled,
                                       int32_t raw_encoder_signed)
{
    float error_rad = target_rad - actual_rad;

    debug_uart_printf("%d,%d,%d,%d,%d,%d,%d,%ld\n",
                      (int)(target_rad * 1000.0f),
                      (int)(actual_rad * 1000.0f),
                      (int)(error_rad * 1000.0f),
                      (int)(output_vel_rad_per_sec * 1000.0f),
                      (int)motor_setup_done,
                      (int)motor_rx_seen,
                      (int)can_tx_stalled,
                      (long)raw_encoder_signed);
}
