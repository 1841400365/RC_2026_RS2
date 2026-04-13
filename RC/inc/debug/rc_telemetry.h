#ifndef RC_TELEMETRY_H
#define RC_TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief 发送应用层启动文本
 */
void rc_telemetry_send_boot_text(void);

/**
 * @brief 发送位置控制调试帧
 * @param target_rad 目标位置，单位 rad
 * @param actual_rad 实际位置，单位 rad
 * @param output_vel_rad_per_sec 位置环输出速度，单位 rad/s
 * @param motor_setup_done 电机初始化完成标志
 * @param motor_rx_seen 是否收到过反馈
 * @param can_tx_stalled CAN 发送是否卡住
 * @param raw_encoder_signed 居中有符号原始编码器值
 *
 * @note
 * 输出格式继续保持 VOFA+ FireWater 单行 CSV，不改上位机解析口径。
 */
void rc_telemetry_send_position_status(float target_rad,
                                       float actual_rad,
                                       float output_vel_rad_per_sec,
                                       uint8_t motor_setup_done,
                                       uint8_t motor_rx_seen,
                                       uint8_t can_tx_stalled,
                                       int32_t raw_encoder_signed);

#ifdef __cplusplus
}
#endif

#endif /* RC_TELEMETRY_H */
