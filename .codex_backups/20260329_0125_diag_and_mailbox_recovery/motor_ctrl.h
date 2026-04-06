#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

void motor_ctrl_init(void);
void motor_ctrl_set_speed(float speed, float limit_cur);
void motor_ctrl_start_speed_test(float test_speed_rad_per_sec,
                                 float limit_cur,
                                 uint32_t run_hold_ms,
                                 uint32_t stop_hold_ms);
void motor_ctrl_stop_speed_test(void);
void motor_ctrl_task(void);
void motor_ctrl_on_can_rx(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef motor_ctrl_tx_test(void);

extern volatile HAL_StatusTypeDef g_can_tx_status;
extern volatile uint8_t g_motor_rx_seen;
extern volatile uint32_t g_motor_last_rx_id;
extern volatile uint32_t g_motor_last_rx_tick;
extern volatile uint32_t g_motor_last_tx_tick;
extern volatile uint32_t g_can_error_flags;
extern volatile uint32_t g_can_tx_pending_mask;
extern volatile uint32_t g_can_tx_free_level;
extern volatile uint8_t g_can_tx_stalled;
extern volatile uint8_t g_motor_run_mode;
extern volatile uint8_t g_motor_pattern;
extern volatile uint8_t g_motor_fault_bits;
extern volatile uint8_t g_motor_status_frame_type;
extern volatile float g_motor_feedback_speed_rad_per_sec;

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CTRL_H */
