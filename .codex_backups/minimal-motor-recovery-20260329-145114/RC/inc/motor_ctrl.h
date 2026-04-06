#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

enum {
    MOTOR_CTRL_SETUP_IDLE = 0U,
    MOTOR_CTRL_SETUP_QUERY_RUN_MODE = 1U,
    MOTOR_CTRL_SETUP_SET_SPEED_MODE = 2U,
    MOTOR_CTRL_SETUP_ENABLE_MOTOR = 3U,
    MOTOR_CTRL_SETUP_ENABLE_REPORT = 4U,
    MOTOR_CTRL_SETUP_WAIT_MOTOR_RUN = 5U,
    MOTOR_CTRL_SETUP_SET_CURRENT_LIMIT = 6U,
    MOTOR_CTRL_SETUP_SET_ACCEL_LIMIT = 7U,
    MOTOR_CTRL_SETUP_READY = 8U,
    MOTOR_CTRL_SETUP_BLOCKED = 9U
};

enum {
    MOTOR_CTRL_TRIP_NONE = 0U,
    MOTOR_CTRL_TRIP_CAN_ERROR = 1U,
    MOTOR_CTRL_TRIP_TX_STALL = 2U,
    MOTOR_CTRL_TRIP_FEEDBACK_LOST = 3U,
    MOTOR_CTRL_TRIP_STARTUP_TIMEOUT = 4U
};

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
extern volatile uint8_t g_motor_setup_stage;
extern volatile uint8_t g_motor_safety_trip_reason;
extern volatile uint8_t g_motor_output_blocked;
extern volatile uint8_t g_motor_speed_test_enabled;
extern volatile uint8_t g_can_tx_recover_count;

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CTRL_H */
