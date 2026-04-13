#ifndef RC_ZERO_TEST_H
#define RC_ZERO_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "motor_position.h"
#include "position_ctrl.h"
#include <stdint.h>

typedef enum {
    RC_ZERO_TEST_STATE_IDLE = 0,
    RC_ZERO_TEST_STATE_WAIT_READY,
    RC_ZERO_TEST_STATE_CALC_TARGET,
    RC_ZERO_TEST_STATE_RETURNING,
    RC_ZERO_TEST_STATE_HOLDING,
    RC_ZERO_TEST_STATE_ERROR_LIMIT,
    RC_ZERO_TEST_STATE_ERROR_TIMEOUT,
    RC_ZERO_TEST_STATE_ERROR_COMM
} RcZeroTestState_t;

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral_limit_rad;
    float return_speed_limit_rad_per_sec;
    float command_current_limit_a;
    float zero_tolerance_rad;
    uint32_t ramp_time_ms;
    uint32_t timeout_ms;
} RcZeroTestConfig_t;

typedef struct {
    uint8_t motor_idx;
    uint8_t has_feedback;
    RcZeroTestState_t state;

    uint32_t request_tick_ms;
    uint32_t motion_start_tick_ms;

    float zero_ref_rad;
    float actual_position_rad;
    float command_target_rad;
    float safe_target_rad;
    float target_delta_rad;
    float ramp_start_rad;

    RcZeroTestConfig_t config;
    MotorPosition_Unwrap motor_pos_unwrap;
    PositionController_t position_ctrl;
} RcZeroTest_t;

void rc_zero_test_init(RcZeroTest_t *io_test, uint8_t motor_idx);
void rc_zero_test_set_config(RcZeroTest_t *io_test, const RcZeroTestConfig_t *config);
uint8_t rc_zero_test_request_start(RcZeroTest_t *io_test, float zero_ref_rad);
void rc_zero_test_request_stop(RcZeroTest_t *io_test);
void rc_zero_test_step_1ms(RcZeroTest_t *io_test, uint32_t now_tick_ms);

RcZeroTestState_t rc_zero_test_get_state(const RcZeroTest_t *test);
uint8_t rc_zero_test_is_active(const RcZeroTest_t *test);
float rc_zero_test_get_actual_position_rad(const RcZeroTest_t *test);
float rc_zero_test_get_target_position_rad(const RcZeroTest_t *test);
float rc_zero_test_get_output_speed_rad_per_sec(const RcZeroTest_t *test);

#ifdef __cplusplus
}
#endif

#endif /* RC_ZERO_TEST_H */
