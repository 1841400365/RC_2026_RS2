#include "app/rc_zero_test.h"

#include "motor_ctrl.h"
#include <math.h>
#include <string.h>

#define RC_ZERO_TEST_DEFAULT_KP                      4.0f
#define RC_ZERO_TEST_DEFAULT_KI                      0.3f
#define RC_ZERO_TEST_DEFAULT_KD                      0.0f
#define RC_ZERO_TEST_DEFAULT_INTEGRAL_LIMIT_RAD      5.0f
#define RC_ZERO_TEST_DEFAULT_SPEED_LIMIT_RAD_PER_SEC 1.5f
#define RC_ZERO_TEST_DEFAULT_COMMAND_CURRENT_LIMIT_A 2.0f
#define RC_ZERO_TEST_DEFAULT_TOLERANCE_RAD           0.05f
#define RC_ZERO_TEST_DEFAULT_RAMP_TIME_MS            2000U
#define RC_ZERO_TEST_DEFAULT_TIMEOUT_MS              5000U

static void rc_zero_test_apply_pid_config(RcZeroTest_t *io_test);
static void rc_zero_test_reset_runtime(RcZeroTest_t *io_test);
static uint8_t rc_zero_test_update_feedback(RcZeroTest_t *io_test);
static float rc_zero_test_calc_ramp_target_rad(const RcZeroTest_t *test, uint32_t now_tick_ms);
static void rc_zero_test_output_zero_speed(const RcZeroTest_t *test);

void rc_zero_test_init(RcZeroTest_t *io_test, uint8_t motor_idx)
{
    if (io_test == NULL) {
        return;
    }

    memset(io_test, 0, sizeof(*io_test));

    io_test->motor_idx = motor_idx;
    io_test->state = RC_ZERO_TEST_STATE_IDLE;

    io_test->config.kp = RC_ZERO_TEST_DEFAULT_KP;
    io_test->config.ki = RC_ZERO_TEST_DEFAULT_KI;
    io_test->config.kd = RC_ZERO_TEST_DEFAULT_KD;
    io_test->config.integral_limit_rad = RC_ZERO_TEST_DEFAULT_INTEGRAL_LIMIT_RAD;
    io_test->config.return_speed_limit_rad_per_sec = RC_ZERO_TEST_DEFAULT_SPEED_LIMIT_RAD_PER_SEC;
    io_test->config.command_current_limit_a = RC_ZERO_TEST_DEFAULT_COMMAND_CURRENT_LIMIT_A;
    io_test->config.zero_tolerance_rad = RC_ZERO_TEST_DEFAULT_TOLERANCE_RAD;
    io_test->config.ramp_time_ms = RC_ZERO_TEST_DEFAULT_RAMP_TIME_MS;
    io_test->config.timeout_ms = RC_ZERO_TEST_DEFAULT_TIMEOUT_MS;

    motor_position_init(&io_test->motor_pos_unwrap);
    position_ctrl_init(&io_test->position_ctrl);
    rc_zero_test_apply_pid_config(io_test);
}

void rc_zero_test_set_config(RcZeroTest_t *io_test, const RcZeroTestConfig_t *config)
{
    if ((io_test == NULL) || (config == NULL)) {
        return;
    }

    io_test->config = *config;
    rc_zero_test_apply_pid_config(io_test);
}

void rc_zero_test_request_stop(RcZeroTest_t *io_test)
{
    if (io_test == NULL) {
        return;
    }

    rc_zero_test_output_zero_speed(io_test);
    rc_zero_test_reset_runtime(io_test);
    io_test->state = RC_ZERO_TEST_STATE_IDLE;
}

uint8_t rc_zero_test_request_start(RcZeroTest_t *io_test, float zero_ref_rad)
{
    if (io_test == NULL) {
        return 0U;
    }

    rc_zero_test_request_stop(io_test);
    io_test->zero_ref_rad = zero_ref_rad;
    io_test->state = RC_ZERO_TEST_STATE_WAIT_READY;
    return 1U;
}

void rc_zero_test_step_1ms(RcZeroTest_t *io_test, uint32_t now_tick_ms)
{
    uint32_t elapsed_motion_ms = 0U;

    if (io_test == NULL) {
        return;
    }

    if (io_test->state == RC_ZERO_TEST_STATE_IDLE) {
        return;
    }

    if (io_test->state == RC_ZERO_TEST_STATE_WAIT_READY) {
        if (io_test->request_tick_ms == 0U) {
            io_test->request_tick_ms = now_tick_ms;
        }

        if ((now_tick_ms - io_test->request_tick_ms) > io_test->config.timeout_ms) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_TIMEOUT;
            return;
        }

        if (!motor_ctrl_is_comm_ok(io_test->motor_idx) ||
            !motor_ctrl_is_motor_ready(io_test->motor_idx)) {
            rc_zero_test_output_zero_speed(io_test);
            return;
        }

        if (!rc_zero_test_update_feedback(io_test)) {
            rc_zero_test_output_zero_speed(io_test);
            return;
        }

        io_test->state = RC_ZERO_TEST_STATE_CALC_TARGET;
    }

    if (io_test->state == RC_ZERO_TEST_STATE_CALC_TARGET) {
        if (!rc_zero_test_update_feedback(io_test)) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_COMM;
            return;
        }

        if (!position_ctrl_calc_nearest_stand_target(io_test->actual_position_rad,
                                                     io_test->zero_ref_rad,
                                                     &io_test->safe_target_rad,
                                                     &io_test->target_delta_rad)) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_LIMIT;
            return;
        }

        io_test->ramp_start_rad = io_test->actual_position_rad;
        io_test->command_target_rad = io_test->actual_position_rad;
        io_test->motion_start_tick_ms = now_tick_ms;
        position_ctrl_set_target(&io_test->position_ctrl, io_test->actual_position_rad);
        io_test->state = RC_ZERO_TEST_STATE_RETURNING;
    }

    if (io_test->state == RC_ZERO_TEST_STATE_RETURNING) {
        if (!motor_ctrl_is_comm_ok(io_test->motor_idx)) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_COMM;
            return;
        }

        if (!rc_zero_test_update_feedback(io_test)) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_COMM;
            return;
        }

        elapsed_motion_ms = now_tick_ms - io_test->motion_start_tick_ms;
        if (elapsed_motion_ms > io_test->config.timeout_ms) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_TIMEOUT;
            return;
        }

        io_test->command_target_rad = rc_zero_test_calc_ramp_target_rad(io_test, now_tick_ms);
        position_ctrl_set_target(&io_test->position_ctrl, io_test->command_target_rad);
        motor_ctrl_set_speed_motor(io_test->motor_idx,
                                   position_ctrl_run(&io_test->position_ctrl),
                                   io_test->config.command_current_limit_a);

        if ((elapsed_motion_ms >= io_test->config.ramp_time_ms) &&
            (fabsf(io_test->actual_position_rad - io_test->safe_target_rad) <=
             io_test->config.zero_tolerance_rad)) {
            io_test->state = RC_ZERO_TEST_STATE_HOLDING;
        }
        return;
    }

    if (io_test->state == RC_ZERO_TEST_STATE_HOLDING) {
        if (!motor_ctrl_is_comm_ok(io_test->motor_idx)) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_COMM;
            return;
        }

        if (!rc_zero_test_update_feedback(io_test)) {
            rc_zero_test_output_zero_speed(io_test);
            io_test->state = RC_ZERO_TEST_STATE_ERROR_COMM;
            return;
        }

        io_test->command_target_rad = io_test->safe_target_rad;
        position_ctrl_set_target(&io_test->position_ctrl, io_test->safe_target_rad);
        motor_ctrl_set_speed_motor(io_test->motor_idx,
                                   position_ctrl_run(&io_test->position_ctrl),
                                   io_test->config.command_current_limit_a);
        return;
    }

    rc_zero_test_output_zero_speed(io_test);
}

RcZeroTestState_t rc_zero_test_get_state(const RcZeroTest_t *test)
{
    if (test == NULL) {
        return RC_ZERO_TEST_STATE_IDLE;
    }

    return test->state;
}

uint8_t rc_zero_test_is_active(const RcZeroTest_t *test)
{
    if (test == NULL) {
        return 0U;
    }

    return (test->state != RC_ZERO_TEST_STATE_IDLE) ? 1U : 0U;
}

float rc_zero_test_get_actual_position_rad(const RcZeroTest_t *test)
{
    if (test == NULL) {
        return 0.0f;
    }

    return test->actual_position_rad;
}

float rc_zero_test_get_target_position_rad(const RcZeroTest_t *test)
{
    if (test == NULL) {
        return 0.0f;
    }

    return test->command_target_rad;
}

float rc_zero_test_get_output_speed_rad_per_sec(const RcZeroTest_t *test)
{
    if (test == NULL) {
        return 0.0f;
    }

    return test->position_ctrl.output_vel;
}

static void rc_zero_test_apply_pid_config(RcZeroTest_t *io_test)
{
    if (io_test == NULL) {
        return;
    }

    position_ctrl_set_pid(&io_test->position_ctrl,
                          io_test->config.kp,
                          io_test->config.ki,
                          io_test->config.kd,
                          io_test->config.integral_limit_rad,
                          io_test->config.return_speed_limit_rad_per_sec);
}

static void rc_zero_test_reset_runtime(RcZeroTest_t *io_test)
{
    if (io_test == NULL) {
        return;
    }

    io_test->has_feedback = 0U;
    io_test->request_tick_ms = 0U;
    io_test->motion_start_tick_ms = 0U;
    io_test->actual_position_rad = 0.0f;
    io_test->command_target_rad = 0.0f;
    io_test->safe_target_rad = 0.0f;
    io_test->target_delta_rad = 0.0f;
    io_test->ramp_start_rad = 0.0f;

    motor_position_reset(&io_test->motor_pos_unwrap);
    position_ctrl_init(&io_test->position_ctrl);
    rc_zero_test_apply_pid_config(io_test);
}

static uint8_t rc_zero_test_update_feedback(RcZeroTest_t *io_test)
{
    uint16_t raw_encoder = 0U;

    if (io_test == NULL) {
        return 0U;
    }

    if (!motor_ctrl_is_comm_ok(io_test->motor_idx)) {
        return 0U;
    }

    raw_encoder = motor_ctrl_get_raw_encoder(io_test->motor_idx);

    if (io_test->has_feedback == 0U) {
        motor_position_reset(&io_test->motor_pos_unwrap);
        io_test->has_feedback = 1U;
    }

    motor_position_update(&io_test->motor_pos_unwrap, raw_encoder);
    io_test->actual_position_rad = motor_position_get_rad(&io_test->motor_pos_unwrap);
    position_ctrl_update_feedback(&io_test->position_ctrl, io_test->actual_position_rad);
    return 1U;
}

static float rc_zero_test_calc_ramp_target_rad(const RcZeroTest_t *test, uint32_t now_tick_ms)
{
    float progress = 1.0f;
    uint32_t elapsed_ms = 0U;

    if (test == NULL) {
        return 0.0f;
    }

    if (test->config.ramp_time_ms == 0U) {
        return test->safe_target_rad;
    }

    elapsed_ms = now_tick_ms - test->motion_start_tick_ms;
    if (elapsed_ms < test->config.ramp_time_ms) {
        progress = (float)elapsed_ms / (float)test->config.ramp_time_ms;
    }

    return test->ramp_start_rad +
           (test->safe_target_rad - test->ramp_start_rad) * progress;
}

static void rc_zero_test_output_zero_speed(const RcZeroTest_t *test)
{
    if (test == NULL) {
        return;
    }

    motor_ctrl_set_speed_motor(test->motor_idx,
                               0.0f,
                               test->config.command_current_limit_a);
}
