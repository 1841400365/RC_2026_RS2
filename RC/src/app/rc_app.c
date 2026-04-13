#include "app/rc_app.h"

#include "ax_sbus_c.h"
#include "comm/rc_host_cmd.h"
#include "config/rc_zero_ref_store.h"
#include "debug/rc_telemetry.h"
#include "debug_uart.h"
#include "input/rc_remote.h"
#include "motor_ctrl.h"
#include "motor_position.h"
#include "position_ctrl.h"

/* 调度周期参数 */
#define RC_APP_CONTROL_PERIOD_MS    1U
#define RC_APP_MOTOR_PERIOD_MS      20U
#define RC_APP_TELEMETRY_PERIOD_MS  100U

/* 单电机回零测试配置 */
#define RC_APP_ZERO_TEST_MOTOR_IDX                     0U
#define RC_APP_ZERO_TEST_KP                            4.0f
#define RC_APP_ZERO_TEST_KI                            0.3f
#define RC_APP_ZERO_TEST_KD                            0.0f
#define RC_APP_ZERO_TEST_INTEGRAL_LIMIT_RAD            5.0f
#define RC_APP_ZERO_TEST_SPEED_LIMIT_RAD_PER_SEC       1.5f
#define RC_APP_ZERO_TEST_COMMAND_CURRENT_LIMIT_A       2.0f
#define RC_APP_ZERO_TEST_TOLERANCE_RAD                 0.05f
#define RC_APP_ZERO_TEST_RAMP_TIME_MS                  2000U
#define RC_APP_ZERO_TEST_TIMEOUT_MS                    5000U

/* 遥控器通道映射。
 * 这里明确约定：数组下标 4 对应人类口径的 CH5。
 * 这样写是为了避免后面再出现“CH5 到底是 [4] 还是 [5]”的隐式约定错误。 */
#define RC_APP_SBUS_INDEX_CH5                          4U

/* 应用层内部状态，只允许本模块写入 */
static PositionController_t s_position_ctrl;
static MotorPosition_Unwrap s_motor_pos_unwrap;
static RcZeroTest_t s_zero_test;
static float s_target_position_rad = 0.0f;
static uint8_t s_has_motor_feedback = 0U;
static uint8_t s_control_armed = 0U;
static uint8_t s_rc_frame_updated = 0U;
static uint8_t s_zero_test_request_latched = 0U;
static uint8_t s_zero_test_was_active = 0U;
static RcZeroTestState_t s_last_reported_zero_test_state = RC_ZERO_TEST_STATE_IDLE;
static uint32_t s_last_control_tick_ms = 0U;
static uint32_t s_last_motor_tick_ms = 0U;
static uint32_t s_last_telemetry_tick_ms = 0U;
static uint16_t s_rc_channels[16];

static void rc_app_step_control_1ms(uint32_t now_tick_ms);
static void rc_app_step_motor_20ms(uint32_t now_tick_ms);
static void rc_app_step_failsafe(void);
static void rc_app_step_telemetry_100ms(uint32_t now_tick_ms);
static void rc_app_init_zero_test_config(void);
static void rc_app_reset_manual_position_loop(void);
static void rc_app_handle_zero_test_remote_request(void);
static void rc_app_step_manual_position_loop(void);
static void rc_app_step_host_command(void);
static uint8_t rc_app_try_get_current_motor_position_rad(float *out_position_rad);
static void rc_app_report_zero_ref_boot_state(void);
static void rc_app_report_zero_test_state_if_changed(void);
static const char *rc_app_zero_test_state_name(RcZeroTestState_t state);
static const char *rc_app_zero_test_error_reason(RcZeroTestState_t state,
                                                 RcZeroTestState_t previous_state);

void rc_app_init(void)
{
    s_target_position_rad = 0.0f;
    s_has_motor_feedback = 0U;
    s_control_armed = 0U;
    s_rc_frame_updated = 0U;
    s_zero_test_request_latched = 0U;
    s_zero_test_was_active = 0U;
    s_last_reported_zero_test_state = RC_ZERO_TEST_STATE_IDLE;
    s_last_control_tick_ms = 0U;
    s_last_motor_tick_ms = 0U;
    s_last_telemetry_tick_ms = 0U;

    AX_SBUS_EnableRxIT();
    rc_zero_ref_store_init();
    rc_host_cmd_init();
    motor_position_init(&s_motor_pos_unwrap);
    position_ctrl_init(&s_position_ctrl);
    position_ctrl_set_pid(&s_position_ctrl, 4.0f, 0.3f, 0.0f, 5.0f, 5.0f);

    rc_zero_test_init(&s_zero_test, RC_APP_ZERO_TEST_MOTOR_IDX);
    rc_app_init_zero_test_config();

    motor_ctrl_init();
    rc_telemetry_send_boot_text();
    rc_app_report_zero_ref_boot_state();
}

void rc_app_run(void)
{
    uint32_t now_tick_ms = HAL_GetTick();

    rc_app_step_host_command();
    rc_app_step_control_1ms(now_tick_ms);
    rc_app_step_motor_20ms(now_tick_ms);
    rc_app_step_failsafe();
    rc_app_step_telemetry_100ms(now_tick_ms);
}

uint8_t rc_app_request_zero_test_start(float zero_ref_rad)
{
    return rc_zero_test_request_start(&s_zero_test, zero_ref_rad);
}

void rc_app_request_zero_test_stop(void)
{
    rc_zero_test_request_stop(&s_zero_test);
}

RcZeroTestState_t rc_app_get_zero_test_state(void)
{
    return rc_zero_test_get_state(&s_zero_test);
}

/**
 * @brief 1ms 控制节拍
 * @param now_tick_ms 当前系统节拍，单位 ms
 *
 * @note
 * 1. 这里先处理遥控器 CH5 的回零测试触发，再决定当前由哪条控制链接管电机。
 * 2. 如果回零测试正在运行，手动位置环暂停，避免两条链同时写同一个电机目标。
 * 3. 这样写是为了保证“谁拥有目标、谁写速度命令”在代码里显式可见。
 */
static void rc_app_step_control_1ms(uint32_t now_tick_ms)
{
    if ((now_tick_ms - s_last_control_tick_ms) < RC_APP_CONTROL_PERIOD_MS) {
        return;
    }
    s_last_control_tick_ms = now_tick_ms;

    rc_app_handle_zero_test_remote_request();
    rc_app_report_zero_test_state_if_changed();

    if (rc_zero_test_is_active(&s_zero_test)) {
        rc_zero_test_step_1ms(&s_zero_test, now_tick_ms);
        rc_app_report_zero_test_state_if_changed();
        s_zero_test_was_active = 1U;
        return;
    }

    if (s_zero_test_was_active != 0U) {
        rc_app_reset_manual_position_loop();
        s_zero_test_was_active = 0U;
    }

    rc_app_step_manual_position_loop();
}

static void rc_app_step_motor_20ms(uint32_t now_tick_ms)
{
    if ((now_tick_ms - s_last_motor_tick_ms) < RC_APP_MOTOR_PERIOD_MS) {
        return;
    }

    s_last_motor_tick_ms = now_tick_ms;
    motor_ctrl_task();
}

static void rc_app_step_failsafe(void)
{
    uint8_t failsafe = 0U;
    uint8_t frame_lost = 0U;

    AX_SBUS_GetFlags(&failsafe, &frame_lost);
    (void)frame_lost;

    if (failsafe) {
        if (rc_zero_test_is_active(&s_zero_test)) {
            rc_zero_test_request_stop(&s_zero_test);
            debug_uart_print("ZT STOP: FAILSAFE\n");
            s_zero_test_request_latched = 0U;
            return;
        }

        s_target_position_rad = motor_position_get_rad(&s_motor_pos_unwrap);
    }
}

static void rc_app_step_telemetry_100ms(uint32_t now_tick_ms)
{
    extern volatile uint8_t g_motor_setup_done;
    extern volatile uint8_t g_motor_rx_seen;
    extern volatile uint8_t g_can_tx_stalled;

    uint16_t raw_encoder = 0U;
    int32_t raw_encoder_signed = 0;
    float debug_target_rad = 0.0f;
    float debug_actual_rad = 0.0f;
    float debug_output_speed_rad_per_sec = 0.0f;

    if ((now_tick_ms - s_last_telemetry_tick_ms) < RC_APP_TELEMETRY_PERIOD_MS) {
        return;
    }

    s_last_telemetry_tick_ms = now_tick_ms;
    raw_encoder = motor_ctrl_get_raw_encoder(0);
    raw_encoder_signed = (int32_t)raw_encoder - 32768;

    if (rc_zero_test_is_active(&s_zero_test)) {
        debug_target_rad = rc_zero_test_get_target_position_rad(&s_zero_test);
        debug_actual_rad = rc_zero_test_get_actual_position_rad(&s_zero_test);
        debug_output_speed_rad_per_sec = rc_zero_test_get_output_speed_rad_per_sec(&s_zero_test);
    } else {
        debug_target_rad = position_ctrl_get_target(&s_position_ctrl);
        debug_actual_rad = position_ctrl_get_actual(&s_position_ctrl);
        debug_output_speed_rad_per_sec = s_position_ctrl.output_vel;
    }

    rc_telemetry_send_position_status(debug_target_rad,
                                      debug_actual_rad,
                                      debug_output_speed_rad_per_sec,
                                      g_motor_setup_done,
                                      g_motor_rx_seen,
                                      g_can_tx_stalled,
                                      raw_encoder_signed);
}

static void rc_app_init_zero_test_config(void)
{
    RcZeroTestConfig_t zero_test_config;

    zero_test_config.kp = RC_APP_ZERO_TEST_KP;
    zero_test_config.ki = RC_APP_ZERO_TEST_KI;
    zero_test_config.kd = RC_APP_ZERO_TEST_KD;
    zero_test_config.integral_limit_rad = RC_APP_ZERO_TEST_INTEGRAL_LIMIT_RAD;
    zero_test_config.return_speed_limit_rad_per_sec = RC_APP_ZERO_TEST_SPEED_LIMIT_RAD_PER_SEC;
    zero_test_config.command_current_limit_a = RC_APP_ZERO_TEST_COMMAND_CURRENT_LIMIT_A;
    zero_test_config.zero_tolerance_rad = RC_APP_ZERO_TEST_TOLERANCE_RAD;
    zero_test_config.ramp_time_ms = RC_APP_ZERO_TEST_RAMP_TIME_MS;
    zero_test_config.timeout_ms = RC_APP_ZERO_TEST_TIMEOUT_MS;

    rc_zero_test_set_config(&s_zero_test, &zero_test_config);
}

/**
 * @brief 处理遥控器 CH5 的单电机回零测试触发
 *
 * @note
 * 1. CH5 高档位触发启动，回到非高档位时停止。
 * 2. 这里做上升沿锁存，是为了避免开关保持在高位时每个 1ms 周期都重复重启状态机。
 * 3. 当前零点参考角先使用 `RC_APP_ZERO_TEST_REF_RAD` 常量，后续可替换成上位机设零结果。
 */
/**
 * @brief 处理遥控器 CH5 的单电机回零测试触发
 *
 * @note
 * 1. CH5 高档位触发启动，回到非高档位时停止。
 * 2. 这里做上升沿锁存，是为了避免开关保持在高位时每个 1ms 周期都重复重启状态机。
 * 3. 当前回零目标不再使用编译期常量，而是使用上电时从 Flash 读出的已保存零点。
 */
static void rc_app_handle_zero_test_remote_request(void)
{
    uint8_t has_new_frame = 0U;
    uint8_t zero_test_requested = 0U;
    float zero_ref_rad = 0.0f;

    s_rc_frame_updated = 0U;
    has_new_frame = AX_SBUS_GetRxData(s_rc_channels);
    if (has_new_frame == 0U) {
        return;
    }
    s_rc_frame_updated = 1U;

    zero_test_requested = rc_remote_is_zero_test_requested(s_rc_channels[RC_APP_SBUS_INDEX_CH5]);

    if ((zero_test_requested != 0U) && (s_zero_test_request_latched == 0U)) {
        if (!rc_zero_ref_store_is_valid()) {
            s_zero_test_request_latched = 1U;
            debug_uart_print("ZT BLOCKED: ZERO_REF_NOT_SAVED\n");
            return;
        }

        zero_ref_rad = rc_zero_ref_store_get_zero_ref_rad();
        if (!rc_zero_test_request_start(&s_zero_test, zero_ref_rad)) {
            s_zero_test_request_latched = 1U;
            debug_uart_print("ZT BLOCKED: REQUEST_REJECTED\n");
            return;
        }

        debug_uart_printf("ZT START OK: ref=%.4f rad\n", zero_ref_rad);
        s_zero_test_request_latched = 1U;
        return;
    }

    if ((zero_test_requested == 0U) && (s_zero_test_request_latched != 0U)) {
        if (rc_zero_test_is_active(&s_zero_test)) {
            debug_uart_print("ZT STOP: CH5_LOW\n");
        }
        rc_zero_test_request_stop(&s_zero_test);
        s_zero_test_request_latched = 0U;
    }
}

/**
 * @brief 原有手动位置环控制链
 *
 * @note
 * 1. 这条链只在“单电机回零测试未接管电机”时运行。
 * 2. 它负责读取 CH1 增量，做位置环，再把速度命令发给电机 0。
 */
static void rc_app_step_manual_position_loop(void)
{
    uint16_t raw_encoder = 0U;
    float actual_position_rad = 0.0f;

    if (!motor_ctrl_is_comm_ok(0)) {
        s_position_ctrl.output_vel = 0.0f;
        return;
    }

    raw_encoder = motor_ctrl_get_raw_encoder(0);

    if (s_has_motor_feedback == 0U) {
        motor_position_reset(&s_motor_pos_unwrap);
        s_has_motor_feedback = 1U;
    }

    motor_position_update(&s_motor_pos_unwrap, raw_encoder);
    actual_position_rad = motor_position_get_rad(&s_motor_pos_unwrap);
    position_ctrl_update_feedback(&s_position_ctrl, actual_position_rad);

    if (s_control_armed == 0U) {
        s_target_position_rad = actual_position_rad;
        position_ctrl_set_target(&s_position_ctrl, s_target_position_rad);
        s_position_ctrl.output_vel = 0.0f;

        if (motor_ctrl_is_motor_ready(0)) {
            s_control_armed = 1U;
        }
        return;
    }

    if (s_rc_frame_updated != 0U) {
        s_target_position_rad += rc_remote_calc_position_delta_rad(s_rc_channels[0]);
    }
    position_ctrl_set_target(&s_position_ctrl, s_target_position_rad);
    motor_ctrl_set_speed(position_ctrl_run(&s_position_ctrl), 2.0f);
}

/**
 * @brief 回零测试结束后，重置手动位置环内部状态
 *
 * @note
 * 回零测试和手动位置环都会维护自己的位置解卷绕与位置环状态。
 * 如果回零测试结束后不重置这里的状态，手动链会拿着旧积分和旧目标继续运行，
 * 可能导致退出测试瞬间又给电机一个不该有的速度命令。
 */
static void rc_app_reset_manual_position_loop(void)
{
    s_target_position_rad = 0.0f;
    s_has_motor_feedback = 0U;
    s_control_armed = 0U;
    s_rc_frame_updated = 0U;

    motor_position_reset(&s_motor_pos_unwrap);
    position_ctrl_init(&s_position_ctrl);
    position_ctrl_set_pid(&s_position_ctrl, 4.0f, 0.3f, 0.0f, 5.0f, 5.0f);
}

static void rc_app_step_host_command(void)
{
    RcHostCmd_t host_cmd;
    HAL_StatusTypeDef save_status = HAL_OK;
    RcZeroRefState_t zero_ref_state;
    float current_position_rad = 0.0f;

    if (!rc_host_cmd_fetch(&host_cmd)) {
        return;
    }

    if (host_cmd.type == RC_HOST_CMD_ZERO_SAVE_CURRENT) {
        if (!rc_app_try_get_current_motor_position_rad(&current_position_rad)) {
            debug_uart_print("ZERO SAVE FAIL: NO_MOTOR_FEEDBACK\n");
            return;
        }

        save_status = rc_zero_ref_store_save(current_position_rad);
        if (save_status == HAL_OK) {
            debug_uart_printf("ZERO SAVE OK: ref=%.4f rad\n", current_position_rad);
        } else {
            debug_uart_printf("ZERO SAVE FAIL: status=%d\n", (int)save_status);
        }
        return;
    }

    if (host_cmd.type == RC_HOST_CMD_ZERO_SET_RAD) {
        save_status = rc_zero_ref_store_save(host_cmd.value_rad);
        if (save_status == HAL_OK) {
            debug_uart_printf("ZERO SET OK: ref=%.4f rad\n", host_cmd.value_rad);
        } else {
            debug_uart_printf("ZERO SET FAIL: status=%d\n", (int)save_status);
        }
        return;
    }

    if (host_cmd.type == RC_HOST_CMD_ZERO_GET) {
        zero_ref_state = rc_zero_ref_store_get_state();
        if (zero_ref_state.is_valid != 0U) {
            debug_uart_printf("ZERO GET: SAVED ref=%.4f rad\n",
                              zero_ref_state.zero_ref_rad);
        } else {
            debug_uart_print("ZERO GET: EMPTY\n");
        }
        return;
    }

    if (host_cmd.type == RC_HOST_CMD_ZERO_CLEAR) {
        save_status = rc_zero_ref_store_clear();
        if (save_status == HAL_OK) {
            debug_uart_print("ZERO CLEAR OK: EMPTY\n");
        } else {
            debug_uart_printf("ZERO CLEAR FAIL: status=%d\n", (int)save_status);
        }
    }
}

static uint8_t rc_app_try_get_current_motor_position_rad(float *out_position_rad)
{
    if (out_position_rad == NULL) {
        return 0U;
    }

    if (rc_zero_test_is_active(&s_zero_test)) {
        *out_position_rad = rc_zero_test_get_actual_position_rad(&s_zero_test);
        return 1U;
    }

    if (s_has_motor_feedback == 0U) {
        return 0U;
    }

    *out_position_rad = position_ctrl_get_actual(&s_position_ctrl);
    return 1U;
}

static void rc_app_report_zero_ref_boot_state(void)
{
    RcZeroRefState_t zero_ref_state = rc_zero_ref_store_get_state();

    if (zero_ref_state.is_valid != 0U) {
        debug_uart_printf("ZERO LOAD: SAVED ref=%.4f rad\n", zero_ref_state.zero_ref_rad);
        return;
    }

    debug_uart_print("ZERO LOAD: EMPTY\n");
}

static void rc_app_report_zero_test_state_if_changed(void)
{
    RcZeroTestState_t current_state = rc_zero_test_get_state(&s_zero_test);
    RcZeroTestState_t previous_state = s_last_reported_zero_test_state;
    const char *error_reason = NULL;

    if (current_state == previous_state) {
        return;
    }

    s_last_reported_zero_test_state = current_state;
    error_reason = rc_app_zero_test_error_reason(current_state, previous_state);
    if (error_reason != NULL) {
        debug_uart_printf("ZT FAIL: %s\n", error_reason);
    }
    debug_uart_printf("ZT STATE: %s\n", rc_app_zero_test_state_name(current_state));
}

static const char *rc_app_zero_test_state_name(RcZeroTestState_t state)
{
    switch (state) {
        case RC_ZERO_TEST_STATE_IDLE:
            return "IDLE";
        case RC_ZERO_TEST_STATE_WAIT_READY:
            return "WAIT_READY";
        case RC_ZERO_TEST_STATE_CALC_TARGET:
            return "CALC_TARGET";
        case RC_ZERO_TEST_STATE_RETURNING:
            return "RETURNING";
        case RC_ZERO_TEST_STATE_HOLDING:
            return "HOLDING";
        case RC_ZERO_TEST_STATE_ERROR_LIMIT:
            return "ERROR_LIMIT";
        case RC_ZERO_TEST_STATE_ERROR_TIMEOUT:
            return "ERROR_TIMEOUT";
        case RC_ZERO_TEST_STATE_ERROR_COMM:
            return "ERROR_COMM";
        default:
            return "UNKNOWN";
    }
}

static const char *rc_app_zero_test_error_reason(RcZeroTestState_t state,
                                                 RcZeroTestState_t previous_state)
{
    switch (state) {
        case RC_ZERO_TEST_STATE_ERROR_LIMIT:
            return "NEAREST_TARGET_EXCEEDS_PI";
        case RC_ZERO_TEST_STATE_ERROR_TIMEOUT:
            if (previous_state == RC_ZERO_TEST_STATE_WAIT_READY) {
                return "WAIT_READY_TIMEOUT";
            }
            return "RETURN_TIMEOUT";
        case RC_ZERO_TEST_STATE_ERROR_COMM:
            if (previous_state == RC_ZERO_TEST_STATE_WAIT_READY) {
                return "MOTOR_NOT_READY_OR_COMM_NOT_OK";
            }
            return "MOTOR_COMM_LOST";
        default:
            return NULL;
    }
}
