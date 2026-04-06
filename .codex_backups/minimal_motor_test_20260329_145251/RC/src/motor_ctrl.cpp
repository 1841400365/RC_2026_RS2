#include "Robstride.h"
#include "motor_ctrl.h"
#include "main.h"

namespace {
constexpr uint8_t kMotorCanId = 0x01U;
constexpr uint32_t kSetupPeriodMs = 50U;
constexpr uint32_t kStatusPollPeriodMs = 100U;
constexpr uint32_t kControlPeriodMs = 20U;
constexpr uint32_t kTxStallThresholdMs = 100U;
constexpr uint32_t kTxRecoveryGraceMs = 150U;
constexpr uint32_t kStartupFeedbackTimeoutMs = 2000U;
constexpr uint32_t kFeedbackLostTimeoutMs = 1000U;
constexpr float kTestStopSpeedRadPerSec = 0.0f;
constexpr float kDefaultTestSpeedRadPerSec = 2.0f;
constexpr float kDefaultTestCurrentLimitA = 3.0f;
constexpr float kDefaultAccelLimitRadPerSec2 = 10.0f;
constexpr float kMotorSpeedLimitRadPerSec = 20.0f;
constexpr float kMotorCurrentLimitA = 6.0f;
constexpr float kStatusSpeedMinRadPerSec = -44.0f;
constexpr float kStatusSpeedMaxRadPerSec = 44.0f;
constexpr uint32_t kDefaultRunHoldMs = 3000U;
constexpr uint32_t kDefaultStopHoldMs = 1500U;

enum SpeedTestPhase {
    SPEED_TEST_FORWARD = 0,
    SPEED_TEST_STOP_AFTER_FORWARD,
    SPEED_TEST_REVERSE,
    SPEED_TEST_STOP_AFTER_REVERSE
};
}

static RobStride_Motor motor1(kMotorCanId, false);

volatile HAL_StatusTypeDef g_can_tx_status = HAL_OK;
volatile uint8_t g_motor_rx_seen = 0U;
volatile uint32_t g_motor_last_rx_id = 0U;
volatile uint32_t g_motor_last_rx_tick = 0U;
volatile uint32_t g_motor_last_tx_tick = 0U;
volatile uint32_t g_can_error_flags = HAL_CAN_ERROR_NONE;
volatile uint32_t g_can_tx_pending_mask = 0U;
volatile uint32_t g_can_tx_free_level = 3U;
volatile uint8_t g_can_tx_stalled = 0U;
volatile uint8_t g_motor_run_mode = 0U;
volatile uint8_t g_motor_pattern = 0U;
volatile uint8_t g_motor_fault_bits = 0U;
volatile uint8_t g_motor_status_frame_type = 0U;
volatile float g_motor_feedback_speed_rad_per_sec = 0.0f;
volatile uint8_t g_motor_setup_stage = MOTOR_CTRL_SETUP_IDLE;
volatile uint8_t g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_NONE;
volatile uint8_t g_motor_output_blocked = 0U;
volatile uint8_t g_motor_speed_test_enabled = 0U;
volatile uint8_t g_can_tx_recover_count = 0U;

static uint32_t s_last_setup_tick = 0U;
static uint32_t s_last_control_tick = 0U;
static uint32_t s_last_status_poll_tick = 0U;
static uint32_t s_speed_test_start_tick = 0U;
static uint32_t s_speed_phase_start_tick = 0U;
static SpeedTestPhase s_speed_test_phase = SPEED_TEST_FORWARD;
static uint8_t s_speed_test_enabled = 0U;
static uint8_t s_output_blocked = 0U;
static uint8_t s_setup_round_robin = 0U;
static uint8_t s_tx_stall_recovery_attempted = 0U;
static uint8_t s_speed_mode_ready = 0U;
static uint8_t s_current_limit_ready = 0U;
static uint8_t s_accel_limit_ready = 0U;
static uint8_t s_proactive_report_ready = 0U;
static uint32_t s_tx_stall_recovery_tick = 0U;
static float s_test_speed_abs_rad_per_sec = kDefaultTestSpeedRadPerSec;
static float s_test_current_limit_a = kDefaultTestCurrentLimitA;
static uint32_t s_test_run_hold_ms = kDefaultRunHoldMs;
static uint32_t s_test_stop_hold_ms = kDefaultStopHoldMs;

static void motor_ctrl_set_setup_stage(uint8_t stage)
{
    g_motor_setup_stage = stage;
}

static void motor_ctrl_set_output_blocked(uint8_t blocked)
{
    s_output_blocked = blocked;
    g_motor_output_blocked = blocked;

    if (blocked != 0U) {
        motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_BLOCKED);
    }
}

static void motor_ctrl_set_speed_test_enabled(uint8_t enabled)
{
    s_speed_test_enabled = enabled;
    g_motor_speed_test_enabled = enabled;
}

static float motor_ctrl_absf(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float motor_ctrl_clamp(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }

    if (value > max_value) {
        return max_value;
    }

    return value;
}

static float motor_ctrl_uint16_to_float(
    uint16_t value, float min_value, float max_value, uint16_t bits)
{
    uint32_t span = (1UL << bits) - 1UL;
    float offset = max_value - min_value;
    return (offset * (float)(value & span) / (float)span) + min_value;
}

static float motor_ctrl_limit_speed(float speed_rad_per_sec)
{
    /* 把测试速度约束在协议允许范围内，避免参数填错后直接打满。 */
    return motor_ctrl_clamp(
        speed_rad_per_sec, -kMotorSpeedLimitRadPerSec, kMotorSpeedLimitRadPerSec);
}

static float motor_ctrl_limit_current(float limit_cur)
{
    if (limit_cur <= 0.0f) {
        return kDefaultTestCurrentLimitA;
    }

    return motor_ctrl_clamp(limit_cur, 0.0f, kMotorCurrentLimitA);
}

static float motor_ctrl_get_positive_test_speed(void)
{
    return motor_ctrl_absf(s_test_speed_abs_rad_per_sec);
}

static float motor_ctrl_get_test_speed_command(void)
{
    uint32_t elapsed_ms = HAL_GetTick() - s_speed_phase_start_tick;
    float positive_speed = motor_ctrl_get_positive_test_speed();

    switch (s_speed_test_phase) {
    case SPEED_TEST_FORWARD:
        if (elapsed_ms >= s_test_run_hold_ms) {
            s_speed_test_phase = SPEED_TEST_STOP_AFTER_FORWARD;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return positive_speed;

    case SPEED_TEST_STOP_AFTER_FORWARD:
        if (elapsed_ms >= s_test_stop_hold_ms) {
            s_speed_test_phase = SPEED_TEST_REVERSE;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return kTestStopSpeedRadPerSec;

    case SPEED_TEST_REVERSE:
        if (elapsed_ms >= s_test_run_hold_ms) {
            s_speed_test_phase = SPEED_TEST_STOP_AFTER_REVERSE;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return -positive_speed;

    case SPEED_TEST_STOP_AFTER_REVERSE:
    default:
        if (elapsed_ms >= s_test_stop_hold_ms) {
            s_speed_test_phase = SPEED_TEST_FORWARD;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return kTestStopSpeedRadPerSec;
    }
}

static void motor_ctrl_refresh_can_diag(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t pending_mask = HAL_CAN_IsTxMessagePending(
        &hcan1,
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    uint32_t free_level = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);

    g_can_error_flags = HAL_CAN_GetError(&hcan1);
    g_can_tx_free_level = free_level;
    g_can_tx_pending_mask = pending_mask;
    g_can_tx_stalled =
        (pending_mask != 0U) && (free_level == 0U) &&
        ((now - g_motor_last_tx_tick) > kTxStallThresholdMs);

    if (g_can_tx_stalled == 0U) {
        s_tx_stall_recovery_attempted = 0U;
    }
}

static uint8_t motor_ctrl_can_send_now(void)
{
    return (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) ? 1U : 0U;
}

static void motor_ctrl_mark_tx(void)
{
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
}

static uint8_t motor_ctrl_is_speed_mode_active(void)
{
    return (motor1.drw.run_mode.data == Speed_control_mode) ? 1U : 0U;
}

static uint8_t motor_ctrl_is_motor_running_state(void)
{
    return (g_motor_pattern == 2U) ? 1U : 0U;
}

static void motor_ctrl_reset_setup_state(void)
{
    s_setup_round_robin = 0U;
    s_speed_mode_ready = 0U;
    s_current_limit_ready = 0U;
    s_accel_limit_ready = 0U;
    s_proactive_report_ready = 0U;
    motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_QUERY_RUN_MODE);
}

static void motor_ctrl_service_tx_stall_recovery(uint32_t now)
{
    if (g_can_tx_stalled == 0U) {
        return;
    }

    if (s_tx_stall_recovery_attempted != 0U) {
        return;
    }

    /* 先释放卡住的发送邮箱，再给速度模式建链过程一次自恢复机会。 */
    if (HAL_CAN_AbortTxRequest(
            &hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2) != HAL_OK) {
        return;
    }

    s_tx_stall_recovery_attempted = 1U;
    s_tx_stall_recovery_tick = now;
    g_can_tx_recover_count++;
    motor_ctrl_refresh_can_diag();

    if (motor_ctrl_can_send_now() != 0U) {
        motor_ctrl_reset_setup_state();
        s_last_setup_tick = now - kSetupPeriodMs;
        s_last_status_poll_tick = now - kStatusPollPeriodMs;
    }
}

static void motor_ctrl_service_setup(uint32_t now)
{
    if ((now - s_last_setup_tick) < kSetupPeriodMs) {
        return;
    }

    if (motor_ctrl_can_send_now() == 0U) {
        return;
    }

    s_last_setup_tick = now;

    if (motor_ctrl_is_speed_mode_active() == 0U) {
        /* 先轮流查询运行模式、切到速度模式、再发一次使能。
           这样每次只占 1 个邮箱，避免第一次上电就把后面的关键帧挤掉。 */
        switch (s_setup_round_robin) {
        case 0:
            motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_QUERY_RUN_MODE);
            motor1.Get_RobStride_Motor_parameter(0x7005);
            break;
        case 1:
            motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_SET_SPEED_MODE);
            motor1.Set_RobStride_Motor_parameter(0x7005, Speed_control_mode, Set_mode);
            break;
        case 2:
        default:
            motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_ENABLE_MOTOR);
            motor1.Enable_Motor();
            break;
        }

        s_setup_round_robin = (uint8_t)((s_setup_round_robin + 1U) % 3U);
        motor_ctrl_mark_tx();
        return;
    }

    s_speed_mode_ready = 1U;

    if (s_proactive_report_ready == 0U) {
        motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_ENABLE_REPORT);
        motor1.RobStride_Motor_ProactiveEscalationSet(1U);
        s_proactive_report_ready = 1U;
        motor_ctrl_mark_tx();
        return;
    }

    if (motor_ctrl_is_motor_running_state() == 0U) {
        motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_WAIT_MOTOR_RUN);
        motor1.Enable_Motor();
        motor_ctrl_mark_tx();
        return;
    }

    if (s_current_limit_ready == 0U) {
        motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_SET_CURRENT_LIMIT);
        motor1.Set_RobStride_Motor_parameter(0x7018, s_test_current_limit_a, Set_parameter);
        s_current_limit_ready = 1U;
        motor_ctrl_mark_tx();
        return;
    }

    if (s_accel_limit_ready == 0U) {
        motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_SET_ACCEL_LIMIT);
        motor1.Set_RobStride_Motor_parameter(
            0x7022, kDefaultAccelLimitRadPerSec2, Set_parameter);
        s_accel_limit_ready = 1U;
        motor_ctrl_mark_tx();
        return;
    }

    motor_ctrl_set_setup_stage(MOTOR_CTRL_SETUP_READY);
}

static void motor_ctrl_service_status_poll(uint32_t now)
{
    if ((now - s_last_status_poll_tick) < kStatusPollPeriodMs) {
        return;
    }

    if (motor_ctrl_can_send_now() == 0U) {
        return;
    }

    s_last_status_poll_tick = now;

    if (motor_ctrl_is_speed_mode_active() != 0U) {
        /* 轮询实际转速，既能保活 RX 指示，也能证明速度模式真的在响应。 */
        motor1.Get_RobStride_Motor_parameter(0x701B);
    } else {
        motor1.Get_RobStride_Motor_parameter(0x7005);
    }

    motor_ctrl_mark_tx();
}

static void motor_ctrl_update_status_diag_from_rx(const uint8_t *rx_data, uint32_t rx_id)
{
    uint32_t frame_type = (rx_id >> 24) & 0x3FUL;
    uint32_t motor_id = (rx_id >> 8) & 0xFFUL;

    if ((motor_id != kMotorCanId) || ((frame_type != 2U) && (frame_type != 24U))) {
        return;
    }

    g_motor_status_frame_type = (uint8_t)frame_type;
    g_motor_fault_bits = (uint8_t)((rx_id >> 16) & 0x3FUL);
    g_motor_pattern = (uint8_t)((rx_id >> 22) & 0x03UL);
    g_motor_feedback_speed_rad_per_sec = motor_ctrl_uint16_to_float(
        (uint16_t)((rx_data[2] << 8) | rx_data[3]),
        kStatusSpeedMinRadPerSec,
        kStatusSpeedMaxRadPerSec,
        16U);
}

static void motor_ctrl_force_safe_stop(void)
{
    if (s_output_blocked != 0U) {
        return;
    }

    /* 一旦反馈丢失或 CAN 异常，就锁住输出，避免测试循环继续发速度指令。 */
    motor_ctrl_set_speed_test_enabled(0U);
    motor_ctrl_set_output_blocked(1U);

    if (motor_ctrl_can_send_now() != 0U) {
        motor1.Set_RobStride_Motor_parameter(0x700A, kTestStopSpeedRadPerSec, Set_parameter);
        motor_ctrl_mark_tx();
    }

    if (motor_ctrl_can_send_now() != 0U) {
        motor1.Disenable_Motor(0U);
        motor_ctrl_mark_tx();
    }
}

static uint8_t motor_ctrl_should_trip_safety(uint32_t now)
{
    g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_NONE;

    if ((g_can_error_flags != HAL_CAN_ERROR_NONE) || (g_can_tx_stalled != 0U)) {
        if (g_can_error_flags != HAL_CAN_ERROR_NONE) {
            g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_CAN_ERROR;
            return 1U;
        }

        if ((s_tx_stall_recovery_attempted != 0U) &&
            ((now - s_tx_stall_recovery_tick) > kTxRecoveryGraceMs)) {
            g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_TX_STALL;
            return 1U;
        }

        return 0U;
    }

    if (s_speed_test_enabled == 0U) {
        return 0U;
    }

    if (g_motor_rx_seen != 0U) {
        if ((now - g_motor_last_rx_tick) > kFeedbackLostTimeoutMs) {
            g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_FEEDBACK_LOST;
            return 1U;
        }

        return 0U;
    }

    if ((now - s_speed_test_start_tick) > kStartupFeedbackTimeoutMs) {
        g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_STARTUP_TIMEOUT;
        return 1U;
    }

    return 0U;
}

extern "C" void motor_ctrl_init(void)
{
    HAL_Delay(500);

    /* Clear any latched fault once before enabling the motor. */
    motor1.Disenable_Motor(1U);
    HAL_Delay(20);
    motor1.Enable_Motor();
    motor_ctrl_mark_tx();
    motor1.Get_RobStride_Motor_parameter(0x7005);
    motor_ctrl_mark_tx();
    HAL_Delay(100);

    s_last_setup_tick = HAL_GetTick();
    s_last_control_tick = HAL_GetTick();
    s_last_status_poll_tick = HAL_GetTick();
    s_speed_test_start_tick = HAL_GetTick();
    s_speed_phase_start_tick = HAL_GetTick();
    s_speed_test_phase = SPEED_TEST_FORWARD;
    motor_ctrl_set_speed_test_enabled(0U);
    motor_ctrl_set_output_blocked(0U);
    g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_NONE;
    s_tx_stall_recovery_attempted = 0U;
    s_tx_stall_recovery_tick = 0U;
    g_can_tx_recover_count = 0U;
    motor_ctrl_reset_setup_state();
    motor_ctrl_refresh_can_diag();
}

extern "C" void motor_ctrl_set_speed(float speed, float limit_cur)
{
    s_test_current_limit_a = motor_ctrl_limit_current(limit_cur);

    if (motor_ctrl_can_send_now() == 0U) {
        g_can_tx_status = HAL_BUSY;
        motor_ctrl_refresh_can_diag();
        return;
    }

    g_can_tx_status = HAL_OK;
    motor1.Set_RobStride_Motor_parameter(
        0x700A, motor_ctrl_limit_speed(speed), Set_parameter);
    motor_ctrl_mark_tx();
}

extern "C" void motor_ctrl_start_speed_test(float test_speed_rad_per_sec,
                                            float limit_cur,
                                            uint32_t run_hold_ms,
                                            uint32_t stop_hold_ms)
{
    s_test_speed_abs_rad_per_sec = motor_ctrl_absf(
        motor_ctrl_limit_speed(test_speed_rad_per_sec));
    s_test_current_limit_a = motor_ctrl_limit_current(limit_cur);
    s_test_run_hold_ms = (run_hold_ms > 0U) ? run_hold_ms : kDefaultRunHoldMs;
    s_test_stop_hold_ms = (stop_hold_ms > 0U) ? stop_hold_ms : kDefaultStopHoldMs;
    s_speed_test_start_tick = HAL_GetTick();
    s_speed_phase_start_tick = HAL_GetTick();
    s_speed_test_phase = SPEED_TEST_FORWARD;
    motor_ctrl_set_output_blocked(0U);
    g_motor_safety_trip_reason = MOTOR_CTRL_TRIP_NONE;
    s_tx_stall_recovery_attempted = 0U;
    s_tx_stall_recovery_tick = 0U;
    motor_ctrl_reset_setup_state();
    motor_ctrl_set_speed_test_enabled(1U);
}

extern "C" void motor_ctrl_stop_speed_test(void)
{
    motor_ctrl_set_speed_test_enabled(0U);
    motor_ctrl_set_speed(kTestStopSpeedRadPerSec, s_test_current_limit_a);
}

extern "C" void motor_ctrl_task(void)
{
    uint32_t now = HAL_GetTick();

    motor_ctrl_refresh_can_diag();
    motor_ctrl_service_tx_stall_recovery(now);

    if (motor_ctrl_should_trip_safety(now) != 0U) {
        motor_ctrl_force_safe_stop();
    }

    if (s_output_blocked != 0U) {
        return;
    }

    motor_ctrl_service_setup(now);
    motor_ctrl_service_status_poll(now);

    if ((now - s_last_control_tick) >= kControlPeriodMs) {
        s_last_control_tick = now;
        if ((s_speed_test_enabled != 0U) && (motor_ctrl_is_speed_mode_active() != 0U) &&
            (s_current_limit_ready != 0U) && (s_accel_limit_ready != 0U)) {
            motor_ctrl_set_speed(motor_ctrl_get_test_speed_command(), s_test_current_limit_a);
        }
    }
}

extern "C" void motor_ctrl_on_can_rx(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    uint32_t rx_id;

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    rx_id = (rx_header.IDE == CAN_ID_EXT) ? rx_header.ExtId : rx_header.StdId;
    g_motor_last_rx_id = rx_id;
    g_motor_last_rx_tick = HAL_GetTick();
    g_motor_rx_seen = 1U;
    motor_ctrl_update_status_diag_from_rx(rx_data, rx_id);
    motor1.RobStride_Motor_Analysis(rx_data, rx_id);
    g_motor_run_mode = (uint8_t)motor1.drw.run_mode.data;
    if (((rx_id >> 24) & 0x3FUL) == 17U) {
        g_motor_feedback_speed_rad_per_sec = motor1.drw.mechVel.data;
    }
}

extern "C" HAL_StatusTypeDef motor_ctrl_tx_test(void)
{
    CAN_TxHeaderTypeDef tx_header;
    uint8_t tx_data[8] = {0};
    uint32_t mailbox;

    tx_header.IDE = CAN_ID_EXT;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8;
    tx_header.ExtId = (0x03UL << 24) | (0xFDUL << 8) | kMotorCanId;
    tx_header.TransmitGlobalTime = DISABLE;

    g_can_tx_status = HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &mailbox);
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
    return g_can_tx_status;
}
