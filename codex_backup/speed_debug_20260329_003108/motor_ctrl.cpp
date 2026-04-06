#include "Robstride.h"
#include "motor_ctrl.h"
#include "main.h"

namespace {
constexpr uint8_t kMotorCanId = 0x01U;
constexpr uint32_t kKeepalivePeriodMs = 200U;
constexpr uint32_t kControlPeriodMs = 20U;
constexpr uint32_t kTxStallThresholdMs = 100U;
constexpr uint32_t kStartupFeedbackTimeoutMs = 1000U;
constexpr uint32_t kFeedbackLostTimeoutMs = 500U;
constexpr float kTestStopSpeedRadPerSec = 0.0f;
constexpr float kDefaultTestSpeedRadPerSec = 1.0f;
constexpr float kDefaultTestCurrentLimitA = 2.0f;
constexpr float kMotorSpeedLimitRadPerSec = 20.0f;
constexpr float kMotorCurrentLimitA = 6.0f;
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

static uint32_t s_last_keepalive_tick = 0U;
static uint32_t s_last_control_tick = 0U;
static uint32_t s_speed_test_start_tick = 0U;
static uint32_t s_speed_phase_start_tick = 0U;
static SpeedTestPhase s_speed_test_phase = SPEED_TEST_FORWARD;
static uint8_t s_speed_test_enabled = 0U;
static uint8_t s_output_blocked = 0U;
static float s_test_speed_abs_rad_per_sec = kDefaultTestSpeedRadPerSec;
static float s_test_current_limit_a = kDefaultTestCurrentLimitA;
static uint32_t s_test_run_hold_ms = kDefaultRunHoldMs;
static uint32_t s_test_stop_hold_ms = kDefaultStopHoldMs;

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

    g_can_error_flags = HAL_CAN_GetError(&hcan1);
    g_can_tx_free_level = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
    g_can_tx_pending_mask = pending_mask;
    g_can_tx_stalled =
        (pending_mask != 0U) && ((now - g_motor_last_tx_tick) > kTxStallThresholdMs);
}

static void motor_ctrl_force_safe_stop(void)
{
    if (s_output_blocked != 0U) {
        return;
    }

    /* 一旦反馈丢失或 CAN 异常，就锁住输出，避免测试循环继续发速度指令。 */
    s_speed_test_enabled = 0U;
    s_output_blocked = 1U;
    motor1.RobStride_Motor_Speed_control(kTestStopSpeedRadPerSec, s_test_current_limit_a);
    motor1.Disenable_Motor(0U);
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
}

static uint8_t motor_ctrl_should_trip_safety(uint32_t now)
{
    if ((g_can_error_flags != HAL_CAN_ERROR_NONE) || (g_can_tx_stalled != 0U)) {
        return 1U;
    }

    if (s_speed_test_enabled == 0U) {
        return 0U;
    }

    if (g_motor_rx_seen != 0U) {
        return ((now - g_motor_last_rx_tick) > kFeedbackLostTimeoutMs) ? 1U : 0U;
    }

    return ((now - s_speed_test_start_tick) > kStartupFeedbackTimeoutMs) ? 1U : 0U;
}

extern "C" void motor_ctrl_init(void)
{
    HAL_Delay(500);

    /* Clear any latched fault once before enabling the motor. */
    motor1.Disenable_Motor(1U);
    HAL_Delay(20);
    motor1.Enable_Motor();
    motor1.Get_RobStride_Motor_parameter(0x7005);
    HAL_Delay(100);

    s_last_keepalive_tick = HAL_GetTick();
    s_last_control_tick = HAL_GetTick();
    s_speed_test_start_tick = HAL_GetTick();
    s_speed_phase_start_tick = HAL_GetTick();
    s_speed_test_phase = SPEED_TEST_FORWARD;
    s_speed_test_enabled = 0U;
    s_output_blocked = 0U;
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
}

extern "C" void motor_ctrl_set_speed(float speed, float limit_cur)
{
    g_can_tx_status = HAL_OK;
    s_test_current_limit_a = motor_ctrl_limit_current(limit_cur);
    motor1.RobStride_Motor_Speed_control(
        motor_ctrl_limit_speed(speed), s_test_current_limit_a);
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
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
    s_output_blocked = 0U;
    s_speed_test_enabled = 1U;
}

extern "C" void motor_ctrl_stop_speed_test(void)
{
    s_speed_test_enabled = 0U;
    motor_ctrl_set_speed(kTestStopSpeedRadPerSec, s_test_current_limit_a);
}

extern "C" void motor_ctrl_task(void)
{
    uint32_t now = HAL_GetTick();

    motor_ctrl_refresh_can_diag();

    if (motor_ctrl_should_trip_safety(now) != 0U) {
        motor_ctrl_force_safe_stop();
    }

    if (s_output_blocked != 0U) {
        return;
    }

    if ((now - s_last_keepalive_tick) >= kKeepalivePeriodMs) {
        s_last_keepalive_tick = now;
        g_can_tx_status = HAL_OK;
        motor1.Enable_Motor();
        motor1.Get_RobStride_Motor_parameter(0x7005);
        g_motor_last_tx_tick = HAL_GetTick();
        motor_ctrl_refresh_can_diag();
    }

    if ((now - s_last_control_tick) >= kControlPeriodMs) {
        s_last_control_tick = now;
        if (s_speed_test_enabled != 0U) {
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
    motor1.RobStride_Motor_Analysis(rx_data, rx_id);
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
