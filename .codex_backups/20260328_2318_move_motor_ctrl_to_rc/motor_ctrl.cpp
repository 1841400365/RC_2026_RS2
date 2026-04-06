#include "Robstride.h"
#include "motor_ctrl.h"
#include "main.h"

namespace {
constexpr uint8_t kMotorCanId = 0x01U;
/* 周期性重发使能帧和查询帧，便于持续观察总线状态。 */
constexpr uint32_t kKeepalivePeriodMs = 200U;
/* 速度环测试发送周期。 */
constexpr uint32_t kControlPeriodMs = 20U;
/* 如果发送帧长时间挂在邮箱里，就认为总线层可能有故障。 */
constexpr uint32_t kTxStallThresholdMs = 100U;
/* 私有协议速度环测试参数：先正转，再停，再反转，再停。 */
constexpr bool kEnableSpeedLoopTest = true;
constexpr float kTestForwardSpeedRadPerSec = 1.0f;
constexpr float kTestReverseSpeedRadPerSec = -1.0f;
constexpr float kTestStopSpeedRadPerSec = 0.0f;
constexpr float kTestCurrentLimitA = 2.0f;
constexpr uint32_t kForwardHoldMs = 3000U;
constexpr uint32_t kStopHoldMs = 1500U;
constexpr uint32_t kReverseHoldMs = 3000U;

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
static uint32_t s_speed_phase_start_tick = 0U;
static SpeedTestPhase s_speed_test_phase = SPEED_TEST_FORWARD;

static float motor_ctrl_get_test_speed_command(void)
{
    uint32_t elapsed_ms = HAL_GetTick() - s_speed_phase_start_tick;

    switch (s_speed_test_phase) {
    case SPEED_TEST_FORWARD:
        if (elapsed_ms >= kForwardHoldMs) {
            s_speed_test_phase = SPEED_TEST_STOP_AFTER_FORWARD;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return kTestForwardSpeedRadPerSec;

    case SPEED_TEST_STOP_AFTER_FORWARD:
        if (elapsed_ms >= kStopHoldMs) {
            s_speed_test_phase = SPEED_TEST_REVERSE;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return kTestStopSpeedRadPerSec;

    case SPEED_TEST_REVERSE:
        if (elapsed_ms >= kReverseHoldMs) {
            s_speed_test_phase = SPEED_TEST_STOP_AFTER_REVERSE;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return kTestReverseSpeedRadPerSec;

    case SPEED_TEST_STOP_AFTER_REVERSE:
    default:
        if (elapsed_ms >= kStopHoldMs) {
            s_speed_test_phase = SPEED_TEST_FORWARD;
            s_speed_phase_start_tick = HAL_GetTick();
        }
        return kTestStopSpeedRadPerSec;
    }
}

static void motor_ctrl_refresh_can_diag(void)
{
    uint32_t now = HAL_GetTick();
    /* 检查是否存在“请求发送后仍长时间占用”的发送邮箱。 */
    uint32_t pending_mask = HAL_CAN_IsTxMessagePending(
        &hcan1,
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);

    /* 这些诊断量会被 main.c 读取，用来驱动 RGB 指示灯。 */
    g_can_error_flags = HAL_CAN_GetError(&hcan1);
    g_can_tx_free_level = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
    g_can_tx_pending_mask = pending_mask;
    g_can_tx_stalled =
        (pending_mask != 0U) && ((now - g_motor_last_tx_tick) > kTxStallThresholdMs);
}

extern "C" void motor_ctrl_init(void)
{
    HAL_Delay(500);
    /* 先请求电机进入运行状态，再读取一个已知参数确认链路通畅。 */
    motor1.Enable_Motor();
    motor1.Get_RobStride_Motor_parameter(0x7005);
    HAL_Delay(100);
    s_last_keepalive_tick = HAL_GetTick();
    s_last_control_tick = HAL_GetTick();
    s_speed_phase_start_tick = HAL_GetTick();
    s_speed_test_phase = SPEED_TEST_FORWARD;
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
}

extern "C" void motor_ctrl_set_speed(float speed, float limit_cur)
{
    g_can_tx_status = HAL_OK;
    motor1.RobStride_Motor_Speed_control(speed, limit_cur);
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
}

extern "C" void motor_ctrl_task(void)
{
    uint32_t now = HAL_GetTick();

    /* 即使当前不发运动指令，也持续刷新 CAN 控制器诊断信息。 */
    motor_ctrl_refresh_can_diag();

    if ((now - s_last_keepalive_tick) >= kKeepalivePeriodMs) {
        s_last_keepalive_tick = now;
        g_can_tx_status = HAL_OK;
        /* 周期性发送轻量保活帧，让反馈和灯态保持更新。 */
        motor1.Enable_Motor();
        motor1.Get_RobStride_Motor_parameter(0x7005);
        g_motor_last_tx_tick = HAL_GetTick();
        motor_ctrl_refresh_can_diag();
    }

    if ((now - s_last_control_tick) >= kControlPeriodMs) {
        s_last_control_tick = now;
        if (kEnableSpeedLoopTest) {
            /* 使用私有协议速度模式做一个低速往返测试，便于确认速度环已跑通。 */
            motor_ctrl_set_speed(motor_ctrl_get_test_speed_command(), kTestCurrentLimitA);
        }
    }
}

extern "C" void motor_ctrl_on_can_rx(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    uint32_t rx_id;

    /* 从 FIFO0 中真正取出一帧数据；如果不调用这个函数，
       回调虽然会触发，但我们拿不到实际的 CAN 数据。 */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    /* 电机反馈可能是标准帧，也可能是扩展帧，这里统一取出对应 ID。 */
    rx_id = (rx_header.IDE == CAN_ID_EXT) ? rx_header.ExtId : rx_header.StdId;
    g_motor_last_rx_id = rx_id;
    g_motor_last_rx_tick = HAL_GetTick();
    g_motor_rx_seen = 1U;
    /* 让厂家提供的协议库把原始 CAN 数据解析成电机状态。 */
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
    /* Type=0x03 对应私有协议里的“电机使能”帧。 */
    tx_header.ExtId = (0x03UL << 24) | (0xFDUL << 8) | kMotorCanId;
    tx_header.TransmitGlobalTime = DISABLE;

    g_can_tx_status = HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &mailbox);
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
    return g_can_tx_status;
}
