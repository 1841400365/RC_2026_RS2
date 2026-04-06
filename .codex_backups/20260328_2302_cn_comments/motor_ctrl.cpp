#include "Robstride.h"
#include "motor_ctrl.h"
#include "main.h"

namespace {
constexpr uint8_t kMotorCanId = 0x01U;
/* We periodically re-send enable/query frames so the bus state stays visible. */
constexpr uint32_t kKeepalivePeriodMs = 200U;
/* Test-motion hook; left disabled until hardware bring-up is confirmed safe. */
constexpr uint32_t kControlPeriodMs = 20U;
/* If a frame stays pending too long, we treat it as a bus-level fault. */
constexpr uint32_t kTxStallThresholdMs = 100U;
constexpr bool kEnableTestMotion = false;
constexpr float kTestSpeedRadPerSec = 0.5f;
constexpr float kTestCurrentLimitA = 1.0f;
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

static void motor_ctrl_refresh_can_diag(void)
{
    uint32_t now = HAL_GetTick();
    /* Check whether any TX mailbox is still busy after we asked CAN to send. */
    uint32_t pending_mask = HAL_CAN_IsTxMessagePending(
        &hcan1,
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);

    /* These values are read by main.c to drive the RGB diagnostic LED. */
    g_can_error_flags = HAL_CAN_GetError(&hcan1);
    g_can_tx_free_level = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
    g_can_tx_pending_mask = pending_mask;
    g_can_tx_stalled =
        (pending_mask != 0U) && ((now - g_motor_last_tx_tick) > kTxStallThresholdMs);
}

extern "C" void motor_ctrl_init(void)
{
    HAL_Delay(500);
    /* Ask the motor to enter the running state, then query a known parameter. */
    motor1.Enable_Motor();
    motor1.Get_RobStride_Motor_parameter(0x7005);
    HAL_Delay(100);
    s_last_keepalive_tick = HAL_GetTick();
    s_last_control_tick = HAL_GetTick();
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

    /* Refresh controller-level diagnostics even when we are not sending motion. */
    motor_ctrl_refresh_can_diag();

    if ((now - s_last_keepalive_tick) >= kKeepalivePeriodMs) {
        s_last_keepalive_tick = now;
        g_can_tx_status = HAL_OK;
        /* Re-send a lightweight keepalive so feedback and LED state stay fresh. */
        motor1.Enable_Motor();
        motor1.Get_RobStride_Motor_parameter(0x7005);
        g_motor_last_tx_tick = HAL_GetTick();
        motor_ctrl_refresh_can_diag();
    }

    if ((now - s_last_control_tick) >= kControlPeriodMs) {
        s_last_control_tick = now;
        if (kEnableTestMotion) {
            motor_ctrl_set_speed(kTestSpeedRadPerSec, kTestCurrentLimitA);
        }
    }
}

extern "C" void motor_ctrl_on_can_rx(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    uint32_t rx_id;

    /* Pull one frame out of FIFO0; without this call the callback only rings
       the bell, it does not hand us the actual CAN payload. */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    /* The motor may answer with either a standard or extended identifier. */
    rx_id = (rx_header.IDE == CAN_ID_EXT) ? rx_header.ExtId : rx_header.StdId;
    g_motor_last_rx_id = rx_id;
    g_motor_last_rx_tick = HAL_GetTick();
    g_motor_rx_seen = 1U;
    /* Let the vendor library decode raw CAN bytes into motor state fields. */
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
    /* Type=0x03 is the private-protocol "enable motor" frame. */
    tx_header.ExtId = (0x03UL << 24) | (0xFDUL << 8) | kMotorCanId;
    tx_header.TransmitGlobalTime = DISABLE;

    g_can_tx_status = HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &mailbox);
    g_motor_last_tx_tick = HAL_GetTick();
    motor_ctrl_refresh_can_diag();
    return g_can_tx_status;
}
