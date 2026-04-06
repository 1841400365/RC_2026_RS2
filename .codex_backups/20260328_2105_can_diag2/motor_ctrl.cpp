#include "Robstride.h"
#include "motor_ctrl.h"
#include "main.h"

namespace {
constexpr uint8_t kMotorCanId = 0x01U;
constexpr uint32_t kKeepalivePeriodMs = 200U;
constexpr uint32_t kControlPeriodMs = 20U;
constexpr bool kEnableTestMotion = false;
constexpr float kTestSpeedRadPerSec = 0.5f;
constexpr float kTestCurrentLimitA = 1.0f;
}

static RobStride_Motor motor1(kMotorCanId, false);

volatile HAL_StatusTypeDef g_can_tx_status = HAL_OK;
volatile uint8_t g_motor_rx_seen = 0U;
volatile uint32_t g_motor_last_rx_id = 0U;
volatile uint32_t g_motor_last_rx_tick = 0U;

static uint32_t s_last_keepalive_tick = 0U;
static uint32_t s_last_control_tick = 0U;

extern "C" void motor_ctrl_init(void)
{
    HAL_Delay(500);
    motor1.Enable_Motor();
    motor1.Get_RobStride_Motor_parameter(0x7005);
    HAL_Delay(100);
    s_last_keepalive_tick = HAL_GetTick();
    s_last_control_tick = HAL_GetTick();
}

extern "C" void motor_ctrl_set_speed(float speed, float limit_cur)
{
    g_can_tx_status = HAL_OK;
    motor1.RobStride_Motor_Speed_control(speed, limit_cur);
}

extern "C" void motor_ctrl_task(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - s_last_keepalive_tick) >= kKeepalivePeriodMs) {
        s_last_keepalive_tick = now;
        g_can_tx_status = HAL_OK;
        motor1.Enable_Motor();
        motor1.Get_RobStride_Motor_parameter(0x7005);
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
    return g_can_tx_status;
}
