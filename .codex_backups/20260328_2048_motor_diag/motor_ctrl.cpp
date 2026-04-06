#include "Robstride.h"
#include "motor_ctrl.h"
#include "main.h"

static RobStride_Motor motor1(0x01, false);  /* CAN ID=0x01，扩展协议速度模式 */

/* 发送结果诊断：0=成功，非0=HAL错误码，可通过调试器或LED观察 */
volatile HAL_StatusTypeDef g_can_tx_status = HAL_OK;

extern "C" void motor_ctrl_init(void)
{
    HAL_Delay(500);        /* 等电机 CAN 节点上电稳定 */
    motor1.Enable_Motor(); /* 发使能帧 0x03 */
    HAL_Delay(100);
}

extern "C" void motor_ctrl_set_speed(float speed, float limit_cur)
{
    motor1.RobStride_Motor_Speed_control(speed, limit_cur);
}

/* 诊断函数：直接发一帧最简单的扩展帧，检查邮箱是否可用 */
extern "C" HAL_StatusTypeDef motor_ctrl_tx_test(void)
{
    CAN_TxHeaderTypeDef txHeader;
    uint8_t txData[8] = {0};
    uint32_t mailbox;

    txHeader.IDE = CAN_ID_EXT;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = 8;
    txHeader.ExtId = (0x03UL << 24) | (0xFDUL << 8) | 0x01UL;  /* 使能帧：Type=3, Master=0xFD, Motor=0x01 */
    txHeader.TransmitGlobalTime = DISABLE;

    g_can_tx_status = HAL_CAN_AddTxMessage(&hcan1, &txHeader, txData, &mailbox);
    return g_can_tx_status;
}
