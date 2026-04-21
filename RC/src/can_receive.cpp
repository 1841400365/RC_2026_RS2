#include "can_receive.h"
#include "motor_control.h"
#include <string.h>

extern "C" void can_receive_on_irq(CAN_HandleTypeDef *hcan)
{
    /* hd: 当前接收帧头 */
    CAN_RxHeaderTypeDef hd;
    /* dat: 当前接收数据 */
    uint8_t dat[8];
    /* now_ms: 当前系统 tick */
    uint32_t now_ms = 0U;

    if (hcan == 0) {
        return;
    }

    /*
     * IRQ 里尽量快，只做：
     * 1. 从 FIFO 取帧
     * 2. 转交给 motor_control
     */
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U) {
        memset(&hd, 0, sizeof(hd));
        memset(dat, 0, sizeof(dat));

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hd, dat) != HAL_OK) {
            return;
        }

        now_ms = HAL_GetTick();
        motor_control_on_can_frame(&hd, dat, now_ms);
    }
}
