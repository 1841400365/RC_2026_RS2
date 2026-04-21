#ifndef RC_2026_RS2_CAN_RECEIVE_H
#define RC_2026_RS2_CAN_RECEIVE_H

#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * CAN 接收层只负责收包和分发。
 * 不负责电机业务判断，不负责控制策略。
 */
void can_receive_on_irq(CAN_HandleTypeDef *hcan);

#ifdef __cplusplus
}
#endif

#endif
