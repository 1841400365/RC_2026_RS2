//
// Created by 琚海峰 on 2026/4/19.
//

#ifndef RC_2026_RS2_MOTOR_CONTROL_H
#define RC_2026_RS2_MOTOR_CONTROL_H

#include <stdint.h>
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

void rs_motor_driver_init(void);
void motor_enable(uint8_t motor_idx);
uint8_t motor_enable_chk(uint8_t motor_idx);
uint8_t motor_enable_all_chk(void);
void motor_on_rx(uint8_t can_id, uint32_t tick_ms);
void motor_on_can_rx(CAN_HandleTypeDef *hcan);

#ifdef __cplusplus
}
#endif

#endif //RC_2026_RS2_MOTOR_CONTROL_H
