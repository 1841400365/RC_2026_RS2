#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

void motor_ctrl_init(void);
void motor_ctrl_set_speed(float speed, float limit_cur);
HAL_StatusTypeDef motor_ctrl_tx_test(void);

extern volatile HAL_StatusTypeDef g_can_tx_status;

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CTRL_H */
