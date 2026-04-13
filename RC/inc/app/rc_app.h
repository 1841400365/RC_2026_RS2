#ifndef RC_APP_H
#define RC_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app/rc_zero_test.h"
#include <stdint.h>

/**
 * @brief 应用层初始化入口
 *
 * @note
 * 1. 负责初始化遥控接收、位置控制、电机控制和应用层内部状态。
 * 2. 由 main() 在全部外设初始化完成后调用一次。
 */
void rc_app_init(void);

/**
 * @brief 应用层统一调度入口
 *
 * @note
 * 1. 内部自行读取 HAL_GetTick()，并按 1ms / 20ms / 100ms 节拍调度各子任务。
 * 2. main() 中只调用这个函数，不再展开业务逻辑。
 */
void rc_app_run(void);

uint8_t rc_app_request_zero_test_start(float zero_ref_rad);
void rc_app_request_zero_test_stop(void);
RcZeroTestState_t rc_app_get_zero_test_state(void);

#ifdef __cplusplus
}
#endif

#endif /* RC_APP_H */
