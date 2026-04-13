#ifndef RC_ZERO_REF_STORE_H
#define RC_ZERO_REF_STORE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

/**
 * @brief 持久化零点配置状态
 *
 * @note
 * 1. `is_valid` 为 1 表示 Flash 中已有可用零点。
 * 2. `zero_ref_rad` 单位为 rad，供 CH5 回零测试直接使用。
 */
typedef struct {
    uint8_t is_valid;
    float zero_ref_rad;
} RcZeroRefState_t;

void rc_zero_ref_store_init(void);
RcZeroRefState_t rc_zero_ref_store_get_state(void);
uint8_t rc_zero_ref_store_is_valid(void);
float rc_zero_ref_store_get_zero_ref_rad(void);
HAL_StatusTypeDef rc_zero_ref_store_save(float zero_ref_rad);
HAL_StatusTypeDef rc_zero_ref_store_clear(void);

#ifdef __cplusplus
}
#endif

#endif /* RC_ZERO_REF_STORE_H */
