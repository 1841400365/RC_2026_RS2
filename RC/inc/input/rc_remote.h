#ifndef RC_REMOTE_H
#define RC_REMOTE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief 根据 SBUS 通道值计算位置目标增量
 * @param sbus_ch0 遥控器通道 0 原始值
 * @return 目标位置增量，单位 rad
 *
 * @note
 * 1. 返回 0 表示当前摇杆处于死区内，不更新目标。
 * 2. 这个函数只做“输入解释”，不直接修改全局目标位置。
 */
float rc_remote_calc_position_delta_rad(uint16_t sbus_ch0);

/**
 * @brief 判断遥控器 CH5 是否请求启动单电机回零测试
 * @param sbus_ch5 遥控器 CH5 原始值
 * @return 1 表示 CH5 处于“启动回零测试”档位，0 表示未启动
 *
 * @note
 * 这里约定 CH5 使用高档位触发回零测试，避免把中位也误判成启动。
 */
uint8_t rc_remote_is_zero_test_requested(uint16_t sbus_ch5);

#ifdef __cplusplus
}
#endif

#endif /* RC_REMOTE_H */
