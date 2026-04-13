#include "input/rc_remote.h"

/* 遥控输入解释参数 */
#define RC_REMOTE_CENTER_VALUE            992.0f
#define RC_REMOTE_NORMALIZE_DENOMINATOR   500.0f
#define RC_REMOTE_DEADZONE_VALUE          120.0f
#define RC_REMOTE_POSITION_SENSITIVITY_RAD 0.02f
#define RC_REMOTE_SWITCH_ON_THRESHOLD      1300U

/**
 * @brief 根据 SBUS 通道值计算位置目标增量
 * @param sbus_ch0 遥控器通道 0 原始值
 * @return 目标位置增量，单位 rad
 *
 * @note
 * 1. 这里只做摇杆值到目标增量的线性换算。
 * 2. 死区判断放在这里，避免应用层重复写同一段输入解释逻辑。
 */
float rc_remote_calc_position_delta_rad(uint16_t sbus_ch0)
{
    float stick_offset = (float)sbus_ch0 - RC_REMOTE_CENTER_VALUE;
    float stick_normalized = 0.0f;

    if (stick_offset > -RC_REMOTE_DEADZONE_VALUE &&
        stick_offset < RC_REMOTE_DEADZONE_VALUE) {
        return 0.0f;
    }

    stick_normalized = stick_offset / RC_REMOTE_NORMALIZE_DENOMINATOR;
    return stick_normalized * RC_REMOTE_POSITION_SENSITIVITY_RAD;
}

uint8_t rc_remote_is_zero_test_requested(uint16_t sbus_ch5)
{
    if (sbus_ch5 >= RC_REMOTE_SWITCH_ON_THRESHOLD) {
        return 1U;
    }

    return 0U;
}
