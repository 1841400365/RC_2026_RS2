#ifndef MOTOR_POSITION_H
#define MOTOR_POSITION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/**
 * @brief 多圈位置解卷绕数据结构
 * @note  用于处理编码器0-65535范围内的数值跨越边界时的圈数计算
 */
typedef struct {
    int64_t total_position;   /**< 总位置（编码器计数，64位） */
    int32_t wrap_count;       /**< 圈数（正/负） */
    uint16_t last_raw;        /**< 上次原始值 */
    uint8_t initialized;      /**< 初始化标志 */
    float position_rad;       /**< 转换为弧度的位置 */
} MotorPosition_Unwrap;

/**
 * @brief 初始化位置解卷绕结构
 * @param pos 位置解卷绕结构指针
 */
void motor_position_init(MotorPosition_Unwrap *pos);

/**
 * @brief 更新位置解卷绕数据
 * @param pos 位置解卷绕结构指针
 * @param raw_angle 原始编码器角度值 (0-65535)
 * @note  根据当前原始值和上次原始值判断编码器是否跨越了0/65535边界
 */
void motor_position_update(MotorPosition_Unwrap *pos, uint16_t raw_angle);

/**
 * @brief 获取当前位置（弧度）
 * @param pos 位置解卷绕结构指针
 * @return 位置值（弧度）
 */
float motor_position_get_rad(const MotorPosition_Unwrap *pos);

/**
 * @brief 获取当前位置（编码器计数）
 * @param pos 位置解卷绕结构指针
 * @return 位置值（编码器计数，64位）
 */
int64_t motor_position_get_counts(const MotorPosition_Unwrap *pos);

/**
 * @brief 重置位置解卷绕结构
 * @param pos 位置解卷绕结构指针
 * @note  将所有计数清零，需要重新初始化
 */
void motor_position_reset(MotorPosition_Unwrap *pos);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_POSITION_H */
