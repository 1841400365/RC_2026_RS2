/**
 * @file motor_position.cpp
 * @brief 电机位置解卷绕算法实现
 * @note  处理16位编码器(0-65535)回零跳变，实现多圈位置连续累积
 */

#include "motor_position.h"
#include <string.h>

/* 常量定义 */
#define ENCODER_COUNTS_PER_REV  65536LL     /**< 每圈编码器计数 (2^16) */
#define ENCODER_WRAP_THRESHOLD  32768       /**< 检测跳变的阈值 */
#define P_MIN                   -12.5f      /**< 最小角度 (rad) */
#define P_MAX                   12.5f       /**< 最大角度 (rad) */

/**
 * @brief 初始化位置解卷绕结构
 * @param pos 位置解卷绕结构指针
 * @note  清零所有字段，设置初始化标志为0
 */
void motor_position_init(MotorPosition_Unwrap *pos)
{
    if (pos == NULL) {
        return;
    }
    
    /* 清零所有字段 */
    memset(pos, 0, sizeof(MotorPosition_Unwrap));
    
    /* 初始化标志置0，表示尚未完成首次采样 */
    pos->initialized = 0;
}

/**
 * @brief 更新位置解卷绕数据
 * @param pos 位置解卷绕结构指针
 * @param raw_angle 原始编码器角度值 (0-65535)
 * @note  核心算法：检测编码器跨越0/65535边界，累积多圈位置
 */
void motor_position_update(MotorPosition_Unwrap *pos, uint16_t raw_angle)
{
    if (pos == NULL) {
        return;
    }
    
    /* 首次调用：仅记录初始值，不计算delta */
    if (!pos->initialized) {
        pos->last_raw = raw_angle;
        pos->initialized = 1;
        pos->total_position = 0;
        pos->wrap_count = 0;
        /* 初始位置转换为弧度（以中点为零点） */
        float normalized = ((float)raw_angle / (float)ENCODER_COUNTS_PER_REV) * (P_MAX - P_MIN) + P_MIN;
        pos->position_rad = normalized;
        return;
    }
    
    /* 计算原始差值（有符号32位整数） */
    int32_t delta = (int32_t)raw_angle - (int32_t)pos->last_raw;
    
    /* 检测正向回零跳变：从65535附近跳变到0附近 */
    if (delta > ENCODER_WRAP_THRESHOLD) {
        delta -= (int32_t)ENCODER_COUNTS_PER_REV;  /* delta -= 65536 */
        pos->wrap_count--;
    }
    /* 检测反向回零跳变：从0附近跳变到65535附近 */
    else if (delta < -ENCODER_WRAP_THRESHOLD) {
        delta += (int32_t)ENCODER_COUNTS_PER_REV;  /* delta += 65536 */
        pos->wrap_count++;
    }
    
    /* 累积总位置（编码器计数） */
    pos->total_position += delta;
    
    /* 更新上次原始值 */
    pos->last_raw = raw_angle;
    
    /* 计算当前位置（弧度）
     * 公式：总弧度 = 圈数 × 每圈弧度 + 当前圈内归一化角度
     * 其中每圈弧度 = P_MAX - P_MIN = 25.0 rad
     */
    float normalized_angle = ((float)raw_angle / (float)ENCODER_COUNTS_PER_REV) * (P_MAX - P_MIN) + P_MIN;
    pos->position_rad = (float)pos->wrap_count * (P_MAX - P_MIN) + normalized_angle;
}

/**
 * @brief 获取当前位置（弧度）
 * @param pos 位置解卷绕结构指针
 * @return 位置值（弧度），未初始化时返回0
 */
float motor_position_get_rad(const MotorPosition_Unwrap *pos)
{
    if (pos == NULL) {
        return 0.0f;
    }
    
    return pos->position_rad;
}

/**
 * @brief 获取当前位置（编码器计数）
 * @param pos 位置解卷绕结构指针
 * @return 位置值（编码器计数，64位），未初始化时返回0
 */
int64_t motor_position_get_counts(const MotorPosition_Unwrap *pos)
{
    if (pos == NULL) {
        return 0;
    }
    
    return pos->total_position;
}

/**
 * @brief 重置位置解卷绕结构
 * @param pos 位置解卷绕结构指针
 * @note  将所有计数清零，需要重新初始化
 */
void motor_position_reset(MotorPosition_Unwrap *pos)
{
    if (pos == NULL) {
        return;
    }
    
    /* 清零所有字段，与init相同 */
    memset(pos, 0, sizeof(MotorPosition_Unwrap));
    pos->initialized = 0;
}
