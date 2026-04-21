#ifndef RC_2026_RS2_MOTION_CALCULATION_H
#define RC_2026_RS2_MOTION_CALCULATION_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * FL 电机原始角
 * 含义：直接来自电机反馈的原始角度
 * 单位：rad
 */
typedef struct
{
    float a_rad;   /* drive_a 原始角 */
    float b_rad;   /* drive_b 原始角 */
} FlRaw;

/*
 * FL 软件关节角
 * 含义：把原始角经过方向修正和零位平移后，
 *       得到项目内部统一使用的关节角
 * 单位：rad
 */
typedef struct
{
    float a_rad;   /* drive_a 对应的软件关节角 */
    float b_rad;   /* drive_b 对应的软件关节角 */
} FlQ;

/*
 * FL 足端位置
 * 坐标系约定：
 * - x+ 朝头方向
 * - z+ 朝下方向
 * 单位：m
 */
typedef struct
{
    float x_m;     /* 足端 x 坐标 */
    float z_m;     /* 足端 z 坐标 */
} FlPos;

/*
 * FL 原始角 -> 软件关节角
 * 作用：
 * - 把电机反馈角转换成运动学使用的统一角度
 * - 后续 FK/IK 都基于这个 q 角工作
 */
bool fl_raw_to_q(const FlRaw *raw, FlQ *out_q);

/*
 * FL 软件关节角 -> 原始角
 * 作用：
 * - 把 IK 得到的关节角再换回电机目标角
 * - 后续真正下发到电机时用这一层结果
 */
bool fl_q_to_raw(const FlQ *q, FlRaw *out_raw);

/*
 * FL 正运动学
 * 输入：软件关节角 q_a、q_b
 * 输出：足端位置 x、z
 * 作用：
 * - 用当前腿角推算足端实际位置
 * - 联调时可用于检查当前姿态是否合理
 */
bool fl_fk(const FlQ *q, FlPos *out_pos);

/*
 * FL 逆运动学
 * 输入：足端位置 x、z
 * 输出：软件关节角 q_a、q_b
 * 作用：
 * - 给定足端目标位置，反解这条腿该走到的角度
 * - 当前固定只走 POS 分支
 */
bool fl_ik(const FlPos *pos, FlQ *out_q);

/*
 * FL 原始角直接做正运动学
 * 作用：
 * - 联调时少写一层 raw -> q 的调用
 * - 适合直接拿实时反馈做足端位置检查
 */
bool fl_raw_fk(const FlRaw *raw, FlPos *out_pos);

/*
 * FL 足端目标直接反解到原始角
 * 作用：
 * - 联调时少写一层 q -> raw 的调用
 * - 适合后续直接把 IK 结果转成电机命令目标
 */
bool fl_ik_to_raw(const FlPos *pos, FlRaw *out_raw);

#ifdef __cplusplus
}
#endif

#endif
