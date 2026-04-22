#ifndef RC_2026_RS2_MOTION_CALCULATION_H
#define RC_2026_RS2_MOTION_CALCULATION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 单腿工作分支类型。
 * 当前工程只允许使用 POS 工作分支。
 */
typedef enum
{
    LEG_BRANCH_POS = 0
} leg_branch_t;

/*
 * 工程内四条腿的逻辑编号。
 */
typedef enum
{
    LEG_ID_FL = 0,
    LEG_ID_FR = 1,
    LEG_ID_RL = 2,
    LEG_ID_RR = 3
} leg_id_t;

/*
 * 通用原始角。
 * 含义：直接来自电机反馈的原始角度。
 * 单位：rad
 */
typedef struct
{
    float a_rad;   /* drive_a 原始角 */
    float b_rad;   /* drive_b 原始角 */
} leg_raw_t;

/*
 * 通用软件关节角。
 * 含义：把原始角经过方向修正和零位平移后，
 *       得到项目内部统一使用的关节角。
 * 单位：rad
 */
typedef struct
{
    float a_rad;   /* drive_a 对应的软件关节角 */
    float b_rad;   /* drive_b 对应的软件关节角 */
} leg_q_t;

/*
 * 通用足端位置。
 * 坐标系约定：
 * - x+ 朝头方向
 * - z+ 朝下方向
 * 单位：m
 */
typedef struct
{
    float x_m;     /* 足端 x 坐标 */
    float z_m;     /* 足端 z 坐标 */
} leg_pos_t;

/*
 * 单腿标定与解释规则。
 * 这是每条腿 raw/q/th 映射的唯一真相源。
 */
typedef struct
{
    leg_id_t leg_id;           /* 腿编号 */
    uint8_t drive_a_can_id;    /* drive_a 电机 CAN ID */
    uint8_t drive_b_can_id;    /* drive_b 电机 CAN ID */
    float dir_a;               /* drive_a 方向系数 */
    float dir_b;               /* drive_b 方向系数 */
    float raw_zero_a_rad;      /* drive_a 软件零位对应 raw */
    float raw_zero_b_rad;      /* drive_b 软件零位对应 raw */
    float q_zero_a_rad;        /* drive_a 软件零位 q */
    float q_zero_b_rad;        /* drive_b 软件零位 q */
    float th_a0_rad;           /* drive_a 固定几何偏角 */
    float th_b0_rad;           /* drive_b 固定几何偏角 */
    leg_branch_t branch;       /* 当前工作分支 */
} leg_cfg_t;

/*
 * 取某条腿的静态配置。
 */
const leg_cfg_t *leg_get_cfg(leg_id_t leg_id);

/*
 * 通用 raw -> q。
 * 作用：
 * - 把电机反馈角转换成运动学使用的统一角度
 * - 后续 FK/IK 都基于这个 q 角工作
 */
bool leg_raw_to_q(const leg_cfg_t *cfg, const leg_raw_t *raw, leg_q_t *out_q);

/*
 * 通用 q -> raw。
 * 作用：
 * - 把 IK 得到的关节角再换回电机目标角
 * - 后续真正下发到电机时用这一层结果
 */
bool leg_q_to_raw(const leg_cfg_t *cfg, const leg_q_t *q, leg_raw_t *out_raw);

/*
 * 通用正运动学。
 * 输入：软件关节角 q_a、q_b
 * 输出：足端位置 x、z
 */
bool leg_fk(const leg_cfg_t *cfg, const leg_q_t *q, leg_pos_t *out_pos);

/*
 * 通用逆运动学。
 * 输入：足端位置 x、z
 * 输出：软件关节角 q_a、q_b
 */
bool leg_ik(const leg_cfg_t *cfg, const leg_pos_t *pos, leg_q_t *out_q);

/*
 * 通用原始角直接做正运动学。
 */
bool leg_raw_fk(const leg_cfg_t *cfg, const leg_raw_t *raw, leg_pos_t *out_pos);

/*
 * 通用足端目标直接反解到原始角。
 */
bool leg_ik_to_raw(const leg_cfg_t *cfg, const leg_pos_t *pos, leg_raw_t *out_raw);

/*
 * 以下保留 FL 兼容包装。
 * 目的：
 * 1. 当前调用点先不一起大改
 * 2. 先把底层运动学参数化稳定下来
 */
typedef leg_raw_t FlRaw;
typedef leg_q_t FlQ;
typedef leg_pos_t FlPos;

bool fl_raw_to_q(const FlRaw *raw, FlQ *out_q);
bool fl_q_to_raw(const FlQ *q, FlRaw *out_raw);
bool fl_fk(const FlQ *q, FlPos *out_pos);
bool fl_ik(const FlPos *pos, FlQ *out_q);
bool fl_raw_fk(const FlRaw *raw, FlPos *out_pos);
bool fl_ik_to_raw(const FlPos *pos, FlRaw *out_raw);

#ifdef __cplusplus
}
#endif

#endif
