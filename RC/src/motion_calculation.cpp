//
// Created by MECHREVO on 2026/4/20.
//

#include "motion_calculation.h"
#include <math.h>

/*
 * 当前工程四条腿共用同一套几何长度。
 * l1：主动轴 -> 中间转轴
 * l2：中间转轴 -> 闭链底点
 * 单位：m
 */
static const float LEG_L1_M = 0.150f;
static const float LEG_L2_M = 0.245f;

/*
 * 四条腿的静态标定配置表。
 * 这是 raw/q/th 映射的唯一真相源。
 */
static const leg_cfg_t g_leg_cfgs[] = {
    {
        LEG_ID_FL,
        4U,
        3U,
        -1.0f,
        1.0f,
        0.7363f,
        0.7697f,
        0.0f,
        0.0f,
        -0.8587f,
        0.8587f,
        LEG_BRANCH_POS
    },
    {
        LEG_ID_FR,
        2U,
        1U,
        -1.0f,
        1.0f,
        0.6761f,
        0.6439f,
        0.0f,
        0.0f,
        -0.8587f,
        0.8587f,
        LEG_BRANCH_POS
    },
    {
        LEG_ID_RL,
        5U,
        6U,
        -1.0f,
        1.0f,
        0.7164f,
        0.4156f,
        0.0f,
        0.0f,
        -0.8587f,
        0.8587f,
        LEG_BRANCH_POS
    },
    {
        LEG_ID_RR,
        7U,
        8U,
        -1.0f,
        1.0f,
        0.8441f,
        0.4962f,
        0.0f,
        0.0f,
        -0.8587f,
        0.8587f,
        LEG_BRANCH_POS
    }
};

/*
 * 常用数学常量
 * PI / 2PI：给角度归一化用
 * EPS：给浮点比较和边界容差用
 */
static const float LEG_PI = 3.1415926f;
static const float LEG_2PI = 6.2831852f;
static const float LEG_EPS = 1e-6f;

const leg_cfg_t *leg_get_cfg(leg_id_t leg_id)
{
    uint32_t i = 0U;   /* 配置表下标 */

    for (i = 0U; i < (sizeof(g_leg_cfgs) / sizeof(g_leg_cfgs[0])); i++)
    {
        if (g_leg_cfgs[i].leg_id == leg_id)
        {
            return &g_leg_cfgs[i];
        }
    }

    return 0;
}

/*
 * 求平方
 * 作用：
 * - 少写重复乘法
 * - 保持公式更直观
 */
static float leg_sq(float v)
{
    return v * v;
}

/*
 * 角度归一化到 [-pi, pi]
 * 作用：
 * - 避免两个角度明明很接近，
 *   但因为跨过 pi 边界而被误判成差很大
 */
static float leg_norm_ang(float ang_rad)
{
    while (ang_rad > LEG_PI)
    {
        ang_rad -= LEG_2PI;
    }

    while (ang_rad < -LEG_PI)
    {
        ang_rad += LEG_2PI;
    }

    return ang_rad;
}

/*
 * 计算两个角度的最小差值绝对值
 * 作用：
 * - 给 IK 选 a/b 对应膝点时做“哪个更接近参考方向”的判断
 */
static float leg_ang_err(float a_rad, float b_rad)
{
    float d_rad;    /* 角度差，先做归一化再取绝对值 */

    d_rad = leg_norm_ang(a_rad - b_rad);
    return fabsf(d_rad);
}

/*
 * 由几何角 th 计算上连杆末端点 mid
 *
 * 几何角 th 的定义：
 * - 以 z+ 竖直向下为 0
 * - 朝头偏为正
 * - 朝尾偏为负
 *
 * 作用：
 * - 这是 FK 的基础步骤
 * - 先由连杆角求出两个膝点，再由两个膝点求足端
 */
static void leg_mid_from_th(float th_rad, float *out_x_m, float *out_z_m)
{
    *out_x_m = LEG_L1_M * sinf(th_rad);
    *out_z_m = LEG_L1_M * cosf(th_rad);
}

/*
 * 由上连杆末端点反算几何角 th
 * 这里用 atan2(x, z)
 * 原因：
 * - 当前角度基准不是 x 轴，而是 z+ 方向
 */
static float leg_th_from_mid(float x_m, float z_m)
{
    return atan2f(x_m, z_m);
}

/*
 * 已知两个膝点，求闭链交点
 *
 * 输入：
 * - mid_a = (ax, az)
 * - mid_b = (bx, bz)
 *
 * 输出：
 * - foot = (x, z)
 *
 * 当前 branch 约定：
 * - branch = POS
 * - POS 固定选 z 更大的那个交点
 * 因为当前 z+ 朝下，所以这就是“膝下工作分支”
 */
static bool leg_pick_pos_foot(float ax_m,
                              float az_m,
                              float bx_m,
                              float bz_m,
                              float *out_x_m,
                              float *out_z_m)
{
    float dx_m;     /* 两个膝点在 x 方向的差值 */
    float dz_m;     /* 两个膝点在 z 方向的差值 */
    float d2_m;     /* 两个膝点间距的平方 */
    float d_m;      /* 两个膝点间距 */
    float mx_m;     /* 两个膝点连线中点的 x */
    float mz_m;     /* 两个膝点连线中点的 z */
    float h2_m;     /* 中点到交点距离的平方 */
    float h_m;      /* 中点到交点距离 */
    float nx_m;     /* 连线法向单位向量的 x 分量 */
    float nz_m;     /* 连线法向单位向量的 z 分量 */
    float x0_m;     /* 第 1 个候选交点的 x */
    float z0_m;     /* 第 1 个候选交点的 z */
    float x1_m;     /* 第 2 个候选交点的 x */
    float z1_m;     /* 第 2 个候选交点的 z */

    dx_m = bx_m - ax_m;
    dz_m = bz_m - az_m;
    d2_m = leg_sq(dx_m) + leg_sq(dz_m);

    if (d2_m <= LEG_EPS)
    {
        return false;
    }

    d_m = sqrtf(d2_m);
    if (d_m > (2.0f * LEG_L2_M))
    {
        return false;
    }

    mx_m = 0.5f * (ax_m + bx_m);
    mz_m = 0.5f * (az_m + bz_m);

    h2_m = leg_sq(LEG_L2_M) - leg_sq(0.5f * d_m);
    if (h2_m < 0.0f)
    {
        if (h2_m > -LEG_EPS)
        {
            h2_m = 0.0f;
        }
        else
        {
            return false;
        }
    }

    h_m = sqrtf(h2_m);

    nx_m = -dz_m / d_m;
    nz_m = dx_m / d_m;

    x0_m = mx_m + h_m * nx_m;
    z0_m = mz_m + h_m * nz_m;

    x1_m = mx_m - h_m * nx_m;
    z1_m = mz_m - h_m * nz_m;

    if (z0_m >= z1_m)
    {
        *out_x_m = x0_m;
        *out_z_m = z0_m;
    }
    else
    {
        *out_x_m = x1_m;
        *out_z_m = z1_m;
    }

    return true;
}

/*
 * 已知足端点，求两个候选膝点
 *
 * 说明：
 * - 当前口径中，两个主动轴中心距按 0 处理
 * - 所以这里把主动轴原点当成同一个原点
 *
 * 这一步会得到两个候选膝点：
 * - 一个更接近 a 的零位方向
 * - 一个更接近 b 的零位方向
 * 后面再用参考方向把它们分给 a / b
 */
static bool leg_get_mid_pair(float foot_x_m,
                             float foot_z_m,
                             float *out_x0_m,
                             float *out_z0_m,
                             float *out_x1_m,
                             float *out_z1_m)
{
    float d2_m;     /* 足端点到原点距离的平方 */
    float d_m;      /* 足端点到原点距离 */
    float a_m;      /* 沿 foot 方向到弦中点的投影距离 */
    float h2_m;     /* 弦中点到交点距离的平方 */
    float h_m;      /* 弦中点到交点距离 */
    float px_m;     /* 弦中点的 x 坐标 */
    float pz_m;     /* 弦中点的 z 坐标 */
    float nx_m;     /* 垂直于 foot 向量的单位法向 x 分量 */
    float nz_m;     /* 垂直于 foot 向量的单位法向 z 分量 */

    d2_m = leg_sq(foot_x_m) + leg_sq(foot_z_m);
    if (d2_m <= LEG_EPS)
    {
        return false;
    }

    d_m = sqrtf(d2_m);

    if (d_m > (LEG_L1_M + LEG_L2_M))
    {
        return false;
    }

    if (d_m < fabsf(LEG_L1_M - LEG_L2_M))
    {
        return false;
    }

    a_m = (leg_sq(LEG_L1_M) - leg_sq(LEG_L2_M) + d2_m) / (2.0f * d_m);

    h2_m = leg_sq(LEG_L1_M) - leg_sq(a_m);
    if (h2_m < 0.0f)
    {
        if (h2_m > -LEG_EPS)
        {
            h2_m = 0.0f;
        }
        else
        {
            return false;
        }
    }

    h_m = sqrtf(h2_m);

    px_m = a_m * foot_x_m / d_m;
    pz_m = a_m * foot_z_m / d_m;

    nx_m = -foot_z_m / d_m;
    nz_m = foot_x_m / d_m;

    *out_x0_m = px_m + h_m * nx_m;
    *out_z0_m = pz_m + h_m * nz_m;

    *out_x1_m = px_m - h_m * nx_m;
    *out_z1_m = pz_m - h_m * nz_m;

    return true;
}

/*
 * 由足端点选出 a 侧和 b 侧各自对应的膝点
 *
 * 为什么要做这一步：
 * - 两个候选膝点谁属于 a，谁属于 b，不能只靠 x 大小硬分
 * - 因为当前项目里 a/b 的定义是“左电机 / 右电机”
 * - 更稳妥的做法是：看哪个候选膝点更接近 a 的零位方向
 *
 * 当前规则：
 * - 更接近 cfg->th_a0_rad 的点 -> 分给 a
 * - 剩下那个点 -> 分给 b
 */
static bool leg_pick_mid_pair(const leg_cfg_t *cfg,
                              float foot_x_m,
                              float foot_z_m,
                              float *out_ax_m,
                              float *out_az_m,
                              float *out_bx_m,
                              float *out_bz_m)
{
    float x0_m;         /* 候选膝点 0 的 x */
    float z0_m;         /* 候选膝点 0 的 z */
    float x1_m;         /* 候选膝点 1 的 x */
    float z1_m;         /* 候选膝点 1 的 z */
    float th0_rad;      /* 候选膝点 0 对应的几何角 */
    float th1_rad;      /* 候选膝点 1 对应的几何角 */
    float err_a_0_rad;  /* 候选膝点 0 与 a 参考方向的角度误差 */
    float err_a_1_rad;  /* 候选膝点 1 与 a 参考方向的角度误差 */

    if ((cfg == 0) ||
        !leg_get_mid_pair(foot_x_m,
                          foot_z_m,
                          &x0_m,
                          &z0_m,
                          &x1_m,
                          &z1_m))
    {
        return false;
    }

    th0_rad = leg_th_from_mid(x0_m, z0_m);
    th1_rad = leg_th_from_mid(x1_m, z1_m);

    err_a_0_rad = leg_ang_err(th0_rad, cfg->th_a0_rad);
    err_a_1_rad = leg_ang_err(th1_rad, cfg->th_a0_rad);

    if (err_a_0_rad <= err_a_1_rad)
    {
        *out_ax_m = x0_m;
        *out_az_m = z0_m;
        *out_bx_m = x1_m;
        *out_bz_m = z1_m;
    }
    else
    {
        *out_ax_m = x1_m;
        *out_az_m = z1_m;
        *out_bx_m = x0_m;
        *out_bz_m = z0_m;
    }

    return true;
}

/*
 * 通用原始角 -> 软件关节角
 * 这是整条链路最前面的一层
 * 后面的 FK/IK 全都基于 q 角工作
 */
bool leg_raw_to_q(const leg_cfg_t *cfg, const leg_raw_t *raw, leg_q_t *out_q)
{
    if ((cfg == 0) || (raw == 0) || (out_q == 0))
    {
        return false;
    }

    out_q->a_rad = cfg->dir_a * (raw->a_rad - cfg->raw_zero_a_rad) + cfg->q_zero_a_rad;
    out_q->b_rad = cfg->dir_b * (raw->b_rad - cfg->raw_zero_b_rad) + cfg->q_zero_b_rad;

    return true;
}

/*
 * 通用软件关节角 -> 原始角
 * 这是整条链路最后准备下发电机前的一层
 */
bool leg_q_to_raw(const leg_cfg_t *cfg, const leg_q_t *q, leg_raw_t *out_raw)
{
    if ((cfg == 0) || (q == 0) || (out_raw == 0))
    {
        return false;
    }

    out_raw->a_rad = cfg->raw_zero_a_rad + (q->a_rad - cfg->q_zero_a_rad) / cfg->dir_a;
    out_raw->b_rad = cfg->raw_zero_b_rad + (q->b_rad - cfg->q_zero_b_rad) / cfg->dir_b;

    return true;
}

/*
 * 通用正运动学
 * 链路：
 * q -> 几何角 th -> 两个膝点 -> POS 分支足端点
 */
bool leg_fk(const leg_cfg_t *cfg, const leg_q_t *q, leg_pos_t *out_pos)
{
    float th_a_rad;  /* a 连杆的真实几何角 */
    float th_b_rad;  /* b 连杆的真实几何角 */
    float ax_m;      /* a 连杆末端膝点的 x */
    float az_m;      /* a 连杆末端膝点的 z */
    float bx_m;      /* b 连杆末端膝点的 x */
    float bz_m;      /* b 连杆末端膝点的 z */

    if ((cfg == 0) || (q == 0) || (out_pos == 0))
    {
        return false;
    }

    if (cfg->branch != LEG_BRANCH_POS)
    {
        return false;
    }

    /*
     * 先把软件角换成真实几何角
     * 原因：
     * - 当前软件零位不是“几何上竖直朝下”
     * - 所以必须加上固定偏角，才能得到真实连杆方向
     */
    th_a_rad = q->a_rad + cfg->th_a0_rad;
    th_b_rad = q->b_rad + cfg->th_b0_rad;

    leg_mid_from_th(th_a_rad, &ax_m, &az_m);
    leg_mid_from_th(th_b_rad, &bx_m, &bz_m);

    return leg_pick_pos_foot(ax_m,
                             az_m,
                             bx_m,
                             bz_m,
                             &out_pos->x_m,
                             &out_pos->z_m);
}

/*
 * 通用逆运动学
 * 链路：
 * 足端点 -> 选 a/b 对应膝点 -> 求几何角 th -> 回软件角 q
 */
bool leg_ik(const leg_cfg_t *cfg, const leg_pos_t *pos, leg_q_t *out_q)
{
    float ax_m;      /* a 连杆对应膝点的 x */
    float az_m;      /* a 连杆对应膝点的 z */
    float bx_m;      /* b 连杆对应膝点的 x */
    float bz_m;      /* b 连杆对应膝点的 z */
    float th_a_rad;  /* a 连杆的真实几何角 */
    float th_b_rad;  /* b 连杆的真实几何角 */

    if ((cfg == 0) || (pos == 0) || (out_q == 0))
    {
        return false;
    }

    if (cfg->branch != LEG_BRANCH_POS)
    {
        return false;
    }

    if (!leg_pick_mid_pair(cfg,
                           pos->x_m,
                           pos->z_m,
                           &ax_m,
                           &az_m,
                           &bx_m,
                           &bz_m))
    {
        return false;
    }

    th_a_rad = leg_th_from_mid(ax_m, az_m);
    th_b_rad = leg_th_from_mid(bx_m, bz_m);

    /*
     * IK 先得到真实几何角
     * 再减去固定零位偏角，回到软件角
     */
    out_q->a_rad = th_a_rad - cfg->th_a0_rad;
    out_q->b_rad = th_b_rad - cfg->th_b0_rad;

    return true;
}

/*
 * 通用原始角直接做 FK
 * 链路：
 * raw -> q -> FK
 */
bool leg_raw_fk(const leg_cfg_t *cfg, const leg_raw_t *raw, leg_pos_t *out_pos)
{
    leg_q_t q;   /* 由原始角换算得到的软件关节角 */

    if (!leg_raw_to_q(cfg, raw, &q))
    {
        return false;
    }

    return leg_fk(cfg, &q, out_pos);
}

/*
 * 通用足端目标直接反解到原始角
 * 链路：
 * xz -> IK -> q -> raw
 */
bool leg_ik_to_raw(const leg_cfg_t *cfg, const leg_pos_t *pos, leg_raw_t *out_raw)
{
    leg_q_t q;   /* IK 得到的软件关节角，再换算成原始角 */

    if (!leg_ik(cfg, pos, &q))
    {
        return false;
    }

    return leg_q_to_raw(cfg, &q, out_raw);
}

bool fl_raw_to_q(const FlRaw *raw, FlQ *out_q)
{
    return leg_raw_to_q(leg_get_cfg(LEG_ID_FL), raw, out_q);
}

bool fl_q_to_raw(const FlQ *q, FlRaw *out_raw)
{
    return leg_q_to_raw(leg_get_cfg(LEG_ID_FL), q, out_raw);
}

bool fl_fk(const FlQ *q, FlPos *out_pos)
{
    return leg_fk(leg_get_cfg(LEG_ID_FL), q, out_pos);
}

bool fl_ik(const FlPos *pos, FlQ *out_q)
{
    return leg_ik(leg_get_cfg(LEG_ID_FL), pos, out_q);
}

bool fl_raw_fk(const FlRaw *raw, FlPos *out_pos)
{
    return leg_raw_fk(leg_get_cfg(LEG_ID_FL), raw, out_pos);
}

bool fl_ik_to_raw(const FlPos *pos, FlRaw *out_raw)
{
    return leg_ik_to_raw(leg_get_cfg(LEG_ID_FL), pos, out_raw);
}
