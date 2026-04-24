#include "walking_gait.h"

#include "ax_sbus_c.h"
#include "debug_uart.h"
#include "motion_calculation.h"
#include "motor_control.h"
#include "main.h"
#include <math.h>

/*
 * 本模块当前先实现最小可上板的整身对角步态：
 * 1. 上电起点固定按四条腿 (x,z)=(0,0) 建立参考位
 * 2. 先执行一次 A 组起步相位，建立 (+100,0) / (-100,0) 的对角相位
 * 3. 再进入 A/B 两组交替的稳态循环
 *
 * 分组约定：
 * - A 组 = FL + RR
 * - B 组 = FR + RL
 *
 * 坐标约定：
 * - 物理世界 x=0: 支撑相中点
 * - 物理世界 z=0: 地面
 * - 物理世界 z=+20mm: 最大抬腿
 */

#define WALK_CH_GAIT_IX          5U
#define WALK_GAIT_ON_RAW      1400U
#define WALK_X_MM               60
#define WALK_Z_MM               20
/*
 * 上层步态目标刷新节拍。
 * 从 10ms 提到 5ms，目的是让整身位置参考更密，
 * 进一步压低“逐帧跳”的观感。
 */
#define WALK_CMD_MS              5U
#define WALK_POS_SPD           2.0f
/*
 * 足端目标一阶跟随强度。
 * 数值越小，越快贴近参考点。
 * 这里从 6 收到 4，减少过软跟随带来的拖拽感。
 */
#define WALK_FOLLOW_DIV          4

#define WALK_DBG_MS            200U

#define WALK_START_LIFT_MS    300U
#define WALK_START_SWING_MS   600U
#define WALK_START_DROP_MS    300U
#define WALK_DS_HOLD_MS       200U

#define WALK_SWING_LIFT_MS    240U
#define WALK_SWING_MOVE_MS    480U
#define WALK_SWING_DROP_MS    240U
#define WALK_SWING_TOTAL_MS  (WALK_SWING_LIFT_MS + WALK_SWING_MOVE_MS + WALK_SWING_DROP_MS)
#define WALK_PI_F         3.1415926f

/*
 * 单腿运行态。
 * 作用：
 * 1. 保存某条腿的参考点、当前位置与原始角目标
 * 2. 保存当前虚拟摇杆值
 * 3. 保存平滑链中间状态，直接复用现有位置控制链
 */
typedef struct
{
    const leg_cfg_t *cfg; /* 当前腿配置，只读真值入口 */
    leg_pos_t ref;        /* 软件零位 q=0 对应的参考足端 */
    leg_pos_t pos;        /* 当前有效目标点 */
    leg_raw_t raw;        /* 当前有效目标点对应的原始角 */
    int16_t nx;           /* 当前虚拟 x，范围 -100 ~ 100 */
    int16_t nz;           /* 当前虚拟 z，范围 0 ~ 100 */
    uint32_t cmd_ms;      /* 最近一次下发位置命令时刻 */
    int32_t ref_x_mm;     /* 当前参考 x，单位 mm */
    int32_t ref_z_mm;     /* 当前参考 z，单位 mm */
    int32_t cmd_x_mm;     /* 平滑后的 x，单位 mm */
    int32_t cmd_z_mm;     /* 平滑后的 z，单位 mm */
    uint8_t ok;           /* 当前腿是否初始化成功 */
} walking_leg_rt_t;

/*
 * 整身步态状态。
 * 说明：
 * - START_* 只在每次从静止进入步态时执行一次
 * - A_SWING/B_SWING 是稳态摆动相
 * - A_HOLD/B_HOLD 是双支撑缓冲相
 */
typedef enum
{
    WALK_ST_IDLE = 0,
    WALK_ST_START_A_LIFT = 1,
    WALK_ST_START_A_SWING = 2,
    WALK_ST_START_A_DROP = 3,
    WALK_ST_START_DS = 4,
    WALK_ST_B_SWING = 5,
    WALK_ST_B_HOLD = 6,
    WALK_ST_A_SWING = 7,
    WALK_ST_A_HOLD = 8
} walking_state_t;

/*
 * 腿下标固定映射。
 * 这里单独列出来，避免数组下标语义散在代码里。
 */
typedef enum
{
    WALK_LEG_FL = 0,
    WALK_LEG_FR = 1,
    WALK_LEG_RL = 2,
    WALK_LEG_RR = 3,
    WALK_LEG_NUM = 4
} walking_leg_ix_t;

/* g_ch: SBUS 最新 16 路通道缓存。 */
static uint16_t g_ch[16];

/* g_leg_rt: 四条腿运行态。 */
static walking_leg_rt_t g_leg_rt[WALK_LEG_NUM];

/* g_on: 当前是否允许步态运行。 */
static uint8_t g_on = 0U;

/* g_state: 当前整身步态状态。 */
static walking_state_t g_state = WALK_ST_IDLE;

/* g_state_ms: 当前状态进入时刻。 */
static uint32_t g_state_ms = 0U;

/* g_dbg_ms: 最近一次整身步态调试打印时刻。 */
static uint32_t g_dbg_ms = 0U;

/*
 * 整数线性斜坡函数。
 * 作用：
 * 1. 让离散状态里的 nx/nz 在一个状态时长内平滑插值
 * 2. 保持和现有 gait 代码一致的整型风格
 */
static int16_t walking_ramp_i16(int16_t v0,
                                int16_t v1,
                                uint32_t dt_ms,
                                uint32_t seg_ms)
{
    int32_t dv = 0;
    int32_t out = 0;

    if (dt_ms >= seg_ms) {
        return v1;
    }

    dv = (int32_t)v1 - (int32_t)v0;
    out = (int32_t)v0 + (dv * (int32_t)dt_ms) / (int32_t)seg_ms;

    return (int16_t)out;
}

/*
 * 余弦缓动相位。
 * 作用：
 * 1. 把 0~seg_ms 的时间归一化到 0~1
 * 2. 用余弦曲线生成首尾速度为 0 的平滑插值因子
 * 3. 避免线性插值在段切换处出现速度突变
 */
static float walking_ease_cos_01(uint32_t dt_ms, uint32_t seg_ms)
{
    float t = 0.0f;

    if (seg_ms == 0U) {
        return 1.0f;
    }

    if (dt_ms >= seg_ms) {
        return 1.0f;
    }

    t = (float)dt_ms / (float)seg_ms;
    return 0.5f - 0.5f * cosf(WALK_PI_F * t);
}

/*
 * 余弦插值整数版本。
 * 作用：
 * 1. 保留当前整型 nx/nz 风格
 * 2. 让插值段首尾速度自然收敛到 0
 */
static int16_t walking_ease_i16(int16_t v0,
                                int16_t v1,
                                uint32_t dt_ms,
                                uint32_t seg_ms)
{
    float s = 0.0f;
    float out = 0.0f;

    s = walking_ease_cos_01(dt_ms, seg_ms);
    out = (float)v0 + ((float)v1 - (float)v0) * s;

    if (out >= 0.0f) {
        return (int16_t)(out + 0.5f);
    }

    return (int16_t)(out - 0.5f);
}

/*
 * 整数一阶跟随函数。
 * 作用：
 * 1. 让位置目标按固定比例逼近参考点
 * 2. 避免状态切换时 raw 目标跳变过硬
 */
static int32_t walking_follow_i32(int32_t cur, int32_t dst, int32_t div)
{
    int32_t d = 0;
    int32_t step = 0;

    d = dst - cur;
    step = d / div;

    if ((step == 0) && (d != 0)) {
        if (d > 0) {
            step = 1;
        } else {
            step = -1;
        }
    }

    return cur + step;
}

/*
 * 进入新步态状态。
 * 作用：
 * 1. 显式切状态
 * 2. 刷新进入时刻，给后续插值和超时判断使用
 */
static void walking_enter_state(walking_state_t st, uint32_t now_ms)
{
    g_state = st;
    g_state_ms = now_ms;
}

/*
 * 当前状态名。
 * 作用：
 * 1. 给串口日志一个短名字
 * 2. 上板时便于确认是否卡在某个状态
 */
static const char *walking_state_name(walking_state_t st)
{
    switch (st) {
    case WALK_ST_IDLE:
        return "IDLE";
    case WALK_ST_START_A_LIFT:
        return "SA_LIFT";
    case WALK_ST_START_A_SWING:
        return "SA_SW";
    case WALK_ST_START_A_DROP:
        return "SA_DROP";
    case WALK_ST_START_DS:
        return "S_DS";
    case WALK_ST_B_SWING:
        return "B_SW";
    case WALK_ST_B_HOLD:
        return "B_HOLD";
    case WALK_ST_A_SWING:
        return "A_SW";
    case WALK_ST_A_HOLD:
        return "A_HOLD";
    default:
        return "?";
    }
}

/*
 * 清空四条腿当前虚拟摇杆值。
 * 作用：
 * 1. gait 关闭时统一回零
 * 2. 每次生成新状态前先清空，避免遗漏某条腿旧值
 */
static void walking_zero_all_n(void)
{
    uint32_t i = 0U;

    for (i = 0U; i < WALK_LEG_NUM; i++) {
        g_leg_rt[i].nx = 0;
        g_leg_rt[i].nz = 0;
    }
}

/*
 * 给 A 组统一写入 nx/nz。
 * A 组 = FL + RR
 */
static void walking_set_a_group_n(int16_t nx, int16_t nz)
{
    g_leg_rt[WALK_LEG_FL].nx = nx;
    g_leg_rt[WALK_LEG_FL].nz = nz;
    g_leg_rt[WALK_LEG_RR].nx = nx;
    g_leg_rt[WALK_LEG_RR].nz = nz;
}

/*
 * 给 B 组统一写入 nx/nz。
 * B 组 = FR + RL
 */
static void walking_set_b_group_n(int16_t nx, int16_t nz)
{
    g_leg_rt[WALK_LEG_FR].nx = nx;
    g_leg_rt[WALK_LEG_FR].nz = nz;
    g_leg_rt[WALK_LEG_RL].nx = nx;
    g_leg_rt[WALK_LEG_RL].nz = nz;
}

/*
 * 生成稳态摆动组的 nx/nz。
 * 物理语义：
 * 1. 摆动从后点 x=-100 起步
 * 2. 抬腿到 z=+20mm
 * 3. 空中前摆到 x=+100
 * 4. 在前点落地
 */
static void walking_make_swing_n(uint32_t dt_ms, int16_t *out_nx, int16_t *out_nz)
{
    float t = 0.0f;
    float x = 0.0f;
    float z = 0.0f;

    if (dt_ms >= WALK_SWING_TOTAL_MS) {
        *out_nx = 100;
        *out_nz = 0;
        return;
    }

    t = (float)dt_ms / (float)WALK_SWING_TOTAL_MS;
    x = -100.0f * cosf(WALK_PI_F * t);
    z = 50.0f * (1.0f - cosf(2.0f * WALK_PI_F * t));

    if (x >= 0.0f) {
        *out_nx = (int16_t)(x + 0.5f);
    } else {
        *out_nx = (int16_t)(x - 0.5f);
    }

    *out_nz = (int16_t)(z + 0.5f);
}

/*
 * 生成支撑组的 nx/nz。
 * 物理语义：
 * 1. 支撑从前点 x=+100 开始
 * 2. 着地后向后蹬到 x=-100
 * 3. 全程不抬腿，始终 z=0
 */
static void walking_make_support_n(uint32_t dt_ms, int16_t *out_nx, int16_t *out_nz)
{
    float t = 0.0f;
    float x = 0.0f;

    if (dt_ms >= WALK_SWING_TOTAL_MS) {
        *out_nx = -100;
        *out_nz = 0;
        return;
    }

    t = (float)dt_ms / (float)WALK_SWING_TOTAL_MS;
    x = 100.0f * cosf(WALK_PI_F * t);

    if (x >= 0.0f) {
        *out_nx = (int16_t)(x + 0.5f);
    } else {
        *out_nx = (int16_t)(x - 0.5f);
    }

    *out_nz = 0;
}

/*
 * 取当前状态持续时长。
 * 用途：
 * 1. 统一状态切换阈值
 * 2. 避免每个 switch 分支重复写魔数
 */
static uint32_t walking_state_len_ms(walking_state_t st)
{
    switch (st) {
    case WALK_ST_START_A_LIFT:
        return WALK_START_LIFT_MS;
    case WALK_ST_START_A_SWING:
        return WALK_START_SWING_MS;
    case WALK_ST_START_A_DROP:
        return WALK_START_DROP_MS;
    case WALK_ST_START_DS:
    case WALK_ST_A_HOLD:
    case WALK_ST_B_HOLD:
        return WALK_DS_HOLD_MS;
    case WALK_ST_A_SWING:
    case WALK_ST_B_SWING:
        return WALK_SWING_TOTAL_MS;
    default:
        return 0U;
    }
}

/*
 * 根据当前状态生成四条腿的 nx/nz。
 * 这里是整身步态的唯一调度真相源。
 */
static void walking_make_state_n(uint32_t now_ms)
{
    uint32_t dt_ms = 0U;
    int16_t nx = 0;
    int16_t nz = 0;

    walking_zero_all_n();
    dt_ms = now_ms - g_state_ms;

    switch (g_state) {
    case WALK_ST_START_A_LIFT:
        walking_set_a_group_n(0, walking_ease_i16(0, 100, dt_ms, WALK_START_LIFT_MS));
        walking_set_b_group_n(0, 0);
        break;

    case WALK_ST_START_A_SWING:
        walking_set_a_group_n(walking_ease_i16(0, 100, dt_ms, WALK_START_SWING_MS), 100);
        walking_set_b_group_n(walking_ease_i16(0, -100, dt_ms, WALK_START_SWING_MS), 0);
        break;

    case WALK_ST_START_A_DROP:
        walking_set_a_group_n(100, walking_ease_i16(100, 0, dt_ms, WALK_START_DROP_MS));
        walking_set_b_group_n(-100, 0);
        break;

    case WALK_ST_START_DS:
        walking_set_a_group_n(100, 0);
        walking_set_b_group_n(-100, 0);
        break;

    case WALK_ST_B_SWING:
        walking_make_support_n(dt_ms, &nx, &nz);
        walking_set_a_group_n(nx, nz);
        walking_make_swing_n(dt_ms, &nx, &nz);
        walking_set_b_group_n(nx, nz);
        break;

    case WALK_ST_B_HOLD:
        walking_set_a_group_n(-100, 0);
        walking_set_b_group_n(100, 0);
        break;

    case WALK_ST_A_SWING:
        walking_make_swing_n(dt_ms, &nx, &nz);
        walking_set_a_group_n(nx, nz);
        walking_make_support_n(dt_ms, &nx, &nz);
        walking_set_b_group_n(nx, nz);
        break;

    case WALK_ST_A_HOLD:
        walking_set_a_group_n(100, 0);
        walking_set_b_group_n(-100, 0);
        break;

    case WALK_ST_IDLE:
    default:
        walking_zero_all_n();
        break;
    }
}

/*
 * 推进整身步态状态机。
 * 规则：
 * 1. 上电起步先单次执行 START_*，从 (0,0) 建相
 * 2. 起步完成后，进入 B -> A 交替稳态
 * 3. gait 关闭后，状态清回 IDLE，由位置链平滑回参考位
 */
static void walking_state_step(uint32_t now_ms, uint8_t gait_on)
{
    uint32_t dt_ms = 0U;
    uint32_t len_ms = 0U;

    if (gait_on != 0U) {
        if (g_on == 0U) {
            g_on = 1U;
            walking_enter_state(WALK_ST_START_A_LIFT, now_ms);
        }
    } else {
        g_on = 0U;
        walking_enter_state(WALK_ST_IDLE, now_ms);
        walking_zero_all_n();
        return;
    }

    walking_make_state_n(now_ms);

    len_ms = walking_state_len_ms(g_state);
    if (len_ms == 0U) {
        return;
    }

    dt_ms = now_ms - g_state_ms;
    if (dt_ms < len_ms) {
        return;
    }

    switch (g_state) {
    case WALK_ST_START_A_LIFT:
        walking_enter_state(WALK_ST_START_A_SWING, now_ms);
        break;
    case WALK_ST_START_A_SWING:
        walking_enter_state(WALK_ST_START_A_DROP, now_ms);
        break;
    case WALK_ST_START_A_DROP:
        walking_enter_state(WALK_ST_START_DS, now_ms);
        break;
    case WALK_ST_START_DS:
        walking_enter_state(WALK_ST_B_SWING, now_ms);
        break;
    case WALK_ST_B_SWING:
        walking_enter_state(WALK_ST_B_HOLD, now_ms);
        break;
    case WALK_ST_B_HOLD:
        walking_enter_state(WALK_ST_A_SWING, now_ms);
        break;
    case WALK_ST_A_SWING:
        walking_enter_state(WALK_ST_A_HOLD, now_ms);
        break;
    case WALK_ST_A_HOLD:
        walking_enter_state(WALK_ST_B_SWING, now_ms);
        break;
    case WALK_ST_IDLE:
    default:
        break;
    }
}

/*
 * 初始化单条腿运行态。
 * 作用：
 * 1. 用 q=0 建立参考位
 * 2. 初始化当前位置和平滑链
 * 3. 请求这条腿的两台电机进入使能流程
 */
static void walking_leg_init(walking_leg_rt_t *rt, leg_id_t leg_id)
{
    leg_q_t q0;
    int32_t x0_mm = 0;
    int32_t z0_mm = 0;

    rt->cfg = leg_get_cfg(leg_id);
    rt->ok = 0U;
    rt->nx = 0;
    rt->nz = 0;
    rt->cmd_ms = HAL_GetTick();

    if (rt->cfg == 0) {
        return;
    }

    q0.a_rad = 0.0f;
    q0.b_rad = 0.0f;

    motor_control_req_en(rt->cfg->drive_a_can_id);
    motor_control_req_en(rt->cfg->drive_b_can_id);

    if (!leg_fk(rt->cfg, &q0, &rt->ref)) {
        return;
    }

    rt->pos = rt->ref;
    if (!leg_ik_to_raw(rt->cfg, &rt->pos, &rt->raw)) {
        return;
    }

    x0_mm = (int32_t)(rt->ref.x_m * 1000.0f);
    z0_mm = (int32_t)(rt->ref.z_m * 1000.0f);

    rt->ref_x_mm = x0_mm;
    rt->ref_z_mm = z0_mm;
    rt->cmd_x_mm = x0_mm;
    rt->cmd_z_mm = z0_mm;
    rt->ok = 1U;
}

/*
 * 把某条腿的 nx/nz 应用到位置控制链。
 * 链路：
 * 1. nx/nz -> 目标 x/z
 * 2. 目标 x/z -> 平滑后的 x/z
 * 3. 平滑后的 x/z -> IK -> raw
 * 4. raw -> motor_control_set_pos
 */
static void walking_leg_apply_n(walking_leg_rt_t *rt, uint32_t now_ms)
{
    int32_t dx_mm = 0;
    int32_t dz_mm = 0;
    uint8_t ok_a = 0U;
    uint8_t ok_b = 0U;
    leg_pos_t pos;
    leg_raw_t raw;

    if ((rt == 0) || (rt->ok == 0U) || (rt->cfg == 0)) {
        return;
    }

    dx_mm = ((int32_t)rt->nx * WALK_X_MM) / 100;
    dz_mm = ((int32_t)rt->nz * WALK_Z_MM) / 100;

    rt->ref_x_mm = (int32_t)(rt->ref.x_m * 1000.0f) + dx_mm;
    rt->ref_z_mm = (int32_t)(rt->ref.z_m * 1000.0f) - dz_mm;

    if ((now_ms - rt->cmd_ms) < WALK_CMD_MS) {
        return;
    }

    rt->cmd_ms = now_ms;
    rt->cmd_x_mm = walking_follow_i32(rt->cmd_x_mm, rt->ref_x_mm, WALK_FOLLOW_DIV);
    rt->cmd_z_mm = walking_follow_i32(rt->cmd_z_mm, rt->ref_z_mm, WALK_FOLLOW_DIV);

    pos.x_m = (float)rt->cmd_x_mm * 0.001f;
    pos.z_m = (float)rt->cmd_z_mm * 0.001f;

    if (leg_ik_to_raw(rt->cfg, &pos, &raw)) {
        rt->pos = pos;
        rt->raw = raw;
    }

    ok_a = motor_control_is_ready(rt->cfg->drive_a_can_id);
    ok_b = motor_control_is_ready(rt->cfg->drive_b_can_id);

    if ((ok_a != 0U) && (ok_b != 0U)) {
        motor_control_set_pos(rt->cfg->drive_a_can_id, rt->raw.a_rad, WALK_POS_SPD);
        motor_control_set_pos(rt->cfg->drive_b_can_id, rt->raw.b_rad, WALK_POS_SPD);
    }
}

/*
 * 低频整身步态日志。
 * 作用：
 * 1. 看当前状态机是否按预期推进
 * 2. 看四条腿当前位置是否平滑
 * 3. 看 8 台电机距离上次真实位置帧发送已经过去多久
 *
 * 说明：
 * - 这里用 motor_item_t.pos_ms 看“真实位置帧发送年龄”
 * - 如果某条腿持续很大，说明底层调度确实没有及时轮到它
 */
static void walking_log(uint32_t now_ms)
{
    const motor_item_t *fl_a = 0;
    const motor_item_t *fl_b = 0;
    const motor_item_t *fr_a = 0;
    const motor_item_t *fr_b = 0;
    const motor_item_t *rl_a = 0;
    const motor_item_t *rl_b = 0;
    const motor_item_t *rr_a = 0;
    const motor_item_t *rr_b = 0;
    uint32_t fl_a_age_ms = 0U;
    uint32_t fl_b_age_ms = 0U;
    uint32_t fr_a_age_ms = 0U;
    uint32_t fr_b_age_ms = 0U;
    uint32_t rl_a_age_ms = 0U;
    uint32_t rl_b_age_ms = 0U;
    uint32_t rr_a_age_ms = 0U;
    uint32_t rr_b_age_ms = 0U;

    if ((now_ms - g_dbg_ms) < WALK_DBG_MS) {
        return;
    }

    g_dbg_ms = now_ms;

    fl_a = motor_control_get_item(g_leg_rt[WALK_LEG_FL].cfg->drive_a_can_id);
    fl_b = motor_control_get_item(g_leg_rt[WALK_LEG_FL].cfg->drive_b_can_id);
    fr_a = motor_control_get_item(g_leg_rt[WALK_LEG_FR].cfg->drive_a_can_id);
    fr_b = motor_control_get_item(g_leg_rt[WALK_LEG_FR].cfg->drive_b_can_id);
    rl_a = motor_control_get_item(g_leg_rt[WALK_LEG_RL].cfg->drive_a_can_id);
    rl_b = motor_control_get_item(g_leg_rt[WALK_LEG_RL].cfg->drive_b_can_id);
    rr_a = motor_control_get_item(g_leg_rt[WALK_LEG_RR].cfg->drive_a_can_id);
    rr_b = motor_control_get_item(g_leg_rt[WALK_LEG_RR].cfg->drive_b_can_id);

    if ((fl_a != 0) && (fl_a->pos_ms != 0U)) {
        fl_a_age_ms = now_ms - fl_a->pos_ms;
    }
    if ((fl_b != 0) && (fl_b->pos_ms != 0U)) {
        fl_b_age_ms = now_ms - fl_b->pos_ms;
    }
    if ((fr_a != 0) && (fr_a->pos_ms != 0U)) {
        fr_a_age_ms = now_ms - fr_a->pos_ms;
    }
    if ((fr_b != 0) && (fr_b->pos_ms != 0U)) {
        fr_b_age_ms = now_ms - fr_b->pos_ms;
    }
    if ((rl_a != 0) && (rl_a->pos_ms != 0U)) {
        rl_a_age_ms = now_ms - rl_a->pos_ms;
    }
    if ((rl_b != 0) && (rl_b->pos_ms != 0U)) {
        rl_b_age_ms = now_ms - rl_b->pos_ms;
    }
    if ((rr_a != 0) && (rr_a->pos_ms != 0U)) {
        rr_a_age_ms = now_ms - rr_a->pos_ms;
    }
    if ((rr_b != 0) && (rr_b->pos_ms != 0U)) {
        rr_b_age_ms = now_ms - rr_b->pos_ms;
    }

    debug_uart_printf(
        "walk st=%s on=%u "
        "FL[nx=%d nz=%d x=%ld z=%ld tx=%lu/%lu] "
        "FR[nx=%d nz=%d x=%ld z=%ld tx=%lu/%lu] "
        "RL[nx=%d nz=%d x=%ld z=%ld tx=%lu/%lu] "
        "RR[nx=%d nz=%d x=%ld z=%ld tx=%lu/%lu]\r\n",
        walking_state_name(g_state),
        (unsigned int)g_on,
        (int)g_leg_rt[WALK_LEG_FL].nx,
        (int)g_leg_rt[WALK_LEG_FL].nz,
        (long)g_leg_rt[WALK_LEG_FL].cmd_x_mm,
        (long)g_leg_rt[WALK_LEG_FL].cmd_z_mm,
        (unsigned long)fl_a_age_ms,
        (unsigned long)fl_b_age_ms,
        (int)g_leg_rt[WALK_LEG_FR].nx,
        (int)g_leg_rt[WALK_LEG_FR].nz,
        (long)g_leg_rt[WALK_LEG_FR].cmd_x_mm,
        (long)g_leg_rt[WALK_LEG_FR].cmd_z_mm,
        (unsigned long)fr_a_age_ms,
        (unsigned long)fr_b_age_ms,
        (int)g_leg_rt[WALK_LEG_RL].nx,
        (int)g_leg_rt[WALK_LEG_RL].nz,
        (long)g_leg_rt[WALK_LEG_RL].cmd_x_mm,
        (long)g_leg_rt[WALK_LEG_RL].cmd_z_mm,
        (unsigned long)rl_a_age_ms,
        (unsigned long)rl_b_age_ms,
        (int)g_leg_rt[WALK_LEG_RR].nx,
        (int)g_leg_rt[WALK_LEG_RR].nz,
        (long)g_leg_rt[WALK_LEG_RR].cmd_x_mm,
        (long)g_leg_rt[WALK_LEG_RR].cmd_z_mm,
        (unsigned long)rr_a_age_ms,
        (unsigned long)rr_b_age_ms);
}

void walking_gait_init(void)
{
    uint32_t i = 0U;

    for (i = 0U; i < 16U; i++) {
        g_ch[i] = 0U;
    }

    AX_SBUS_EnableRxIT();

    walking_leg_init(&g_leg_rt[WALK_LEG_FL], LEG_ID_FL);
    walking_leg_init(&g_leg_rt[WALK_LEG_FR], LEG_ID_FR);
    walking_leg_init(&g_leg_rt[WALK_LEG_RL], LEG_ID_RL);
    walking_leg_init(&g_leg_rt[WALK_LEG_RR], LEG_ID_RR);

    g_on = 0U;
    g_state = WALK_ST_IDLE;
    g_state_ms = HAL_GetTick();
    g_dbg_ms = HAL_GetTick();
    walking_zero_all_n();
}

void walking_gait_step(void)
{
    uint32_t now_ms = HAL_GetTick();
    uint8_t gait_on = 0U;
    uint32_t i = 0U;

    if (AX_SBUS_GetRxData(g_ch) != 0U) {
        if (g_ch[WALK_CH_GAIT_IX] > WALK_GAIT_ON_RAW) {
            gait_on = 1U;
        }
    } else {
        if (g_ch[WALK_CH_GAIT_IX] > WALK_GAIT_ON_RAW) {
            gait_on = 1U;
        }
    }

    walking_state_step(now_ms, gait_on);

    for (i = 0U; i < WALK_LEG_NUM; i++) {
        walking_leg_apply_n(&g_leg_rt[i], now_ms);
    }

    walking_log(now_ms);
}
