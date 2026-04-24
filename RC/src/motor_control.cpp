#include "motor_control.h"
#include "Robstride.h"
#include "can.h"
#include "debug_uart.h"
#include <cstring>

/*
 * 当前这一层不是 RS 库。
 * 这里只做：
 * 1. 电机实例管理
 * 2. 上电使能判断
 * 3. 参数查询
 * 4. 调试状态整理
 * 5. 位置控制 bring-up 小状态机
 */
/*
 * 下面这些常量统一描述 bring-up 与位置控制链路的关键节拍和参数索引。
 * 这样做的原因：
 * 1. 避免控制链里散落魔数
 * 2. 后面调“切模速度 / 查询周期 / 写位置周期”时只改这里
 * 3. 把 RS02 私有协议里用到的关键参数索引固定写清楚
 */
#define MOT_BOOT_WAIT_MS   6000U
#define MOT_EN_RETRY_MS     200U
#define MOT_WAIT_FB_QRY_MS   20U
#define MOT_PROACTIVE_ON_CMD 1U
#define MOT_QRY_GAP_MS      500U
#define MOT_COMM_TO_MS      500U
#define MOT_POS_STEP_MS      10U
#define MOT_RUN_TX_MS         1U
#define MOT_POS_STOP_SETTLE_MS 100U
#define MOT_POS_QRY_TO_MS   300U
#define MOT_HOST_ID       0xFDU
#define MOT_RUN_MODE_IDX  0x7005U
#define MOT_POS_REF_IDX   0x7016U
#define MOT_CSP_SPD_IDX   0x7017U
#define MOT_CSP_CUR_IDX   0x7018U
#define MOT_CSP_CUR_A      7.0f
#define MOT_TRACE_ON         0U

#if MOT_TRACE_ON
#define MOT_TRACE_PRINTF(...) debug_uart_printf(__VA_ARGS__)
#else
#define MOT_TRACE_PRINTF(...) ((void)0)
#endif

/* 8 个固定电机对象。这里不用动态内存，结构更直白。 */
static RobStride_Motor g_m1(0x01U, false);
static RobStride_Motor g_m2(0x02U, false);
static RobStride_Motor g_m3(0x03U, false);
static RobStride_Motor g_m4(0x04U, false);
static RobStride_Motor g_m5(0x05U, false);
static RobStride_Motor g_m6(0x06U, false);
static RobStride_Motor g_m7(0x07U, false);
static RobStride_Motor g_m8(0x08U, false);

/* 固定对象表。下标 0~7 对应 CAN ID 1~8。 */
static RobStride_Motor *g_obj[MOTOR_MAX_NUM] = {
    &g_m1, &g_m2, &g_m3, &g_m4,
    &g_m5, &g_m6, &g_m7, &g_m8
};

/* 电机管理状态表。 */
static motor_item_t g_it[MOTOR_MAX_NUM];

/* 系统初始化时刻。用于统一做冷启动等待。 */
static uint32_t g_init_ms = 0U;

/*
 * WAIT_FB 轮询起点。
 * 作用：
 * 1. 让 1~8 号电机轮流拿到 bring-up 发送机会
 * 2. 避免循环总从低 ID 开始，导致高 ID 长期抢不到邮箱
 */
static uint8_t g_wait_fb_rr_ix = 0U;
/*
 * 位置模式轮询起点。
 * 注意：
 * - 这里不再按“单电机”轮询
 * - 而是按“同一条腿的两台电机”轮询
 */
static uint8_t g_pos_rr_ix = 0U;
/*
 * RUN 态位置参考轮询起点。
 * 作用：
 * 1. 让已经进入 POS_ST_RUN 的电机轮流拿到高频位置帧发送机会
 * 2. 避免每次都从低 ID 开始，导致高 ID 刷新更稀
 */
static uint8_t g_run_rr_ix = 0U;

#define MOT_POS_GROUP_NUM 4U

/*
 * 位置模式分组表。
 * 当前按项目真值固定为四条腿的双电机分组：
 * 1. FL = 4/3
 * 2. FR = 2/1
 * 3. RL = 5/6
 * 4. RR = 7/8
 *
 * 表内存的是 motor_item_t 下标，所以要减 1：
 * 4->3, 3->2, 2->1, 1->0, 5->4, 6->5, 7->6, 8->7
 */
static const uint8_t g_pos_group_ix[MOT_POS_GROUP_NUM][2] = {
    {3U, 2U},
    {1U, 0U},
    {4U, 5U},
    {6U, 7U}
};

/* 全局调试状态。 */
volatile motor_dbg_t g_mot_dbg = {};

static uint8_t id_to_ix(uint8_t id)
{
    /* ix: 电机数组下标 */
    uint8_t ix = 0xFFU;

    if ((id >= 1U) && (id <= MOTOR_MAX_NUM)) {
        ix = (uint8_t)(id - 1U);
    }

    return ix;
}

static RobStride_Motor *get_obj(uint8_t ix)
{
    /* obj: 电机对象指针 */
    RobStride_Motor *obj = 0;

    if (ix < MOTOR_MAX_NUM) {
        obj = g_obj[ix];
    }

    return obj;
}

static void clr_it(uint8_t ix)
{
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    it->id = (uint8_t)(ix + 1U);
    it->req_en = 0U;
    it->online = 0U;
    it->ready = 0U;
    it->pat = 0U;
    it->mode = 0U;
    it->retry = 0U;
    it->st = MOTOR_ST_STOP;
    it->cmd_ms = 0U;
    it->qry_ms = 0U;
    it->rx_ms = 0U;
    it->status_ms = 0U;
    it->mode_ms = 0U;
    it->wait_fb_st = MOTOR_WAIT_FB_ST_PROACTIVE;
    it->wait_fb_ms = 0U;
    it->last_comm = 0U;
    it->last_idx = 0U;
    it->pos_rad = 0.0f;
    it->vel_rad_s = 0.0f;
    it->tor_nm = 0.0f;
    it->tmp_c = 0.0f;
    it->pos_req = 0U;           /* 默认没有位置控制请求 */
    it->pos_st = POS_ST_IDLE;   /* 默认位置状态机空闲 */
    it->pos_ms = 0U;            /* 默认还没有执行过位置状态机动作 */
    it->pos_st_ms = 0U;         /* 默认还没有进入过任何位置状态 */
    it->tgt_pos_rad = 0.0f;     /* 默认位置目标为 0 rad */
    it->tgt_spd_rad_s = 0.0f;   /* 默认 CSP 限速为 0 rad/s */
}

static void snap_tx(uint32_t box)
{
    /* box_u8: 最近一次邮箱号，调试用 */
    uint8_t box_u8 = (uint8_t)box;

    g_mot_dbg.tx_box = box_u8;
    g_mot_dbg.tx_err = HAL_CAN_GetError(&hcan1);
    g_mot_dbg.tsr = hcan1.Instance->TSR;
    g_mot_dbg.esr = hcan1.Instance->ESR;
    g_mot_dbg.free_lv = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
}

static void snap_tx_fail(void)
{
    g_mot_dbg.tx_box = 0xFFU;
    g_mot_dbg.tx_err = HAL_CAN_GetError(&hcan1);
    g_mot_dbg.tsr = hcan1.Instance->TSR;
    g_mot_dbg.esr = hcan1.Instance->ESR;
    g_mot_dbg.free_lv = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
}

/*
 * 统一扩展帧发送入口。
 * 作用：
 * 1. 统一检查 HAL_CAN_AddTxMessage 是否成功
 * 2. 成功时记录邮箱快照，失败时记录失败快照
 * 3. 给上层状态机提供“是否真的发出去”的布尔结果
 */
static uint8_t can_send_ext_checked(uint32_t ext_id, const uint8_t *dat, uint8_t dlc)
{
    CAN_TxHeaderTypeDef hd = {};
    uint8_t txdat[8] = {0};
    uint32_t box = 0U;
    HAL_StatusTypeDef st = HAL_ERROR;
    uint8_t n = 0U;

    hd.IDE = CAN_ID_EXT;
    hd.RTR = CAN_RTR_DATA;
    hd.DLC = dlc;
    hd.ExtId = ext_id;

    if (dat != 0) {
        for (n = 0U; (n < dlc) && (n < 8U); n++) {
            txdat[n] = dat[n];
        }
    }

    st = HAL_CAN_AddTxMessage(&hcan1, &hd, txdat, &box);
    if (st == HAL_OK) {
        snap_tx(box);
        return 1U;
    }

    snap_tx_fail();
    return 0U;
}

static uint8_t send_stop_only(uint8_t id)
{
    /* dat: 停止帧 8 字节数据区，当前全部发 0。 */
    uint8_t dat[8] = {0};
    /* hd: 当前发送帧头。 */
    return can_send_ext_checked(((uint32_t)Communication_Type_MotorStop << 24)
                              | ((uint32_t)MOT_HOST_ID << 8)
                              | (uint32_t)id,
                              dat,
                              8U);
}

/*
 * 位置状态机切换日志。
 * 作用：
 * 1. 只在位置状态机步骤真的变化时打一条短日志
 * 2. 让上板时能直接看到某台电机卡在 STOP / SET_MODE / QRY_MODE / EN / SET_SPD / SET_CUR / RUN 哪一步
 */
static void set_pos_st_with_log(motor_item_t *it,
                                motor_pos_st_t next_st,
                                const char *why,
                                uint32_t now_ms)
{
    /* old_st: 切换前的位置状态。 */
    motor_pos_st_t old_st = it->pos_st;

    if (old_st == next_st) {
        return;
    }

    it->pos_st = next_st;
    it->pos_st_ms = now_ms;
    MOT_TRACE_PRINTF("pos id=%u %u->%u %s m=%u req=%u\r\n",
                     (unsigned int)it->id,
                     (unsigned int)old_st,
                     (unsigned int)next_st,
                     why,
                     (unsigned int)it->mode,
                     (unsigned int)it->pos_req);
}

static uint8_t send_enable_frame(uint8_t id)
{
    uint8_t dat[8] = {0};

    return can_send_ext_checked(((uint32_t)Communication_Type_MotorEnable << 24)
                              | ((uint32_t)MOT_HOST_ID << 8)
                              | (uint32_t)id,
                              dat,
                              8U);
}

static uint8_t send_get_param_u16(uint8_t id, uint16_t idx)
{
    uint8_t dat[8] = {0};

    dat[0] = (uint8_t)idx;
    dat[1] = (uint8_t)(idx >> 8);

    return can_send_ext_checked(((uint32_t)Communication_Type_GetSingleParameter << 24)
                              | ((uint32_t)MOT_HOST_ID << 8)
                              | (uint32_t)id,
                              dat,
                              8U);
}

static uint8_t send_set_mode_u8(uint8_t id, uint16_t idx, uint8_t mode)
{
    uint8_t dat[8] = {0};

    dat[0] = (uint8_t)idx;
    dat[1] = (uint8_t)(idx >> 8);
    dat[4] = mode;

    return can_send_ext_checked(((uint32_t)Communication_Type_SetSingleParameter << 24)
                              | ((uint32_t)MOT_HOST_ID << 8)
                              | (uint32_t)id,
                              dat,
                              8U);
}

static uint8_t send_set_param_f32(uint8_t id, uint16_t idx, float val)
{
    uint8_t dat[8] = {0};

    dat[0] = (uint8_t)idx;
    dat[1] = (uint8_t)(idx >> 8);
    memcpy(&dat[4], &val, 4);

    return can_send_ext_checked(((uint32_t)Communication_Type_SetSingleParameter << 24)
                              | ((uint32_t)MOT_HOST_ID << 8)
                              | (uint32_t)id,
                              dat,
                              8U);
}

static uint8_t send_proactive_frame(uint8_t id, uint8_t on_cmd)
{
    uint8_t dat[8] = {0};

    dat[0] = 0x01U;
    dat[1] = 0x02U;
    dat[2] = 0x03U;
    dat[3] = 0x04U;
    dat[4] = 0x05U;
    dat[5] = 0x06U;
    dat[6] = on_cmd;
    dat[7] = 0x08U;

    return can_send_ext_checked(((uint32_t)Communication_Type_ProactiveEscalationSet << 24)
                              | ((uint32_t)MOT_HOST_ID << 8)
                              | (uint32_t)id,
                              dat,
                              8U);
}

/*
 * 位置控制小状态机步进函数。
 * 作用：
 * 1. 在 READY 状态下，分步完成 CSP 位置模式的切换和运行
 * 2. 每次调用最多只发一步 CAN 指令，避免双电机同时塞爆邮箱
 * 3. 把“切模式”和“正常写位置目标”明确分开
 *
 * 输入：
 * - ix: 电机数组下标，范围 0~7
 * - now_ms: 当前系统时刻，单位 ms
 *
 * 输出：
 * - 无直接返回值
 *
 * 副作用：
 * - 会发送 CAN 帧
 * - 会修改 g_it[ix] 里的 pos_st / pos_ms / 位置控制状态
 *
 * 调用位置：
 * - 由 motor_control_step_10ms() 调用
 *
 * 调用周期：
 * - 10ms 周期
 */
static uint8_t step_pos_mode(uint8_t ix, uint32_t now_ms)
{
    /* it: 当前电机状态项。 */
    motor_item_t *it = &g_it[ix];

    if (it->pos_req == 0U) {
        return 0U;
    }

    /*
     * 这里用 pos_ms 做最小步进间隔限制。
     * 原因是切模式阶段不是实时闭环，没必要每个 10ms 都把一整串命令全部发完。
     * 留出间隔后，更容易让双电机交错完成各自步骤。
     */
    if ((now_ms - it->pos_ms) < MOT_POS_STEP_MS) {
        return 0U;
    }

    /*
     * 进入状态机的第一步：
     * - 如果当前已经在 CSP(5)，就直接进入 RUN
     * - 如果当前还不在 CSP，就从 STOP 开始一步一步切过去
     */
    if (it->pos_st == POS_ST_IDLE) {
        if (it->mode == (uint8_t)CSP_control_mode) {
            set_pos_st_with_log(it, POS_ST_RUN, "already_csp", now_ms);
        } else {
            set_pos_st_with_log(it, POS_ST_STOP, "need_csp", now_ms);
        }
    }

    if (it->pos_st == POS_ST_STOP) {
        if (send_stop_only(it->id) != 0U) {
            it->pos_ms = now_ms;
            set_pos_st_with_log(it, POS_ST_SET_MODE, "stop_sent", now_ms);
            return 1U;
        }
        return 0U;
    }

    if (it->pos_st == POS_ST_SET_MODE) {
        /*
         * 电机模式切换要求在失能状态下进行。
         * 这里在 stop_sent 之后额外等一段时间，再去写 0x7005，
         * 避免“刚发失能就立刻切模式”导致目标电机不认。
         */
        if ((now_ms - it->pos_st_ms) < MOT_POS_STOP_SETTLE_MS) {
            return 0U;
        }

        if (send_set_mode_u8(it->id, MOT_RUN_MODE_IDX, (uint8_t)CSP_control_mode) != 0U) {
            MOT_TRACE_PRINTF("set_mode id=%u val=%u ps=%u\r\n",
                             (unsigned int)it->id,
                             (unsigned int)CSP_control_mode,
                             (unsigned int)it->pos_st);
            it->pos_ms = now_ms;
            set_pos_st_with_log(it, POS_ST_QRY_MODE, "set_mode_5", now_ms);
            return 1U;
        }
        return 0U;
    }

    if (it->pos_st == POS_ST_QRY_MODE) {
        /*
         * 这里主动查询 0x7005，而不是盲目前进到下一步。
         * 原因是只有确认 run_mode 已经变成 5，后面的使能和写位置才有意义。
         */
        if (send_get_param_u16(it->id, MOT_RUN_MODE_IDX) != 0U) {
            it->pos_ms = now_ms;
        } else {
            return 0U;
        }

        if (it->mode == (uint8_t)CSP_control_mode) {
            set_pos_st_with_log(it, POS_ST_EN, "qry_ok", now_ms);
            return 1U;
        }

        if ((it->online != 0U) && ((now_ms - it->pos_st_ms) >= MOT_POS_QRY_TO_MS)) {
            MOT_TRACE_PRINTF("qry_retry id=%u age=%lu m=%u lk=%u\r\n",
                             (unsigned int)it->id,
                             (unsigned long)(now_ms - it->pos_st_ms),
                             (unsigned int)it->mode,
                             (unsigned int)it->online);
            set_pos_st_with_log(it, POS_ST_STOP, "qry_retry", now_ms);
        }
        return 1U;
    }

    if (it->pos_st == POS_ST_EN) {
        if (send_enable_frame(it->id) != 0U) {
            it->pos_ms = now_ms;
            set_pos_st_with_log(it, POS_ST_SET_SPD, "enable_sent", now_ms);
            return 1U;
        }
        return 0U;
    }

    if (it->pos_st == POS_ST_SET_SPD) {
        if (send_set_param_f32(it->id, MOT_CSP_SPD_IDX, it->tgt_spd_rad_s) != 0U) {
            it->pos_ms = now_ms;
            set_pos_st_with_log(it, POS_ST_SET_CUR, "spd_sent", now_ms);
            return 1U;
        }
        return 0U;
    }

    if (it->pos_st == POS_ST_SET_CUR) {
        /*
         * CSP 位置链除了速度上限，还要显式把 0x7018 电流限制写出来。
         * 下地后支撑腿能不能顶住负载，和这个限制直接相关。
         */
        if (send_set_param_f32(it->id, MOT_CSP_CUR_IDX, MOT_CSP_CUR_A) != 0U) {
            it->pos_ms = now_ms;
            set_pos_st_with_log(it, POS_ST_RUN, "cur_sent", now_ms);
            return 1U;
        }
        return 0U;
    }

    if (it->pos_st == POS_ST_RUN) {
        /*
         * RUN 态单独走 1ms 高频轮询。
         * 原因：
         * 1. 切模式阶段需要保守调度，RUN 态则需要更高刷新率
         * 2. 如果 RUN 也继续混在 10ms 轮询里，四条腿同时走时会明显“一帧一帧”
         */
        return 0U;
    }

    return 0U;
}

static void can_rec_if_boff(void)
{
    if ((hcan1.Instance->ESR & CAN_ESR_BOFF) == 0U) {
        return;
    }

    if (g_mot_dbg.boff_cnt < 255U) {
        g_mot_dbg.boff_cnt++;
    }

    (void)HAL_CAN_Stop(&hcan1);
    (void)HAL_CAN_Start(&hcan1);
    (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    if (g_mot_dbg.rec_cnt < 255U) {
        g_mot_dbg.rec_cnt++;
    }
}

static void upd_fdb(uint8_t ix, RobStride_Motor *obj)
{
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    it->pat = (uint8_t)obj->Pos_Info.pattern;
    it->mode = (uint8_t)obj->drw.run_mode.data;
    it->pos_rad = obj->Pos_Info.Angle;
    it->vel_rad_s = obj->Pos_Info.Speed;
    it->tor_nm = obj->Pos_Info.Torque;
    it->tmp_c = obj->Pos_Info.Temp;
}

static void try_mark_ready(uint8_t ix)
{
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    if (it->req_en == 0U) {
        return;
    }

    if (it->online == 0U) {
        return;
    }

    if (it->rx_ms == 0U) {
        return;
    }

    if (it->mode_ms == 0U) {
        return;
    }

    /*
     * READY 判据按当前手册语义收敛为：
     * 1. 已请求使能
     * 2. 最近有合法扩展回包，说明基础通信链还在
     * 3. 收到过 0x7005 回读，说明模式查询链还在
     * 4. run_mode 在当前已知合法范围内
     *
     * comm=2 只表示主动上报状态链是否正常，
     * 不再作为 READY 的硬门槛。
     */
    if (it->mode > 5U) {
        return;
    }

    it->ready = 1U;
    it->st = MOTOR_ST_READY;
}

static uint8_t send_enable_only(uint8_t ix, uint32_t now_ms)
{
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    if (send_enable_frame(it->id) == 0U) {
        return 0U;
    }

    it->cmd_ms = now_ms;
    return 1U;
}

/*
 * 只发“开启主动上报”命令。
 * 作用：
 * 1. 在 WAIT_FB 建链阶段先尝试恢复 comm=2 状态帧
 * 2. 不直接改 READY 判据，先验证目标电机是否开始持续回包
 */
static uint8_t send_proactive_only(uint8_t ix, uint32_t now_ms)
{
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    if (send_proactive_frame(it->id, MOT_PROACTIVE_ON_CMD) == 0U) {
        return 0U;
    }

    it->wait_fb_ms = now_ms;

    /*
     * 这里只打一条很短的日志。
     * 这样上板时能确认这条命令确实发过，
     * 同时又不会把 10ms 周期日志刷得太满。
     */
    MOT_TRACE_PRINTF("mot proactive on id=%u\r\n",
                     (unsigned int)it->id);
    return 1U;
}

static uint8_t send_qry_mode(uint8_t ix, uint32_t now_ms)
{
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    if (send_get_param_u16(it->id, MOT_RUN_MODE_IDX) == 0U) {
        return 0U;
    }

    it->qry_ms = now_ms;
    return 1U;
}

/*
 * WAIT_FB 单步推进。
 * 作用：
 * 1. 把 bring-up 拆成“先开主动上报，再使能，再查询模式”
 * 2. 每次调用最多只发 1 帧，减少邮箱瞬时拥塞
 *
 * 调用位置：
 * - 由 motor_control_step_10ms() 的 WAIT_FB 轮询调度调用
 */
static void step_wait_fb(uint8_t ix, uint32_t now_ms)
{
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    if (it->wait_fb_st == MOTOR_WAIT_FB_ST_PROACTIVE) {
        if (send_proactive_only(ix, now_ms) != 0U) {
            it->wait_fb_st = MOTOR_WAIT_FB_ST_EN;
        }
        return;
    }

    if (it->wait_fb_st == MOTOR_WAIT_FB_ST_EN) {
        if (send_enable_only(ix, now_ms) != 0U) {
            it->wait_fb_ms = now_ms;
            it->wait_fb_st = MOTOR_WAIT_FB_ST_QRY;
        }
        return;
    }

    if (send_qry_mode(ix, now_ms) != 0U) {
        it->wait_fb_ms = now_ms;
        it->wait_fb_st = MOTOR_WAIT_FB_ST_EN;

        if (it->retry < 255U) {
            it->retry++;
        }
    }
}

static uint8_t has_pos_active_req(void)
{
    uint8_t ix = 0U;

    for (ix = 0U; ix < MOTOR_MAX_NUM; ix++) {
        if (g_it[ix].req_en == 0U) {
            continue;
        }
        if (g_it[ix].ready == 0U) {
            continue;
        }
        if (g_it[ix].pos_req == 0U) {
            continue;
        }
        return 1U;
    }

    return 0U;
}

static void step_pos_mode_rr(uint32_t now_ms)
{
    uint8_t off = 0U;

    for (off = 0U; off < MOT_POS_GROUP_NUM; off++) {
        uint8_t grp_ix = (uint8_t)((g_pos_rr_ix + off) % MOT_POS_GROUP_NUM);
        uint8_t sent_cnt = 0U;
        uint8_t slot = 0U;

        /*
         * 同一轮优先尝试同一条腿的两台电机。
         * 目标：
         * 1. 一条腿最多占用两个邮箱
         * 2. 两台电机尽量同轮推进同一步
         * 3. 仍然保持“发送成功才推进状态机”
         */
        for (slot = 0U; slot < 2U; slot++) {
            uint8_t ix = g_pos_group_ix[grp_ix][slot];
            motor_item_t *it = &g_it[ix];

            if (it->req_en == 0U) {
                continue;
            }
            if (it->ready == 0U) {
                continue;
            }
            if (it->pos_req == 0U) {
                continue;
            }

            if (step_pos_mode(ix, now_ms) != 0U) {
                sent_cnt++;
            }
        }

        if (sent_cnt != 0U) {
            g_pos_rr_ix = (uint8_t)((grp_ix + 1U) % MOT_POS_GROUP_NUM);
            break;
        }
    }
}

/*
 * RUN 态高频位置发送单步。
 * 作用：
 * 1. 只处理已经进入 POS_ST_RUN 的电机
 * 2. 每次最多给 1 台电机发 1 帧位置参考
 * 3. 让稳态位置控制和切模式阶段解耦
 */
static uint8_t step_pos_run(uint8_t ix, uint32_t now_ms)
{
    /* it: 当前电机状态项。 */
    motor_item_t *it = &g_it[ix];

    if (it->req_en == 0U) {
        return 0U;
    }
    if (it->ready == 0U) {
        return 0U;
    }
    if (it->pos_req == 0U) {
        return 0U;
    }
    if (it->pos_st != POS_ST_RUN) {
        return 0U;
    }

    /*
     * RUN 态不需要再等 10ms。
     * 这里把最小发送间隔收紧到 1ms，
     * 目标是让四腿同时走时单腿也能保持较高刷新率。
     */
    if ((now_ms - it->pos_ms) < MOT_RUN_TX_MS) {
        return 0U;
    }

    if (send_set_param_f32(it->id, MOT_POS_REF_IDX, it->tgt_pos_rad) != 0U) {
        it->pos_ms = now_ms;
        return 1U;
    }

    return 0U;
}

/*
 * RUN 态高频轮询调度器。
 * 作用：
 * 1. 在 1ms 周期里高频轮询 RUN 态电机
 * 2. 每次只发 1 帧，避免把 3 个邮箱瞬间打满
 * 3. 先解决整身步态时“位置参考更新过稀”的问题
 */
static void step_pos_run_rr(uint32_t now_ms)
{
    /* off: 相对轮询偏移。 */
    uint8_t off = 0U;

    for (off = 0U; off < MOTOR_MAX_NUM; off++) {
        /* ix: 当前被轮询到的电机下标。 */
        uint8_t ix = (uint8_t)((g_run_rr_ix + off) % MOTOR_MAX_NUM);

        if (step_pos_run(ix, now_ms) != 0U) {
            g_run_rr_ix = (uint8_t)((ix + 1U) % MOTOR_MAX_NUM);
            break;
        }
    }
}

/*
 * WAIT_FB 轮询调度器。
 * 作用：
 * 1. 每个 10ms 周期最多只给 1 台 WAIT_FB 电机发 1 帧
 * 2. 用轮询起点保证高低 ID 都能轮到
 */
static void step_wait_fb_rr(uint32_t now_ms)
{
    /* off: 相对轮询偏移 */
    uint8_t off = 0U;

    for (off = 0U; off < MOTOR_MAX_NUM; off++) {
        /* ix: 当前被轮询到的电机下标 */
        uint8_t ix = (uint8_t)((g_wait_fb_rr_ix + off) % MOTOR_MAX_NUM);
        /* it: 当前电机状态项 */
        motor_item_t *it = &g_it[ix];

        if (it->req_en == 0U) {
            continue;
        }

        if (it->st != MOTOR_ST_WAIT_FB) {
            continue;
        }

        if (it->wait_fb_st == MOTOR_WAIT_FB_ST_PROACTIVE) {
            if ((now_ms - it->wait_fb_ms) < MOT_WAIT_FB_QRY_MS) {
                continue;
            }
        } else if (it->wait_fb_st == MOTOR_WAIT_FB_ST_EN) {
            if ((now_ms - it->cmd_ms) < MOT_EN_RETRY_MS) {
                continue;
            }
        } else {
            if ((now_ms - it->wait_fb_ms) < MOT_WAIT_FB_QRY_MS) {
                continue;
            }
        }

        step_wait_fb(ix, now_ms);
        g_wait_fb_rr_ix = (uint8_t)((ix + 1U) % MOTOR_MAX_NUM);
        break;
    }
}

extern "C" void motor_control_init(void)
{
    /* ix: 电机数组下标 */
    uint8_t ix = 0U;

    g_init_ms = HAL_GetTick();

    for (ix = 0U; ix < MOTOR_MAX_NUM; ix++) {
        clr_it(ix);
    }

    g_mot_dbg.rx_cnt = 0U;
    g_mot_dbg.raw_id = 0U;
    g_mot_dbg.ide = 0U;
    g_mot_dbg.can_id = 0U;
    g_mot_dbg.comm = 0U;
    g_mot_dbg.idx = 0U;
    g_mot_dbg.tx_err = 0U;
    g_mot_dbg.tsr = 0U;
    g_mot_dbg.esr = 0U;
    g_mot_dbg.free_lv = 0U;
    g_mot_dbg.tx_box = 0U;
    g_mot_dbg.abort_cnt = 0U;
    g_mot_dbg.boff_cnt = 0U;
    g_mot_dbg.rec_cnt = 0U;
    g_wait_fb_rr_ix = 0U;
    g_pos_rr_ix = 0U;
    g_run_rr_ix = 0U;
}

extern "C" void motor_control_req_en(uint8_t id)
{
    /* ix: 电机数组下标 */
    uint8_t ix = id_to_ix(id);
    /* it: 当前电机状态项 */
    motor_item_t *it = 0;
    /* now_ms: 当前系统 tick */
    uint32_t now_ms = HAL_GetTick();

    if (ix == 0xFFU) {
        return;
    }

    it = &g_it[ix];

    it->req_en = 1U;
    it->online = 0U;
    it->ready = 0U;
    it->retry = 0U;
    it->cmd_ms = 0U;
    it->qry_ms = 0U;
    it->rx_ms = 0U;
    it->status_ms = 0U;
    it->mode_ms = 0U;
    it->wait_fb_st = MOTOR_WAIT_FB_ST_PROACTIVE;
    it->wait_fb_ms = 0U;
    it->pos_req = 0U;
    it->pos_st = POS_ST_IDLE;
    it->pos_ms = 0U;
    it->pos_st_ms = 0U;
    it->tgt_pos_rad = 0.0f;
    it->tgt_spd_rad_s = 0.0f;

    if ((now_ms - g_init_ms) < MOT_BOOT_WAIT_MS) {
        it->st = MOTOR_ST_WAIT_BOOT;
    } else {
        it->st = MOTOR_ST_WAIT_FB;
    }
}

extern "C" void motor_control_req_dis(uint8_t id, uint8_t clr_err)
{
    /* ix: 电机数组下标 */
    uint8_t ix = id_to_ix(id);
    /* obj: 电机对象 */
    RobStride_Motor *obj = 0;
    /* it: 当前电机状态项 */
    motor_item_t *it = 0;

    if (ix == 0xFFU) {
        return;
    }

    obj = get_obj(ix);
    it = &g_it[ix];

    it->req_en = 0U;
    it->online = 0U;
    it->ready = 0U;
    it->st = MOTOR_ST_STOP;
    it->pos_req = 0U;          /* 失能后清掉位置控制请求，防止旧请求残留 */
    it->pos_st = POS_ST_IDLE;  /* 失能后把位置状态机退回空闲态 */
    it->pos_ms = 0U;           /* 清空位置状态机动作时间戳 */
    it->pos_st_ms = 0U;        /* 清空位置状态机进入时间戳 */

    if (obj == 0) {
        return;
    }

    obj->Disenable_Motor(clr_err);
    snap_tx(obj->get_tx_mailbox());
}

extern "C" void motor_control_query_mode(uint8_t id)
{
    /* ix: 电机数组下标 */
    uint8_t ix = id_to_ix(id);

    if (ix == 0xFFU) {
        return;
    }

    send_qry_mode(ix, HAL_GetTick());
}

extern "C" void motor_control_set_speed(uint8_t id, float spd_rad_s, float lim_cur_a)
{
    /* ix: 电机数组下标 */
    uint8_t ix = id_to_ix(id);
    /* obj: 电机对象 */
    RobStride_Motor *obj = 0;
    /* it: 当前电机状态项 */
    motor_item_t *it = 0;

    if (ix == 0xFFU) {
        return;
    }

    obj = get_obj(ix);
    it = &g_it[ix];

    if (obj == 0) {
        return;
    }

    /*
     * 当前阶段先做最保守保护：
     * 没 READY 就不发运动指令。
     */
    if (it->ready == 0U) {
        return;
    }

    obj->RobStride_Motor_Speed_control(spd_rad_s, lim_cur_a);
    snap_tx(obj->get_tx_mailbox());
    it->cmd_ms = HAL_GetTick();
}

extern "C" void motor_control_set_pos(uint8_t id, float pos_rad, float lim_spd_rad_s)
{
    /* ix: 电机数组下标。 */
    uint8_t ix = id_to_ix(id);
    /* it: 当前电机状态项。 */
    motor_item_t *it = 0;

    if (ix == 0xFFU) {
        return;
    }

    it = &g_it[ix];

    if (it->ready == 0U) {
        return;
    }

    /*
     * 这里不直接连续发“停止/切模/查询/使能/写限速/写位置”。
     * 原因是：
     * 1. 双电机同时联调时，连续发太多帧容易把 CAN 邮箱占满
     * 2. 切模式属于配置阶段，不应该和正常位置控制混成一口气发送
     * 3. 上层 set_pos 只负责表达“我要去哪里”，真正怎么一步步切过去交给位置状态机
     */
    it->tgt_pos_rad = pos_rad;           /* 记录最新目标位置 */
    it->tgt_spd_rad_s = lim_spd_rad_s;   /* 记录最新 CSP 限速 */
    it->pos_req = 1U;                    /* 标记：该电机存在位置控制请求 */

    /*
     * 如果当前已经在 CSP，就直接进入 RUN。
     * 如果当前还不在 CSP，而且状态机仍空闲，就从 STOP 开始走 bring-up。
     */
    if (it->mode == (uint8_t)CSP_control_mode) {
        it->pos_st = POS_ST_RUN;
        it->pos_st_ms = HAL_GetTick();
    } else if (it->pos_st == POS_ST_IDLE) {
        it->pos_st = POS_ST_STOP;
        it->pos_st_ms = HAL_GetTick();
    }
}

extern "C" void motor_control_on_can_frame(const CAN_RxHeaderTypeDef *hd,
                                           const uint8_t *dat,
                                           uint32_t now_ms)
{
    /* raw_id: 当前原始扩展帧 ID */
    uint32_t raw_id = 0U;
    /* id: 当前解析出的电机 ID */
    uint8_t id = 0U;
    /* comm: 当前通信类型 */
    uint8_t comm = 0U;
    /* ix: 电机数组下标 */
    uint8_t ix = 0xFFU;
    /* idx: 当前参数索引 */
    uint16_t idx = 0U;
    /* obj: 电机对象 */
    RobStride_Motor *obj = 0;
    /* it: 当前电机状态项 */
    motor_item_t *it = 0;

    if ((hd == 0) || (dat == 0)) {
        return;
    }

    g_mot_dbg.rx_cnt++;
    g_mot_dbg.ide = (uint8_t)hd->IDE;

    /*
     * 当前阶段只走 RS 私有协议扩展帧。
     * MIT 标准帧以后再单独接，不和这轮混在一起。
     */
    if (hd->IDE != CAN_ID_EXT) {
        g_mot_dbg.raw_id = hd->StdId;
        g_mot_dbg.can_id = 0U;
        g_mot_dbg.comm = 0U;
        g_mot_dbg.idx = 0U;
        return;
    }

    raw_id = hd->ExtId;
    id = (uint8_t)((raw_id >> 8) & 0xFFU);
    comm = (uint8_t)((raw_id >> 24) & 0x3FU);

    g_mot_dbg.raw_id = raw_id;
    g_mot_dbg.can_id = id;
    g_mot_dbg.comm = comm;

    ix = id_to_ix(id);
    if (ix == 0xFFU) {
        g_mot_dbg.idx = 0U;
        return;
    }

    obj = get_obj(ix);
    it = &g_it[ix];

    if (obj == 0) {
        return;
    }

    if (comm == 17U) {
        idx = (uint16_t)dat[0] | ((uint16_t)dat[1] << 8);
        g_mot_dbg.idx = idx;
    } else {
        g_mot_dbg.idx = 0U;
    }

    obj->RobStride_Motor_Analysis((uint8_t *)dat, raw_id);

    it->rx_ms = now_ms;
    it->online = 1U;
    it->last_comm = comm;
    if (comm == 17U) {
        it->last_idx = idx;
    } else {
        it->last_idx = 0U;
    }

    if ((comm == 17U) && (idx == MOT_RUN_MODE_IDX)) {
        it->mode_ms = now_ms;
        it->mode = (uint8_t)obj->drw.run_mode.data;
        MOT_TRACE_PRINTF("mode_fb id=%u val=%u ps=%u req=%u r=%u\r\n",
                         (unsigned int)it->id,
                         (unsigned int)it->mode,
                         (unsigned int)it->pos_st,
                         (unsigned int)it->pos_req,
                         (unsigned int)it->ready);
        try_mark_ready(ix);
    }

    if (comm == 2U) {
        it->status_ms = now_ms;
        upd_fdb(ix, obj);
        try_mark_ready(ix);
    }
}

extern "C" void motor_control_step_1ms(uint32_t now_ms)
{
    /* ix: 电机数组下标 */
    uint8_t ix = 0U;
    /* it: 当前电机状态项 */
    motor_item_t *it = 0;

    can_rec_if_boff();

    for (ix = 0U; ix < MOTOR_MAX_NUM; ix++) {
        it = &g_it[ix];

        if (it->req_en == 0U) {
            continue;
        }

        /*
         * READY 后如果长时间没有任何合法扩展回包，就回退到 WAIT_FB。
         * 这里看基础通信链是否还在，不再把 comm=2 主动上报
         * 当成唯一在线依据。
         */
        if (it->online != 0U) {
            if ((now_ms - it->rx_ms) > MOT_COMM_TO_MS) {
                it->online = 0U;
                it->ready = 0U;
                it->st = MOTOR_ST_WAIT_FB;
                it->wait_fb_st = MOTOR_WAIT_FB_ST_PROACTIVE;
                it->wait_fb_ms = 0U;
            }
        }
    }

    step_pos_run_rr(now_ms);
}

extern "C" void motor_control_step_10ms(uint32_t now_ms)
{
    /* ix: 电机数组下标 */
    uint8_t ix = 0U;
    /* it: 当前电机状态项 */
    motor_item_t *it = 0;

    for (ix = 0U; ix < MOTOR_MAX_NUM; ix++) {
        it = &g_it[ix];

        if (it->req_en == 0U) {
            continue;
        }

        if (it->st == MOTOR_ST_WAIT_BOOT) {
            if ((now_ms - g_init_ms) >= MOT_BOOT_WAIT_MS) {
                it->st = MOTOR_ST_WAIT_FB;
                it->wait_fb_st = MOTOR_WAIT_FB_ST_PROACTIVE;
                it->wait_fb_ms = 0U;
            } else {
                continue;
            }
        }

        if (it->st == MOTOR_ST_READY) {
            /*
             * READY 后先推进位置控制小状态机。
             * 这样位置模式切换和正常位置下发都统一走这里，
             * 不会再在上层调用点瞬间堆很多帧。
             */
            continue;
        }
    }

    step_pos_mode_rr(now_ms);

    if (has_pos_active_req() == 0U) {
        for (ix = 0U; ix < MOTOR_MAX_NUM; ix++) {
            it = &g_it[ix];

            if (it->req_en == 0U) {
                continue;
            }
            if (it->st != MOTOR_ST_READY) {
                continue;
            }
            if ((now_ms - it->qry_ms) >= MOT_QRY_GAP_MS) {
                if (send_qry_mode(ix, now_ms) != 0U) {
                    break;
                }
            }
        }
    }

    step_wait_fb_rr(now_ms);
}

extern "C" const motor_item_t *motor_control_get_item(uint8_t id)
{
    /* ix: 电机数组下标 */
    uint8_t ix = id_to_ix(id);

    if (ix == 0xFFU) {
        return 0;
    }

    return &g_it[ix];
}

extern "C" uint8_t motor_control_is_ready(uint8_t id)
{
    /* it: 当前电机状态项 */
    const motor_item_t *it = motor_control_get_item(id);

    if (it == 0) {
        return 0U;
    }

    return it->ready;
}
