#include "motor_control.h"
#include "Robstride.h"
#include "can.h"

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
#define MOT_QRY_GAP_MS      500U
#define MOT_COMM_TO_MS      500U
#define MOT_POS_STEP_MS      10U
#define MOT_HOST_ID       0xFDU
#define MOT_RUN_MODE_IDX  0x7005U
#define MOT_POS_REF_IDX   0x7016U
#define MOT_CSP_SPD_IDX   0x7017U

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

/* 全局调试状态。 */
volatile motor_dbg_t g_mot_dbg = {0};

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
    it->mode_ms = 0U;
    it->pos_rad = 0.0f;
    it->vel_rad_s = 0.0f;
    it->tor_nm = 0.0f;
    it->tmp_c = 0.0f;
    it->pos_req = 0U;           /* 默认没有位置控制请求 */
    it->pos_st = POS_ST_IDLE;   /* 默认位置状态机空闲 */
    it->pos_ms = 0U;            /* 默认还没有执行过位置状态机动作 */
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

static void send_stop_only(uint8_t id)
{
    /* dat: 停止帧 8 字节数据区，当前全部发 0。 */
    uint8_t dat[8] = {0};
    /* hd: 当前发送帧头。 */
    CAN_TxHeaderTypeDef hd = {0};
    /* box: 本次发送占用的邮箱号。 */
    uint32_t box = 0U;

    /*
     * 这里只发“停止运行帧”。
     * 不直接调用 RS 库里的 Disenable_Motor()，
     * 因为那个函数还会顺手把 run_mode 写回 0，
     * 会把我们正在验证的 CSP 切模过程打乱。
     *
     * 这个 helper 只服务于“位置模式切换前”的准备阶段，
     * 不参与正常运行态的位置目标下发。
     */
    hd.IDE = CAN_ID_EXT;
    hd.RTR = CAN_RTR_DATA;
    hd.DLC = 8U;
    hd.ExtId = ((uint32_t)Communication_Type_MotorStop << 24)
             | ((uint32_t)MOT_HOST_ID << 8)
             | (uint32_t)id;

    (void)HAL_CAN_AddTxMessage(&hcan1, &hd, dat, &box);
    snap_tx(box);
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
static void step_pos_mode(uint8_t ix, uint32_t now_ms)
{
    /* obj: 当前电机对象。 */
    RobStride_Motor *obj = get_obj(ix);
    /* it: 当前电机状态项。 */
    motor_item_t *it = &g_it[ix];

    if (obj == 0) {
        return;
    }

    if (it->pos_req == 0U) {
        return;
    }

    /*
     * 这里用 pos_ms 做最小步进间隔限制。
     * 原因是切模式阶段不是实时闭环，没必要每个 10ms 都把一整串命令全部发完。
     * 留出间隔后，更容易让双电机交错完成各自步骤。
     */
    if ((now_ms - it->pos_ms) < MOT_POS_STEP_MS) {
        return;
    }

    /*
     * 进入状态机的第一步：
     * - 如果当前已经在 CSP(5)，就直接进入 RUN
     * - 如果当前还不在 CSP，就从 STOP 开始一步一步切过去
     */
    if (it->pos_st == POS_ST_IDLE) {
        if (it->mode == (uint8_t)CSP_control_mode) {
            it->pos_st = POS_ST_RUN;
        } else {
            it->pos_st = POS_ST_STOP;
        }
    }

    if (it->pos_st == POS_ST_STOP) {
        send_stop_only(it->id);
        it->pos_ms = now_ms;
        it->pos_st = POS_ST_SET_MODE;
        return;
    }

    if (it->pos_st == POS_ST_SET_MODE) {
        obj->Set_RobStride_Motor_parameter(MOT_RUN_MODE_IDX,
                                           (float)CSP_control_mode,
                                           Set_mode);
        snap_tx(obj->get_tx_mailbox());
        it->pos_ms = now_ms;
        it->pos_st = POS_ST_QRY_MODE;
        return;
    }

    if (it->pos_st == POS_ST_QRY_MODE) {
        /*
         * 这里主动查询 0x7005，而不是盲目前进到下一步。
         * 原因是只有确认 run_mode 已经变成 5，后面的使能和写位置才有意义。
         */
        obj->Get_RobStride_Motor_parameter(MOT_RUN_MODE_IDX);
        snap_tx(obj->get_tx_mailbox());
        it->pos_ms = now_ms;

        if (it->mode == (uint8_t)CSP_control_mode) {
            it->pos_st = POS_ST_EN;
        }
        return;
    }

    if (it->pos_st == POS_ST_EN) {
        obj->Enable_Motor();
        snap_tx(obj->get_tx_mailbox());
        it->pos_ms = now_ms;
        it->pos_st = POS_ST_SET_SPD;
        return;
    }

    if (it->pos_st == POS_ST_SET_SPD) {
        obj->Set_RobStride_Motor_parameter(MOT_CSP_SPD_IDX,
                                           it->tgt_spd_rad_s,
                                           Set_parameter);
        snap_tx(obj->get_tx_mailbox());
        it->pos_ms = now_ms;
        it->pos_st = POS_ST_RUN;
        return;
    }

    if (it->pos_st == POS_ST_RUN) {
        /*
         * 进入 RUN 后，当前位置目标由上层持续更新，
         * 这里周期性写 0x7016 即可。
         */
        obj->Set_RobStride_Motor_parameter(MOT_POS_REF_IDX,
                                           it->tgt_pos_rad,
                                           Set_parameter);
        snap_tx(obj->get_tx_mailbox());
        it->pos_ms = now_ms;
        return;
    }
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

    if (it->mode_ms == 0U) {
        return;
    }

    /*
     * READY 判据先保持简单：
     * 1. 收到反馈
     * 2. 收到 run_mode 回读
     * 3. pattern == 2
     * 4. mode 在 0~5 合法范围内
     */
    if (it->pat != 2U) {
        return;
    }

    if (it->mode > 5U) {
        return;
    }

    it->ready = 1U;
    it->st = MOTOR_ST_READY;
}

static void send_en_qry(uint8_t ix, uint32_t now_ms)
{
    /* obj: 电机对象 */
    RobStride_Motor *obj = get_obj(ix);
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    if (obj == 0) {
        return;
    }

    /*
     * 这里固定“使能 + 查询 run_mode”一起发。
     * 原因是只看到状态帧还不够，还要确认参数查询链确实通。
     */
    obj->Enable_Motor();
    snap_tx(obj->get_tx_mailbox());

    obj->Get_RobStride_Motor_parameter(MOT_RUN_MODE_IDX);
    snap_tx(obj->get_tx_mailbox());

    it->cmd_ms = now_ms;
    it->qry_ms = now_ms;

    if (it->retry < 255U) {
        it->retry++;
    }
}

static void send_qry_mode(uint8_t ix, uint32_t now_ms)
{
    /* obj: 电机对象 */
    RobStride_Motor *obj = get_obj(ix);
    /* it: 当前电机状态项 */
    motor_item_t *it = &g_it[ix];

    if (obj == 0) {
        return;
    }

    obj->Get_RobStride_Motor_parameter(MOT_RUN_MODE_IDX);
    snap_tx(obj->get_tx_mailbox());
    it->qry_ms = now_ms;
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
    it->mode_ms = 0U;
    it->pos_req = 0U;
    it->pos_st = POS_ST_IDLE;
    it->pos_ms = 0U;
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
    } else if (it->pos_st == POS_ST_IDLE) {
        it->pos_st = POS_ST_STOP;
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

    it->online = 1U;
    it->rx_ms = now_ms;

    if ((comm == 17U) && (idx == MOT_RUN_MODE_IDX)) {
        it->mode_ms = now_ms;
    }

    upd_fdb(ix, obj);
    try_mark_ready(ix);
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
         * READY 后如果长时间没新反馈，就回退到 WAIT_FB。
         * 这样后面单腿联调不会误吃旧数据。
         */
        if (it->online != 0U) {
            if ((now_ms - it->rx_ms) > MOT_COMM_TO_MS) {
                it->online = 0U;
                it->ready = 0U;
                it->st = MOTOR_ST_WAIT_FB;
            }
        }
    }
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
            } else {
                continue;
            }
        }

        if (it->st == MOTOR_ST_WAIT_FB) {
            if ((now_ms - it->cmd_ms) >= MOT_EN_RETRY_MS) {
                send_en_qry(ix, now_ms);
            }
            continue;
        }

        if (it->st == MOTOR_ST_READY) {
            /*
             * READY 后先推进位置控制小状态机。
             * 这样位置模式切换和正常位置下发都统一走这里，
             * 不会再在上层调用点瞬间堆很多帧。
             */
            step_pos_mode(ix, now_ms);

            /*
             * run_mode 的周期查询仍然保留。
             * 这样调试日志里的 mode 字段会持续刷新，
             * 便于观察电机是否真的稳定停在目标模式。
             */
            if ((now_ms - it->qry_ms) >= MOT_QRY_GAP_MS) {
                send_qry_mode(ix, now_ms);
            }
            continue;
        }
    }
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
