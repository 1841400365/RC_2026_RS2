#ifndef RC_2026_RS2_MOTOR_CONTROL_H
#define RC_2026_RS2_MOTOR_CONTROL_H

#include <stdint.h>
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_MAX_NUM 8U

/*
 * 电机管理层状态。
 * 这不是 RS 底层驱动状态，而是本项目上层管理状态。
 */
typedef enum
{
    MOTOR_ST_STOP = 0,
    MOTOR_ST_WAIT_BOOT = 1,
    MOTOR_ST_WAIT_FB = 2,
    MOTOR_ST_READY = 3,
    MOTOR_ST_ERR = 4
} motor_st_t;

/*
 * WAIT_FB 子步骤。
 * 作用：
 * 1. 先尝试打开主动上报，再使能，再查询模式
 * 2. 避免一个 10ms 周期里对同一台电机连续塞多帧
 */
typedef enum
{
    MOTOR_WAIT_FB_ST_PROACTIVE = 0, /* 先开主动上报 */
    MOTOR_WAIT_FB_ST_EN = 1,        /* 再发使能帧 */
    MOTOR_WAIT_FB_ST_QRY = 2        /* 最后查 0x7005 run_mode */
} motor_wait_fb_st_t;

/*
 * 位置控制 bring-up 小状态机。
 * 作用：
 * 1. 把 CSP 切模过程拆成多个小步
 * 2. 每个周期每台电机只发一步，避免双电机同时塞很多帧
 * 3. 把“切模式”和“正常位置运行”明确分开
 */
typedef enum
{
    POS_ST_IDLE = 0,     /* 空闲态：当前没有位置控制请求 */
    POS_ST_STOP = 1,     /* 先发停止帧，准备切模式 */
    POS_ST_SET_MODE = 2, /* 写 0x7005 = 5，切到 CSP */
    POS_ST_QRY_MODE = 3, /* 查询 0x7005，确认是否真的切到 5 */
    POS_ST_EN = 4,       /* 模式确认后重新使能电机 */
    POS_ST_SET_SPD = 5,  /* 写 0x7017，设置 CSP 速度限制 */
    POS_ST_SET_CUR = 6,  /* 写 0x7018，设置 CSP 电流限制 */
    POS_ST_RUN = 7       /* 正常运行态：周期写 0x7016 位置目标 */
} motor_pos_st_t;

/*
 * 单个电机的管理状态。
 * 后面 watch 窗口、联调日志、单腿 bring-up 都看这里。
 */
typedef struct
{
    uint8_t id;         /* 电机 CAN ID */
    uint8_t req_en;     /* 是否请求使能 */
    uint8_t online;     /* 最近通信是否在线：最近是否收到任意合法扩展回包 */
    uint8_t ready;      /* 当前是否准备好 */
    uint8_t pat;        /* 运行态 pattern */
    uint8_t mode;       /* 当前 run_mode */
    uint8_t retry;      /* 使能重试次数 */
    motor_st_t st;      /* 当前管理状态 */
    uint32_t cmd_ms;    /* 最近一次发命令时刻 */
    uint32_t qry_ms;    /* 最近一次发查询时刻 */
    uint32_t rx_ms;     /* 最近一次收到任意合法扩展回包时刻 */
    uint32_t status_ms; /* 最近一次收到主动上报状态帧(comm=2)时刻 */
    uint32_t mode_ms;   /* 最近一次收到 0x7005(run_mode) 回读时刻 */
    motor_wait_fb_st_t wait_fb_st; /* WAIT_FB 子步骤：当前该发使能还是查模式 */
    uint32_t wait_fb_ms;           /* WAIT_FB 子步骤最近一次动作时刻 */
    uint8_t last_comm;  /* 最近一次收到的通信类型 */
    uint16_t last_idx;  /* 最近一次收到的参数索引；非 17 类帧时为 0 */
    float pos_rad;      /* 当前反馈位置 */
    float vel_rad_s;    /* 当前反馈速度 */
    float tor_nm;       /* 当前反馈力矩 */
    float tmp_c;        /* 当前反馈温度 */
    uint8_t pos_req;         /* 是否存在位置控制请求 */
    motor_pos_st_t pos_st;   /* 位置控制小状态机当前步骤 */
    uint32_t pos_ms;         /* 位置状态机最近一次动作时刻 */
    uint32_t pos_st_ms;      /* 当前位置状态进入时刻，用于卡步超时判断 */
    float tgt_pos_rad;       /* 目标位置，单位 rad */
    float tgt_spd_rad_s;     /* CSP 限速，单位 rad/s */
} motor_item_t;

/*
 * CAN 调试状态。
 * 只保留最关键的一组字段，避免之前那样散成很多全局变量。
 */
typedef struct
{
    uint32_t rx_cnt;    /* 收包计数 */
    uint32_t raw_id;    /* 最近一次原始 CAN ID */
    uint8_t ide;        /* 最近一次 IDE */
    uint8_t can_id;     /* 最近一次解析出的 CAN ID */
    uint8_t comm;       /* 最近一次通信类型 */
    uint16_t idx;       /* 最近一次参数索引 */
    uint32_t tx_err;    /* 最近一次 CAN 发送错误 */
    uint32_t tsr;       /* 最近一次 TSR 快照 */
    uint32_t esr;       /* 最近一次 ESR 快照 */
    uint32_t free_lv;   /* 最近一次空邮箱数量 */
    uint8_t tx_box;     /* 最近一次发送邮箱 */
    uint8_t abort_cnt;  /* 发送中止次数 */
    uint8_t boff_cnt;   /* bus-off 次数 */
    uint8_t rec_cnt;    /* bus-off 恢复次数 */
} motor_dbg_t;

extern volatile motor_dbg_t g_mot_dbg;

/*
 * 初始化 motor_control。
 * 作用：
 * 1. 建立 8 个电机实例映射
 * 2. 清空状态和调试信息
 * 3. 给后续 step 函数做准备
 */
void motor_control_init(void);

/*
 * 1ms 周期任务。
 * 当前主要处理：
 * 1. bus-off 恢复
 * 2. 通信超时回退
 */
void motor_control_step_1ms(uint32_t now_ms);

/*
 * 10ms 周期任务。
 * 当前主要处理：
 * 1. 冷启动等待
 * 2. 非阻塞使能重试
 * 3. 位置模式调度
 * 4. 周期查询 run_mode
 */
void motor_control_step_10ms(uint32_t now_ms);

/*
 * 请求某个电机进入使能流程。
 */
void motor_control_req_en(uint8_t id);

/*
 * 请求某个电机失能。
 */
void motor_control_req_dis(uint8_t id, uint8_t clr_err);

/*
 * 主动查询 run_mode(0x7005)。
 */
void motor_control_query_mode(uint8_t id);

/*
 * 速度模式接口。
 * 当前只是统一出口，后面可继续叠加限幅和状态检查。
 */
void motor_control_set_speed(uint8_t id, float spd_rad_s, float lim_cur_a);

/*
 * 位置模式接口。
 * 当前只记录目标值和请求标志。
 * 真正的切模、使能、限速和位置下发放到 10ms 周期状态机里完成。
 */
void motor_control_set_pos(uint8_t id, float pos_rad, float lim_spd_rad_s);

/*
 * 来自 can_receive 的收包入口。
 */
void motor_control_on_can_frame(const CAN_RxHeaderTypeDef *hd,
                                const uint8_t *dat,
                                uint32_t now_ms);

/*
 * 取某个电机当前状态。
 * 这是只读指针，外部不要写。
 */
const motor_item_t *motor_control_get_item(uint8_t id);

/*
 * 判断某个电机当前是否 READY。
 */
uint8_t motor_control_is_ready(uint8_t id);

#ifdef __cplusplus
}
#endif

#endif
