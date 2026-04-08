#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include "motor_position.h"

/* ============================================================================
 * 多电机配置参数
 * ============================================================================ */

/**
 * @brief 最大支持电机数量
 * @note  固定支持8个电机，对应CAN ID 0x01 ~ 0x08
 *        数组索引0对应CAN ID 0x01，索引1对应0x02，以此类推
 */
#define MOTOR_CTRL_MAX_MOTORS       8U

/**
 * @brief 电机ID起始值（0x01表示第一个电机）
 */
#define MOTOR_CTRL_ID_BASE          0x01U

/* ============================================================================
 * 急停保护类型定义
 * ============================================================================ */

/**
 * @brief 急停触发类型枚举
 * @note  用于区分不同类型的急停事件，便于故障诊断
 */
typedef enum {
    EMERGENCY_STOP_NONE = 0,       /*!< 正常状态，无急停 */
    EMERGENCY_STOP_SOFTWARE,       /*!< 软件急停：用户主动触发 */
    EMERGENCY_STOP_COMM_TIMEOUT,   /*!< 通信超时：超过阈值未收到电机反馈 */
    EMERGENCY_STOP_MOTOR_FAULT,    /*!< 电机故障：电机返回故障码 */
    EMERGENCY_STOP_HARDWARE        /*!< 硬件急停：外部急停信号（预留） */
} EmergencyStopType_t;

/**
 * @brief 急停状态结构体
 * @note  记录急停触发的时间、类型和复位状态
 */
typedef struct {
    EmergencyStopType_t type;      /*!< 急停类型 */
    uint32_t trigger_tick;         /*!< 触发时间戳（ms） */
    uint8_t is_triggered;          /*!< 是否已触发急停标志 */
    uint8_t requires_reset;        /*!< 是否需要手动复位（防止误恢复） */
} EmergencyStopState_t;

/* ============================================================================
 * 电机状态结构体（每个电机的独立状态）
 * ============================================================================ */

/**
 * @brief 单个电机的状态结构体
 * @note  每个电机都有独立的诊断和反馈数据
 */
typedef struct {
    /* 电机使能状态 */
    uint8_t is_enabled;                     /*!< 是否使能 */
    uint8_t setup_done;                     /*!< 初始化是否完成 */
    
    /* 目标值 */
    float target_speed_rad_per_sec;         /*!< 目标速度（rad/s） */
    float current_limit_a;                  /*!< 电流限制（A） */
    
    /* 反馈数据 */
    float feedback_speed_rad_per_sec;       /*!< 反馈速度（rad/s） */
    float feedback_position_rad;            /*!< 反馈位置（rad） */
    uint16_t raw_encoder;                   /*!< 原始编码器值（0-65535） */
    
    /* 通信诊断 */
    uint32_t last_rx_tick;                  /*!< 上次接收时间戳 */
    uint8_t rx_seen;                        /*!< 是否收到过反馈 */
    uint32_t last_rx_id;                    /*!< 上次接收的CAN ID */
    
    /* 多圈位置管理器（每个电机独立） */
    MotorPosition_Unwrap position_unwrap;   /*!< 多圈位置解包器 */
} MotorState_t;

/* ============================================================================
 * 全局变量声明
 * ============================================================================ */

/**
 * @brief 电机状态数组（全局可访问）
 * @note  索引0对应CAN ID 0x01状态，索引1对应0x02状态，以此类推 。
 *        使用前请通过 motor_ctrl_get_motor_count() 获取实际电机数量
 */
extern MotorState_t g_motor_states[MOTOR_CTRL_MAX_MOTORS];

/**
 * @brief 实际配置的电机数量
 * @note  在 motor_ctrl_init_multi() 中设置，用于遍历电机
 */
extern uint8_t g_motor_count;

/**
 * @brief 急停状态（全局）
 */
extern EmergencyStopState_t g_emergency_stop;

/* ============================================================================
 * 函数声明 - 多电机管理
 * ============================================================================ */

/**
 * @brief  初始化多电机控制系统
 * @param  motor_count: 实际电机数量（1-8）
 * @retval HAL_OK: 成功, HAL_ERROR: 失败（参数越界）
 * @note   必须在其他电机控制函数之前调用
 *         电机会被分配ID: 0x01, 0x02, ..., 0x0N（N=motor_count）
 */
HAL_StatusTypeDef motor_ctrl_init_multi(uint8_t motor_count);

/**
 * @brief  获取实际配置的电机数量
 * @retval 电机数量（1-8）
 */
uint8_t motor_ctrl_get_motor_count(void);

/**
 * @brief  设置指定电机的速度
 * @param  motor_idx: 电机索引（0-7，对应ID 0x01-0x08）
 * @param  speed: 目标速度（rad/s）
 * @param  limit_cur: 电流限制（A）
 * @retval HAL_OK: 成功, HAL_ERROR: 失败（索引越界）
 * @note   速度范围会被限制在 [-20, 20] rad/s
 *         电流限制会被限制在 [0, 6] A
 */
HAL_StatusTypeDef motor_ctrl_set_speed_motor(uint8_t motor_idx, float speed, float limit_cur);

/**
 * @brief  获取指定电机的多圈位置（弧度）
 * @param  motor_idx: 电机索引（0-7）
 * @retval 多圈位置（弧度），索引越界返回0
 */
float motor_ctrl_get_position_multiturn(uint8_t motor_idx);

/**
 * @brief  获取指定电机的原始编码器值
 * @param  motor_idx: 电机索引（0-7）
 * @retval 原始编码器值（0-65535），索引越界返回0
 */
uint16_t motor_ctrl_get_raw_encoder(uint8_t motor_idx);

/**
 * @brief  获取指定电机的反馈速度
 * @param  motor_idx: 电机索引（0-7）
 * @retval 反馈速度（rad/s），索引越界返回0
 */
float motor_ctrl_get_feedback_speed(uint8_t motor_idx);

/**
 * @brief  获取指定电机的单圈位置
 * @param  motor_idx: 电机索引（0-7）
 * @retval 单圈位置（rad），索引越界返回0
 */
float motor_ctrl_get_feedback_position(uint8_t motor_idx);

/* ============================================================================
 * 函数声明 - 周期任务和回调
 * ============================================================================ */

/**
 * @brief  周期任务：推进初始化、保活使能、按节拍发速度指令
 * @note   应在主循环中以10-20ms周期调用
 *         内部会处理所有电机的状态更新和CAN通信
 */
void motor_ctrl_task(void);

/**
 * @brief  CAN接收回调入口
 * @param  hcan: CAN句柄
 * @note   在HAL_CAN_RxFifo0MsgPendingCallback中调用
 *         自动分发到对应电机的状态更新
 */
void motor_ctrl_on_can_rx(CAN_HandleTypeDef *hcan);

/* ============================================================================
 * 函数声明 - 急停保护
 * ============================================================================ */

/**
 * @brief  触发急停
 * @param  type: 急停类型（见EmergencyStopType_t枚举）
 * @note   触发后会：
 *         1. 立即发送失能命令给所有电机
 *         2. 清空CAN发送队列
 *         3. 设置急停标志，阻止新的控制命令
 *         4. 记录触发时间和类型
 */
void motor_ctrl_emergency_stop(EmergencyStopType_t type);

/**
 * @brief  复位急停状态
 * @note   复位后需要重新初始化电机或手动使能
 *         只有确认故障已清除后才能调用
 */
void motor_ctrl_emergency_reset(void);

/**
 * @brief  查询是否处于急停状态
 * @retval 1: 已急停, 0: 正常
 */
uint8_t motor_ctrl_is_emergency_stopped(void);

/**
 * @brief  获取急停类型
 * @retval 急停类型枚举，未急停返回EMERGENCY_STOP_NONE
 */
EmergencyStopType_t motor_ctrl_get_emergency_type(void);

/**
 * @brief  检查通信超时并自动急停
 * @note   在主循环中周期性调用，建议每100ms调用一次
 *         超过500ms未收到任何电机反馈将触发通信超时急停
 */
void motor_ctrl_check_comm_timeout(void);

/* ============================================================================
 * 函数声明 - 诊断和调试
 * ============================================================================ */

/**
 * @brief  获取指定电机的初始化状态
 * @param  motor_idx: 电机索引（0-7）
 * @retval 1: 初始化完成, 0: 未完成/索引越界
 */
uint8_t motor_ctrl_is_motor_ready(uint8_t motor_idx);
uint8_t motor_ctrl_get_setup_step(uint8_t motor_idx);
int32_t motor_ctrl_get_run_mode_cache(uint8_t motor_idx);

/**
 * @brief  获取最后一次CAN发送状态
 * @retval HAL_OK: 正常, HAL_BUSY: 邮箱满, 其他: 错误
 */
HAL_StatusTypeDef motor_ctrl_get_last_tx_status(void);

/**
 * @brief  诊断函数：检查指定电机的通信状态
 * @param  motor_idx: 电机索引（0-7）
 * @retval 1: 通信正常（近期收到过反馈）, 0: 通信异常
 */
uint8_t motor_ctrl_is_comm_ok(uint8_t motor_idx);

/* ============================================================================
 * 保留的向后兼容接口（单电机模式）
 * @warning 这些函数仅用于兼容旧代码，新代码请使用多电机API
 * ============================================================================ */

/**
 * @brief  初始化单电机（ID=0x01）
 * @note   向后兼容接口，内部调用 motor_ctrl_init_multi(1)
 */
void motor_ctrl_init(void);

/**
 * @brief  设置单电机速度（索引0）
 * @note   向后兼容接口，内部调用 motor_ctrl_set_speed_motor(0, speed, limit_cur)
 */
void motor_ctrl_set_speed(float speed, float limit_cur);

/**
 * @brief  获取全局多圈位置（索引0）
 * @note   向后兼容接口，返回第一个电机的多圈位置
 */
float motor_ctrl_get_position_multiturn_legacy(void);

/* ============================================================================
 * 全局诊断变量（保留用于调试）
 * ============================================================================ */

/* 最近一次/当前一次发包结果 */
extern volatile HAL_StatusTypeDef g_can_tx_status;
extern volatile HAL_StatusTypeDef g_motor_last_tx_status;

/* CAN 诊断信息，用来辅助判断是不是邮箱卡住或总线异常 */
extern volatile uint32_t g_can_error_flags;
extern volatile uint32_t g_can_tx_pending_mask;
extern volatile uint32_t g_can_tx_free_level;
extern volatile uint8_t g_can_tx_stalled;

/* 最近一次发送时间戳（用于诊断） */
extern volatile uint32_t g_motor_last_tx_tick;

/* 全局反馈数据（索引0的电机，向后兼容） */
extern volatile uint8_t g_motor_rx_seen;
extern volatile uint32_t g_motor_last_rx_id;
extern volatile uint32_t g_motor_last_rx_tick;
extern volatile uint8_t g_motor_setup_done;
extern volatile float g_motor_feedback_speed_rad_per_sec;
extern volatile float g_motor_feedback_position_rad;
extern volatile uint16_t g_motor_raw_encoder;

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CTRL_H */
