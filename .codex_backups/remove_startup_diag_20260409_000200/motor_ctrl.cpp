/**
 * @file    motor_ctrl.cpp
 * @brief   多电机控制模块 - 支持最多8个电机
 * 
 * 本模块实现对最多8个RoboStride电机的集中管理，包括：
 * - 多电机初始化（CAN ID: 0x01 ~ 0x08）
 * - 速度模式控制
 * - 多圈位置管理（每个电机独立）
 * - 急停保护（通信超时、软件急停、故障急停）
 * - 通信诊断
 * 
 * @note   电机索引与CAN ID对应关系：
 *         索引0 -> CAN ID 0x01
 *         索引1 -> CAN ID 0x02
 *         ...
 *         索引7 -> CAN ID 0x08
 * 
 * @author  Robocon Team
 * @date    2026-04-05
 */

#include "motor_ctrl.h"
#include "Robstride.h"
#include <cstring>  /* 用于 memset */

/* ============================================================================
 * 常量定义 - 系统参数配置
 * ============================================================================ */

namespace {
    
/* 系统时序参数 */
constexpr uint32_t kPowerOnDelayMs = 500U;              /*!< 上电延时，等待电机就绪 */
constexpr uint32_t kSetupPeriodMs = 50U;                /*!< 初始化阶段每帧间隔 */
constexpr uint32_t kKeepalivePeriodMs = 200U;           /*!< 保活指令发送周期 */
constexpr uint32_t kControlPeriodMs = 20U;              /*!< 速度控制指令发送周期 */
constexpr uint32_t kTxStallThresholdMs = 100U;          /*!< CAN发送超时阈值 */

/* 运动限制参数 */
constexpr float kMaxSpeedRadPerSec = 20.0f;             /*!< 最大速度限制 */
constexpr float kMaxCurrentLimitA = 6.0f;               /*!< 最大电流限制 */
constexpr float kDefaultCurrentLimitA = 2.0f;           /*!< 默认电流限制 */
constexpr float kDefaultAccelerationRadPerSec2 = 10.0f; /*!< 默认加速度限制 */

/* 急停参数 */
constexpr uint32_t kCommTimeoutMs = 500U;               /*!< 通信超时阈值 */
constexpr uint32_t kEmergencyResetDelayMs = 1000U;      /*!< 急停复位后等待时间 */

/* 寄存器地址 */
constexpr uint16_t kRunModeIndex = 0x7005U;             /*!< 运行模式寄存器 */
constexpr uint16_t kSpeedRefIndex = 0x700AU;            /*!< 速度参考寄存器 */
constexpr uint16_t kCurrentLimitIndex = 0x7018U;        /*!< 电流限制寄存器 */
constexpr uint16_t kAccelLimitIndex = 0x7022U;          /*!< 加速度限制寄存器 */

/* 初始化步骤枚举 - 每帧只执行一步，避免CAN邮箱溢出 */
enum class SetupStep {
    SET_SPEED_MODE = 0,         /*!< 设置速度模式 */
    QUERY_RUN_MODE,             /*!< 查询运行模式确认 */
    ENABLE_REPORT,              /*!< 使能主动上报 */
    SET_CURRENT_LIMIT,          /*!< 设置电流限制 */
    SET_ACCEL_LIMIT,            /*!< 设置加速度限制 */
    SET_SPEED_ZERO,             /*!< 先写入零速度，避免使能瞬间乱跑 */
    ENABLE_MOTOR,               /*!< 使能电机 */
    SETUP_COMPLETE              /*!< 初始化完成 */
};

/* ============================================================================
 * 工具函数
 * ============================================================================ */

/**
 * @brief 浮点数限幅函数
 * @param value: 输入值
 * @param min_value: 最小值
 * @param max_value: 最大值
 * @retval 限幅后的值
 */
static float motor_ctrl_clamp(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

/**
 * @brief 浮点数绝对值
 */
static float motor_ctrl_absf(float value)
{
    return (value >= 0.0f) ? value : -value;
}

/**
 * @brief 获取当前时间戳（ms）
 */
static inline uint32_t get_tick(void)
{
    return HAL_GetTick();
}

} // namespace

/* ============================================================================
 * 全局变量定义
 * ============================================================================ */

/* 电机对象数组 - 每个电机一个RobStride_Motor实例 */
static RobStride_Motor* s_motor_objects[MOTOR_CTRL_MAX_MOTORS] = {nullptr};

/* 电机状态数组 - 每个电机的状态数据 */
MotorState_t g_motor_states[MOTOR_CTRL_MAX_MOTORS];

/* 实际配置的电机数量（由init函数设置） */
uint8_t g_motor_count = 0;

/* 急停状态（全局） */
EmergencyStopState_t g_emergency_stop;

/* CAN通信诊断变量 */
volatile HAL_StatusTypeDef g_can_tx_status = HAL_OK;
volatile HAL_StatusTypeDef g_motor_last_tx_status = HAL_OK;
volatile uint32_t g_can_error_flags = HAL_CAN_ERROR_NONE;
volatile uint32_t g_can_tx_pending_mask = 0U;
volatile uint32_t g_can_tx_free_level = 3U;
volatile uint8_t g_can_tx_stalled = 0U;
volatile uint32_t g_motor_last_tx_tick = 0U;

/* 向后兼容的全局变量（映射到索引0的电机） */
volatile uint8_t g_motor_rx_seen = 0U;
volatile uint32_t g_motor_last_rx_id = 0U;
volatile uint32_t g_motor_last_rx_tick = 0U;
volatile uint8_t g_motor_setup_done = 0U;
volatile float g_motor_feedback_speed_rad_per_sec = 0.0f;
volatile float g_motor_feedback_position_rad = 0.0f;
volatile uint16_t g_motor_raw_encoder = 0;

/* ============================================================================
 * 私有变量
 * ============================================================================ */

static uint32_t s_last_setup_tick = 0U;
static uint32_t s_last_keepalive_tick = 0U;
static uint32_t s_last_control_tick = 0U;
static SetupStep s_setup_step[MOTOR_CTRL_MAX_MOTORS];   /*!< 每个电机的初始化步骤 */
static uint8_t s_initialized = 0U;                       /*!< 模块是否已初始化 */

/* ============================================================================
 * 内部函数声明
 * ============================================================================ */

static void motor_ctrl_refresh_can_diag(void);
static uint8_t motor_ctrl_can_send_now(void);
static void motor_ctrl_send_next_setup_frame(uint8_t motor_idx);
static void motor_ctrl_send_speed_command(uint8_t motor_idx);
static void motor_ctrl_disenable_all_motors(void);
static void motor_ctrl_update_global_compat_vars(uint8_t motor_idx);

/* ============================================================================
 * CAN通信诊断函数
 * ============================================================================ */

/**
 * @brief 刷新CAN诊断信息
 * @note  更新邮箱状态、错误标志、发送停滞检测
 */
static void motor_ctrl_refresh_can_diag(void)
{
    uint32_t now = get_tick();
    uint32_t pending_mask = HAL_CAN_IsTxMessagePending(
        &hcan1,
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);

    g_can_error_flags = HAL_CAN_GetError(&hcan1);
    g_can_tx_free_level = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
    g_can_tx_pending_mask = pending_mask;
    
    /* 检测发送停滞：有等待邮件但邮箱已满，且超过阈值时间 */
    g_can_tx_stalled = (pending_mask != 0U) && 
                       (g_can_tx_free_level == 0U) &&
                       ((now - g_motor_last_tx_tick) > kTxStallThresholdMs);
}

/**
 * @brief 检查CAN是否可以发送
 * @retval 1: 可以发送, 0: 邮箱已满
 * @note   不阻塞等待，只检查当前状态
 */
static uint8_t motor_ctrl_can_send_now(void)
{
    motor_ctrl_refresh_can_diag();

    if (g_can_tx_free_level == 0U) {
        g_can_tx_status = HAL_BUSY;
        g_motor_last_tx_status = HAL_BUSY;
        return 0U;
    }

    g_can_tx_status = HAL_OK;
    g_motor_last_tx_status = HAL_OK;
    g_motor_last_tx_tick = get_tick();
    return 1U;
}

/* ============================================================================
 * 初始化函数
 * ============================================================================ */

/**
 * @brief 初始化多电机控制系统
 * @param motor_count: 实际电机数量（1-8）
 * @retval HAL_OK: 成功, HAL_ERROR: 失败（参数越界或内存不足）
 * @note   电机会被分配ID: 0x01 ~ 0x0N
 *         必须在其他电机控制函数之前调用
 */
extern "C" HAL_StatusTypeDef motor_ctrl_init_multi(uint8_t motor_count)
{
    /* 参数检查 */
    if (motor_count == 0 || motor_count > MOTOR_CTRL_MAX_MOTORS) {
        return HAL_ERROR;
    }

    /* 上电延时，等待电机就绪 */
    HAL_Delay(kPowerOnDelayMs);

    /* 保存电机数量 */
    g_motor_count = motor_count;

    /* 初始化每个电机 */
    for (uint8_t i = 0; i < motor_count; i++) {
        uint8_t can_id = MOTOR_CTRL_ID_BASE + i;  /* CAN ID: 0x01, 0x02, ... */
        
        /* 创建电机对象（非MIT模式） */
        s_motor_objects[i] = new RobStride_Motor(can_id, false);
        if (s_motor_objects[i] == nullptr) {
            /* 内存分配失败，清理已分配的 */
            for (uint8_t j = 0; j < i; j++) {
                delete s_motor_objects[j];
                s_motor_objects[j] = nullptr;
            }
            g_motor_count = 0;
            return HAL_ERROR;
        }

        /* 初始化状态结构 */
        memset(&g_motor_states[i], 0, sizeof(MotorState_t));
        g_motor_states[i].current_limit_a = kDefaultCurrentLimitA;
        s_setup_step[i] = SetupStep::SET_SPEED_MODE;
        
        /* 初始化多圈位置管理器 */
        motor_position_init(&g_motor_states[i].position_unwrap);
    }

    /* 初始化全局变量 */
    s_last_setup_tick = get_tick();
    s_last_keepalive_tick = get_tick();
    s_last_control_tick = get_tick();
    s_initialized = 1U;

    /* 初始化急停状态 */
    g_emergency_stop.type = EMERGENCY_STOP_NONE;
    g_emergency_stop.is_triggered = 0;
    g_emergency_stop.requires_reset = 0;

    /* 清一次故障（广播方式） */
    if (motor_ctrl_can_send_now() != 0U && motor_count > 0) {
        s_motor_objects[0]->Disenable_Motor(1U);
    }
    HAL_Delay(20);

    return HAL_OK;
}

/**
 * @brief 获取实际配置的电机数量
 */
extern "C" uint8_t motor_ctrl_get_motor_count(void)
{
    return g_motor_count;
}

/* ============================================================================
 * 设置函数
 * ============================================================================ */

/**
 * @brief 设置指定电机的速度
 * @param motor_idx: 电机索引（0-7，对应ID 0x01-0x08）
 * @param speed: 目标速度（rad/s）
 * @param limit_cur: 电流限制（A）
 * @retval HAL_OK: 成功, HAL_ERROR: 失败（索引越界或未初始化）
 */
extern "C" HAL_StatusTypeDef motor_ctrl_set_speed_motor(uint8_t motor_idx, 
                                                         float speed, 
                                                         float limit_cur)
{
    /* 参数检查 */
    if (motor_idx >= g_motor_count || s_initialized == 0U) {
        return HAL_ERROR;
    }

    /* 急停状态下拒绝新的控制命令 */
    if (g_emergency_stop.is_triggered) {
        return HAL_ERROR;
    }

    /* 限幅处理 */
    g_motor_states[motor_idx].target_speed_rad_per_sec = 
        motor_ctrl_clamp(speed, -kMaxSpeedRadPerSec, kMaxSpeedRadPerSec);
    
    g_motor_states[motor_idx].current_limit_a = 
        motor_ctrl_clamp(limit_cur, 0.0f, kMaxCurrentLimitA);
    
    if (g_motor_states[motor_idx].current_limit_a <= 0.0f) {
        g_motor_states[motor_idx].current_limit_a = kDefaultCurrentLimitA;
    }

    return HAL_OK;
}

/* ============================================================================
 * 获取函数
 * ============================================================================ */

/**
 * @brief 获取指定电机的多圈位置
 */
extern "C" float motor_ctrl_get_position_multiturn(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count) {
        return 0.0f;
    }
    return motor_position_get_rad(&g_motor_states[motor_idx].position_unwrap);
}

/**
 * @brief 获取指定电机的原始编码器值
 */
extern "C" uint16_t motor_ctrl_get_raw_encoder(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count) {
        return 0;
    }
    return g_motor_states[motor_idx].raw_encoder;
}

/**
 * @brief 获取指定电机的反馈速度
 */
extern "C" float motor_ctrl_get_feedback_speed(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count) {
        return 0.0f;
    }
    return g_motor_states[motor_idx].feedback_speed_rad_per_sec;
}

/**
 * @brief 获取指定电机的单圈位置
 */
extern "C" float motor_ctrl_get_feedback_position(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count) {
        return 0.0f;
    }
    return g_motor_states[motor_idx].feedback_position_rad;
}

/* ============================================================================
 * 周期任务
 * ============================================================================ */

/**
 * @brief 发送下一个初始化帧
 * @param motor_idx: 电机索引
 * @note  每个电机独立进行初始化，每帧只执行一步
 */
static void motor_ctrl_send_next_setup_frame(uint8_t motor_idx)
{
    RobStride_Motor* motor = s_motor_objects[motor_idx];
    
    switch (s_setup_step[motor_idx]) {
    case SetupStep::SET_SPEED_MODE:
        /* 切到速度模式 */
        motor->Set_RobStride_Motor_parameter(kRunModeIndex, Speed_control_mode, Set_mode);
        s_setup_step[motor_idx] = SetupStep::QUERY_RUN_MODE;
        break;

    case SetupStep::QUERY_RUN_MODE:
        /* 查询运行模式确认 */
        motor->Get_RobStride_Motor_parameter(kRunModeIndex);
        /* 检查是否进入速度模式 */
        if (motor->drw.run_mode.data == Speed_control_mode) {
            s_setup_step[motor_idx] = SetupStep::ENABLE_REPORT;
        }
        break;

    case SetupStep::ENABLE_REPORT:
        /* 打开主动上报 */
        motor->RobStride_Motor_ProactiveEscalationSet(1U);
        s_setup_step[motor_idx] = SetupStep::SET_CURRENT_LIMIT;
        break;

    case SetupStep::SET_CURRENT_LIMIT:
        /* 设置电流限制 */
        motor->Set_RobStride_Motor_parameter(kCurrentLimitIndex, 
                                              g_motor_states[motor_idx].current_limit_a, 
                                              Set_parameter);
        s_setup_step[motor_idx] = SetupStep::SET_ACCEL_LIMIT;
        break;

    case SetupStep::SET_ACCEL_LIMIT:
        /* 设置加速度限制 */
        motor->Set_RobStride_Motor_parameter(kAccelLimitIndex, 
                                              kDefaultAccelerationRadPerSec2, 
                                              Set_parameter);
        s_setup_step[motor_idx] = SetupStep::SET_SPEED_ZERO;
        break;

    case SetupStep::SET_SPEED_ZERO:
        /* 使能前先明确写入零速度，避免沿用上电前残留指令 */
        motor->Set_RobStride_Motor_parameter(kSpeedRefIndex, 0.0f, Set_parameter);
        g_motor_states[motor_idx].target_speed_rad_per_sec = 0.0f;
        s_setup_step[motor_idx] = SetupStep::ENABLE_MOTOR;
        break;

    case SetupStep::ENABLE_MOTOR:
        /* 确认速度模式和零速度后，再使能电机 */
        motor->Enable_Motor();
        g_motor_states[motor_idx].setup_done = 1U;
        s_setup_step[motor_idx] = SetupStep::SETUP_COMPLETE;
        break;

    case SetupStep::SETUP_COMPLETE:
    default:
        /* 已完成，周期性查询保持连接 */
        motor->Get_RobStride_Motor_parameter(kRunModeIndex);
        break;
    }
}

/**
 * @brief 发送速度控制指令
 * @param motor_idx: 电机索引
 */
static void motor_ctrl_send_speed_command(uint8_t motor_idx)
{
    RobStride_Motor* motor = s_motor_objects[motor_idx];
    float target_speed = g_motor_states[motor_idx].target_speed_rad_per_sec;
    float current_limit = g_motor_states[motor_idx].current_limit_a;
    
    motor->RobStride_Motor_Speed_control(target_speed, current_limit);
}

/**
 * @brief 周期任务：处理所有电机的状态更新和CAN通信
 * @note  应在主循环中以10-20ms周期调用
 */
extern "C" void motor_ctrl_task(void)
{
    /* 检查初始化状态 */
    if (s_initialized == 0U || g_motor_count == 0U) {
        return;
    }

    uint32_t now = get_tick();

    /* 急停状态下不发送控制命令，但继续处理诊断 */
    if (g_emergency_stop.is_triggered) {
        /* 检查是否可以复位 */
        if (g_emergency_stop.requires_reset == 0U && 
            (now - g_emergency_stop.trigger_tick) > kEmergencyResetDelayMs) {
            /* 自动允许复位（软急停） */
            g_emergency_stop.requires_reset = 1U;
        }
        return;
    }

    /* 检查是否所有电机都已完成初始化 */
    uint8_t all_setup_done = 1U;
    for (uint8_t i = 0; i < g_motor_count; i++) {
        if (g_motor_states[i].setup_done == 0U) {
            all_setup_done = 0U;
            break;
        }
    }

    /* 初始化阶段 */
    if (all_setup_done == 0U) {
        if ((now - s_last_setup_tick) >= kSetupPeriodMs) {
            s_last_setup_tick = now;
            
            /* 轮询每个未完成的电机 */
            for (uint8_t i = 0; i < g_motor_count; i++) {
                if (g_motor_states[i].setup_done == 0U) {
                    if (motor_ctrl_can_send_now() != 0U) {
                        motor_ctrl_send_next_setup_frame(i);
                    }
                    /* 每帧只初始化一个电机，避免CAN拥堵 */
                    break;
                }
            }
        }
        return;
    }

    /* 保活阶段：周期性发送使能指令 */
    if ((now - s_last_keepalive_tick) >= kKeepalivePeriodMs) {
        s_last_keepalive_tick = now;
        
        for (uint8_t i = 0; i < g_motor_count; i++) {
            if (motor_ctrl_can_send_now() != 0U) {
                s_motor_objects[i]->Enable_Motor();
            } else {
                break;  /* 邮箱满，下次再试 */
            }
        }
        return;
    }

    /* 控制阶段：按周期发送速度指令 */
    if ((now - s_last_control_tick) < kControlPeriodMs) {
        return;
    }
    s_last_control_tick = now;

    /* 发送所有电机的速度指令 */
    for (uint8_t i = 0; i < g_motor_count; i++) {
        if (motor_ctrl_can_send_now() == 0U) {
            break;  /* 邮箱满，停止发送 */
        }
        motor_ctrl_send_speed_command(i);
    }
}

/* ============================================================================
 * CAN接收回调
 * ============================================================================ */

/**
 * @brief 更新向后兼容的全局变量
 * @param motor_idx: 电机索引（通常使用第一个电机）
 */
static void motor_ctrl_update_global_compat_vars(uint8_t motor_idx)
{
    /* 向后兼容：更新旧的全局变量 */
    g_motor_rx_seen = g_motor_states[motor_idx].rx_seen;
    g_motor_last_rx_id = g_motor_states[motor_idx].last_rx_id;
    g_motor_last_rx_tick = g_motor_states[motor_idx].last_rx_tick;
    g_motor_setup_done = g_motor_states[motor_idx].setup_done;
    g_motor_feedback_speed_rad_per_sec = g_motor_states[motor_idx].feedback_speed_rad_per_sec;
    g_motor_feedback_position_rad = g_motor_states[motor_idx].feedback_position_rad;
    g_motor_raw_encoder = g_motor_states[motor_idx].raw_encoder;
}

/**
 * @brief CAN接收回调入口
 * @param hcan: CAN句柄
 * @note  解析CAN ID，分发到对应电机的状态更新
 */
extern "C" void motor_ctrl_on_can_rx(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header{};
    uint8_t rx_data[8] = {0};
    uint32_t rx_id = 0U;

    /* 读取CAN消息 */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    rx_id = (rx_header.IDE == CAN_ID_EXT) ? rx_header.ExtId : rx_header.StdId;
    uint32_t now = get_tick();

    /* 根据CAN ID找到对应的电机索引 */
    uint8_t motor_can_id = 0U;

    if (rx_header.IDE == CAN_ID_EXT) {
        /* RoboStride 私有协议扩展帧回包中，电机ID位于 ExtId[15:8] */
        motor_can_id = (uint8_t)((rx_id >> 8) & 0xFFU);
    } else {
        /* 标准帧（如MIT模式）仍按低8位处理 */
        motor_can_id = (uint8_t)(rx_id & 0xFFU);
    }

    uint8_t motor_idx = motor_can_id - MOTOR_CTRL_ID_BASE;

    /* 检查索引有效性 */
    if (motor_idx >= g_motor_count) {
        return;  /* 未知电机 */
    }

    /* 更新接收时间戳 */
    g_motor_states[motor_idx].last_rx_tick = now;
    g_motor_states[motor_idx].rx_seen = 1U;
    g_motor_states[motor_idx].last_rx_id = rx_id;

    /* 调用官方库解析 */
    s_motor_objects[motor_idx]->RobStride_Motor_Analysis(rx_data, rx_id);
    
    /* 更新反馈数据 */
    g_motor_states[motor_idx].feedback_speed_rad_per_sec = 
        s_motor_objects[motor_idx]->Pos_Info.Speed;
    g_motor_states[motor_idx].feedback_position_rad = 
        s_motor_objects[motor_idx]->Pos_Info.Angle;

    /* 更新多圈位置（非MIT模式，角度在bytes[0:1]） */
    uint16_t raw_angle = ((uint16_t)rx_data[0] << 8) | rx_data[1];
    g_motor_states[motor_idx].raw_encoder = raw_angle;
    motor_position_update(&g_motor_states[motor_idx].position_unwrap, raw_angle);
    
    /* 用多圈位置覆盖单圈位置 */
    g_motor_states[motor_idx].feedback_position_rad = 
        motor_position_get_rad(&g_motor_states[motor_idx].position_unwrap);

    /* 更新向后兼容变量（使用第一个电机） */
    if (motor_idx == 0) {
        motor_ctrl_update_global_compat_vars(0);
    }
}

/* ============================================================================
 * 急停保护函数
 * ============================================================================ */

/**
 * @brief 触发急停
 * @param type: 急停类型
 * @note  触发后会立即失能所有电机，阻止新的控制命令
 */
extern "C" void motor_ctrl_emergency_stop(EmergencyStopType_t type)
{
    /* 避免重复触发 */
    if (g_emergency_stop.is_triggered) {
        return;
    }

    /* 记录急停信息 */
    g_emergency_stop.type = type;
    g_emergency_stop.trigger_tick = get_tick();
    g_emergency_stop.is_triggered = 1U;
    g_emergency_stop.requires_reset = 1U;

    /* 立即失能所有电机 */
    motor_ctrl_disenable_all_motors();

    /* 清空目标速度 */
    for (uint8_t i = 0; i < g_motor_count; i++) {
        g_motor_states[i].target_speed_rad_per_sec = 0.0f;
    }
}

/**
 * @brief 失能所有电机（内部函数）
 */
static void motor_ctrl_disenable_all_motors(void)
{
    for (uint8_t i = 0; i < g_motor_count; i++) {
        if (motor_ctrl_can_send_now() != 0U) {
            s_motor_objects[i]->Disenable_Motor(1U);  /* 清故障并失能 */
        } else {
            break;  /* 邮箱满 */
        }
    }
}

/**
 * @brief 复位急停状态
 * @note  复位后需要重新初始化电机或手动使能
 */
extern "C" void motor_ctrl_emergency_reset(void)
{
    g_emergency_stop.type = EMERGENCY_STOP_NONE;
    g_emergency_stop.is_triggered = 0U;
    g_emergency_stop.requires_reset = 0U;
    g_emergency_stop.trigger_tick = 0;

    /* 重新初始化所有电机的初始化步骤 */
    for (uint8_t i = 0; i < g_motor_count; i++) {
        s_setup_step[i] = SetupStep::SET_SPEED_MODE;
        g_motor_states[i].setup_done = 0U;
    }
    
    s_last_setup_tick = get_tick();
}

/**
 * @brief 查询是否处于急停状态
 * @retval 1: 已急停, 0: 正常
 */
extern "C" uint8_t motor_ctrl_is_emergency_stopped(void)
{
    return g_emergency_stop.is_triggered;
}

/**
 * @brief 获取急停类型
 */
extern "C" EmergencyStopType_t motor_ctrl_get_emergency_type(void)
{
    if (!g_emergency_stop.is_triggered) {
        return EMERGENCY_STOP_NONE;
    }
    return g_emergency_stop.type;
}

/**
 * @brief 检查通信超时并自动急停
 * @note  建议每100ms在主循环中调用一次
 */
extern "C" void motor_ctrl_check_comm_timeout(void)
{
    if (g_emergency_stop.is_triggered) {
        return;  /* 已经急停 */
    }

    uint32_t now = get_tick();
    uint8_t any_timeout = 0U;

    for (uint8_t i = 0; i < g_motor_count; i++) {
        /* 检查该电机是否通信超时 */
        if (g_motor_states[i].rx_seen && 
            (now - g_motor_states[i].last_rx_tick) > kCommTimeoutMs) {
            any_timeout = 1U;
            break;
        }
    }

    if (any_timeout) {
        motor_ctrl_emergency_stop(EMERGENCY_STOP_COMM_TIMEOUT);
    }
}

/* ============================================================================
 * 诊断函数
 * ============================================================================ */

/**
 * @brief 检查电机是否就绪
 */
extern "C" uint8_t motor_ctrl_is_motor_ready(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count) {
        return 0U;
    }
    return g_motor_states[motor_idx].setup_done;
}

extern "C" uint8_t motor_ctrl_get_setup_step(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count) {
        return 0xFFU;
    }
    return static_cast<uint8_t>(s_setup_step[motor_idx]);
}

extern "C" int32_t motor_ctrl_get_run_mode_cache(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count || s_motor_objects[motor_idx] == nullptr) {
        return -1;
    }

    if (g_motor_states[motor_idx].rx_seen == 0U) {
        return -1;
    }

    return static_cast<int32_t>(s_motor_objects[motor_idx]->drw.run_mode.data);
}

/**
 * @brief 获取最后一次CAN发送状态
 */
extern "C" HAL_StatusTypeDef motor_ctrl_get_last_tx_status(void)
{
    return g_motor_last_tx_status;
}

/**
 * @brief 检查指定电机的通信状态
 */
extern "C" uint8_t motor_ctrl_is_comm_ok(uint8_t motor_idx)
{
    if (motor_idx >= g_motor_count) {
        return 0U;
    }
    
    if (!g_motor_states[motor_idx].rx_seen) {
        return 0U;  /* 从未收到过反馈 */
    }
    
    uint32_t now = get_tick();
    if ((now - g_motor_states[motor_idx].last_rx_tick) > kCommTimeoutMs) {
        return 0U;  /* 通信超时 */
    }
    
    return 1U;  /* 通信正常 */
}

/* ============================================================================
 * 向后兼容接口（单电机模式）
 * ============================================================================ */

/**
 * @brief 初始化单电机（ID=0x01）
 * @note  向后兼容，内部调用 motor_ctrl_init_multi(1)
 */
extern "C" void motor_ctrl_init(void)
{
    motor_ctrl_init_multi(1);
}

/**
 * @brief 设置单电机速度（索引0）
 * @note  向后兼容，内部调用多电机API
 */
extern "C" void motor_ctrl_set_speed(float speed, float limit_cur)
{
    motor_ctrl_set_speed_motor(0, speed, limit_cur);
}

/**
 * @brief 获取全局多圈位置（索引0）
 * @note  向后兼容
 */
extern "C" float motor_ctrl_get_position_multiturn_legacy(void)
{
    return motor_ctrl_get_position_multiturn(0);
}

/**
 * @brief 向后兼容：获取原始编码器值（索引0）
 */
extern "C" uint16_t motor_ctrl_get_raw_encoder_legacy(void)
{
    return motor_ctrl_get_raw_encoder(0);
}

/**
 * @brief 向后兼容：发送测试帧
 */
extern "C" HAL_StatusTypeDef motor_ctrl_tx_test(void)
{
    if (g_motor_count == 0U) {
        return HAL_ERROR;
    }
    
    if (motor_ctrl_can_send_now() == 0U) {
        return g_can_tx_status;
    }

    s_motor_objects[0]->Enable_Motor();
    return g_can_tx_status;
}
