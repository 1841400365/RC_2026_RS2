//
// Created by 琚海峰 on 2026/4/19.
//

#include "motor_control.h"
#include "Robstride.h"
#include "can.h"

// 定义电机数组
static RobStride_Motor* motors[8] = {nullptr};

// 记录每个电机最近一次收到反馈的时刻
static volatile uint32_t rx_tick[8] = {0};

// 记录每个电机是否收到过反馈
static volatile uint8_t rx_seen[8] = {0};

static RobStride_Motor* rs_get_motor(uint8_t motor_idx)
{
    if (motor_idx >= 8U) {
        return nullptr;
    }

    return motors[motor_idx];
}

// 普通模式构造八个电机
extern "C" void rs_motor_driver_init(void)
{
    motors[0] = new RobStride_Motor(0x01, false);
    motors[1] = new RobStride_Motor(0x02, false);
    motors[2] = new RobStride_Motor(0x03, false);
    motors[3] = new RobStride_Motor(0x04, false);
    motors[4] = new RobStride_Motor(0x05, false);
    motors[5] = new RobStride_Motor(0x06, false);
    motors[6] = new RobStride_Motor(0x07, false);
    motors[7] = new RobStride_Motor(0x08, false);
}

// 单个电机最小使能接口
extern "C" void motor_enable(uint8_t motor_idx)
{
    RobStride_Motor* motor = rs_get_motor(motor_idx);

    if (motor == nullptr) {
        return;
    }

    motor->Enable_Motor();
}

// 把邮箱编号转换成 HAL 查询 pending 时要用的 mask
static uint32_t tx_mask(uint32_t tx_box)
{
    if (tx_box == 0U) {
        return CAN_TX_MAILBOX0;
    }

    if (tx_box == 1U) {
        return CAN_TX_MAILBOX1;
    }

    if (tx_box == 2U) {
        return CAN_TX_MAILBOX2;
    }

    return 0U;
}

// 判据1：对应邮箱里的帧已经真正发出去了
static uint8_t tx_done(uint32_t tx_box, uint32_t to_ms)
{
    uint32_t start_tick = HAL_GetTick();
    uint32_t mask = tx_mask(tx_box);

    if (mask == 0U) {
        return 0U;
    }

    while (HAL_CAN_IsTxMessagePending(&hcan1, mask) != 0U) {
        if ((HAL_GetTick() - start_tick) > to_ms) {
            return 0U;
        }
    }

    return 1U;
}

// 判据2：该电机在本次命令之后收到了新反馈
static uint8_t fb_new(uint8_t motor_idx, uint32_t base_tick, uint32_t to_ms)
{
    uint32_t start_tick = HAL_GetTick();

    if (motor_idx >= 8U) {
        return 0U;
    }

    while ((HAL_GetTick() - start_tick) <= to_ms) {
        if ((rx_seen[motor_idx] != 0U) && (rx_tick[motor_idx] > base_tick)) {
            return 1U;
        }
    }

    return 0U;
}

// 判据3：电机已经进入运行态
static uint8_t pattern_ok(uint8_t motor_idx)
{
    RobStride_Motor* motor = rs_get_motor(motor_idx);

    if (motor == nullptr) {
        return 0U;
    }

    if (motor->Pos_Info.pattern == 2) {
        return 1U;
    }

    return 0U;
}

// 判据4：run_mode 参数已经读回，并且值在合法范围内
static uint8_t mode_ok(uint8_t motor_idx)
{
    RobStride_Motor* motor = rs_get_motor(motor_idx);
    uint8_t mode = 0U;

    if (motor == nullptr) {
        return 0U;
    }

    mode = (uint8_t)motor->drw.run_mode.data;

    if (mode <= 4U) {
        return 1U;
    }

    return 0U;
}

// 从扩展帧 ID 中取出电机 CAN ID
static uint8_t get_can_id(uint32_t ext_id)
{
    return (uint8_t)((ext_id >> 8) & 0xFFU);
}

// CAN 接收层收到反馈后，调用这个函数更新时间戳
extern "C" void motor_on_rx(uint8_t can_id, uint32_t tick_ms)
{
    uint8_t motor_idx = 0U;

    if ((can_id < 1U) || (can_id > 8U)) {
        return;
    }

    motor_idx = (uint8_t)(can_id - 1U);
    rx_seen[motor_idx] = 1U;
    rx_tick[motor_idx] = tick_ms;
}

// 在 CAN 中断里取出一帧反馈，并分发给对应电机对象解析
extern "C" void motor_on_can_rx(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header = {0};
    uint8_t rx_data[8] = {0};
    uint8_t can_id = 0U;
    uint8_t motor_idx = 0U;

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    if (rx_header.IDE != CAN_ID_EXT) {
        return;
    }

    can_id = get_can_id(rx_header.ExtId);
    if ((can_id < 1U) || (can_id > 8U)) {
        return;
    }

    motor_idx = (uint8_t)(can_id - 1U);
    if (motors[motor_idx] == nullptr) {
        return;
    }

    motors[motor_idx]->RobStride_Motor_Analysis(rx_data, rx_header.ExtId);
    motor_on_rx(can_id, HAL_GetTick());
}

// 准完整版单电机使能判据
extern "C" uint8_t motor_enable_chk(uint8_t motor_idx)
{
    RobStride_Motor* motor = rs_get_motor(motor_idx);
    uint32_t base_tick = 0U;
    uint32_t tx_box = 0U;

    if (motor == nullptr) {
        return 0U;
    }

    base_tick = rx_tick[motor_idx];

    // 1. 发使能命令
    motor->Enable_Motor();
    tx_box = motor->get_tx_mailbox();

    // 2. 使能命令已经从邮箱发出去
    if (!tx_done(tx_box, 10U)) {
        return 0U;
    }

    // 3. 主动读一次运行模式，确认参数查询链也能通
    motor->Get_RobStride_Motor_parameter(0x7005);
    tx_box = motor->get_tx_mailbox();

    if (!tx_done(tx_box, 10U)) {
        return 0U;
    }

    // 4. 必须收到本次使能之后的新反馈
    if (!fb_new(motor_idx, base_tick, 50U)) {
        return 0U;
    }

    // 5. 必须进入运行态
    if (!pattern_ok(motor_idx)) {
        return 0U;
    }

    // 6. run_mode 必须是合法值
    if (!mode_ok(motor_idx)) {
        return 0U;
    }

    return 1U;
}

// 串行使能 8 个电机，只要有一台失败就停
extern "C" uint8_t motor_enable_all_chk(void)
{
    uint8_t i = 0U;

    for (i = 0U; i < 8U; i++) {
        if (!motor_enable_chk(i)) {
            return 0U;
        }
    }

    return 1U;
}
