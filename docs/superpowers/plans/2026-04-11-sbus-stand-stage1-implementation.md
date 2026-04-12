# Stage1 SBUS 安全起立与站立保持 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 `STM32F407 + RoboMaster C 板 + RS02 + SBUS` 平台上落地第一阶段“位置主导的安全起立 / 站立保持”，并为后续 `MIT / VMC` 扩展保留接口。

**Architecture:** 控制主链固定为 `SBUS/IMU/电机反馈 -> 统一状态 -> FSM -> 站姿目标 -> 姿态补偿 -> 单腿 IK -> 关节位置目标 -> rc_joint_servo -> 目标速度 -> motor_ctrl speed mode`。`main.c` 只保留初始化、1ms 节拍入口、统一调度调用和最小故障壳；控制逻辑全部进入 `RC/inc` 与 `RC/src`。前 3 个阻塞任务必须串行完成并各自验收，只有在接口冻结后才允许把后半段边界清楚的任务并行化。

**Tech Stack:** STM32CubeMX, HAL, C/C++, RoboMaster C 板板载 BMI088, SBUS(UART3/PC11 反相链路), RS02 私有 CAN 协议, CMake, OpenOCD, Git worktree

**Locked Hardware Baseline:** 当前执行会话必须直接服从最新 `.ioc` 和已生成代码，不再把 `SBUS/IMU` 视为抽象资源。固定基线如下：

- `SBUS / DBUS`
  - `USART3_RX = PC11`
  - `USART3_TX = PC10`
  - `USART3` 配置为 `100000 / 9bit / even / 2 stop / RX`
  - `PC11` 必须保持 `GPIO_PULLUP`
  - `USART3_IRQHandler()` 中必须先调用 `AX_SBUS_IRQHandler()`，再进入 `HAL_UART_IRQHandler(&huart3)`
- `BMI088 + IST8310`
  - `SPI1 = PB3(SCK) / PB4(MISO) / PA7(MOSI)`
  - `SPI1 Prescaler = 16`，当前基线约 `5.25 Mbit/s`
  - `CS1_ACCEL = PA4`
  - `CS1_GYRO = PB0`
  - `I2C3 = PA8(SCL) / PC9(SDA)`
  - `INT1_ACCEL = PC4 -> EXTI4`
  - `INT1_GYRO = PC5 -> EXTI9_5`
  - `DRDY_IST8310 = PG3 -> EXTI3`
  - `RSTN_IST8310 = PG6`
- 现有 IMU 低层库已经在仓库中：
  - `RC/src/BMI088Middleware.c`
  - `RC/inc/BMI088driver.h`
  - `rc_board_imu` 必须封装并复用这套现有底层，不允许平行再造一套新的 `SPI/I2C/GPIO` 访问层

---

## 执行策略

1. `Task 0 -> Task 1 -> Task 2 -> Task 3` 必须串行，不允许跳步。
2. `Task 1/2/3` 各自通过验收后，才允许进入后续控制任务。
3. `Task 4 -> Task 8` 默认仍按顺序推进；若 `rc_types.h / rc_config.h / rc_motor_iface.h / rc_leg_kinematics.h` 接口已经冻结，可把 `Task 5` 与 `Task 6` 分给独立执行线程。
4. 每个任务结束后先做本任务验证，再决定是否继续，不把问题堆到最后总联调。

### Task 0: Worktree 建立与链路基线确认

**Files:**
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\.gitignore`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\.idea\workspace.xml`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\skills\clion-cubemx-stlink-stm32\references\commands.json`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\skills\stlink-only-openocd-stm32\references\commands.json`

- [ ] **Step 1: 先检查 `.worktrees/` 是否已经被忽略，再决定是否需要修改 `.gitignore`**

Run:
```powershell
git check-ignore -q .worktrees
if ($LASTEXITCODE -eq 0) { 'ignored' } else { 'not_ignored' }
```

Expected:
- 若输出 `ignored`，说明当前仓库已经满足 worktree 安全前提，可跳过 `.gitignore` 修改
- 若输出 `not_ignored`，再执行下一步补充忽略规则

- [ ] **Step 2: 仅在未忽略时，把项目级 worktree 目录纳入忽略，防止隔离工作区污染主仓库**

```gitignore
# Local worktrees
.worktrees/
```

- [ ] **Step 3: 仅在本次确实修改了 `.gitignore` 时提交忽略规则，作为后续自动化与实现的保护锚点**

Run:
```powershell
git add .gitignore
git commit -m "chore: ignore local worktrees"
```

Expected: 生成一条只包含 `.gitignore` 的提交记录。

- [ ] **Step 4: 创建第一阶段实现专用 worktree**

Run:
```powershell
git worktree add .worktrees/sbus-stand-stage1 -b feat/sbus-stand-stage1
```

Expected: 在 `E:\project\stm32\TWO\RC_2026_RS2\.worktrees\sbus-stand-stage1` 生成隔离工作区。

- [ ] **Step 5: 在 worktree 内先做启动检查和构建检查，不写任何业务代码**

Run:
```powershell
Set-Location E:\project\stm32\TWO\RC_2026_RS2\.worktrees\sbus-stand-stage1
& .\scripts\project_start_check.ps1
cmake --preset Debug
cmake --build --preset Debug --target RC_2026_RS2 -j 12
```

Expected:
- `project_start_check.ps1` 仍显示 `main.c calls CAN init entry` 为 `[x]`
- `cmake --preset Debug` 成功
- `cmake --build --preset Debug --target RC_2026_RS2 -j 12` 成功

- [ ] **Step 6: 校验 worktree 下的烧录/调试路径没有因为目录变化而失配**

Run:
```powershell
Get-Content .\skills\clion-cubemx-stlink-stm32\references\commands.json
Get-Content .\skills\stlink-only-openocd-stm32\references\commands.json
```

Run if board is connected:
```powershell
"D:/APP/STM32/stm32cubeclt/openocd-20260121/OpenOCD-20260121-0.12.0/bin/openocd.exe" -s "D:/APP/STM32/stm32cubeclt/openocd-20260121/OpenOCD-20260121-0.12.0/share/openocd/scripts" -f ".\config\F4.cfg" -c "init; targets; shutdown"
```

Expected:
- `commands.json` 中 `workspaceRoot` 展开后仍指向当前 worktree
- 若板子在线，`targets` 输出正常，不出现路径错误或 ELF 路径错误

- [ ] **Step 7: 记录 worktree 基线**

Run:
```powershell
git status --short
```

Expected: 输出为空，表示 worktree 基线干净。

### Task 1: 板级输入适配与统一状态层

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_types.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_config.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_board_sbus.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_board_imu.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_robot_state.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_board_sbus.c`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_board_imu.c`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_robot_state.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\CMakeLists.txt`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\RC_2026_RS2.ioc`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\Core\Inc\main.h`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\Core\Src\gpio.c`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\Core\Src\usart.c`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\Core\Src\stm32f4xx_it.c`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\BMI088Middleware.c`
- Verify: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\BMI088driver.h`

- [ ] **Step 1: 固化统一类型、坐标契约和第一阶段参数入口**

```c
#ifndef RC_TYPES_H
#define RC_TYPES_H

#include "stm32f4xx_hal.h"

typedef enum {
    RC_LEG_FL = 0,
    RC_LEG_FR = 1,
    RC_LEG_RL = 2,
    RC_LEG_RR = 3,
    RC_LEG_COUNT = 4
} rc_leg_id_t;

typedef enum {
    RC_JOINT_DRIVE_A = 0,
    RC_JOINT_DRIVE_B = 1,
    RC_JOINT_PER_LEG = 2,
    RC_JOINT_COUNT = 8
} rc_joint_axis_t;

typedef struct {
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    uint32_t tick_ms;
    uint8_t valid;
} rc_attitude_t;

typedef struct {
    float body_height_target_m;
    float body_pitch_target_rad;
    float body_roll_target_rad;
    float body_x_bias_target_m;
    uint8_t sw_kill;
    uint8_t sw_posture;
    uint32_t tick_ms;
    uint8_t online;
} rc_command_t;

typedef struct {
    rc_attitude_t imu;
    rc_command_t command;
    uint32_t now_ms;
} rc_robot_state_t;

uint8_t rc_command_is_available(const rc_robot_state_t *state, uint32_t now_ms);

#endif
```

```c
#ifndef RC_CONFIG_H
#define RC_CONFIG_H

#define RC_SBUS_LOST_TIMEOUT_MS            30U
#define RC_IMU_STALE_TIMEOUT_MS            20U
#define RC_MOTOR_FEEDBACK_STALE_MS         30U
#define RC_CONTROL_SEND_JITTER_BUDGET_MS   2U
#define RC_SCHEDULER_OVERRUN_BUDGET_MS     1U

#define RC_BODY_X_FORWARD_SIGN             (+1.0f)
#define RC_PITCH_NOSE_UP_SIGN              (+1.0f)
#define RC_ROLL_LEFT_UP_SIGN               (+1.0f)

#define RC_IMU_ROLL_SIGN                   (+1.0f)
#define RC_IMU_PITCH_SIGN                  (+1.0f)
#define RC_IMU_ACCEL_NORM_MIN_MPS2         7.0f
#define RC_IMU_ACCEL_NORM_MAX_MPS2         13.0f

#endif
```

- [ ] **Step 2: 封装 SBUS 输入，统一输出归一化命令，不让上层直接依赖 `ax_sbus_c`**

本步骤执行时必须遵守以下固定约束：

- `SBUS` 底层继续复用现有 `ax_sbus_c`
- `USART3 / PC11` 为固定链路，不允许改脚或换串口
- `AX_SBUS_EnableRxIT()` 必须在 `MX_USART3_UART_Init()` 之后调用
- `USART3_IRQHandler()` 中必须先 `AX_SBUS_IRQHandler()`，再 `HAL_UART_IRQHandler(&huart3)`
- `PC11` 作为 `DBUS` 反相输入口必须保持上拉，不能把这条约束遗漏在 `.ioc` 之外

```c
#include "rc_board_sbus.h"
#include "ax_sbus_c.h"
#include <string.h>

static float rc_sbus_norm(uint16_t raw)
{
    const float center = 1024.0f;
    const float span = 660.0f;
    float value = ((float)raw - center) / span;
    if (value > 1.0f) value = 1.0f;
    if (value < -1.0f) value = -1.0f;
    return value;
}

uint8_t rc_board_sbus_poll(rc_command_t *out_cmd)
{
    uint16_t ch[16] = {0};
    uint8_t failsafe = 0U;
    uint8_t frame_lost = 0U;

    AX_SBUS_GetFlags(&failsafe, &frame_lost);
    if (!AX_SBUS_GetRxData(ch)) {
        return 0U;
    }

    memset(out_cmd, 0, sizeof(*out_cmd));
    out_cmd->body_height_target_m = 0.18f + 0.04f * rc_sbus_norm(ch[1]);
    out_cmd->body_pitch_target_rad = 0.18f * rc_sbus_norm(ch[2]);
    out_cmd->body_roll_target_rad = 0.18f * rc_sbus_norm(ch[3]);
    out_cmd->body_x_bias_target_m = 0.03f * rc_sbus_norm(ch[0]);
    out_cmd->sw_kill = (uint8_t)(ch[4] > 1360U);
    out_cmd->sw_posture = (uint8_t)(ch[5] > 1360U ? 2U : (ch[5] < 760U ? 0U : 1U));
    out_cmd->tick_ms = HAL_GetTick();
    out_cmd->online = (uint8_t)((failsafe == 0U) && (frame_lost == 0U));
    return 1U;
}
```

- [ ] **Step 3: 封装 BMI088 读取，输出姿态时间戳和有效标志**

本步骤执行时必须遵守以下固定约束：

- `rc_board_imu` 站在现有 `BMI088driver / BMI088Middleware` 之上封装，不允许平行重写一套新的 `SPI/I2C/CS/EXTI` 底层
- 真实硬件链路固定为 `SPI1 + I2C3 + EXTI3/4/9_5`
- `SPI1` 当前基线分频为 `Prescaler = 16`，后续若变更必须同步回写 `.ioc` 和文档
- 第一阶段允许先用 `BMI088` 加速度计计算 `roll/pitch`，但 `IST8310` 相关的 `I2C3 / DRDY / RSTN` 资源必须保留，不能因为第一阶段暂时不用磁力计就把资源从 `.ioc` 中删掉

```c
#include "rc_board_imu.h"
#include "BMI088driver.h"
#include "rc_config.h"
#include <math.h>
#include <string.h>

static uint8_t s_imu_inited = 0U;

void rc_board_imu_init_once(void)
{
    if (s_imu_inited == 0U) {
        s_imu_inited = (uint8_t)(BMI088_init() == 0U);
    }
}

uint8_t rc_board_imu_poll(rc_attitude_t *out_att)
{
    fp32 gyro[3] = {0.0f};
    fp32 accel[3] = {0.0f};
    fp32 temp = 0.0f;
    float ax = 0.0f;
    float ay = 0.0f;
    float az = 0.0f;
    float accel_norm = 0.0f;

    memset(out_att, 0, sizeof(*out_att));
    if (s_imu_inited == 0U) {
        return 0U;
    }

    BMI088_read(gyro, accel, &temp);
    ax = accel[0];
    ay = accel[1];
    az = accel[2];
    accel_norm = sqrtf(ax * ax + ay * ay + az * az);

    out_att->tick_ms = HAL_GetTick();
    out_att->yaw_rad = 0.0f;
    if ((accel_norm < RC_IMU_ACCEL_NORM_MIN_MPS2) || (accel_norm > RC_IMU_ACCEL_NORM_MAX_MPS2)) {
        out_att->valid = 0U;
        return 1U;
    }

    out_att->roll_rad = RC_IMU_ROLL_SIGN * atan2f(ay, az);
    out_att->pitch_rad = RC_IMU_PITCH_SIGN * atan2f(-ax, sqrtf(ay * ay + az * az));
    out_att->valid = 1U;
    return 1U;
}
```

- [ ] **Step 4: 建立统一机器人状态快照层，让后续 FSM / IK / 安全模块只读这一层**

```c
#include "rc_robot_state.h"
#include "rc_board_sbus.h"
#include "rc_board_imu.h"
#include <string.h>

static rc_robot_state_t s_robot_state;

void rc_robot_state_init(void)
{
    memset(&s_robot_state, 0, sizeof(s_robot_state));
    s_robot_state.timing_diag.motor_timing_ok = 1U;
    s_robot_state.timing_diag.scheduler_timing_ok = 1U;
    s_robot_state.timing_diag.timing_contract_ok = 1U;
    s_robot_state.command.online = 0U;
    s_robot_state.imu.valid = 0U;
    rc_board_imu_init_once();
}

void rc_robot_state_update_1ms(void)
{
    rc_command_t cmd = {0};
    rc_attitude_t att = {0};

    s_robot_state.now_ms = HAL_GetTick();
    if (rc_board_sbus_poll(&cmd)) {
        s_robot_state.command = cmd;
    }
    (void)rc_board_imu_poll(&att);
    s_robot_state.imu = att;
}

const rc_robot_state_t *rc_robot_state_get(void)
{
    return &s_robot_state;
}
```

- [ ] **Step 5: 把新模块加入构建**

```cmake
target_sources(${PROJECT_NAME} PRIVATE
    RC/src/rc_board_sbus.c
    RC/src/rc_board_imu.c
    RC/src/rc_robot_state.c
)
```

- [ ] **Step 6: 通过本任务验收，不进入下一任务前先确认输入层健康**

Run:
```powershell
cmake --build --preset Debug --target RC_2026_RS2 -j 12
```

Bring-up check:
```text
1. 上电后 UART 调试口能持续打印 SBUS 在线/离线状态。
2. 摇杆拨动时，height / pitch / roll / x_bias 四个值能变化。
3. 机身静止放平时，roll / pitch 接近 0；抬头时 pitch 符号符合“抬头为正”，左侧抬高时 roll 符号符合“左高为正”。
4. IMU 时间戳持续更新；拔掉、数据异常或加速度模长超出合理范围时 valid 必须掉为 0。
5. IMU 异常帧必须覆盖统一状态层中的上一帧姿态，禁止保留旧的 valid=1 姿态快照。
6. `main.c` 初始化链中必须能看到 `MX_I2C3_Init()`、`MX_SPI1_Init()`、`MX_USART3_UART_Init()`，且 `AX_SBUS_EnableRxIT()` 发生在 `MX_USART3_UART_Init()` 之后。
7. `.ioc`、`main.h`、`gpio.c`、`usart.c`、`stm32f4xx_it.c` 与实际使用链路一致：`PC11 pull-up` 在位，`USART3_IRQn` 在位，`EXTI3/4/9_5` 在位，IMU 引脚标签与 `BMI088Middleware` 实际使用的宏一致。
```

Expected: `Task 1` 结束时，已经能拿到统一的 `rc_robot_state_t`，而不是散落在 `main.c` 和旧模块中。

### Task 2: RS02 接口、主动上报与新鲜度/抖动合同

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_motor_iface.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_motor_iface.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\motor_ctrl.h`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\motor_ctrl.cpp`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_types.h`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_robot_state.c`

- [ ] **Step 1: 在统一类型中补齐 8 关节反馈与底层链路时序字段**

```c
typedef struct {
    float pos_rad;
    float vel_rad_s;
    uint32_t last_rx_tick_ms;
    uint8_t ready;
    uint8_t online;
    uint16_t fault_bits;
} rc_joint_feedback_t;

typedef struct {
    uint32_t last_flush_tick_ms;
    uint32_t last_flush_delta_ms;
    uint32_t last_scheduler_loop_cost_ms;
    uint32_t flush_jitter_violation_count;
    uint32_t scheduler_overrun_count;
    uint8_t motor_timing_ok;
    uint8_t scheduler_timing_ok;
    uint8_t timing_contract_ok;
} rc_timing_diag_t;

typedef struct {
    rc_attitude_t imu;
    rc_command_t command;
    rc_joint_feedback_t joint_feedback[RC_JOINT_COUNT];
    uint32_t last_motor_cmd_tick_ms;
    rc_timing_diag_t timing_diag;
    uint32_t now_ms;
} rc_robot_state_t;
```

- [ ] **Step 2: 用 `rc_motor_iface` 承接“8 关节反馈 + 目标速度缓存 + 新鲜度判断”，不让上层直接碰 `motor_ctrl` 细节**

```c
#include "rc_motor_iface.h"
#include "motor_ctrl.h"
#include "rc_config.h"

static float s_target_speed_cache[RC_JOINT_COUNT];
static uint32_t s_last_send_tick_ms = 0U;
static rc_timing_diag_t s_timing_diag = {
    .motor_timing_ok = 1U,
    .scheduler_timing_ok = 1U,
    .timing_contract_ok = 1U
};

void rc_motor_iface_update_feedback(rc_joint_feedback_t out_feedback[RC_JOINT_COUNT])
{
    for (uint8_t i = 0; i < RC_JOINT_COUNT; ++i) {
        out_feedback[i].pos_rad = motor_ctrl_get_position_multiturn(i);
        out_feedback[i].vel_rad_s = motor_ctrl_get_feedback_speed(i);
        out_feedback[i].last_rx_tick_ms = g_motor_states[i].last_rx_tick;
        out_feedback[i].ready = motor_ctrl_is_motor_ready(i);
        out_feedback[i].online = (uint8_t)((HAL_GetTick() - g_motor_states[i].last_rx_tick) <= RC_MOTOR_FEEDBACK_STALE_MS);
        out_feedback[i].fault_bits = 0U;
    }
}

void rc_motor_iface_set_target_speed(uint8_t joint_id, float target_speed_rad_s)
{
    s_target_speed_cache[joint_id] = target_speed_rad_s;
}

void rc_motor_iface_flush_20ms(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t delta_ms = (s_last_send_tick_ms == 0U) ? 20U : (now - s_last_send_tick_ms);

    s_timing_diag.motor_timing_ok = 1U;
    s_timing_diag.last_flush_tick_ms = now;
    s_timing_diag.last_flush_delta_ms = delta_ms;
    if ((delta_ms > (20U + RC_CONTROL_SEND_JITTER_BUDGET_MS)) ||
        (delta_ms + RC_CONTROL_SEND_JITTER_BUDGET_MS < 20U)) {
        s_timing_diag.flush_jitter_violation_count++;
        s_timing_diag.motor_timing_ok = 0U;
    }

    s_last_send_tick_ms = now;
    for (uint8_t i = 0; i < RC_JOINT_COUNT; ++i) {
        (void)motor_ctrl_set_speed_motor(i, s_target_speed_cache[i], 2.0f);
    }
}

const rc_timing_diag_t *rc_motor_iface_get_timing_diag(void)
{
    return &s_timing_diag;
}
```

- [ ] **Step 3: 在 `motor_ctrl` 中补齐第一阶段必须暴露的时序与协议约束接口**

```c
uint32_t motor_ctrl_get_control_period_ms(void);
uint32_t motor_ctrl_get_setup_period_ms(void);
uint32_t motor_ctrl_get_keepalive_period_ms(void);
uint32_t motor_ctrl_get_last_control_tick_ms(void);
```

```cpp
uint32_t motor_ctrl_get_control_period_ms(void) { return kControlPeriodMs; }
uint32_t motor_ctrl_get_setup_period_ms(void) { return kSetupPeriodMs; }
uint32_t motor_ctrl_get_keepalive_period_ms(void) { return kKeepalivePeriodMs; }
uint32_t motor_ctrl_get_last_control_tick_ms(void) { return s_last_control_tick; }
```

- [ ] **Step 4: 在状态层写入 8 关节反馈和发送时序，形成统一可诊断状态**

```c
void rc_robot_state_update_1ms(void)
{
    rc_command_t cmd = {0};
    rc_attitude_t att = {0};
    const rc_timing_diag_t *timing_diag = NULL;

    s_robot_state.now_ms = HAL_GetTick();
    if (rc_board_sbus_poll(&cmd)) {
        s_robot_state.command = cmd;
    }
    (void)rc_board_imu_poll(&att);
    s_robot_state.imu = att;

    rc_motor_iface_update_feedback(s_robot_state.joint_feedback);
    s_robot_state.last_motor_cmd_tick_ms = motor_ctrl_get_last_control_tick_ms();
    timing_diag = rc_motor_iface_get_timing_diag();
    s_robot_state.timing_diag.last_flush_tick_ms = timing_diag->last_flush_tick_ms;
    s_robot_state.timing_diag.last_flush_delta_ms = timing_diag->last_flush_delta_ms;
    s_robot_state.timing_diag.flush_jitter_violation_count = timing_diag->flush_jitter_violation_count;
    s_robot_state.timing_diag.motor_timing_ok = timing_diag->motor_timing_ok;
    s_robot_state.timing_diag.timing_contract_ok =
        (uint8_t)(s_robot_state.timing_diag.motor_timing_ok &&
                  s_robot_state.timing_diag.scheduler_timing_ok);
}

void rc_robot_state_update_scheduler_diag(uint32_t loop_cost_ms, uint32_t overrun_count)
{
    s_robot_state.timing_diag.last_scheduler_loop_cost_ms = loop_cost_ms;
    s_robot_state.timing_diag.scheduler_overrun_count = overrun_count;
    s_robot_state.timing_diag.scheduler_timing_ok =
        (uint8_t)(loop_cost_ms <= RC_SCHEDULER_OVERRUN_BUDGET_MS);
    s_robot_state.timing_diag.timing_contract_ok =
        (uint8_t)(s_robot_state.timing_diag.motor_timing_ok &&
                  s_robot_state.timing_diag.scheduler_timing_ok);
}
```

- [ ] **Step 5: 明确第一阶段的 RS02 合同，不允许实现者自行改解释**

```c
typedef struct {
    uint32_t motor_feedback_stale_ms;
    uint32_t imu_stale_ms;
    uint32_t control_send_jitter_budget_ms;
    uint32_t scheduler_overrun_budget_ms;
    uint32_t rs02_report_period_ms;
    uint32_t rs02_can_timeout_ms;
} rc_timing_contract_t;
```

规定：
```text
1. 第一阶段后端固定复用现有 position -> speed -> motor_ctrl speed mode 链。
2. motor_ctrl 仍拥有 setup / enable / keepalive 物理发送权。
3. run_mode 切换必须遵守“先停再切”的 RS02 说明书约束。
4. 主动上报必须显式开启，默认按 10ms 理解。
5. control_send_jitter_budget_ms 和 scheduler_overrun_budget_ms 必须转成运行时诊断字段与超预算计数器，不能只停留在配置定义。
6. timing_contract_ok 必须定义为“本周期聚合健康位”：初始化显式置 1，每轮先置 1，若 flush/scheduler 任一超预算再清零。
7. timing_diag 的唯一真相源是 rc_robot_state 内的聚合结果；motor 与 scheduler 只提供各自诊断片段，不允许各自维护独立对外状态。
8. 电机 `ready` 不等于“反馈新鲜且在线”；凡是用于接管、站立保持或安全判定的关节反馈，必须同时满足 `ready=1`、`online=1`、且 `last_rx_tick_ms` 在 stale 门限内。
9. motor 与 scheduler 必须分别产出 `motor_timing_ok / scheduler_timing_ok`，最终只在状态层聚合成 `timing_contract_ok`，任何片段源都不得直接覆盖聚合位。
```

- [ ] **Step 6: 执行本任务验收，确认不是“看起来有反馈”而是“有时序合同”**

Run:
```powershell
cmake --build --preset Debug --target RC_2026_RS2 -j 12
```

Bring-up check:
```text
1. 8 个关节均能看到 last_rx_tick_ms 持续刷新。
2. 任意一台电机断开时，对应 joint_feedback.online 在 stale 门限内掉为 0。
3. 读取 timing_diag.last_flush_delta_ms，确认 20ms 基线抖动在 budget 内。
4. 人为制造延迟后，timing_diag.flush_jitter_violation_count 会增长，timing_diag.timing_contract_ok 会拉低。
5. 不允许再出现“上层模块各自理解反馈超时”的情况。
```

Expected: `Task 2` 结束时，RS02 底层链路、主动上报、新鲜度和发送周期合同全部落到了代码接口层。

### Task 3: 单腿 FK/IK 与名义站姿参数包

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_leg_kinematics.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_leg_kinematics.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_config.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_stand_planner.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_stand_planner.c`

Task 3 执行前必须先固定以下单腿几何前提，不允许边写边猜：

- 当前单腿模型固定按 [狗_v2.pdf](E:\project\stm32\TWO\RC_2026_RS2\docs\motor_manual\狗_v2.pdf) 第 `12` 页同类“同轴型并联闭链腿”处理
- 左右对应连杆等长
- 上侧主动连杆长度：`主动轴 -> 中间转轴 = 0.150 m`
- 下侧连杆长度：`中间转轴 -> 闭链底点 = 0.230 m`
- 主动轴中心距：`0.000 m`
- 真实足端定义固定为“脚掌接地点”，不是“闭链底点”
- 闭链底点到脚掌接地点偏置固定为：`x = 0.000 m`、`z = 0.040 m`
- 上述长度默认按“转轴中心到转轴中心”定义
- `FK / IK / branch / singular / Jacobian` 都必须基于闭链模型，不允许偷换成普通串联二连杆近似
- 单腿关节命名固定使用 `drive_a / drive_b`，其中 `drive_a` 表示左侧驱动，`drive_b` 表示右侧驱动
- 当前实物 bring-up 归一化方向基线固定为：`q_drive_a_rad = -raw_a_rad`、`q_drive_b_rad = +raw_b_rad`
- 前后腿在机身 `body-x` 语义上的镜像由腿坐标到机身坐标的变换处理；不允许靠“后腿单独改一套驱动正负号”去补
- 若后续重新确认几何、足端偏置或驱动方向基线与当前真值不一致，必须先补进 `rc_config` 和计划，再进入实现；不能实现一半后靠局部魔数补偿

- [ ] **Step 1: 固化单腿接口，先把“分支 / 奇异 / 工作区”做成显式返回值**

先把单腿几何参数写入 `rc_config.h`，作为 `FK/IK` 唯一真相源：

```c
#define RC_LEG_COAXIAL_PARALLEL_MODEL            1
#define RC_LEG_LINK_LENGTH_CENTER_TO_CENTER      1
#define RC_LEG_UPPER_LINK_LEFT_M                 0.150f
#define RC_LEG_UPPER_LINK_RIGHT_M                0.150f
#define RC_LEG_LOWER_LINK_LEFT_M                 0.230f
#define RC_LEG_LOWER_LINK_RIGHT_M                0.230f
#define RC_LEG_ACTIVE_AXIS_CENTER_DISTANCE_M     0.000f
#define RC_LEG_FOOT_POINT_IS_CONTACT_POINT       1
#define RC_LEG_FOOT_CONTACT_OFFSET_X_M           0.000f   /* 闭链底点 -> 真实脚掌接地点 */
#define RC_LEG_FOOT_CONTACT_OFFSET_Z_M           0.040f   /* 接地点在闭链底点更下方 */
#define RC_LEG_DRIVE_A_SIGN                      (-1.0f)
#define RC_LEG_DRIVE_B_SIGN                      (+1.0f)
```

```c
typedef enum {
    RC_IK_OK = 0,
    RC_IK_OUT_OF_WORKSPACE,
    RC_IK_BRANCH_INVALID,
    RC_IK_NEAR_SINGULAR
} rc_ik_status_t;

typedef struct {
    float x_m;
    float z_m;
} rc_leg_point_t;

typedef struct {
    float q_drive_a_rad;
    float q_drive_b_rad;
    uint8_t branch_id;
} rc_leg_joint_target_t;

rc_leg_point_t rc_leg_fk(rc_leg_id_t leg_id, const rc_leg_joint_target_t *joint);
rc_ik_status_t rc_leg_ik(rc_leg_id_t leg_id, const rc_leg_point_t *foot, uint8_t expected_branch, rc_leg_joint_target_t *out_joint);
uint8_t rc_leg_identify_branch(rc_leg_id_t leg_id, const rc_leg_joint_target_t *joint, uint8_t *out_branch);
float rc_leg_eval_singularity_margin(rc_leg_id_t leg_id, const rc_leg_joint_target_t *joint);
```

- [ ] **Step 2: 把名义站姿参数包写成代码对象，不接受只存在口头经验里的“站姿”**

```c
typedef struct {
    rc_leg_point_t crouch_foot[RC_LEG_COUNT];
    rc_leg_point_t stand_foot[RC_LEG_COUNT];
    rc_leg_point_t hold_foot[RC_LEG_COUNT];
    rc_leg_joint_target_t crouch_joint[RC_LEG_COUNT];
    uint8_t branch_id[RC_LEG_COUNT];
    float nominal_body_height_m;
    float min_singularity_margin;
    float arming_takeover_branch_margin_min;
    float small_angle_limit_rad;
} rc_nominal_stance_pack_t;

const rc_nominal_stance_pack_t *rc_stand_planner_get_nominal_pack(void);
uint8_t rc_stand_planner_init_nominal_pack(void);
```

```c
static rc_nominal_stance_pack_t k_nominal_pack = {
    .crouch_foot = {
        { .x_m =  0.000f, .z_m = 0.205f },
        { .x_m =  0.000f, .z_m = 0.205f },
        { .x_m =  0.000f, .z_m = 0.205f },
        { .x_m =  0.000f, .z_m = 0.205f },
    },
    .stand_foot = {
        { .x_m =  0.010f, .z_m = 0.175f },
        { .x_m =  0.010f, .z_m = 0.175f },
        { .x_m =  0.010f, .z_m = 0.175f },
        { .x_m =  0.010f, .z_m = 0.175f },
    },
    .hold_foot = {
        { .x_m =  0.010f, .z_m = 0.175f },
        { .x_m =  0.010f, .z_m = 0.175f },
        { .x_m =  0.010f, .z_m = 0.175f },
        { .x_m =  0.010f, .z_m = 0.175f },
    },
    .branch_id = { 0U, 0U, 0U, 0U },
    .nominal_body_height_m = 0.175f,
    .min_singularity_margin = 0.10f,
    .arming_takeover_branch_margin_min = 0.15f,
    .small_angle_limit_rad = 0.18f
};

uint8_t rc_stand_planner_init_nominal_pack(void)
{
    rc_leg_joint_target_t temp_joint = {0};

    /* 名义站姿初始化前提：FK/IK 已经绑定到 0.15m / 0.23m、足端 z 偏置 0.04m 的对称同轴并联腿参数。 */
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        if (rc_leg_ik((rc_leg_id_t)leg,
                      &k_nominal_pack.crouch_foot[leg],
                      k_nominal_pack.branch_id[leg],
                      &k_nominal_pack.crouch_joint[leg]) != RC_IK_OK) {
            return 0U;
        }
        if (rc_leg_ik((rc_leg_id_t)leg,
                      &k_nominal_pack.stand_foot[leg],
                      k_nominal_pack.branch_id[leg],
                      &temp_joint) != RC_IK_OK) {
            return 0U;
        }
        if (rc_leg_ik((rc_leg_id_t)leg,
                      &k_nominal_pack.hold_foot[leg],
                      k_nominal_pack.branch_id[leg],
                      &temp_joint) != RC_IK_OK) {
            return 0U;
        }
    }
    return 1U;
}
```

- [ ] **Step 3: 为 FK/IK 增加自校核函数，验收时必须能给出“同分支、远离奇异、闭环误差”**

```c
typedef struct {
    float max_fk_ik_error_mm;
    uint8_t crouch_ok;
    uint8_t stand_ok;
    uint8_t hold_ok;
    uint8_t branch_ok_all;
    uint8_t singular_margin_ok_all;
} rc_leg_selfcheck_result_t;

rc_leg_selfcheck_result_t rc_leg_selfcheck_nominal(rc_leg_id_t leg_id, const rc_nominal_stance_pack_t *pack);
```

```c
#include <math.h>

rc_leg_selfcheck_result_t rc_leg_selfcheck_nominal(rc_leg_id_t leg_id, const rc_nominal_stance_pack_t *pack)
{
    rc_leg_joint_target_t joint = {0};
    rc_leg_point_t recon = {0};
    rc_leg_selfcheck_result_t result = {0};
    const rc_leg_point_t *targets[3] = {
        &pack->crouch_foot[leg_id],
        &pack->stand_foot[leg_id],
        &pack->hold_foot[leg_id]
    };
    uint8_t *pose_ok[3] = {
        &result.crouch_ok,
        &result.stand_ok,
        &result.hold_ok
    };
    float dx = 0.0f;
    float dz = 0.0f;
    float singular_margin = 0.0f;
    float err_mm = 0.0f;

    result.branch_ok_all = 1U;
    result.singular_margin_ok_all = 1U;

    for (uint8_t i = 0; i < 3U; ++i) {
        if (rc_leg_ik(leg_id, targets[i], pack->branch_id[leg_id], &joint) != RC_IK_OK) {
            result.branch_ok_all = 0U;
            result.singular_margin_ok_all = 0U;
            result.max_fk_ik_error_mm = 999.0f;
            *pose_ok[i] = 0U;
            continue;
        }

        recon = rc_leg_fk(leg_id, &joint);
        dx = recon.x_m - targets[i]->x_m;
        dz = recon.z_m - targets[i]->z_m;
        err_mm = 1000.0f * sqrtf(dx * dx + dz * dz);
        singular_margin = rc_leg_eval_singularity_margin(leg_id, &joint);

        if (err_mm > result.max_fk_ik_error_mm) {
            result.max_fk_ik_error_mm = err_mm;
        }
        if (joint.branch_id != pack->branch_id[leg_id]) {
            result.branch_ok_all = 0U;
        }
        if (singular_margin < pack->min_singularity_margin) {
            result.singular_margin_ok_all = 0U;
        }
        *pose_ok[i] = (uint8_t)((joint.branch_id == pack->branch_id[leg_id]) &&
                                (singular_margin >= pack->min_singularity_margin));
    }
    return result;
}
```

- [ ] **Step 4: 把第一阶段姿态补偿适用范围写入参数，不允许默认复用到坡面**

```c
#define RC_STAGE1_SMALL_ANGLE_LIMIT_RAD     0.18f
#define RC_STAGE1_MIN_SINGULAR_MARGIN       0.10f
#define RC_STAGE1_SLOPE_REUSE_FORBIDDEN     1
#define RC_BODY_HIP_X_FRONT_M               0.020f
#define RC_BODY_HIP_X_REAR_M                0.020f
#define RC_BODY_HIP_Y_LEFT_M                0.020f
#define RC_BODY_HIP_Y_RIGHT_M               0.020f
```

Rule:
```text
1. Stage1 roll/pitch 补偿只允许在平地、小角度、固定腿根坐标条件下启用。
2. 不得直接复用于 30° 斜坡任务。
3. 若 joint limit 触发，不允许单关节静默裁剪后继续执行；必须回退足端目标或转安全态。
```

- [ ] **Step 5: 执行本任务验收，确认几何模型不是“算得出来”而是“适合本机构”**

Run:
```powershell
cmake --build --preset Debug --target RC_2026_RS2 -j 12
```

Bring-up check:
```text
1. 四条腿的 nominal hold/crouch/stand 都能通过同分支 IK。
2. selfcheck 能给出每条腿的欧氏位置误差、分支一致性、奇异裕量是否达标。
3. 若故意把目标点推到工作区外，IK 返回 OUT_OF_WORKSPACE，而不是给出乱值。
4. 若目标靠近死点，IK 返回 NEAR_SINGULAR。
5. 日志或调试输出中必须能直接确认当前 `FK/IK` 采用的单腿几何参数就是 `0.15 m / 0.23 m + 足端 z 偏置 0.04 m`，而不是其他默认值。
6. Task 3 的实现不得把单腿模型退化成普通串联二连杆；若实现者这么做，视为不通过本任务验收。
```

Expected: `Task 3` 结束时，名义站姿参数包已经成为必须交付物，后续状态机只消费这一包。

### Task 4: ARMING_SYNC 与 CROUCH 接管

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_motion_fsm.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_motion_fsm.c`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_joint_cmd.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_joint_cmd.c`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_joint_servo.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_joint_servo.c`

- [ ] **Step 1: 固化第一阶段状态机枚举和状态上下文**

```c
typedef enum {
    RC_FSM_DISABLE = 0,
    RC_FSM_ARMING_SYNC,
    RC_FSM_CROUCH,
    RC_FSM_STAND_UP,
    RC_FSM_STAND_HOLD,
    RC_FSM_ERROR_STOP
} rc_fsm_state_t;

typedef struct {
    rc_fsm_state_t state;
    uint32_t state_enter_tick_ms;
    rc_safety_action_t active_safety_action;
    uint32_t hold_lock_enter_tick_ms;
    rc_command_t last_command;
    uint8_t last_command_valid;
    uint8_t has_seen_command_online;
    rc_leg_joint_target_t latest_valid_joint_snapshot[RC_LEG_COUNT];
    uint8_t have_latest_valid_snapshot;
    rc_leg_joint_target_t latch_joint_target[RC_LEG_COUNT];
    rc_leg_joint_target_t arming_from_joint[RC_LEG_COUNT];
    uint32_t leg_invalid_fault_start_ms;
    rc_safety_result_t pending_leg_target_safety;
    uint8_t has_pending_leg_target_safety;
    uint32_t imu_tilt_fault_start_ms;
} rc_motion_fsm_ctx_t;

const rc_motion_fsm_ctx_t *rc_motion_fsm_get_ctx(void);
rc_motion_fsm_ctx_t *rc_motion_fsm_get_ctx_mutable(void);
```

- [ ] **Step 2: 把 `ARMING_SYNC -> CROUCH` 定义成“同分支关节空间接管”，不允许跨分支脚端重规划**

```c
uint8_t rc_motion_fsm_can_arm(
    const rc_robot_state_t *state,
    const rc_nominal_stance_pack_t *pack,
    rc_leg_joint_target_t actual_joint[RC_LEG_COUNT])
{
    uint8_t actual_branch = 0U;
    float singular_margin = 0.0f;

    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        if (!state->joint_feedback[leg * 2U].ready || !state->joint_feedback[leg * 2U + 1U].ready) {
            return 0U;
        }
        if (!state->joint_feedback[leg * 2U].online || !state->joint_feedback[leg * 2U + 1U].online) {
            return 0U;
        }
        if (((state->now_ms - state->joint_feedback[leg * 2U].last_rx_tick_ms) > RC_MOTOR_FEEDBACK_STALE_MS) ||
            ((state->now_ms - state->joint_feedback[leg * 2U + 1U].last_rx_tick_ms) > RC_MOTOR_FEEDBACK_STALE_MS)) {
            return 0U;
        }

        actual_joint[leg].q_drive_a_rad = state->joint_feedback[leg * 2U].pos_rad;
        actual_joint[leg].q_drive_b_rad = state->joint_feedback[leg * 2U + 1U].pos_rad;

        if (!rc_leg_identify_branch((rc_leg_id_t)leg, &actual_joint[leg], &actual_branch)) {
            return 0U;
        }

        actual_joint[leg].branch_id = actual_branch;
        singular_margin = rc_leg_eval_singularity_margin((rc_leg_id_t)leg, &actual_joint[leg]);

        if (actual_branch != pack->branch_id[leg]) {
            return 0U;
        }
        if (singular_margin < pack->arming_takeover_branch_margin_min) {
            return 0U;
        }
    }
    return 1U;
}
```

```c
void rc_joint_cmd_capture_actual_with_branch(
    rc_leg_joint_target_t out_joint[RC_LEG_COUNT],
    const rc_robot_state_t *state)
{
    uint8_t branch = 0U;

    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        out_joint[leg].q_drive_a_rad = state->joint_feedback[leg * 2U].pos_rad;
        out_joint[leg].q_drive_b_rad = state->joint_feedback[leg * 2U + 1U].pos_rad;
        if (!rc_leg_identify_branch((rc_leg_id_t)leg, &out_joint[leg], &branch)) {
            out_joint[leg].branch_id = 0xFFU;
        } else {
            out_joint[leg].branch_id = branch;
        }
    }
}
```

- [ ] **Step 3: 实现 8 关节位置环归属，明确由 `rc_joint_servo` 负责“位置 -> 目标速度”**

```c
typedef struct {
    float kp;
    float max_speed_rad_s;
} rc_joint_servo_param_t;

float rc_joint_servo_run(float target_pos_rad, float actual_pos_rad, const rc_joint_servo_param_t *param)
{
    float speed = param->kp * (target_pos_rad - actual_pos_rad);
    if (speed > param->max_speed_rad_s) speed = param->max_speed_rad_s;
    if (speed < -param->max_speed_rad_s) speed = -param->max_speed_rad_s;
    return speed;
}
```

- [ ] **Step 4: 实现从当前关节姿态到名义 crouch 的平滑插值**

```c
#define RC_ARMING_TO_CROUCH_DURATION_MS      400U
#define RC_STAND_UP_DURATION_MS              600U

static float rc_fsm_phase_alpha(uint32_t now_ms, uint32_t enter_tick_ms, uint32_t duration_ms)
{
    float alpha = 1.0f;
    if (duration_ms == 0U) {
        return 1.0f;
    }
    alpha = (float)(now_ms - enter_tick_ms) / (float)duration_ms;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    return alpha;
}

static void rc_motion_fsm_enter(rc_motion_fsm_ctx_t *fsm, rc_fsm_state_t next, uint32_t now_ms)
{
    fsm->state = next;
    fsm->state_enter_tick_ms = now_ms;
}

uint8_t rc_command_is_available(const rc_robot_state_t *state, uint32_t now_ms)
{
    return (uint8_t)(state->command.online &&
                     ((now_ms - state->command.tick_ms) <= RC_SBUS_LOST_TIMEOUT_MS));
}

uint8_t rc_motion_fsm_manual_reset_requested(const rc_robot_state_t *state, uint32_t now_ms)
{
    return (uint8_t)(rc_command_is_available(state, now_ms) &&
                     (state->command.sw_kill != 0U) &&
                     (state->command.sw_posture == 0U));
}

void rc_joint_cmd_interp(
    const rc_leg_joint_target_t from[RC_LEG_COUNT],
    const rc_leg_joint_target_t to[RC_LEG_COUNT],
    float alpha,
    rc_leg_joint_target_t out[RC_LEG_COUNT])
{
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        out[leg].q_drive_a_rad = from[leg].q_drive_a_rad + alpha * (to[leg].q_drive_a_rad - from[leg].q_drive_a_rad);
        out[leg].q_drive_b_rad = from[leg].q_drive_b_rad + alpha * (to[leg].q_drive_b_rad - from[leg].q_drive_b_rad);
        out[leg].branch_id = to[leg].branch_id;
    }
}
```

Rule:
```text
1. `sw_posture == 0` 表示保持/回到 DISABLE，`sw_posture == 1` 表示允许接管并保持 CROUCH，`sw_posture == 2` 表示进入 STAND_UP/STAND_HOLD。
2. `sw_kill != 0` 是最高优先级人工干预输入：在正常流程中禁止继续起立；在 HOLD_LOCK / ERROR_STOP 中只作为“人工复位回 DISABLE”的确认条件使用。
3. `ARMING_SYNC -> CROUCH` 的 alpha 来源必须是 `(now_ms - state_enter_tick_ms) / RC_ARMING_TO_CROUCH_DURATION_MS`。
4. `STAND_UP -> STAND_HOLD` 的 alpha 来源必须是 `(now_ms - state_enter_tick_ms) / RC_STAND_UP_DURATION_MS`。
5. 每次状态切换都必须更新 `state_enter_tick_ms`，不允许靠局部临时变量推算阶段时长。
6. 凡是消费遥控命令的地方，都必须同时满足 `command.online == 1` 且 `(now_ms - command.tick_ms) <= RC_SBUS_LOST_TIMEOUT_MS`；不能只看 online 旧值。
7. `rc_motion_fsm_step()` 只负责状态转移、接管资格、阶段时序和安全动作，不再直接生成要下发给伺服层的 `joint_target`。
```

```c
switch (s_fsm_ctx.state) {
case RC_FSM_DISABLE:
    if ((!rc_command_is_available(state, state->now_ms)) || state->command.sw_kill || (state->command.sw_posture == 0U)) {
        break;
    }
    if (rc_motion_fsm_can_arm(state, nominal_pack, actual_joint)) {
        rc_joint_cmd_capture_actual_with_branch(s_fsm_ctx.arming_from_joint, state);
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_ARMING_SYNC, state->now_ms);
    }
    break;

case RC_FSM_ARMING_SYNC:
    if ((!rc_command_is_available(state, state->now_ms)) ||
        state->command.sw_kill || (state->command.sw_posture == 0U) ||
        !rc_motion_fsm_can_arm(state, nominal_pack, actual_joint)) {
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_DISABLE, state->now_ms);
        break;
    }
    if (rc_fsm_phase_alpha(state->now_ms, s_fsm_ctx.state_enter_tick_ms, RC_ARMING_TO_CROUCH_DURATION_MS) >= 1.0f) {
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_CROUCH, state->now_ms);
    }
    break;

case RC_FSM_CROUCH:
    if ((!rc_command_is_available(state, state->now_ms)) ||
        state->command.sw_kill || (state->command.sw_posture == 0U)) {
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_DISABLE, state->now_ms);
        break;
    }
    if (state->command.sw_posture == 2U) {
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_STAND_UP, state->now_ms);
    }
    break;

case RC_FSM_STAND_UP:
    if ((!rc_command_is_available(state, state->now_ms)) ||
        state->command.sw_kill || (state->command.sw_posture == 0U)) {
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_CROUCH, state->now_ms);
        break;
    }
    alpha = rc_fsm_phase_alpha(state->now_ms, s_fsm_ctx.state_enter_tick_ms, RC_STAND_UP_DURATION_MS);
    if (alpha >= 1.0f) {
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_STAND_HOLD, state->now_ms);
    }
    break;

case RC_FSM_STAND_HOLD:
    if ((!rc_command_is_available(state, state->now_ms)) ||
        state->command.sw_kill || (state->command.sw_posture == 0U) || (state->command.sw_posture == 1U)) {
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_CROUCH, state->now_ms);
    }
    break;

case RC_FSM_ERROR_STOP:
default:
    break;
}
```

- [ ] **Step 5: 验收接管过程**

Bring-up check:
```text
1. 重新上电后，不会因为目标直接跳到 crouch 而抽动。
2. 若任一关节反馈不在线、超过 stale 门限、当前姿态不属于名义分支或奇异裕量不足，FSM 必须拒绝接管并回到 DISABLE。
3. 电机 enable 权仍由 motor_ctrl_task() 保持；FSM 只负责目标接管。
4. 接管插值固定在关节空间执行，不允许通过足端重规划跨分支接管。
5. `sw_posture` 能明确驱动 `DISABLE -> ARMING_SYNC -> CROUCH -> STAND_UP -> STAND_HOLD`。
6. `sw_kill` 能阻断起立，并在 `HOLD_LOCK / ERROR_STOP` 中作为唯一人工复位确认入口把系统带回 `DISABLE`。
7. `ARMING_SYNC` 的关节插值虽然由 FSM 定义时序，但最终目标发布必须仍由 `rc_stand_control_step_10ms()` 完成，不能绕开唯一快照链。
8. `latest_valid_joint_snapshot / have_latest_valid_snapshot / leg_invalid_fault_start_ms / pending_leg_target_safety` 只能由 `rc_stand_control` 写入；FSM 与 safety 只读或消费，不允许再有第二处写源。
```

### Task 5: STAND_UP / STAND_HOLD 与基础姿态补偿

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_attitude_comp.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_attitude_comp.c`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_stand_control.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_stand_control.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_stand_planner.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_motion_fsm.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_joint_servo.c`

- [ ] **Step 1: 把 `CROUCH / STAND_UP / STAND_HOLD` 的周期输出目标写死**

```c
void rc_stand_planner_make_crouch_joint_targets(
    const rc_nominal_stance_pack_t *pack,
    rc_leg_joint_target_t out_joint[RC_LEG_COUNT])
{
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        out_joint[leg] = pack->crouch_joint[leg];
    }
}

void rc_stand_planner_make_stand_up_targets(
    const rc_nominal_stance_pack_t *pack,
    float alpha,
    rc_leg_point_t out_foot[RC_LEG_COUNT])
{
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        out_foot[leg].x_m = pack->crouch_foot[leg].x_m +
            alpha * (pack->stand_foot[leg].x_m - pack->crouch_foot[leg].x_m);
        out_foot[leg].z_m = pack->crouch_foot[leg].z_m +
            alpha * (pack->stand_foot[leg].z_m - pack->crouch_foot[leg].z_m);
    }
}

void rc_stand_planner_make_hold_targets(
    const rc_nominal_stance_pack_t *pack,
    const rc_command_t *cmd,
    rc_leg_point_t out_foot[RC_LEG_COUNT])
{
    float delta_height_m = cmd->body_height_target_m - pack->nominal_body_height_m;

    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        out_foot[leg] = pack->hold_foot[leg];
        out_foot[leg].x_m += cmd->body_x_bias_target_m;
        out_foot[leg].z_m -= delta_height_m;
    }
}

typedef struct {
    rc_leg_joint_target_t joint[RC_LEG_COUNT];
    uint32_t tick_ms;
    uint8_t valid;
} rc_joint_target_frame_t;

void rc_stand_control_step_10ms(void);
void rc_stand_control_invalidate_joint_target(void);
uint8_t rc_stand_control_get_joint_target_snapshot(rc_joint_target_frame_t *out_frame);
```

Rule:
```text
1. `CROUCH` 状态每周期直接输出 `nominal_pack->crouch_joint`，不再走脚端重规划。
2. `STAND_UP` 状态每周期输出 `crouch_foot -> stand_foot` 的插值足端目标，再走 IK。
3. `STAND_HOLD` 状态每周期输出 `hold_foot + 遥控 height/x_bias + 姿态补偿` 的足端目标，再走 IK。
4. 三个状态的输出语义必须唯一，不允许实现者自行决定“某状态到底走关节层还是足端层”。
5. `rc_stand_control.c` 是 10ms 规划结果的唯一宿主；全身 `joint_target` 只能在这里提交成快照。
6. `rc_joint_servo_step_1ms()` 只能读取 `rc_stand_control_get_joint_target_snapshot()` 返回的最新快照，不允许再从 FSM/stand planner 局部变量拼第二份目标。
7. `ARMING_SYNC / CROUCH / STAND_UP / STAND_HOLD / HOLD_LOCK` 都必须通过 `rc_stand_control_step_10ms()` 发布快照；`DISABLE / ERROR_STOP` 必须显式失效快照，不允许继续复用旧目标。
8. IK invalid 的延时计时、最近一次一致有效快照刷新、以及“延时后请求 HOLD_LOCK/HARD_STOP”的上报，也必须都挂在 `rc_stand_control_step_10ms()` 这条最终发布链上。
```

- [ ] **Step 2: 把 roll/pitch 线性化补偿落在足端层，并在参数门限外拒绝继续放大**

```c
void rc_attitude_comp_apply(
    const rc_attitude_t *att,
    const rc_command_t *cmd,
    rc_leg_point_t io_foot[RC_LEG_COUNT],
    float small_angle_limit_rad)
{
    uint32_t now = HAL_GetTick();
    float roll_err = cmd->body_roll_target_rad - att->roll_rad;
    float pitch_err = cmd->body_pitch_target_rad - att->pitch_rad;
    float front_dz = 0.0f;
    float rear_dz = 0.0f;
    float left_dz = 0.0f;
    float right_dz = 0.0f;

    if ((att->valid == 0U) || ((now - att->tick_ms) > RC_IMU_STALE_TIMEOUT_MS)) {
        return;
    }

    if (roll_err > small_angle_limit_rad) roll_err = small_angle_limit_rad;
    if (roll_err < -small_angle_limit_rad) roll_err = -small_angle_limit_rad;
    if (pitch_err > small_angle_limit_rad) pitch_err = small_angle_limit_rad;
    if (pitch_err < -small_angle_limit_rad) pitch_err = -small_angle_limit_rad;

    front_dz = -pitch_err * RC_BODY_HIP_X_FRONT_M;
    rear_dz = +pitch_err * RC_BODY_HIP_X_REAR_M;
    left_dz = -roll_err * RC_BODY_HIP_Y_LEFT_M;
    right_dz = +roll_err * RC_BODY_HIP_Y_RIGHT_M;

    io_foot[RC_LEG_FL].z_m += front_dz + left_dz;
    io_foot[RC_LEG_FR].z_m += front_dz + right_dz;
    io_foot[RC_LEG_RL].z_m += rear_dz + left_dz;
    io_foot[RC_LEG_RR].z_m += rear_dz + right_dz;
}
```

- [ ] **Step 3: 在 `CROUCH / STAND_UP / STAND_HOLD` 中把目标链路闭合到 `rc_joint_servo`**

```c
switch (s_fsm_ctx.state) {
case RC_FSM_CROUCH:
    rc_stand_planner_make_crouch_joint_targets(nominal_pack, joint_target);
    break;

case RC_FSM_STAND_UP:
    alpha = rc_fsm_phase_alpha(state->now_ms, s_fsm_ctx.state_enter_tick_ms, RC_STAND_UP_DURATION_MS);
    rc_stand_planner_make_stand_up_targets(nominal_pack, alpha, foot_target);
    break;

case RC_FSM_STAND_HOLD:
    rc_stand_planner_make_hold_targets(nominal_pack, &state->command, foot_target);
    rc_attitude_comp_apply(&state->imu, &state->command, foot_target, nominal_pack->small_angle_limit_rad);
    break;

default:
    break;
}
```

```c
static void rc_stand_control_store_valid_snapshot(
    rc_motion_fsm_ctx_t *fsm,
    const rc_leg_joint_target_t joint_target[RC_LEG_COUNT])
{
    fsm->leg_invalid_fault_start_ms = 0U;
    fsm->has_pending_leg_target_safety = 0U;
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        fsm->latest_valid_joint_snapshot[leg] = joint_target[leg];
    }
    fsm->have_latest_valid_snapshot = 1U;
}
```

```c
static void rc_stand_control_on_leg_invalid(
    rc_motion_fsm_ctx_t *fsm,
    rc_ik_status_t ik_status,
    uint32_t now_ms)
{
    if ((ik_status != RC_IK_BRANCH_INVALID) &&
        (ik_status != RC_IK_NEAR_SINGULAR) &&
        (ik_status != RC_IK_OUT_OF_WORKSPACE)) {
        fsm->leg_invalid_fault_start_ms = 0U;
        fsm->has_pending_leg_target_safety = 0U;
        return;
    }

    if (fsm->leg_invalid_fault_start_ms == 0U) {
        fsm->leg_invalid_fault_start_ms = now_ms;
    }

    if ((now_ms - fsm->leg_invalid_fault_start_ms) < RC_FAULT_IK_INVALID_HOLD_MS) {
        return;
    }

    fsm->pending_leg_target_safety.reason_code = RC_SAFETY_REASON_LEG_TARGET_INVALID;
    fsm->pending_leg_target_safety.fault_tick_ms = now_ms;
    fsm->pending_leg_target_safety.action =
        fsm->have_latest_valid_snapshot ? RC_SAFE_HOLD_LOCK : RC_SAFE_HARD_STOP;
    fsm->has_pending_leg_target_safety = 1U;
}
```

```c
if (s_fsm_ctx.active_safety_action == RC_SAFE_HOLD_LOCK) {
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        joint_target[leg] = s_fsm_ctx.latch_joint_target[leg];
    }
}
```

```c
static rc_joint_target_frame_t s_joint_target_frame = {0};

static void rc_stand_control_commit_joint_target(
    const rc_leg_joint_target_t joint_target[RC_LEG_COUNT],
    uint32_t now_ms)
{
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        s_joint_target_frame.joint[leg] = joint_target[leg];
    }
    s_joint_target_frame.tick_ms = now_ms;
    s_joint_target_frame.valid = 1U;
}

void rc_stand_control_invalidate_joint_target(void)
{
    s_joint_target_frame.valid = 0U;
}

uint8_t rc_stand_control_get_joint_target_snapshot(rc_joint_target_frame_t *out_frame)
{
    if (s_joint_target_frame.valid == 0U) {
        return 0U;
    }
    *out_frame = s_joint_target_frame;
    return 1U;
}
```

```c
void rc_stand_control_step_10ms(void)
{
    const rc_robot_state_t *state = rc_robot_state_get();
    const rc_nominal_stance_pack_t *nominal_pack = rc_stand_planner_get_nominal_pack();
    rc_motion_fsm_ctx_t *fsm = rc_motion_fsm_get_ctx_mutable();
    rc_safety_action_t safety_action = rc_motion_fsm_get_active_safety();
    float alpha = 0.0f;
    rc_leg_point_t foot_target[RC_LEG_COUNT] = {0};
    rc_leg_joint_target_t joint_target[RC_LEG_COUNT] = {0};
    uint8_t all_legs_valid = 1U;

    if ((fsm->state == RC_FSM_DISABLE) || (fsm->state == RC_FSM_ERROR_STOP)) {
        fsm->has_pending_leg_target_safety = 0U;
        fsm->leg_invalid_fault_start_ms = 0U;
        rc_stand_control_invalidate_joint_target();
        return;
    }

    switch (fsm->state) {
    case RC_FSM_ARMING_SYNC:
        alpha = rc_fsm_phase_alpha(state->now_ms, fsm->state_enter_tick_ms, RC_ARMING_TO_CROUCH_DURATION_MS);
        rc_joint_cmd_interp(fsm->arming_from_joint, nominal_pack->crouch_joint, alpha, joint_target);
        break;
    case RC_FSM_CROUCH:
        rc_stand_planner_make_crouch_joint_targets(nominal_pack, joint_target);
        break;
    case RC_FSM_STAND_UP:
        alpha = rc_fsm_phase_alpha(state->now_ms, fsm->state_enter_tick_ms, RC_STAND_UP_DURATION_MS);
        rc_stand_planner_make_stand_up_targets(nominal_pack, alpha, foot_target);
        break;
    case RC_FSM_STAND_HOLD:
        rc_stand_planner_make_hold_targets(nominal_pack, &state->command, foot_target);
        rc_attitude_comp_apply(&state->imu, &state->command, foot_target, nominal_pack->small_angle_limit_rad);
        break;
    default:
        rc_stand_control_invalidate_joint_target();
        return;
    }

    if ((fsm->state == RC_FSM_STAND_UP) || (fsm->state == RC_FSM_STAND_HOLD)) {
        for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
            rc_ik_status_t ik = rc_leg_ik((rc_leg_id_t)leg, &foot_target[leg], nominal_pack->branch_id[leg], &joint_target[leg]);
            if (ik != RC_IK_OK) {
                all_legs_valid = 0U;
                rc_stand_control_on_leg_invalid(fsm, ik, state->now_ms);
                break;
            }
        }
        if (!all_legs_valid) {
            return;
        }
    }

    if (safety_action == RC_SAFE_HOLD_LOCK) {
        for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
            joint_target[leg] = fsm->latch_joint_target[leg];
        }
    }

    rc_stand_control_store_valid_snapshot(fsm, joint_target);
    rc_stand_control_commit_joint_target(joint_target, state->now_ms);
}
```

```c
void rc_joint_servo_step_1ms(void)
{
    rc_joint_target_frame_t frame = {0};

    if (!rc_stand_control_get_joint_target_snapshot(&frame)) {
        return;
    }

    /* 位置环只消费 frame.joint，不再直接碰 stand planner / fsm 的局部目标 */
}
```

Rule:
```text
1. 上述覆盖逻辑必须放在本周期 joint_target 最终提交给 rc_joint_servo 之前，不能只停留在规则描述中。
2. 一旦 active_safety_action 进入 HOLD_LOCK，正常 STAND_UP / STAND_HOLD 本周期新算出的 joint_target 也必须在这里被整包替换。
3. rc_joint_servo_step_1ms() 在 HOLD_LOCK 期间只能消费 latch_joint_target，不允许再回读正常站立规划链输出。
4. 10ms 规划层与 1ms 伺服层之间不允许各自私存一份“当前 joint_target”；唯一真相源就是 `rc_stand_control` 内部快照。
5. `ARMING_SYNC` 也必须走这条 10ms 发布链，不能在 FSM 内部算完关节插值却不进入快照。
6. `DISABLE / ERROR_STOP` 必须让快照失效；1ms 伺服在拿不到有效快照时只能退出，不允许继续消费旧目标，也不允许自动填零目标冒充有效控制输出。
7. `STAND_UP / STAND_HOLD` 中若出现 IK invalid，短时无效不得发布新目标，也不得清掉最近一次有效快照；只保持上一帧已发布快照继续供 1ms 伺服消费。
8. 当 IK invalid 持续超过 `RC_FAULT_IK_INVALID_HOLD_MS`，`rc_stand_control` 必须设置 `pending_leg_target_safety`，由 `rc_motion_fsm_step()` 在统一安全入口消费后进入 `HOLD_LOCK` 或 `HARD_STOP`。
9. `latest_valid_joint_snapshot / have_latest_valid_snapshot / leg_invalid_fault_start_ms / pending_leg_target_safety` 的最终写入路径只有 `rc_stand_control_step_10ms()`，前面的零散草图如果与之冲突，一律以后者为准。
```

```c
void rc_motion_fsm_step(void)
{
    const rc_robot_state_t *state = rc_robot_state_get();
    const rc_nominal_stance_pack_t *nominal_pack = rc_stand_planner_get_nominal_pack();
    float alpha = 0.0f;
    rc_leg_joint_target_t actual_joint[RC_LEG_COUNT] = {0};

    if (state->command.online) {
        s_fsm_ctx.has_seen_command_online = 1U;
    }

    if (((s_fsm_ctx.active_safety_action == RC_SAFE_HOLD_LOCK) ||
         (s_fsm_ctx.state == RC_FSM_ERROR_STOP)) &&
        rc_motion_fsm_manual_reset_requested(state, state->now_ms)) {
        s_fsm_ctx.active_safety_action = RC_SAFE_NONE;
        s_fsm_ctx.hold_lock_enter_tick_ms = 0U;
        s_fsm_ctx.leg_invalid_fault_start_ms = 0U;
        s_fsm_ctx.imu_tilt_fault_start_ms = 0U;
        s_fsm_ctx.last_command_valid = 0U;
        s_fsm_ctx.has_pending_leg_target_safety = 0U;
        rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_DISABLE, state->now_ms);
        return;
    }

    if ((s_fsm_ctx.active_safety_action == RC_SAFE_HOLD_LOCK) &&
        ((state->now_ms - s_fsm_ctx.hold_lock_enter_tick_ms) > RC_HOLD_LOCK_TIMEOUT_MS)) {
        motor_ctrl_emergency_stop(EMERGENCY_STOP_SOFTWARE);
        s_fsm_ctx.active_safety_action = RC_SAFE_HARD_STOP;
        s_fsm_ctx.state = RC_FSM_ERROR_STOP;
        return;
    }

    rc_safety_result_t safety_inputs = rc_safety_eval_inputs(state, &s_fsm_ctx, state->now_ms);

    if (safety_inputs.action != RC_SAFE_NONE) {
        rc_motion_fsm_apply_safety(&s_fsm_ctx, safety_inputs);
        return;
    }

    if (s_fsm_ctx.has_pending_leg_target_safety) {
        rc_safety_result_t leg_safety = s_fsm_ctx.pending_leg_target_safety;
        s_fsm_ctx.has_pending_leg_target_safety = 0U;
        rc_motion_fsm_apply_safety(&s_fsm_ctx, leg_safety);
        return;
    }

    switch (s_fsm_ctx.state) {
    case RC_FSM_DISABLE:
        if ((!rc_command_is_available(state, state->now_ms)) ||
            state->command.sw_kill || (state->command.sw_posture == 0U)) {
            break;
        }
        if (rc_motion_fsm_can_arm(state, nominal_pack, actual_joint)) {
            rc_joint_cmd_capture_actual_with_branch(s_fsm_ctx.arming_from_joint, state);
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_ARMING_SYNC, state->now_ms);
        }
        break;
    case RC_FSM_ARMING_SYNC:
        if ((!rc_command_is_available(state, state->now_ms)) ||
            state->command.sw_kill || (state->command.sw_posture == 0U) ||
            !rc_motion_fsm_can_arm(state, nominal_pack, actual_joint)) {
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_DISABLE, state->now_ms);
            break;
        }
        if (rc_fsm_phase_alpha(state->now_ms, s_fsm_ctx.state_enter_tick_ms, RC_ARMING_TO_CROUCH_DURATION_MS) >= 1.0f) {
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_CROUCH, state->now_ms);
        }
        break;
    case RC_FSM_CROUCH:
        if ((!rc_command_is_available(state, state->now_ms)) ||
            state->command.sw_kill || (state->command.sw_posture == 0U)) {
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_DISABLE, state->now_ms);
            break;
        }
        if (state->command.sw_posture == 2U) {
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_STAND_UP, state->now_ms);
        }
        break;
    case RC_FSM_STAND_UP:
        if ((!rc_command_is_available(state, state->now_ms)) ||
            state->command.sw_kill || (state->command.sw_posture == 0U)) {
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_CROUCH, state->now_ms);
            break;
        }
        alpha = rc_fsm_phase_alpha(state->now_ms, s_fsm_ctx.state_enter_tick_ms, RC_STAND_UP_DURATION_MS);
        if (alpha >= 1.0f) {
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_STAND_HOLD, state->now_ms);
        }
        break;
    case RC_FSM_STAND_HOLD:
        if ((!rc_command_is_available(state, state->now_ms)) ||
            state->command.sw_kill || (state->command.sw_posture == 0U) || (state->command.sw_posture == 1U)) {
            rc_motion_fsm_enter(&s_fsm_ctx, RC_FSM_CROUCH, state->now_ms);
        }
        break;
    case RC_FSM_ERROR_STOP:
    default:
        break;
    }

    if ((s_fsm_ctx.state == RC_FSM_STAND_HOLD) &&
        rc_command_is_available(state, state->now_ms)) {
        s_fsm_ctx.last_command = state->command;
        s_fsm_ctx.last_command_valid = 1U;
    } else {
        s_fsm_ctx.last_command_valid = 0U;
    }
}
```

```c
void rc_motion_fsm_apply_safety(rc_motion_fsm_ctx_t *fsm, rc_safety_result_t safety)
{
    if (safety.action == RC_SAFE_HOLD_LOCK) {
        if (fsm->have_latest_valid_snapshot) {
            rc_safety_freeze_whole_body(fsm->latest_valid_joint_snapshot, fsm->latch_joint_target);
            if (fsm->active_safety_action != RC_SAFE_HOLD_LOCK) {
                fsm->active_safety_action = RC_SAFE_HOLD_LOCK;
                fsm->hold_lock_enter_tick_ms = safety.fault_tick_ms;
            }
            return;
        }
        safety.action = RC_SAFE_HARD_STOP;
    }

    if (safety.action == RC_SAFE_HARD_STOP) {
        fsm->active_safety_action = RC_SAFE_HARD_STOP;
        motor_ctrl_emergency_stop(EMERGENCY_STOP_SOFTWARE);
        fsm->state = RC_FSM_ERROR_STOP;
    }
}
```

- [ ] **Step 4: 验收站立保持**

Bring-up check:
```text
1. SBUS 姿态拨杆只影响 height / pitch / roll / x_bias。
2. 遥控 pitch / roll 微调会改变目标姿态；补偿按“目标姿态 - 当前姿态”误差工作，而不是只做纯调平。
3. 超过小角度补偿范围时，系统只能限幅并报警，不能继续加大补偿。
4. 不得把该补偿直接拿去 30° 斜坡测试。
5. RC_BODY_HIP_X/Y_* 参数必须与实测髋根几何一致，不能用“某个 0.02f 魔数能站住”代替几何参数校核。
6. nominal_body_height_m 必须作为高度零点基准；高度调节验收应验证“命令高度相对名义高度的偏差”是否正确映射到足端 z。
7. 当 IMU invalid 或 stale 时，姿态补偿必须立即退化为零补偿，并把后续安全动作交给 rc_safety 判定。
```

### Task 6: 安全策略、全身冻结与 ERROR_STOP

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_safety.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_safety.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_robot_state.h`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_motion_fsm.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_joint_servo.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_config.h`

- [ ] **Step 1: 把故障门限参数化，不接受描述性条件**

```c
#define RC_FAULT_IK_INVALID_HOLD_MS            50U
#define RC_FAULT_IMU_TILT_LIMIT_RAD            0.52f
#define RC_FAULT_IMU_TILT_HOLD_MS              100U
#define RC_FAULT_CMD_JUMP_HEIGHT_LIMIT_M       0.02f
#define RC_FAULT_CMD_JUMP_X_BIAS_LIMIT_M       0.015f
#define RC_FAULT_CMD_JUMP_LIMIT_RAD            0.20f
#define RC_HOLD_LOCK_TIMEOUT_MS                500U
```

- [ ] **Step 2: 区分 `HOLD_LOCK` 与 `HARD_STOP`，并明确 `HOLD_LOCK` 是 best-effort hold**

```c
typedef enum {
    RC_SAFE_NONE = 0,
    RC_SAFE_HOLD_LOCK,
    RC_SAFE_HARD_STOP
} rc_safety_action_t;

typedef struct {
    rc_safety_action_t action;
    uint32_t fault_tick_ms;
    uint8_t reason_code;
} rc_safety_result_t;
```

```c
typedef enum {
    RC_SAFETY_REASON_NONE = 0,
    RC_SAFETY_REASON_SBUS_LOST,
    RC_SAFETY_REASON_MOTOR_OFFLINE,
    RC_SAFETY_REASON_IMU_INVALID,
    RC_SAFETY_REASON_IMU_STALE,
    RC_SAFETY_REASON_IMU_TILT_LIMIT,
    RC_SAFETY_REASON_CMD_JUMP,
    RC_SAFETY_REASON_LEG_TARGET_INVALID
} rc_safety_reason_t;

rc_safety_result_t rc_safety_eval_inputs(
    const rc_robot_state_t *state,
    rc_motion_fsm_ctx_t *fsm,
    uint32_t now_ms);
```

```c
rc_safety_result_t rc_safety_eval_inputs(
    const rc_robot_state_t *state,
    rc_motion_fsm_ctx_t *fsm,
    uint32_t now_ms)
{
    rc_safety_result_t result = {0};
    float height_jump = 0.0f;
    float x_bias_jump = 0.0f;
    float pitch_jump = 0.0f;
    float roll_jump = 0.0f;
    uint8_t any_motor_offline = 0U;

    for (uint8_t joint = 0; joint < RC_JOINT_COUNT; ++joint) {
        if ((!state->joint_feedback[joint].online) ||
            ((now_ms - state->joint_feedback[joint].last_rx_tick_ms) > RC_MOTOR_FEEDBACK_STALE_MS)) {
            any_motor_offline = 1U;
            break;
        }
    }

    if ((state->command.online == 0U) ||
        ((now_ms - state->command.tick_ms) > RC_SBUS_LOST_TIMEOUT_MS)) {
        if ((fsm->state == RC_FSM_DISABLE) || (fsm->state == RC_FSM_ARMING_SYNC)) {
            result.action = RC_SAFE_NONE;
            result.reason_code = RC_SAFETY_REASON_NONE;
            result.fault_tick_ms = now_ms;
            return result;
        }
        result.action = RC_SAFE_HARD_STOP;
        result.reason_code = RC_SAFETY_REASON_SBUS_LOST;
        result.fault_tick_ms = now_ms;
        return result;
    }

    if ((fsm->state == RC_FSM_STAND_HOLD) && fsm->last_command_valid) {
        height_jump = fabsf(state->command.body_height_target_m - fsm->last_command.body_height_target_m);
        x_bias_jump = fabsf(state->command.body_x_bias_target_m - fsm->last_command.body_x_bias_target_m);
        pitch_jump = fabsf(state->command.body_pitch_target_rad - fsm->last_command.body_pitch_target_rad);
        roll_jump = fabsf(state->command.body_roll_target_rad - fsm->last_command.body_roll_target_rad);
        if ((height_jump > RC_FAULT_CMD_JUMP_HEIGHT_LIMIT_M) ||
            (x_bias_jump > RC_FAULT_CMD_JUMP_X_BIAS_LIMIT_M) ||
            (pitch_jump > RC_FAULT_CMD_JUMP_LIMIT_RAD) ||
            (roll_jump > RC_FAULT_CMD_JUMP_LIMIT_RAD)) {
            result.action = RC_SAFE_HARD_STOP;
            result.reason_code = RC_SAFETY_REASON_CMD_JUMP;
            result.fault_tick_ms = now_ms;
            return result;
        }
    }

    if (any_motor_offline &&
        (fsm->state != RC_FSM_DISABLE) &&
        (fsm->state != RC_FSM_ARMING_SYNC)) {
        result.action = RC_SAFE_HARD_STOP;
        result.reason_code = RC_SAFETY_REASON_MOTOR_OFFLINE;
        result.fault_tick_ms = now_ms;
        return result;
    }

    if (state->imu.valid == 0U) {
        if ((fsm->state == RC_FSM_DISABLE) || (fsm->state == RC_FSM_ARMING_SYNC)) {
            result.action = RC_SAFE_NONE;
            result.reason_code = RC_SAFETY_REASON_NONE;
            result.fault_tick_ms = now_ms;
            return result;
        }
        result.action = fsm->have_latest_valid_snapshot ? RC_SAFE_HOLD_LOCK : RC_SAFE_HARD_STOP;
        result.reason_code = RC_SAFETY_REASON_IMU_INVALID;
        result.fault_tick_ms = now_ms;
        return result;
    }

    if ((now_ms - state->imu.tick_ms) > RC_IMU_STALE_TIMEOUT_MS) {
        if ((fsm->state == RC_FSM_DISABLE) || (fsm->state == RC_FSM_ARMING_SYNC)) {
            result.action = RC_SAFE_NONE;
            result.reason_code = RC_SAFETY_REASON_NONE;
            result.fault_tick_ms = now_ms;
            return result;
        }
        result.action = fsm->have_latest_valid_snapshot ? RC_SAFE_HOLD_LOCK : RC_SAFE_HARD_STOP;
        result.reason_code = RC_SAFETY_REASON_IMU_STALE;
        result.fault_tick_ms = now_ms;
        return result;
    }

    if ((fabsf(state->imu.roll_rad) > RC_FAULT_IMU_TILT_LIMIT_RAD) ||
        (fabsf(state->imu.pitch_rad) > RC_FAULT_IMU_TILT_LIMIT_RAD)) {
        if (fsm->imu_tilt_fault_start_ms == 0U) {
            fsm->imu_tilt_fault_start_ms = now_ms;
        }
        if ((now_ms - fsm->imu_tilt_fault_start_ms) >= RC_FAULT_IMU_TILT_HOLD_MS) {
            result.action = RC_SAFE_HARD_STOP;
            result.reason_code = RC_SAFETY_REASON_IMU_TILT_LIMIT;
            result.fault_tick_ms = now_ms;
            return result;
        }
        result.action = RC_SAFE_NONE;
        result.reason_code = RC_SAFETY_REASON_NONE;
        result.fault_tick_ms = now_ms;
        return result;
    }
    fsm->imu_tilt_fault_start_ms = 0U;

    result.action = RC_SAFE_NONE;
    result.reason_code = RC_SAFETY_REASON_NONE;
    result.fault_tick_ms = now_ms;
    return result;
}
```

Rule:
```text
1. HOLD_LOCK 冻结的是最后一次全腿一致有效的关节目标快照。
2. HOLD_LOCK 期间 rc_joint_servo 继续运行，motor_ctrl_task() 继续下发速度命令。
3. HOLD_LOCK 仅在底层链路健康前提下 best-effort 保持，不承诺刚性锁姿态。
4. HOLD_LOCK 不是立刻等于 ERROR_STOP；它必须拥有独立计时窗口，超出 `RC_HOLD_LOCK_TIMEOUT_MS` 后再升级到 HARD_STOP / ERROR_STOP。
5. 在 `DISABLE / ARMING_SYNC` 期间，SBUS 首帧未到、SBUS 失联、IMU invalid/stale 都只用于“拒绝接管并保持当前待机态”，不允许把系统直接推进到 ERROR_STOP。
6. 只有进入 `CROUCH / STAND_UP / STAND_HOLD` 这些运行态后，SBUS 失联才按 HARD_STOP 处理；IMU invalid/stale 才按“先禁用姿态补偿，再进入 HOLD_LOCK/HARD_STOP”处理。
7. 姿态严重超限需要连续保持至少 `RC_FAULT_IMU_TILT_HOLD_MS` 后才允许触发 HARD_STOP，不允许单个抖动样本立即打停。
8. 上述输入类故障统一由 rc_safety_eval_inputs() 判定并返回 safety_result，rc_motion_fsm 只消费结果，不自行分散判定。
9. 若当前尚未形成 `have_latest_valid_snapshot=1` 的全身一致有效快照，则任何需要 HOLD_LOCK 的输入类故障都必须降级为 HARD_STOP 或保持 DISABLE，不允许冻结到未定义目标。
10. 电机离线/反馈 stale 在 `DISABLE` 与 `ARMING_SYNC` 期间只用于“拒绝接管并保持/回到 DISABLE”，不直接触发 HARD_STOP；进入 `CROUCH / STAND_UP / STAND_HOLD` 后才作为运行态故障进入统一安全动作。
11. 一旦 `active_safety_action == RC_SAFE_HOLD_LOCK`，正常 STAND_UP / STAND_HOLD 目标生成必须停止对下游生效，rc_joint_servo 只能消费 `latch_joint_target`，直到超时升级或人工复位。
12. `HOLD_LOCK / ERROR_STOP` 的人工复位条件必须统一为：`state->command.online == 1`、`sw_kill != 0`、`sw_posture == 0`；满足后清 `active_safety_action` 并回到 `DISABLE`，不允许各模块私自发明恢复入口。
13. `command jump` 只允许在 `STAND_HOLD` 中生效，因为只有这个状态真正消费 `height / pitch / roll / x_bias` 连续命令量；`DISABLE / ARMING_SYNC / CROUCH / STAND_UP` 不允许因为拨杆过快直接打入 HARD_STOP。
```

- [ ] **Step 3: 任一腿目标无效时，冻结整机四腿，不允许只冻结单腿**

```c
void rc_safety_freeze_whole_body(
    const rc_leg_joint_target_t latest_valid_joint[RC_LEG_COUNT],
    rc_leg_joint_target_t out_latched_joint[RC_LEG_COUNT])
{
    for (uint8_t leg = 0; leg < RC_LEG_COUNT; ++leg) {
        out_latched_joint[leg] = latest_valid_joint[leg];
    }
}
```

```c
if ((ik_status == RC_IK_BRANCH_INVALID) ||
    (ik_status == RC_IK_NEAR_SINGULAR) ||
    (ik_status == RC_IK_OUT_OF_WORKSPACE)) {
    rc_safety_freeze_whole_body(last_valid_joint, latched_joint);
    safety_result.reason_code = RC_SAFETY_REASON_LEG_TARGET_INVALID;
    safety_result.action = RC_SAFE_HOLD_LOCK;
}
```

- [ ] **Step 4: 在 `ERROR_STOP` 中执行确定性策略，而不是语义模糊的“停机”**

```c
if (safety_result.action == RC_SAFE_HARD_STOP) {
    motor_ctrl_emergency_stop(EMERGENCY_STOP_SOFTWARE);
    fsm->state = RC_FSM_ERROR_STOP;
}
```

- [ ] **Step 5: 验收安全路径**

Bring-up check:
```text
1. 任一腿 IK 无效时，四腿一起冻结到最近一次一致有效快照。
2. HOLD_LOCK 超时后进入 ERROR_STOP。
3. 遥控失联、电机离线、姿态严重超限、控制命令异常跳变都能落到明确安全动作。
4. 直接失能和 best-effort hold 的场景边界清楚，不再混淆。
5. 上电后在首帧 SBUS 未到、IMU 尚未稳定时，系统保持 DISABLE，不会误进 ERROR_STOP。
6. `RC_FAULT_IK_INVALID_HOLD_MS` 与 `RC_FAULT_IMU_TILT_HOLD_MS` 都会实际生效，短时抖动不会立刻触发安全动作。
7. `sw_kill != 0 && sw_posture == 0` 能把 `HOLD_LOCK / ERROR_STOP` 统一复位回 `DISABLE`，且恢复入口只有这一条。
```

### Task 7: 调度器与 main.c 集成

**Files:**
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_scheduler.h`
- Create: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_scheduler.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\inc\rc_robot_state.h`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\RC\src\rc_robot_state.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\Core\Src\main.c`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\CMakeLists.txt`

- [ ] **Step 1: 把统一调度入口做成模块，不再让 main.c 自己写控制循环**

```c
void rc_scheduler_init(void);
void rc_scheduler_run_once(void);
void rc_robot_state_update_scheduler_diag(uint32_t loop_cost_ms, uint32_t overrun_count);
```

```c
static uint32_t s_last_1ms_tick_ms = 0U;
static uint32_t s_last_10ms_tick_ms = 0U;
static uint32_t s_last_20ms_tick_ms = 0U;
static uint32_t s_last_scheduler_cost_ms = 0U;
static uint32_t s_scheduler_overrun_count = 0U;

void rc_scheduler_init(void)
{
    uint32_t now = HAL_GetTick();
    s_last_1ms_tick_ms = now;
    s_last_10ms_tick_ms = now;
    s_last_20ms_tick_ms = now;
}

void rc_scheduler_run_once(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t loop_start = now;

    while ((now - s_last_1ms_tick_ms) >= 1U) {
        s_last_1ms_tick_ms += 1U;
        rc_robot_state_update_1ms();
        rc_motion_fsm_step();
        rc_joint_servo_step_1ms();
    }

    while ((now - s_last_10ms_tick_ms) >= 10U) {
        s_last_10ms_tick_ms += 10U;
        rc_stand_control_step_10ms();
    }
    while ((now - s_last_20ms_tick_ms) >= 20U) {
        s_last_20ms_tick_ms += 20U;
        rc_motor_iface_flush_20ms();
        motor_ctrl_task();
    }

    s_last_scheduler_cost_ms = HAL_GetTick() - loop_start;
    if (s_last_scheduler_cost_ms > RC_SCHEDULER_OVERRUN_BUDGET_MS) {
        s_scheduler_overrun_count++;
    }
    rc_robot_state_update_scheduler_diag(s_last_scheduler_cost_ms, s_scheduler_overrun_count);
}
```

- [ ] **Step 2: 清理 `main.c`，只保留初始化和调度挂接**

```c
/* USER CODE BEGIN Includes */
#include "ax_sbus_c.h"
#include "motor_ctrl.h"
#include "rc_stand_planner.h"
#include "rc_scheduler.h"
/* USER CODE END Includes */
```

```c
/* USER CODE BEGIN 2 */
AX_SBUS_EnableRxIT();
motor_ctrl_init_multi(8U);
rc_robot_state_init();
if (!rc_stand_planner_init_nominal_pack()) {
    motor_ctrl_emergency_stop(EMERGENCY_STOP_SOFTWARE);
    Error_Handler();
}
rc_scheduler_init();
/* USER CODE END 2 */
```

```c
/* USER CODE BEGIN 3 */
rc_scheduler_run_once();
/* USER CODE END 3 */
```

- [ ] **Step 3: 验收 main.c 职责边界**

Run:
```powershell
cmake --build --preset Debug --target RC_2026_RS2 -j 12
& .\scripts\project_start_check.ps1
```

Expected:
- `main.c` 中不再包含 IK / 姿态补偿 / 站姿目标生成 / 关节控制公式
- 启动检查仍然通过
- `timing_diag.last_scheduler_loop_cost_ms` 和 `timing_diag.scheduler_overrun_count` 可从统一状态或调试口读到

### Task 8: 上板联调、阶段验收与文档回写

**Files:**
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\docs\项目待办.md`
- Modify: `E:\project\stm32\TWO\RC_2026_RS2\docs\项目启动检查报告.md`
- Modify if needed: `E:\project\stm32\TWO\RC_2026_RS2\RC_2026_RS2.ioc`

- [ ] **Step 1: 执行最终构建与烧录**

Run:
```powershell
cmake --build --preset Debug --target RC_2026_RS2 --clean-first -j 12
Get-Content .\skills\stlink-only-openocd-stm32\references\commands.json
Get-Content .\skills\clion-cubemx-stlink-stm32\references\commands.json
<按 commands.json 当前基线执行 flash 或 rebuild_and_flash，不在计划中硬编码 OpenOCD 绝对路径>
```

Expected:
- `commands.json` 中烧录命令仍指向当前 worktree / 当前 ELF
- 烧录成功且目标板复位运行

- [ ] **Step 2: 依次做阶段验收，不把所有问题混在一起**

Bring-up sequence:
```text
1. 输入层验收：SBUS 在线、4 个微调量正确、IMU 新鲜度正确。
2. 电机层验收：8 电机反馈在线、20ms 发送稳定、超时和抖动门限生效。
3. 几何层验收：四腿 nominal 站姿全通过 branch/singular/selfcheck。
4. 动作层验收：DISABLE -> ARMING_SYNC -> CROUCH -> STAND_UP -> STAND_HOLD 正常。
5. 安全层验收：遥控失联 / 单腿目标无效 / 姿态超限都能进入预期安全路径。
```

- [ ] **Step 3: 回写待办与风险记录**

```markdown
- [x] 建立 Stage1 统一状态层
- [x] 建立 RS02 新鲜度与发送周期合同
- [x] 建立单腿 FK/IK 与名义站姿参数包
- [ ] 坡面站立与 30° 斜坡任务（下一阶段）
- [ ] MIT / VMC 实际闭环切换（下一阶段）
```

- [ ] **Step 4: 若本次改动涉及外设配置，同步检查 `.ioc`**

Rule:
```text
1. 若仅新增 RC 用户模块，不改 GPIO/UART/CAN/SPI/I2C/TIM/DMA/NVIC，则 `.ioc` 无需变化。
2. 若为 IMU/SBUS/CAN 修正了任何底层外设配置，则必须同步更新 `RC_2026_RS2.ioc`。
3. 没同步 `.ioc` 的任务不得视为完成。
```

- [ ] **Step 5: 提交阶段结果**

Run:
```powershell
git add <仅本任务实际修改的文件清单，禁止用 RC/Core/docs 目录级通配添加无关改动>
git commit -m "feat: implement stage1 sbus safe stand control"
```

Expected: 形成一个可回退、可继续扩展到 MIT/VMC 的阶段提交。
