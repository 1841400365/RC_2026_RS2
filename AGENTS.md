<!-- 本文件面向 AI Coding Agent 读者。阅读者被假设对该项目一无所知。 -->
<!-- 每次进入本项目开始新任务前，必须先完整阅读本文件。 -->

# RC_2026_RS2 —— 项目协作与开发规范

## 零、项目概览

**RC_2026_RS2** 是面向 **Robocon 仿生足式机器人挑战赛** 的嵌入式固件项目。

- **主控 MCU**：STM32F407IGHx（Cortex-M4，168 MHz，硬件 FPU）
- **执行器**：RoboStride02 关节模组 × 8（四足，每条腿 2 个关节），通过 CAN1 总线通信
- **IMU**：BMI088（SPI1）+ IST8310 磁力计（I2C3）
- **遥控输入**：SBUS 接收机（USART3，100k baud，9-bit，even parity，2 stop bits）
- **调试输出**：USART1 + DMA2_Stream7 环形缓冲区（非阻塞 printf）
- **烧录/调试**：ST-Link V2/V3（SWD），OpenOCD 0.12.0，无 NRST 线

项目当前处于**底层通信与单关节控制验证阶段**。应用层主循环为空，正等待新的控制逻辑接入。前期试验性的应用层代码（`rc_app`、`rc_remote`、`rc_zero_test` 等）已在近期提交中移除。

---

## 一、技术栈与构建体系

| 层级 | 技术 |
|------|------|
| MCU | STM32F407IGHx（Cortex-M4，168 MHz，FPU） |
| HAL | STM32CubeF4 HAL（V1.28.3） |
| CMSIS | Core + Device + 启动汇编（`startup_stm32f407xx.s`） |
| 语言 | C（C11）+ C++（受限子集：无 RTTI、无异常、无 threadsafe statics） |
| 构建 | CMake 3.22+ + Ninja |
| 交叉编译器 | `arm-none-eabi-gcc/g++`（STM32CubeCLT，路径见 `commands.json`） |
| 调试/烧录 | OpenOCD 0.12.0 + ST-Link（SWD，200 kHz） |
| IDE | CLion（集成 STM32CubeMX） |
| 时钟 | HSE 12 MHz → PLL 168 MHz，APB1=42 MHz，APB2=84 MHz |
| CAN | CAN1，1 Mbps（Prescaler=3，BS1=11，BS2=2），引脚 PD0/PD1 |

### 1.1 关键配置文件

| 文件 | 作用 |
|------|------|
| `RC_2026_RS2.ioc` | **硬件配置唯一真相源**。CubeMX 图形配置，涵盖时钟、GPIO、CAN、UART、SPI、I2C、DMA、NVIC。 |
| `CMakeLists.txt`（根） | 用户级 CMake。定义 C11 标准、引入工具链、创建 `RC_2026_RS2` 可执行文件、列出用户源文件。 |
| `CMakePresets.json` | 定义 `Debug`/`Release`/`RelWithDebInfo` 预设，生成器为 Ninja，构建目录为 `build/${presetName}`。 |
| `cmake/gcc-arm-none-eabi.cmake` | ARM GCC 工具链文件。指定 Cortex-M4 + FPU（`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard`），链接脚本 `STM32F407XX_FLASH.ld`。 |
| `cmake/stm32cubemx/CMakeLists.txt` | CubeMX 生成的 CMake。定义 `stm32cubemx` 接口库和 `STM32_Drivers` 对象库，包含全部 HAL 源文件与启动汇编。 |
| `config/F4.cfg` | OpenOCD 配置：ST-Link、SWD、200 kHz、`reset_config none`（无 NRST 线）、目标 `stm32f4x.cfg`。 |

---

## 二、目录结构与模块划分

```
RC_2026_RS2/
├── AGENTS.md                 # 本文件（Agent 协作规范）
├── CLAUDE.md                 # Claude Code 工作指南
├── GEMINI.md                 # 项目任务列表与规划思路
├── CMakeLists.txt            # 根 CMake（用户可编辑）
├── CMakePresets.json         # CMake 预设
├── RC_2026_RS2.ioc           # STM32CubeMX 配置
├── STM32F407XX_FLASH.ld      # 链接器脚本
├── config/
│   └── F4.cfg                # OpenOCD 配置
├── Core/                     # CubeMX 生成代码（只读区外谨慎修改）
│   ├── Inc/                  # 头文件（main.h、can.h、usart.h、spi.h、i2c.h、dma.h、gpio.h）
│   └── Src/                  # 源文件（main.c、can.c、usart.c、spi.c、i2c.c、dma.c、gpio.c、stm32f4xx_it.c、stm32f4xx_hal_msp.c）
├── RC/                       # 用户应用代码（自建模块）
│   ├── inc/                  # 用户头文件
│   └── src/                  # 用户源文件
├── RS/                       # RoboStride 电机驱动库
│   ├── Robstride.h           # 电机类声明
│   └── Robstride01.cpp       # 电机类实现（MIT 模式 + 私有协议）
├── Drivers/                  # ST 官方驱动
│   ├── CMSIS/                # 内核头文件、设备头文件、DSP、启动文件
│   └── STM32F4xx_HAL_Driver/ # HAL 完整源码
├── cmake/                    # 工具链与 CubeMX 生成 CMake
├── docs/                     # 项目文档（待办、规划、日志、记忆、Agent 角色卡、电机手册、实现计划）
├── skills/                   # 可复用技能（构建/烧录/调试命令模板、TDD、系统性调试等）
├── scripts/                  # 自动化脚本（project_start_check.ps1 / .cmd）
├── build/Debug/              # 正式构建输出目录（ELF、map 等）
└── cmake-build-debug/        # CLion 构建目录（尽量保持一致）
```

### 2.1 各模块职责

#### `Core/` —— CubeMX 生成区
- **性质**：由 CubeMX 根据 `.ioc` 自动生成。自定义逻辑必须写在 `/* USER CODE BEGIN ... */` / `/* USER CODE END ... */` 保留区内。
- **`main.c`**：入口点。调用 `HAL_Init()` → `SystemClock_Config()`（168 MHz）→ `MX_GPIO_Init()` → `MX_DMA_Init()` → `MX_CAN1_Init()` → `MX_USART1_UART_Init()` → `MX_I2C3_Init()` → `MX_SPI1_Init()` → `MX_USART3_UART_Init()`。当前主循环为空。
- **`can.c`**：CAN1 初始化（1 Mbps）、过滤器配置、GPIO（PD0/PD1）。
- **`usart.c`**：USART1（调试，异步）、USART3（SBUS 接收）。
- **`stm32f4xx_it.c`**：中断服务程序。关键：
  - `CAN1_RX0_IRQHandler` → `HAL_CAN_IRQHandler` → `motor_ctrl_on_can_rx()`
  - `USART3_IRQHandler` → `AX_SBUS_IRQHandler()` → `HAL_UART_IRQHandler`
  - `DMA2_Stream7_IRQHandler` → USART1 TX DMA 完成

#### `RC/` —— 独立用户模块（应用层与驱动扩展）
- **`RC/inc/motor_ctrl.h`** / **`RC/src/motor_ctrl.cpp`**：多电机管理核心。支持最多 8 台电机（CAN ID 0x01~0x08），含初始化状态机、速度控制、急停、CAN RX 回调、通信超时诊断。
- **`RC/inc/motor_position.h`** / **`RC/src/motor_position.cpp`**：16-bit 编码器多圈解包。
- **`RC/inc/position_ctrl.h`** / **`RC/src/position_ctrl.cpp`**：位置控制逻辑。
- **`RC/inc/pid.h`** / **`RC/src/pid.c`**：PID 控制器实现。
- **`RC/inc/debug_uart.h`** / **`RC/src/debug_uart.c`**：非阻塞 DMA printf（USART1）。
- **`RC/inc/ax_sbus_c.h`** / **`RC/src/ax_sbus_c.c`**：SBUS 接收机协议解析。
- **`RC/inc/BMI088driver.h`** / **`BMI088Middleware.h`** / **`BMI088reg.h`** + 对应 `.c`：IMU 驱动。

#### `RS/` —— 电机协议库
- **`Robstride.h`** / **`Robstride01.cpp`**：
  - 定义 `RobStride_Motor` C++ 类。
  - 支持 MIT 模式（16-bit position + 12-bit speed/Kp/Kd/torque 位打包）与私有协议（参数读写）。
  - 通过 `HAL_CAN_AddTxMessage` 发送命令。
  - 关键参数索引：`0x7005` run mode、`0x7006` current、`0x700A` speed、`0x7018` current limit 等。

---

## 三、构建、烧录与调试命令

项目的统一命令入口维护在：
- `skills/clion-cubemx-stlink-stm32/references/commands.json`
- `skills/stlink-only-openocd-stm32/references/commands.json`

### 3.1 构建命令（CMake + Ninja）

```powershell
# 配置（生成 Ninja 构建文件到 build/Debug）
cmake --preset Debug

# 构建
cmake --build --preset Debug --target RC_2026_RS2 -j 12

# 清理并重建（clean build）
cmake --build --preset Debug --target RC_2026_RS2 --clean-first -j 12
```

**已知问题**：Windows + Ninja 下 `cmake --build --preset Debug --target RC_2026_RS2 -j 12` 有时会挂起不返回（已记录在 `docs/项目待办.md`）。当前 workaround 为手工单文件编译再链接。

### 3.2 烧录命令（OpenOCD + ST-Link）

以下路径以 `commands.json` 中记录的 STM32CubeCLT 安装路径为准（`D:/APP/STM32/stm32cubeclt/...`）。若你的环境不同，需同步更新 `commands.json` 与 CLion 配置。

```powershell
# 直接烧录（程序 + 校验 + 复位 + 退出）
openocd.exe -s "<openocd_scripts>" -f "config/F4.cfg" -c "program build/Debug/RC_2026_RS2.elf verify reset" -c shutdown

# 先擦除整片再烧录（解决某些 Flash 残留导致的行为异常）
openocd.exe -s "<openocd_scripts>" -f "config/F4.cfg" -c "init; reset halt; stm32f4x mass_erase 0; program build/Debug/RC_2026_RS2.elf verify reset" -c shutdown

# 仅连接检查
openocd.exe -s "<openocd_scripts>" -f "config/F4.cfg" -c "init; targets; shutdown"

# 复位并挂起
openocd.exe -s "<openocd_scripts>" -f "config/F4.cfg" -c "init; reset halt; shutdown"

# 复位并运行（不调试）
openocd.exe -s "<openocd_scripts>" -f "config/F4.cfg" -c "init; reset run; shutdown"
```

### 3.3 GDB 调试命令

```powershell
# 1. 启动 OpenOCD 调试服务器（保持运行，监听 GDB :3333）
openocd.exe -s "<openocd_scripts>" -f "config/F4.cfg" -c "init; reset init"

# 2. 在另一个终端启动 GDB 并 attach
arm-none-eabi-gdb.exe build/Debug/RC_2026_RS2.elf -ex "target extended-remote :3333" -ex "monitor reset halt" -ex "break main" -ex "continue"
```

### 3.4 构建/调试配置一致性检查清单

修改构建或调试相关配置后，必须检查以下项是否一致：
- target 名称：`RC_2026_RS2`
- ELF 输出路径：`build/Debug/RC_2026_RS2.elf`
- 构建目录：`build/Debug`
- OpenOCD 配置文件路径：`config/F4.cfg`
- 调试目标与工具链路径

---

## 四、启动检查与待办管理

### 4.1 每次进入项目必须执行

1. **阅读本文件**（`AGENTS.md`）。
2. **阅读 `GEMINI.md`**，了解当前规划与任务思路。
3. **检查 `docs/项目待办.md`**，结合实际代码、`.ioc`、构建状态判断任务完成情况。
4. 若 **`docs/superpowers/current_execution_lock.md`** 存在，必须阅读并视其为“当前阶段直接执行约束”。
5. **执行启动检查脚本**：`scripts/project_start_check.ps1` 或 `scripts/project_start_check.cmd`。
6. 检查 `project_start_check.ps1` 报告中的 `main.c calls MX_CAN_Init`；若为 `[ ]`，相关 CAN 初始化任务不得标记完成。

### 4.2 待办管理规则

- 项目待办统一维护在 **`docs/项目待办.md`**。
- 不允许将关键任务仅停留在对话中而不写入待办文件。
- 完成实际任务后，应检查并更新待办状态（`[x]` 表示完成，`[ ]` 表示未完成）。
- 新的阶段性目标、阻塞项、技术债和必要重构项，均应纳入待办管理。

---

## 五、STM32CubeMX 与 `.ioc` 同步规则

- **任何基础 MCU 或外设 I/O 配置的修改，都必须同步更新 `RC_2026_RS2.ioc`。**
- 当修改 GPIO、CAN、UART、SPI、I2C、定时器、DMA、中断、时钟树或引脚复用配置时，必须同时检查 `.ioc` 是否需要同步；若代码侧已改而 `.ioc` 未改，该任务不得视为完成。
- 当任务涉及外设配置、时钟配置、引脚配置或中断/DMA 映射时，默认以 `.ioc` 作为配置源头；代码层面的对应初始化应视为 `.ioc` 生成结果的展开，而不是独立配置来源。
- 如果本次无法直接修改 `.ioc`（例如当前环境只能改代码、不能打开 CubeMX 图形界面），必须在结果中明确指出“代码已改但 `.ioc` 仍需手动同步”的具体项，不允许默认忽略。
- `.ioc` 文件必须反映项目当前真实的硬件与外设配置状态。不允许留下“代码配置已经修改，但 `.ioc` 未同步”的状态。
- 若由于外部限制无法同步 `.ioc`，必须在任务结果中明确说明未同步的原因和风险。

---

## 六、工程修改位置规则

### 6.1 代码分层原则

- 优先保持工程结构清晰，避免将所有逻辑持续堆积在 `Core/Src` 与 `Core/Inc` 中。
- 修改时应优先保持模块边界清楚，例如区分底层驱动、控制逻辑、运动学、步态和应用层流程。
- 我们自己创建的用户库默认统一放在 **`RC/`** 下维护：头文件放 `RC/inc`，源文件放 `RC/src`；除非有明确例外，不再把新建库直接放在 `RS/`、`Core/Inc` 或 `Core/Src`。

### 6.2 CubeMX 生成区 vs USER CODE 区 vs 独立用户模块

修改外设相关代码时，必须明确自己写入的位置属于以下哪类，并按该类规则执行：

| 区域类型 | 允许内容 | 禁止内容 |
|----------|----------|----------|
| **CubeMX 生成区**（如 `Core/Src/can.c` 的非 USER CODE 区域） | 仅承接与当前 `.ioc` 对应的外设配置和生成结果 | 不随意塞入业务逻辑 |
| **USER CODE 区**（`/* USER CODE BEGIN ... */` / `/* USER CODE END ... */`） | 生成文件内的用户扩展逻辑、附加调用和安全补充 | 不要写大块独立模块逻辑，以免污染生成文件 |
| **独立用户模块**（`RC/` 下自建文件） | 较大块的驱动扩展、控制逻辑、协议处理与应用逻辑 | 不要把外设初始化配置代码挪到这里 |

- 由 CubeMX 负责生成的外设初始化、句柄定义、时钟使能、GPIO 复用、NVIC/DMA 绑定等内容，应保持在 CubeMX 对应生成位置和生成模式下维护。
- 基于外设的业务扩展、额外启动流程、应用层控制、回调后的用户逻辑，应优先写在 `USER CODE` 保留区或独立用户模块中。
- 当 CubeMX 打开某个外设后，若它会在固定文件和固定函数中生成代码，后续修改也必须遵循该位置约定；不能把本该属于外设生成区的配置代码随意挪到别的文件或别的函数里。
- 若必须触碰非 `USER CODE` 区域，必须先判断该改动在下次 CubeMX 重新生成后是否会被覆盖；若存在覆盖风险，应优先改为 `.ioc` 配置、迁移到保留区，或在结果中明确标注风险。
- 新增初始化调用、外设启动、回调注册或用户逻辑时，应优先挂接到 CubeMX 预留的用户代码块、独立模块或用户回调中，避免直接改写自动生成流程主体。

---

## 七、代码风格与可读性约束

### 7.1 总体原则

- 落地代码必须以“我后续能读懂、能维护、能继续改”为优先目标，不允许为了追求炫技、抽象或形式上的优雅而牺牲可读性。
- 代码应优先使用简单语法和简单逻辑去实现复杂事情；在不影响安全、正确性和后续扩展的前提下，优先选择更直接、更容易理解的实现。
- 默认禁止写逻辑和语法难度高的代码；如果能用更简单、更直白的写法表达同样意思，必须优先用简单写法。
- 能用更直接、更可读的写法解决时，不要为了减少几行代码而引入额外抽象；宁可少量重复，也不要为了复用把代码绕复杂。
- 如果存在“更工程化但更难懂”的写法，默认优先选择当前更适合我学习、调试和维护的版本。
- 提交的代码不仅要能工作，还要让我能通过阅读它学会这条链路是怎么跑起来的。

### 7.2 语言与语法约束

- 代码默认优先使用 **C 风格直接实现**；除非仓库现有模块或构建边界明确要求，否则不要主动引入复杂 C++ 写法。
- 如果必须写 C++，只允许使用基础、直白、易读的写法；不要引入模板元编程、复杂泛型封装、继承层级、虚函数分发、异常、RTTI、运算符重载、复杂 lambda、宏技巧或其他我当前难以维护的高级语法。
- 嵌入式控制链默认优先避免动态内存分配；能用静态对象、栈对象、固定容量数组或固定容量缓冲区解决时，不要引入 `new/delete`、不受控堆内存或复杂容器。
- **`1ms / 10ms / 20ms` 周期函数里默认禁止阻塞式操作、长时间打印、动态内存分配和不受控重试。**

### 7.3 函数与模块组织

- 函数应尽量短小、职责单一、输入输出清晰；能拆清楚就拆清楚，但不要为了“看起来模块化”拆成过度碎片化、来回跳转的小函数。
- 头文件只暴露必要的类型、宏和接口；模块内部辅助函数默认放 `.c` 文件并用 `static`。
- 控制流程优先使用直白写法，例如 `if/else`、`switch`、早返回；尽量避免多层嵌套，通常不应超过 `2~3` 层。
- 不要把关键状态变化藏在宏、隐式副作用、复杂回调链或难追踪的封装里；关键状态更新应显式可见。
- 状态机、控制链、安全分支必须写得一眼能看懂；变量名、函数名、结构体字段名必须直接体现用途，不要大量使用难懂缩写或只能靠上下文猜的名字。
- 变量名、函数名、结构体字段名应尽量短、直接、清楚；禁止为了“完整描述”而无节制拉长名字，也不要短到失去含义。
- 跨模块共享状态必须明确“谁拥有、谁写、谁读”；不要让多个模块偷偷写同一份关键状态。

### 7.4 常量、命名与单位

- **禁止在控制链里留下魔数**；阈值、比例系数、限幅、超时应使用带单位后缀的具名常量，并集中到配置区或模块顶部。
- 输出参数、原地修改参数命名要显式，例如 `out_`、`io_`；只读输入尽量使用 `const`。
- 对关键参数、状态量、阈值、反馈值、目标值，命名尽量带单位后缀，例如 `_ms`、`_rad`、`_m`、`_rpm`、`_tick`。
- 对局部变量也要补中文注释；注释应优先说明该变量在当前函数里的角色，避免读者只看到名字还要反复猜。
- 变量设置和初始化应尽量简洁明了；能一眼看懂的初始化写法优先，不要把简单赋值包进难懂表达式。
- 腿编号、电机编号、关节顺序、数组下标含义不要裸写；优先用枚举、常量或清晰注释固定映射关系。

### 7.5 注释规范

- **注释默认使用中文。**
- 关键公共结构体、枚举、控制链函数、状态机、安全逻辑、协议与硬件约束必须补中文注释；明显自解释的简单小函数不强制写模板化注释。
- 关键全局变量、静态变量、局部变量都应补中文注释；至少要让读者知道“这个变量是干什么的”。
- 注释重点解释“为什么这样做、约束是什么、风险是什么”，不要把注释写成对代码逐行翻译。
- 明显自解释的简单赋值、简单判断、简单转发代码不要堆砌翻译式注释，重点注释关键流程、状态切换、硬件约束、安全逻辑和设计原因。
- 如果是关键函数，注释中尽量说明：
  1. 这是干什么的
  2. 输入是什么
  3. 输出是什么
  4. 单位是什么
  5. 它在整条控制链里的位置和作用
  6. 何时调用
  7. 由谁调用
  8. 调用周期，例如 `1ms / 10ms / 20ms`
  9. 调用前必须满足什么条件
  10. 调用后会更新哪些状态
- 对安全逻辑、限幅、失效保护、异常处理、状态切换条件，必须写中文注释说明“为什么这样判”和“如果不这样做会有什么风险”。
- 对协议字段、硬件约束、坐标系、方向约定、镜像规则、关节顺序、数组下标含义，必须写清楚，不允许把这些关键约定只留在实现者脑子里。
- 如果某个函数会修改全局状态、静态状态或统一状态层，注释里必须明确说明副作用，避免调用者误以为它只是纯计算。
- 如果某段实现因为性能、外设限制、协议格式、CubeMX 约束或硬件原因而必须写得相对特殊，必须补中文注释说明原因。

---

## 八、测试策略与验证方法

本项目**没有现成的单元测试框架**。验证依赖以下手段：

### 8.1 构建验证
- 任何代码修改后，必须能通过 `cmake --build --preset Debug --target RC_2026_RS2 -j 12` 编译成功（无 error、无 critical warning）。
- 若标准构建命令挂起，可退而求其次使用手工分步编译链接，但必须在汇报中说明。

### 8.2 硬件在环验证
- **单电机速度测试**：正转 → 停 → 反转 → 停，观察 CAN 反馈与电机实际转动。
- **CAN 通信诊断**：通过 `g_can_tx_status`、`g_can_error_flags`、`g_can_tx_stalled`、`g_motor_last_rx_tick` 等全局诊断变量判断通信健康度。
- **SBUS 输入验证**：连接遥控器，观察 `AX_SBUS_IRQHandler` 解析出的通道值。
- **IMU 数据验证**：读取 BMI088 加速度、陀螺仪数据，确认 SPI 通信与数据合理性。

### 8.3 诊断输出手段
- **`debug_uart_printf()`**：非阻塞 DMA 串口打印，用于运行时日志。注意周期函数内不要大量打印。
- **全局诊断变量**：`motor_ctrl.h` 中暴露的 `g_can_tx_status`、`g_can_error_flags`、`g_can_tx_stalled`、`g_motor_states[]`、`g_emergency_stop` 等。
- **电机通信健康检查**：`motor_ctrl_is_comm_ok()` 按电机检查是否超时未收到反馈。

### 8.4 启动检查脚本
- 执行 `scripts/project_start_check.ps1`（或 `.cmd`），确认项目基础状态正常。

---

## 九、安全与稳定性规则

- 任何电机、执行器或运动控制相关修改，都应优先考虑使能、失能、限位、异常处理和急停逻辑。
- 在底层通信和单关节控制未稳定前，不应盲目推进高层步态或复杂动作开发。
- 对会影响硬件安全、执行器安全或整机稳定性的修改，应明确说明风险点。
- 以后凡是涉及 `RS02` 模式切换的代码，必须优先遵守这一硬约束：**先让电机处于失能状态，再设置模式；模式设置完成后，再使能电机。** 不允许默认边使能边切模式，也不允许把“刚发失能帧”视为“已经稳定失能”而立刻切模式。
- 以后凡是编写 `RS02` 判据、状态机、模式使用流程和协议字段解释时，必须同时以 `docs/motor_manual/RS02使用说明书260112.pdf` 和 `RS/Robstride.h`、`RS/Robstride01.cpp` 的实际实现为依据；手册约束与库实际实现有差异时，必须明确指出差异，不允许只凭记忆或只看其中一方就写代码。
- 以后凡是编写多电机控制、模式切换、参数查询或 bring-up 代码时，必须显式考虑 STM32 `bxCAN` 发送邮箱只有 `3` 个这一事实；要控制 CAN 发送调度，避免同一周期内无节制堆帧，并且关键状态机不得在发送失败时继续推进。
- 电机控制相关代码必须考虑：
  - 通信超时保护（`EMERGENCY_STOP_COMM_TIMEOUT`）
  - 电流/速度限幅（禁止无限制直接下发目标值）
  - 急停后需手动复位（`requires_reset` 标志）
  - 初始化未完成前禁止发送运动指令

---

## 十、Agent 协作角色分工

当前项目固定协作角色包括：

| 角色 | 职责范围 |
|------|----------|
| **Descartes** | 负责 `docs/motor_manual/`、`RS/` 与电机协议/参数/反馈格式分析。默认只做分析，不直接改代码。 |
| **Socrates** | 负责 STM32 底层固件接线、`Core/`、`Drivers/`、`cmake/stm32cubemx/`、`.ioc` 与 CubeMX 边界内修改。 |
| **Maxwell** | 负责关节控制接口、MIT/私有协议使用策略、单关节闭环、FK/IK、VMC、步态与姿态控制相关逻辑。 |
| **Planck** | 负责 CLion/CMake/OpenOCD/ST-Link、构建链路、烧录链路、调试配置与故障定位。 |
| **Mencius** | 负责代码审查、需求符合性检查、隐藏风险识别、CubeMX 覆盖风险和未来技术债预警。完成审查后，若问题边界清晰、修改范围明确且可在其职责范围内直接修复，则可以直接修改代码并完成修复；若涉及较大范围权衡、跨模块冲突或潜在高风险，再反馈主线程统筹处理。 |
| **Zeno** | 负责项目日志、阶段快照、回退锚点、提交/标签/恢复分支建议与回退定位辅助。除维护“可回退到哪个阶段/提交/锚点”的清晰记录外，在用户明确提出回退目标后，可以协助主线程实际执行项目回退；回退前必须先做保护性备份，并优先采用可恢复方案。 |

后续需要并行推进任务时，应优先按以上分工调用对应角色，避免重复分析或职责污染。

---

## 十一、自动化任务备份规则

- 任何针对本项目执行的自动化任务，在正式开始前都必须先执行备份，备份完成后才能继续任务主体。
- 若自动化任务会修改代码、配置、`.ioc`、脚本、构建文件或规则文件，必须优先采用可回退的备份方式。
- 备份优先级默认如下：
  - 优先使用 Git 本地提交、标签或可定位快照作为第一层保护。
  - 如任务风险较高、涉及批量修改或跨目录改动，应补充项目目录时间戳备份或关键文件副本作为第二层保护。
- 若由于环境限制无法完成备份，则该自动化任务不得视为可以直接执行，必须先明确说明风险。

---

## 十二、结果汇报规则

在本项目中完成任务后，应尽量说明：

1. **本轮改了什么**
2. **为什么这样改**
3. **改动落在 `CubeMX 生成区 / USER CODE 区 / 独立用户模块` 的哪一类**
4. **是否涉及 `.ioc`，同步情况如何**
5. **本轮执行了哪些验收或验证命令，结果如何**
6. **还剩什么风险、阻塞或下一步**

如果本次工作影响项目阶段进度，应同步反映到 `docs/项目待办.md`。

---

## 十三、外设问题排查规则

- 当任一外设在调试、联调或验收过程中出现异常时，排查时必须先检查该外设对应的基础配置文件，而不能直接跳到业务代码层做结论。
- 这里的“基础配置文件”至少包括：对应的 `.ioc`、`Core/Inc` 与 `Core/Src` 下该外设的初始化文件、相关中断/DMA/时钟/GPIO 配置文件，以及与该外设直接相关的启动检查脚本或构建/调试配置。
- 若外设问题尚未完成基础配置层排查，不得直接判定为控制逻辑、算法逻辑或上层状态机问题，也不得贸然重写主流程代码。
- 当排查结论来自“基础配置层”而不是“业务逻辑层”时，结果汇报中必须明确说明是哪个配置文件、哪一项配置、如何影响当前现象。

---

## 十四、长期目标约束

- 本项目的长期目标是参加 **Robocon 仿生足式机器人挑战赛**。
- 项目最终需要围绕 `STM32F407 + RoboStride02 关节模组` 逐步实现以下能力：
  - 行走
  - 转弯
  - 原地转弯
  - 小跑
  - 跳跃
  - 路径规划
  - 比赛动作联调与稳定执行
- 所有阶段性开发工作应尽量服务于这一长期目标，而不是脱离整机目标进行零散堆砌。

---

## 十五、当前状态与已知阻塞（截至最近更新）

### 15.1 已就绪的基础设施
- [x] CAN1、USART1、USART3、SPI1、I2C3、DMA 初始化并编译通过
- [x] `RS/Robstride01.cpp` 提供完整的 MIT + 私有协议电机驱动
- [x] `RC/src/motor_ctrl.cpp` 支持最多 8 台电机，含初始化状态机、速度控制、急停、CAN RX 回调
- [x] 非阻塞 DMA printf（USART1）就绪
- [x] SBUS 输入 ISR 已接入 `AX_SBUS_IRQHandler()`
- [x] CLion/CMake/OpenOCD 构建链路已统一

### 15.2 活跃阻塞项（来自 `docs/项目待办.md`）
- [ ] **CAN TX mailbox 挂起**：运行约 8s 后出现 `g_can_tx_stalled=1`，触发安全停机（“电机不转”问题）。
- [ ] **Windows + Ninja 构建挂起**：`cmake --build --preset Debug --target RC_2026_RS2 -j 12` 有时不返回。
- [ ] **电机反馈解析与统一状态结构**尚未完全闭环。
- [ ] **1ms 控制节拍或调度器**尚未建立。
- [ ] **位置控制、运动学、步态**均为未来工作。
- [ ] **应用层主循环为空**：`main.c` 初始化后进入空转，等待新的应用层接入。

---

<!-- EOF -->
