# STM32G431 SguanFOC CubeMX 配置指南

## 1. 目的与适用范围

本文用于从零创建 STM32G431CBU6 裸机电机控制工程的 CubeMX 配置。新工程以 SguanFOC 为唯一电机控制核心，不保留 ODrive、FreeRTOS、CANopen、USB、Bootloader、Hall、NVM 或其他旧工程兼容路径。

硬件依据：

- `docs/hardware/STM32G4开发板原理图.pdf`
- MCU：STM32G431CBU6，UFQFPN48
- 三相功率级：FD6288T + BSC0702LS
- 三路 5 mΩ 低侧电流采样及片内 OPAMP
- KTH7824 SPI 绝对值编码器

旧 `.ioc` 不应截断成空文件，因为空文件不是有效的 CubeMX 工程。正确流程是删除旧 `STM32G4_GPIO.ioc`，在 CubeMX 中重新选择 MCU，并保存为 `SguanFOC_G431.ioc`。旧文件已由 Git 保留，可在需要时恢复用于核对引脚。

### 1.1 先理解“外设”是什么

STM32 内部除了 CPU 核心，还有很多独立工作的硬件模块，这些模块统称为外设。例如：

- GPIO 控制引脚是输入还是输出。
- TIM1 自动产生 PWM 波形。
- ADC 把模拟电压转换成数字。
- OPAMP 放大很小的电流采样电压。
- COMP 比较电压是否超过安全阈值。
- DAC 产生 COMP 使用的阈值电压。
- SPI 与绝对值编码器交换同步数据。
- USART 与上位机交换异步串口数据。
- DMA 在外设和内存之间搬运数据，避免 CPU 逐字节处理。
- NVIC 决定哪个硬件事件可以打断当前代码，以及谁先执行。

外设通常包含若干寄存器。CubeMX 的作用是把图形界面中的选择转换成初始化代码，HAL 再通过这些寄存器配置硬件。CubeMX 只负责“把硬件配置成某种模式”，不会自动完成安全启动、故障锁存、电流校准或 FOC 控制逻辑。

### 1.2 五种常见执行方式

初学者需要区分以下概念：

| 方式 | CPU 做什么 | 适用场景 |
| --- | --- | --- |
| 轮询 Polling | 反复读取标志，等待外设完成 | 很短、固定时间且必须立刻得到结果的操作 |
| 中断 Interrupt | 外设完成后暂停当前代码，进入 ISR | 有明确完成事件且需要及时处理 |
| DMA | 外设直接和内存传输，完成后可产生中断 | 连续或批量数据传输 |
| 硬件触发 | 一个外设直接触发另一个外设 | PWM 与 ADC 这类高精度同步 |
| 主循环 Superloop | CPU 在 `while (1)` 中处理非实时工作 | 命令解析、状态上报和低频诊断 |

DMA 不是必然比轮询快。DMA 的价值通常是减少 CPU 搬运大量数据，而不是减少一个 16 bit 寄存器访问。高速控制链路优先考虑确定性、截止时间和同步关系。

### 1.3 本项目的数据流

```text
TIM1 产生三相互补 PWM
  |
  +-> CH4 在安静窗口产生 TRGO2
        |
        +-> ADC1/ADC2 同时采样三相电流
              |
              +-> ADC1 JEOS 中断运行 20 kHz 电流环
                    |
KTH7824 --SPI3------+-> SguanFOC -> CCR1/2/3 预装载

TIM6 5 kHz -> ADC2 Regular -> DMA -> 母线电压缓冲区

USART3 RX/TX <-> DMA <-> 主循环命令与诊断

OPAMP3 -> COMP1 与 DAC3 阈值比较 -> TIM1 Break -> 硬件关闭 MOE
```

这条链路中，TIM1 是主要时间基准。ADC 不使用软件定时启动，因为软件调用会引入不可预测的延迟和抖动。

## 2. 创建新工程

1. 打开 STM32CubeMX，选择 `New Project -> MCU Selector`。
2. 搜索并选择 `STM32G431CBU6`。
3. 确认封装为 `UFQFPN48`。
4. 将工程保存为 `SguanFOC_G431.ioc`。
5. 启用 `System Core -> SYS -> Debug -> Serial Wire`。
6. HAL Tick 使用 SysTick，NVIC 优先级设为最低的 `15`。
7. 不启用 FreeRTOS、USB、FDCAN、CANopen、Bootloader、Hall、FMAC 和 CORDIC。
8. 完成所有功能引脚分配后，将其余空闲引脚设置为 `Analog / No Pull`。

首版只配置当前确定需要的外设。CORDIC、FMAC 和 SPI DMA 必须在建立性能基线并证明收益后再加入。

### 2.1 先认识 CubeMX 的配置页面

选中一个外设后，CubeMX 下方通常出现几类页面：

- `Parameter Settings`：设置计数周期、分辨率、通信格式等外设内部参数。
- `GPIO Settings`：检查这个外设占用了哪些引脚，以及引脚速度、上下拉和用户标签。
- `DMA Settings`：增加外设的 DMA 请求，并设置方向、Circular/Normal、数据宽度和优先级。
- `NVIC Settings`：选择是否让该外设产生 CPU 中断，以及中断优先级。
- `User Constants`：可给生成代码使用常量，但本项目的安全阈值和实测校准值不在这里写死。

左侧出现黄色警告通常表示配置尚不完整，红色冲突表示引脚或外设组合不可用。不能通过随意换脚消除冲突；先回到第 4 章原理图引脚表，确认板上实际连线允许修改。每配置完一个外设，都回到芯片 Pinout 视图确认没有把已有功能挤到另一根未连接引脚。

## 3. 时钟配置

首版使用 HSI16，不依赖原理图中尚未确认型号和频率的外部晶振。

### 3.1 RCC 和系统时钟是什么

RCC 是 Reset and Clock Control，即复位与时钟控制模块。CPU 和每个外设都需要时钟才能工作。时钟频率决定：

- CPU 每秒能执行多少指令。
- TIM1 每个计数代表多长时间。
- ADC 转换需要多少实际时间。
- SPI 和 USART 能产生多高的数据速率。

HSI16 是 MCU 内部约 16 MHz 的振荡器。PLL 可以把输入频率先分频、再倍频、最后再次分频，得到目标系统时钟：

```text
PLL 输入     = 16 MHz / PLLM 4 = 4 MHz
PLL VCO      = 4 MHz * PLLN 85 = 340 MHz
PLL R 输出   = 340 MHz / PLLR 2 = 170 MHz
```

使用内部时钟的好处是首次启动不依赖外部晶振型号、焊接和负载电容。代价是绝对频率精度通常不如合适的晶振，但对首版 FOC、SWD 和普通串口调试足够。

| 项目 | 配置值 |
| --- | --- |
| System Clock Source | PLLCLK |
| PLL Source | HSI16 |
| PLLM | `/4` |
| PLLN | `85` |
| PLLR | `/2` |
| SYSCLK | `170 MHz` |
| AHB Prescaler | `/1` |
| APB1 Prescaler | `/1` |
| APB2 Prescaler | `/1` |
| ADC12 Clock Source | System Clock |
| ADC Clock Prescaler | `/4`，得到 42.5 MHz |

CubeMX 应自动配置电压调节器 Boost Range 和 Flash Wait State。生成代码后必须确认：

- `SystemCoreClock == 170000000`。
- AHB、APB1、APB2 和 TIM1 时钟均为 170 MHz。
- ADC1/ADC2 内核时钟为 42.5 MHz。

### 3.2 为什么不能随意修改时钟

本文中的 PWM 周期、死区、ADC 采样时间、SPI 时钟和 TIM6 频率都以 170 MHz 为基础。只改时钟而不重新计算这些参数，会导致：

- PWM 不再是 20 kHz。
- SguanFOC 中的 `50 us` 离散周期与真实时间不一致。
- PI、PLL 和滤波器系数失效。
- 死区过短造成上下 MOSFET 直通，或过长造成电压失真。
- 串口波特率和 SPI 时钟错误。

### 3.3 时钟验证方法

最简单的软件检查是调试器观察 `SystemCoreClock`。更可靠的方法是临时使用 MCO 输出某个已知分频时钟，或用 DWT 周期计数器测量固定时间间隔。验证完成后移除临时 MCO，避免占用引脚。

## 4. 引脚分配

### 4.1 GPIO 和复用功能

一个 MCU 引脚通常可以承担多种功能。例如 PA8 可以是普通 GPIO，也可以连接到 TIM1_CH1。引脚被配置成定时器、SPI 或串口功能时，称为 Alternate Function，即复用功能。

常见 GPIO 模式：

- Input：CPU 读取外部高低电平。
- Output Push-Pull：CPU 主动输出高电平或低电平。
- Alternate Function：由 TIM、SPI、USART 等外设接管引脚。
- Analog：关闭数字输入输出缓冲，适合 ADC/OPAMP 或未使用引脚。

`Pull-Up` 和 `Pull-Down` 是 MCU 内部较弱的上拉、下拉电阻。原理图已经存在外部偏置电阻时，通常选择 `No Pull`，避免改变外部电路工作点。

GPIO 的 Low/Medium/High/Very High Speed 指输出边沿速度，不是代码运行速度。边沿越快，信号上升时间越短，但 EMI、串扰和过冲通常越严重，应选择满足时序的最低速度。

| 引脚 | CubeMX 功能 | 板级用途 |
| --- | --- | --- |
| PA0 | ADC2_IN1 | 母线电压采样 |
| PA1 | OPAMP1_VINP | U 相电流正输入 |
| PA2 | OPAMP1_VOUT / ADC1_IN3 | U 相放大输出 |
| PA3 | OPAMP1_VINM | U 相电流负输入 |
| PA5 | OPAMP2_VINM | V 相电流负输入 |
| PA6 | OPAMP2_VOUT / ADC2_IN3 | V 相放大输出 |
| PA7 | OPAMP2_VINP | V 相电流正输入 |
| PA8 | TIM1_CH1 | U 相高侧 PWM |
| PA9 | TIM1_CH2 | V 相高侧 PWM |
| PA10 | TIM1_CH3 | W 相高侧 PWM |
| PA13 | SYS_SWDIO | SWD 调试 |
| PA14 | SYS_SWCLK | SWD 调试 |
| PB0 | OPAMP3_VINP | W 相电流正输入 |
| PB1 | OPAMP3_VOUT / ADC1_IN12 / COMP1_INP | W 相放大输出及硬件过流 |
| PB2 | OPAMP3_VINM | W 相电流负输入 |
| PB3 | SPI3_SCK | KTH7824 时钟 |
| PB4 | SPI3_MISO | KTH7824 数据输入 |
| PB5 | SPI3_MOSI | KTH7824 数据输出 |
| PB9 | GPIO Output | KTH7824 NSS，初始为 High |
| PB10 | USART3_TX | 调试串口发送 |
| PB11 | USART3_RX | 调试串口接收 |
| PB13 | TIM1_CH1N | U 相低侧 PWM |
| PB14 | TIM1_CH2N | V 相低侧 PWM |
| PB15 | TIM1_CH3N | W 相低侧 PWM |
| PC4 | GPIO Output | LED2，初始关闭 |
| PC6 | GPIO Output | LED1，初始关闭 |
| PC10 | GPIO Input | Button1，首版不启用 EXTI |
| PC11 | GPIO Input | Button2，首版不启用 EXTI |
| PC13 | GPIO Input | Button3，首版不启用 EXTI |

PB6、PB7、PB8 的 Hall 功能首版不启用，配置为模拟输入。PB8 同时是 BOOT0，且原理图上的 Hall 网络可能影响其上电电平。首次下载前必须通过 STM32CubeProgrammer 核对 Option Bytes，确保 MCU 固定从主 Flash 启动，不依赖 PB8 电平。具体选项值应以 STM32G431 数据手册和参考手册为准，不凭旧工程猜测。

PA11、PA12 首版不配置 USB 或 FDCAN，保持模拟输入。

### 4.2 上电默认状态为什么重要

MCU 复位期间，多数引脚不是已经配置好的 PWM，而是高阻输入。FD6288T 是否能保证 HIN/LIN 在 MCU 复位期间为低电平，需要通过数据手册和实测确认。软件只能控制初始化完成后的状态，不能弥补复位期间缺失的硬件下拉。

PB9 是编码器片选 NSS。NSS 为低时表示选中编码器，因此 PB9 必须先写入 High，再把引脚切换为输出，避免初始化瞬间产生一个错误的低脉冲。

### 4.3 GPIO 验证方法

首次测试只初始化 GPIO，不启动 PWM：

1. 测量 PA8/PA9/PA10、PB13/PB14/PB15 在上电和复位期间的电平。
2. 控制 PC4、PC6 LED，确认引脚映射和有效电平。
3. 读取三个按键，确认外部电阻已经提供稳定默认电平。
4. 用调试器复位和断点暂停，确认功率驱动输入不会变成危险状态。

## 5. TIM1 和三相 PWM

CubeMX 操作入口：在 `Timers -> TIM1` 将 Clock Source 设为 Internal Clock，依次启用 CH1/CH1N、CH2/CH2N、CH3/CH3N，并把 CH4 配成不输出到引脚的内部比较通道；随后在 `Parameter Settings`、`Break and Dead Time`、`Master/Slave` 页面填写本章表格。不同 CubeMX 版本页签名称可能略有差异，最终以生成寄存器配置核对。

### 5.1 定时器和 PWM 到底是什么

定时器可以理解为一个由硬件时钟驱动的自动计数器。TIM1 每收到一个定时器时钟就把计数值 `CNT` 改变一次；当 `CNT` 与比较寄存器 `CCR` 的值相遇时，定时器硬件改变输出状态，由此形成 PWM。CPU 只需在每个控制周期写入新的 `CCR1/CCR2/CCR3`，不需要自己逐微秒翻转六个引脚。

PWM 用固定周期内“高电平持续多久”表达电压指令。占空比越大，平均输出电压越高。FOC 算出的三相电压最终会被换算成三个 CCR 值：

```text
占空比约等于 CCR / (ARR + 1)
50% 占空比约为 2125 / 4250
```

实际功率级不能只输出三路 PWM。每一相的半桥都有上管和下管，因此 TIM1 同时产生 `CHx` 和互补的 `CHxN`。两者切换时必须插入死区，防止同一桥臂上下 MOSFET 短时间同时导通。

### 5.2 计数方式和三个关键参数

- `PSC`，Prescaler，预分频器：先把输入时钟分频。`PSC=0` 表示除以 `0+1`，因此计数时钟仍为 170 MHz。
- `ARR`，Auto-Reload Register：规定计数边界。`ARR=4249` 表示计数范围包含 0 至 4249，共 4250 个计数。
- `RCR`，Repetition Counter：规定经过多少个计数边界才产生一次更新事件。高级定时器的中心对齐模式在上、下计数边界都可能产生更新机会，`RCR=1` 用于把参数装载和控制节拍整理为每个完整 PWM 周期一次。必须在目标板上用更新事件或 ADC 触发波形确认实际频率为 20 kHz。

边沿对齐 PWM 从 0 单向数到 ARR；中心对齐 PWM 则从 0 数到 ARR，再从 ARR 数回 0。中心对齐的开关边沿关于周期中心对称，通常更适合三相逆变器，也更容易在远离开关边沿的位置安排电流采样。因为一次完整周期包含向上和向下两段，所以频率公式中有系数 2。

在 `Timers -> TIM1` 中配置：

| 项目 | 配置值 |
| --- | --- |
| Clock Source | Internal Clock |
| Prescaler | `0` |
| Counter Mode | Center Aligned Mode 3 |
| Counter Period | `4249` |
| Repetition Counter | `1` |
| Auto-Reload Preload | Enable |
| CH1/CH2/CH3 | PWM Generation CHx CHxN |
| CH1/CH2/CH3 PWM Mode | PWM1 |
| CH1/CH2/CH3 Initial Pulse | `2125` |
| CH4 | PWM Generation No Output |
| CH4 PWM Mode | PWM2 |
| CH4 Initial Pulse | `4000`，暂定采样位置 |
| Master Trigger Output 2 | OC4REF |

该配置的中心对齐 PWM 频率为：

```text
170 MHz / (2 * (4249 + 1)) = 20 kHz
```

20 kHz 对应 `50 us` 控制周期，与 SguanFOC 的初始目标周期一致。

### 5.3 CCR、预装载和占空比更新

`CCR1/CCR2/CCR3` 分别控制 U、V、W 三相的比较位置。启用 CCR Preload 后，CPU 写入的是影子值，新值只在定时器更新事件统一生效。这样三相占空比在同一个周期边界一起改变，不会出现 U 相已经使用新值而 V、W 相仍使用旧值的半周期混合状态。

Auto-Reload Preload 对 ARR 起相同作用。首版运行时不需要改变 PWM 频率，但仍启用它，避免调试期间修改 ARR 立即截断当前周期。

写入 CCR 前必须把 SguanFOC 输出限制在经过验证的最小、最大占空比内。这个限制不是“防止数组越界”那么简单，而是要为死区、驱动器传播延迟、ADC 采样窗口和自举供电留下时间。最终上下限是台架实测参数，当前标记为 `TBD`，不得直接使用理论上的 0% 和 100%。

### 5.4 互补输出、MOE 和安全状态

TIM1 是高级定时器，比普通定时器多一个总输出开关 `MOE`，即 Main Output Enable。即使计数器和 CCR 已经运行，只要 MOE 为 0，六路功率 PWM 就不能正常输出。可以把它理解为所有 PWM 输出前面的最后一道硬件闸门。

- 启动计数器不等于允许功率输出。
- Break 事件会由硬件清除 MOE。
- `Automatic Output=Disable` 表示故障消失后 MOE 不会自行恢复。
- 软件只有在所有检查通过并收到明确 Arm 命令后才能设置 MOE。

Idle State、OSSI 和 OSSR 决定 MOE 关闭、定时器停止或进入空闲状态时引脚是什么电平。这里要求六路为确定的 Low，但仍须结合 FD6288T 输入极性用示波器验证。“MCU 引脚为 Low”只有在驱动芯片把 Low 定义为关断时才真正安全。

PWM 输出安全配置：

- CH1、CH2、CH3 及互补通道均启用 CCR Preload。
- CHx 和 CHxN 的 Idle State 均为 Reset/Low。
- OSSI 和 OSSR 设为 Enable，使 MOE 关闭时输出保持在定义的安全电平。
- Automatic Output 设为 Disable，硬件故障后不自动恢复 PWM。
- Break 设为 Enable、Active High。
- Break Source 首版使用 COMP1。
- Break Filter 暂设为 `2`。
- Break2 暂不启用。

死区首轮只用于低压、无电机的示波器验证：

- Clock Division：DIV2。
- Dead Time：`120`。
- 理论死区约 1.41 us，最终值必须根据 FD6288T HO/LO 和 MOSFET 栅极波形测量确定。

不得为了降低失真而在没有示波器证据时缩短死区。

Dead Time 寄存器不是在所有数值范围内都按同一比例变化。本配置的 `120` 位于线性编码区，结合 `Clock Division=DIV2`，理论值约为：

```text
tDTS = 2 / 170 MHz = 11.76 ns
Dead Time = 120 * 11.76 ns = 1.41 us
```

这里的 1.41 us 只是 MCU 两路数字输出之间的间隔。真正需要观察的是驱动器 HO/LO 和 MOSFET 栅极或开关节点，因为驱动传播延迟、栅极电阻和 MOSFET 关断速度都会改变有效死区。

### 5.5 CH4 为什么不接引脚

CH4 被配置为 `PWM Generation No Output`，它不是第四相 PWM，而是定时器内部的“采样闹钟”。CH4 的比较值决定一个周期中的采样时刻，`OC4REF` 再通过 `TRGO2` 直接启动 ADC1/ADC2 注入转换。整个过程不经过 CPU，因此每次采样相对于 PWM 的位置固定，抖动远小于软件启动 ADC。

CH4 使用 PWM2，是为了选择 OC4REF 所需的有效边沿。中心对齐计数会两次经过 CCR4，但 OC4REF 的上升沿和下降沿不同；ADC 只配置 Rising Edge，从而目标是每个完整 PWM 周期触发一次。`CCR4=4000` 只是首轮位置，必须实际确认：

1. 每 50 us 恰好只有一次 ADC 控制中断。
2. 采样点远离三相 MOSFET 的切换边沿和死区。
3. 从最近一次开关动作到采样时刻之间，OPAMP 已经稳定。
4. 极端占空比下仍有可用的低侧电流采样窗口。

若以上任一条件不成立，应重新计算 CCR4 或改变采样策略，而不是用软件延时补偿。

### 5.6 Break 如何关断 PWM

Break 是 TIM1 的紧急硬件输入。COMP1 检测到过流后，信号在片内直接到达 TIM1，硬件清除 MOE，不需要等待 CPU 进入中断。Break Filter 可以过滤极短毛刺，但滤波也会增加关断延迟；当前值 `2` 必须通过噪声和故障注入测量确认，不能为了消除误触发不断加大。

### 5.7 TIM1 的验证方法和常见错误

首次验证不接电机，使用低压、限流电源，并同时观察同一桥臂的高低侧驱动波形：

1. 测得完整周期为 50 us，即 20 kHz。
2. `CCR=2125` 时确认约 50% 占空比。
3. 放大上下管交接处，测量两方向死区且确认绝无重叠导通。
4. 同时改变三个 CCR，确认都在同一周期边界更新。
5. 触发 COMP1，确认不依赖断点处的 CPU，六路 PWM 立即进入定义的安全状态。
6. 保持故障有效，尝试软件 Arm，确认 MOE 仍不能被重新开启。

常见错误包括把 `PSC=0` 误认为定时器不工作、忘记中心对齐公式中的 2、只启动 CHx 而没有启动 CHxN、启动通道后忘记 MOE、未启用 Preload 导致周期中途改变占空比，以及把逻辑分析仪看到的 MCU 波形误当成 MOSFET 已经安全切换。

## 6. OPAMP 配置

CubeMX 操作入口：在 `Analog` 中分别打开 OPAMP1、OPAMP2、OPAMP3，选择 Standalone 功能后回到 Pinout，确认输入和输出仍严格落在第 4 章规定的 PA1/PA2/PA3、PA5/PA6/PA7、PB0/PB1/PB2。若 CubeMX 自动换到其他 IO，说明选择项错误，不要接受自动换脚。

### 6.1 为什么需要 OPAMP

每相低侧串有一个 5 mΩ 分流电阻。电流流过电阻会产生电压：

```text
分流电压 = 相电流 * 0.005 Ω
例如 10 A 只产生 50 mV
```

几十毫伏只占 ADC 量程的一小部分，直接测量会浪费分辨率，因此板上的电阻网络和 STM32G4 片内 OPAMP 把它放大约 7.333 倍。电流可以正向或反向，而单电源 ADC 不能测负电压，所以模拟前端还把零电流抬到约 1.65 V。零电流不是 ADC 的 0，而应在满量程中间附近。

理论关系为：

```text
OPAMP输出 = 零电流偏置 + 相电流 * 0.005 Ω * 7.333
电流灵敏度约为 36.67 mV/A
12位ADC、VDDA=3.3V时，理论分辨率约为 0.02198 A/count
相电流 = (ADC原始值 - 实测零点count) * 实测A/count
```

这些只是原理图标称值。电阻误差、VDDA、OPAMP 偏置和 PCB 压降都会改变零点和比例，三个相必须分别标定，不能共用一个固定零点。

### 6.2 CubeMX 每个选项的含义

OPAMP1、OPAMP2、OPAMP3 均配置为：

- Mode：Standalone Mode。
- Power Mode：Normal Speed。
- Inverting/Non-Inverting Input：按引脚表选择 IO0。
- Timer Controlled Mux：Disable。
- User Trimming：Factory Trimming。

运行时必须先分别执行 OPAMP Self Calibration，全部成功后才允许启动三路 OPAMP。是否切换 High Speed 模式由电流采样阶跃响应和噪声测量决定。

- `Standalone Mode`：OPAMP 使用外部引脚和板上反馈电阻工作，不使用片内 PGA 固定增益。
- `Power Mode=Normal Speed`：在功耗、带宽和噪声之间取初始平衡。High Speed 可能更快，但功耗和噪声也可能增加，不能仅因为控制频率高就直接启用。
- `VINP/VINM`：分别是同相和反相输入，必须严格按原理图选对应 IO。选反会让电流方向错误，选错通道则可能读到悬空电压。
- `Timer Controlled Mux=Disable`：不让定时器在两组模拟输入之间自动切换，本项目每个 OPAMP 固定服务一相。
- `Factory Trimming`：使用芯片出厂修调值。Self Calibration 会在启动时进一步校正本芯片当前条件下的失调。

### 6.3 自校准、饱和与噪声

自校准时功率 PWM 必须关闭，模拟电源和参考电压应已经稳定。校准完成不代表电流测量已经标定；它只校正 OPAMP 自身的一部分偏差，之后仍需采集每相零电流平均值。

如果 OPAMP 输出接近 0 V 或 VDDA，放大器或 ADC 会饱和。饱和后的读数不能继续按线性公式换算电流。理论上 1.65 V 偏置和 36.67 mV/A 提供约正负 45 A 的理想范围，但实际必须预留 OPAMP 输出摆幅、ADC 输入范围、故障阈值和噪声余量，因此允许电流显著小于理论值，最终范围为 `TBD`。

噪声验证应同时看原始 ADC count、均值和峰峰值。不要先加重滤波掩盖尖峰；应先区分它来自真实开关瞬态、采样时刻错误、模拟布局还是随机噪声。FOC 快速环内的滤波还会引入相位延迟。

### 6.4 OPAMP 验证方法和常见错误

1. PWM 关闭且零电流时，测量 PA2、PA6、PB1，应都在约 1.65 V 且未贴近电源轨。
2. 记录三路 ADC 零点的均值、峰峰值和温漂，分别保存校准结果。
3. 用受控的小电流逐步正向、反向注入，比较万用表/电流源与 ADC 换算结果。
4. 验证三相电流方向定义与 SguanFOC 坐标约定一致。
5. 观察 PWM 开关后采样点处波形是否已经稳定，再决定 Normal Speed 是否足够。

常见错误是把 1.65 V 当成故障、使用理论 2048 代替实测零点、把片内 PGA 增益与板上外部电阻增益重复计算、校准时仍在输出 PWM，以及只检查静态值却没有检查开关瞬态和饱和。

## 7. ADC 注入电流采样

CubeMX 操作入口：在 `Analog -> ADC1` 和 `ADC2` 的 Parameter Settings 中分别展开 Injected Conversion，添加本章规定的 Rank；在外部触发下拉框选择 TIM1 TRGO2，并只在 ADC1 的 NVIC 页面启用 Injected End Of Sequence 所需的 ADC1_2 中断。配置完后用 Pinout 复查 ADC 通道没有占用错误引脚。

### 7.1 ADC 的基本概念

ADC，Analog-to-Digital Converter，把 0 至 VDDA 范围内的模拟电压转换成整数。12 bit 分辨率共有 4096 个码值，理想情况下：

```text
ADC码值约等于 输入电压 / VDDA * 4095
VDDA=3.3V 时，1 count 约等于 0.806 mV
```

ADC 不是在触发瞬间直接得到答案。它先用内部采样电容连接输入一段时间，再进行逐次逼近转换。`Sampling Time` 是采样电容充电的时间；时间过短时，高阻信号可能还没充到真实电压，时间过长则占用更多转换时间。

本配置 ADC 时钟为 42.5 MHz，一个周期约 23.5 ns。12 bit 转换除采样周期外还需要固定的转换周期。以 `12.5 cycles` 采样时间估算，单次转换大约为 25 个 ADC 周期，即约 0.59 us；准确时序必须以 STM32G431 数据手册和实测为准。

“12 bit”只表示量化级数，不保证实际有 12 bit 的无噪声精度。参考电压噪声、OPAMP、采样位置、PCB 地电位和校准都会影响结果。

### 7.2 Regular、Injected、Rank 和触发

STM32 ADC 有两类转换组：

- Regular Group，常规组：适合周期性监测母线电压、温度等后台量。
- Injected Group，注入组：拥有独立触发和结果寄存器，优先服务与 PWM 严格同步的相电流采样。

`Rank` 表示同一组内的转换顺序，而不是优先级。ADC1 的 Rank 1 先转换 U 相，Rank 2 再转换 W 相，结果分别进入 `JDR1` 和 `JDR2`。`JEOS` 是 Injected End Of Sequence，表示整个注入序列已经结束；它不同于每完成一个 Rank 就产生的事件。

`External Trigger=TIM1_TRGO2` 表示 ADC 平时处于等待状态。TIM1 CH4 的 OC4REF 出现指定上升沿后，ADC 硬件自动开始采样。不要同时再用软件启动同一注入组，否则触发次数和样本归属会混乱。

### 7.3 ADC1

- Resolution：12 bit。
- Data Alignment：Right。
- Clock Prescaler：Asynchronous `/4`。
- Scan Conversion Mode：Enable。
- Injected Number of Conversions：2。
- Injected Rank 1：ADC1_IN3，即 U 相 OPAMP1 输出。
- Injected Rank 2：ADC1_IN12，即 W 相 OPAMP3 输出。
- 两个 Rank 的 Sampling Time 首版均设为 `12.5 cycles`。
- External Injected Trigger：TIM1_TRGO2。
- Trigger Edge：Rising Edge。
- Auto Injected Conversion：Disable。
- Injected Queue：Disable。
- Injected Oversampling：Disable。
- 开启 Injected End Of Sequence 中断。

### 7.4 ADC2

- 与 ADC1 使用相同的分辨率、时钟和数据对齐方式。
- Injected Number of Conversions：1。
- Injected Rank 1：ADC2_IN3，即 V 相 OPAMP2 输出。
- Sampling Time：`12.5 cycles`。
- External Injected Trigger：TIM1_TRGO2，Rising Edge。
- 不使用 ADC2 注入完成中断作为控制入口。

ADC1 的两个转换完成时，ADC2 的单次转换已经完成。快速控制 ISR 由 ADC1 JEOS 触发，直接读取：

```text
U = ADC1_JDR1
V = ADC2_JDR1
W = ADC1_JDR2
```

注入组不使用 DMA。三个 JDR 寄存器直接读取比建立 DMA 缓冲区和同步状态更短、更确定。

### 7.5 ADC1 和 ADC2 如何协同

ADC1、ADC2 接收同一个 TIM1_TRGO2 触发后同时开始工作：ADC1 顺序完成 U、W 两次转换，ADC2 只完成 V 一次转换。因为 ADC2 工作量更少，在 ADC1 的 JEOS 到达时，ADC2 的 V 相结果应已经就绪。这一关系必须满足以下前提：

- 两个 ADC 使用相同 ADC 内核时钟和采样时间。
- 两者在同一个触发沿启动。
- ADC2 没有被其他高优先级转换或错误配置延迟。
- ADC1_2 共享中断中只把 ADC1 JEOS 作为控制环入口。

初始化后应给样本附加单调递增的控制周期计数，并检查每个 PWM 周期只有一次 JEOS。若发现 Overrun、漏周期或 ADC2 结果未更新，必须锁存采样故障，不能继续复用上一周期电流。

严格来说，这不是 STM32 ADC 的 Dual Mode 打包 DMA方案，而是两个独立 ADC 接收相同硬件触发。不要在 CubeMX 里额外启用不需要的 Multimode DMA。

### 7.6 为什么电流采样不用 DMA

每个 50 us 周期只需读取三个固定寄存器。使用 DMA 反而需要回答“缓冲区中的三个数是否属于同一个 PWM 周期”“DMA 是否全部完成”“CPU 和 DMA 谁正在访问缓冲区”等问题。直接在 JEOS ISR 中读三个 JDR：

- 数据位置固定，没有读写索引。
- 不需要 DMA 完成中断。
- 不会为了三个半字产生额外缓冲区延迟。
- ISR 一进入就能进行偏置扣除、限幅检查和 FOC 运算。

DMA 适合连续或成批数据，不是“能用就一定更优”。此处的优化目标是最短且可证明的数据路径，而不是 DMA 数量最多。

### 7.7 ADC 校准、验证和常见错误

ADC 单端校准应在 ADC 禁用、PWM 关闭且 VDDA 稳定后执行。校准完成后再启用 ADC 和注入触发。ADC 自校准与电流零点校准是两件事：前者校正 ADC 内部误差，后者测量整条分流电阻、OPAMP、ADC 链路在零电流时的实际 count。

验证步骤：

1. 先用直流已知电压验证每个 ADC 通道的码值与 VDDA 关系。
2. PWM 关闭时记录三相原始 JDR 和零点噪声。
3. 临时翻转一个调试 GPIO，在 ADC1_2 ISR 入口和出口分别置位/清零，用示波器测得 ISR 频率、执行时间和抖动。
4. 同时观察 TIM1 PWM 与调试 GPIO，确认 ISR 每 50 us 一次且采样位置固定。
5. 逐步改变 CCR4，观察开关噪声和电流一致性，确定最终采样窗口。

常见错误包括把 Rank 当成 ADC 通道号、读取 `DR` 而不是 `JDRx`、同时打开软件连续转换和外部触发、启用 ADC2 注入中断造成一周期运行两次控制环、采样时间太短，以及在 ISR 中调用 HAL 阻塞函数、日志或浮点格式化。

## 8. 母线电压 ADC 和 DMA

CubeMX 操作入口：在 `ADC2 -> Parameter Settings` 的 Regular Conversion 中添加 PA0/ADC2_IN1；在 `DMA Settings` 增加 ADC2 请求并设置 Circular；在 `Timers -> TIM6` 设置计数参数和 Master Trigger。TIM6 不启用 NVIC，但若采用本章推荐的半满/满发布方式，需要启用 ADC2 DMA 对应通道的 NVIC。

### 8.1 为什么母线电压走 Regular + DMA

母线电压变化速度远低于 20 kHz 相电流控制，不需要占用快速 ISR。TIM6 每 200 us 产生一次更新事件，经 TRGO 触发 ADC2 Regular 转换；转换结果由 DMA 自动搬到 RAM。CPU 在主循环或低频状态更新中读取最新数据即可。

原理图使用 75 kΩ 与 3 kΩ 分压，理论比例为：

```text
(75 kΩ + 3 kΩ) / 3 kΩ = 26
母线电压理论值 = ADC码值 / 4095 * 实测VDDA * 26
```

PA0 只能承受 MCU 模拟输入允许的电压，因此母线最大允许值还受分压电阻误差、瞬态和 ADC 引脚绝对最大额定值限制。必须按原理图、器件容差和实测 VDDA 核算，不能只看公式得到的标称满量程。

### 8.2 ADC2 Regular 配置含义

ADC2 Regular Rank 1 配置为 PA0/ADC2_IN1：

- Regular Number of Conversions：1。
- External Trigger：TIM6 TRGO，Rising Edge。
- Continuous Conversion：Disable。
- DMA Continuous Requests：Enable。
- Overrun：允许新数据覆盖旧数据，并通过 DMA 进度或时间戳检测停更，不能继续保留过期值。
- DMA Mode：Circular。
- Peripheral Increment：Disable。
- Memory Increment：Enable。
- Peripheral/Memory Alignment：Half Word。
- DMA Priority：Medium。

TIM6 配置：

| 项目 | 配置值 |
| --- | --- |
| Clock | 170 MHz |
| Prescaler | `169`，得到 1 MHz |
| Period | `199`，得到 5 kHz |
| Master Trigger | Update Event |
| TIM6 Interrupt | Disable |

母线分压理论比为 `26:1`。最终电压比例必须用万用表和 ADC 原始值标定，不能直接复制旧工程校准常量。

`Continuous Conversion=Disable` 很重要：每次只由 TIM6 触发一次转换，这样采样率就是确定的 5 kHz，而不是 ADC 完成后立即自行开始下一次。`DMA Continuous Requests=Enable` 允许每次 Regular 转换都持续发出 DMA 请求。

`Peripheral Increment=Disable` 是因为源地址始终是 ADC2 数据寄存器；`Memory Increment=Enable` 让 DMA 依次写入缓冲区元素；`Half Word` 对应 16 bit 存储，足够保存 12 bit ADC 值。DMA 的源和目标宽度必须匹配，使用 Byte 会截断高位，使用 Word 则浪费空间并可能与应用声明不一致。

### 8.3 TIM6 是后台采样节拍器

TIM6 是基本定时器，没有 PWM 引脚，这里只负责计时。170 MHz 先由 `PSC=169` 除以 170 得到 1 MHz，即每计数 1 us；再计 200 个数产生一次 Update：

```text
170 MHz / (169 + 1) / (199 + 1) = 5 kHz
```

Master Trigger 选择 Update Event 后，每次溢出直接触发 ADC2。TIM6 Interrupt 关闭是因为 CPU 不需要介入触发过程；若同时打开 TIM6 中断，只会无意义地增加每秒 5000 次 ISR。

### 8.4 Circular DMA 缓冲区和所有权

Circular 表示 DMA 写到缓冲区末尾后自动回到开头继续写。缓冲区长度是固件实现参数，当前为 `TBD`，应根据滤波窗口、允许延迟和内存预算确定，不能在 CubeMX 配置表里随意复制一个数字。

数据所有权必须明确：DMA 是生产者，主循环是消费者。DMA 正在写的元素不能同时被 CPU 当作稳定样本使用。推荐通过 DMA Half Complete 和 Complete 事件发布“刚刚完成的半缓冲区”，主循环只处理已经完成的那一半；或者读取 DMA 剩余计数定位最新完成元素，并在读取前后检查索引没有跨越。不要靠 `volatile` 猜测一致性，`volatile` 只能阻止编译器省略访问，不能让一个正在被 DMA 改写的多样本窗口自动一致。

每次发布新缓冲区时记录递增序号或时间戳。使用母线电压前检查：

- 新样本距当前时间是否超过允许上限，允许时延为 `TBD`。
- DMA 序号是否持续增加。
- ADC/DMA 是否出现错误标志。
- 换算结果是否处于硬件允许范围。

这里选择 Overrun 覆盖旧数据，是因为保护和控制需要“最新母线电压”。如果 CPU 没及时处理，让 ADC 永远保留旧值会把已经过期的安全信息伪装成有效数据。覆盖并不等于忽略错误：时间戳停更、DMA 错误或异常跳变仍要进入明确故障处理。

### 8.5 母线采样验证和常见错误

1. 不接高压母线，先从 PA0 注入安全范围内的已知低电压，核对原始 ADC count。
2. 使用隔离且额定值足够的万用表测母线，至少选取多个电压点拟合比例和偏置。
3. 观察 DMA 半满/满事件频率与缓冲区长度是否一致，检查序号连续。
4. 暂停 TIM6，确认样本时间戳会超时并触发故障，而不是继续显示最后一次电压。
5. 在最大允许采样负载下检查 ADC Regular 不会干扰注入电流序列。

常见错误包括同时开启 Continuous Conversion 导致采样率失控、DMA 未设 Circular 导致只填满一次、缓冲区声明为 8 bit 截断数据、CPU 读取 DMA 正在写的窗口、只保存换算值而丢失原始 count 和时间戳，以及用一次标称 3.3 V 计算代替 VDDA 与整机标定。

## 9. COMP 和 DAC3 硬件过流

CubeMX 操作入口：先在 `Analog -> DAC3` 启用 Channel 1 的片内连接，再在 `Analog -> COMP1` 选择 PB1 正输入和 DAC3 Channel 1 负输入，最后在 TIM1 的 Break Source 中选择 COMP1。完成后沿“PB1 -> COMP1 -> TIM1 Break”反向核对一次，确认没有只打开比较器却忘记把输出送到 Break。

### 9.1 为什么要有独立硬件保护

软件过流保护需要等待 ADC 采样、进入 ISR、比较数值并执行关断。在 CPU 卡死、中断被阻塞、ADC 没触发或软件尚未初始化完成时，这条路径可能不存在。COMP + DAC + TIM1 Break 是一条不依赖 CPU 指令的片内硬件链路：

```text
W相电流 -> 5mΩ分流 -> OPAMP3放大 -> COMP1正输入
                                      ^
                         DAC3产生阈值 -> COMP1负输入

OPAMP3输出 > DAC3阈值 -> COMP1有效 -> TIM1 Break -> MOE清零 -> PWM关断
```

这条链路的目的不是替代软件诊断，而是在软件来不及反应时先切断能量。软件随后读取故障来源、锁存状态并禁止重新 Arm。

### 9.2 COMP1 配置含义

首个可运行版本只使用原理图已连接并由旧配置验证过引脚关系的 W 相保护：

- COMP1 Input Plus：PB1 / COMP1_IO2，即 OPAMP3 输出。
- COMP1 Input Minus：DAC3 Channel 1。
- Output Polarity：Non-Inverted。
- Hysteresis：None，后续根据噪声测量调整。
- Blanking Source：None，后续根据开关尖峰测量调整。
- COMP1 输出内部连接至 TIM1 Break。

DAC3 Channel 1：

- Trigger：None。
- Output Buffer：Disable。
- Connect On-Chip Peripheral：Internal。
- Sample and Hold：Disable。
- DMA：Disable。

`Non-Inverted` 表示正输入高于负输入时 COMP 输出有效，配合 TIM1 Break Active High。若其中任意一处极性设反，系统可能上电即故障，或者真实过流时完全不关断。必须通过受控电压注入验证整条极性，不能只检查 CubeMX 没有报错。

Hysteresis 在比较器翻转后稍微移动恢复阈值，可减少阈值附近来回抖动；Blanking 会在开关边沿附近暂时屏蔽比较器。两者都可能降低误触发，但也会改变保护灵敏度或产生盲区，因此首版不凭猜测加入，后续只能依据噪声波形、传播延迟和故障注入结果调整。

### 9.3 DAC 阈值如何计算

DAC 阈值不在 `.ioc` 中写死。运行时根据实测零电流偏置计算：

```text
DAC电压 = 零电流偏置电压 + 过流阈值A * 0.005Ω * 7.333
```

再把电压换成 12 bit DAC 码值：

```text
DAC码值约等于 DAC电压 / 实测VDDA * 4095
```

例如仅用于演示计算，假设实测零点恰为 1.65 V、VDDA 为 3.30 V、正向阈值为 10 A：

```text
阈值电压 = 1.65 + 10 * 0.005 * 7.333 = 2.01665 V
DAC码值约为 2.01665 / 3.30 * 4095 = 2502
```

这个 `2502` 不是项目可直接使用的限流值。真实阈值必须来自允许相电流、功率器件安全工作区、驱动关断延迟、采样链偏差和温升评估，并使用每台板实测零点与 VDDA 计算。计算后还要检查 DAC 码值未越界、COMP 输入未饱和，并读取回配置值。

必须先写入 DAC 阈值并启动 DAC，再启动 COMP。COMP 输出处于有效电平时禁止清除 Break 或使能 MOE。

故障处理采用锁存语义：一旦 Break 发生，保存首次故障原因和关键原始数据，保持 MOE 关闭。只有故障输入已经恢复、母线处于安全范围、采样与编码器正常，并收到人工 Clear Fault 和新的 Arm 命令后，才能重新输出。禁止在 ISR 或主循环中自动反复清 Break。

### 9.4 首版保护的已知局限

当前 COMP1 比较的是 W 相 OPAMP3 输出是否高于一个上阈值，所以只覆盖 W 相一个方向的过流。它不能完整覆盖 U/V 相、反向电流、母线短路、驱动器欠压、MOSFET 过温或 MCU 失电。它是首个可验证的硬件保护路径，不是完整量产保护系统。

软件仍要对三相 ADC 做上下限和一致性检查，功率级还应依赖保险、限流电源、驱动器保护和合理的硬件默认关断。后续三相双向保护必须单独完成安全分析和台架验证。

### 9.5 保护链验证和常见错误

首次只在 PWM 无功率输出或低压限流条件下，用安全的模拟电压缓慢跨越阈值：

1. 测量 DAC3 内部阈值对应的配置码值，并通过可观测方法核对 COMP 翻转点。
2. 确认低于阈值时 COMP 无效，高于阈值时 COMP 有效。
3. 让 CPU 停在断点，仍应观察到 Break 清除 MOE，证明关断不依赖软件。
4. 测量从 COMP 输入越过阈值到 PWM 安全状态的最坏延迟。
5. 保持故障有效时执行清错，确认无法重新 Arm。
6. 在正常 PWM 开关噪声下统计误触发，不得通过提高危险阈值来掩盖噪声问题。

常见错误包括先启动 COMP 后写 DAC 导致瞬时误触发、阈值使用理论 1.65 V 而不是实测零点、COMP 与 Break 极性不配套、启用 Automatic Output 导致故障后自动恢复，以及看到 Break 中断就误认为硬件输出一定已经安全。

后续优化目标是评估 COMP1、COMP2、COMP4 分别复用 PA1、PA7、PB0，对三相采样网络进行硬件过流监视，并把三个比较器输出 OR 到 TIM1 Break。该方案必须先完成无电机的小信号注入、误触发和关断延迟测试，不能直接用于功率上电。

## 10. SPI3 和 KTH7824

CubeMX 操作入口：在 `Connectivity -> SPI3` 选择 Full-Duplex Master，再填写本章格式参数。PB9 不交给 SPI 硬件 NSS，而是在 `System Core -> GPIO` 配为普通输出并设置初始 High。

### 10.1 SPI 的四根信号线

SPI 是由主机提供时钟的同步串行总线。本项目 STM32 是 Master，KTH7824 是 Slave：

- `SCK`：PB3，STM32 输出时钟，每个时钟移动一位数据。
- `MOSI`：PB5，Master Out Slave In，STM32 发给编码器的数据。
- `MISO`：PB4，Master In Slave Out，编码器返回给 STM32 的数据。
- `NSS/CS`：PB9，片选，拉低表示本帧开始，拉高表示本帧结束。

SPI 没有像串口那样共同约定的起始位和停止位，所以时钟极性、采样边沿、位宽、最高频率以及 CS 前后延时必须与器件手册完全一致。

### 10.2 配置项逐项解释

SPI3 配置：

| 项目 | 配置值 |
| --- | --- |
| Mode | Master |
| Direction | 2 Lines Full Duplex |
| Data Size | 16 bit |
| Clock Polarity | High |
| Clock Phase | 2 Edge |
| NSS | Software |
| Baud Rate Prescaler | `/32`，得到 5.3125 MHz |
| First Bit | MSB First |
| TI Mode | Disable |
| CRC | Disable |
| NSS Pulse | Disable |

PB9 配置为推挽输出，初始为 High。GPIO 速度从 High 开始，只有示波器确认边沿质量后才调整。

- `Master`：STM32 产生 SCK 并决定传输开始时间。
- `2 Lines Full Duplex`：MOSI 和 MISO 各用一根线，在同一时钟下可同时发送和接收。
- `Data Size=16 bit`：一次读写数据寄存器代表一个 16 bit 帧。缓冲区和 HAL 参数单位必须按 16 bit 数据理解。
- `Clock Polarity=High`、`Clock Phase=2 Edge`：空闲时 SCK 为高，在第二个有效边沿采样，即常说的 SPI Mode 3。该模式目前来自既有资料，仍须以 KTH7824 数据手册和逻辑分析仪结果确认。
- `NSS=Software`：SPI 外设不自动控制 CS，由 GPIO PB9 明确包围整帧。
- `/32`：170 MHz 外设时钟分频后 SCK 为 5.3125 MHz。16 个时钟本身约需 3.01 us，不含 CS 建立、保持和软件开销。
- `MSB First`：最高有效位先传。若传感器手册定义相反，角度位和状态位都会错位。
- `CRC=Disable`：不使用 STM32 SPI 自带 CRC；若 KTH7824 帧内含校验位，应按其协议解析，而不是误开硬件 CRC。

### 10.3 一帧通信的生命周期

一次最小事务应遵循：

```text
确认 SPI 空闲
-> PB9 拉低
-> 等待 CS setup 时间（KTH7824 数据手册值，TBD）
-> 同时发送和接收 16 bit
-> 等待 SPI 不再 Busy
-> 满足 CS hold 时间（TBD）
-> PB9 拉高
-> 校验状态位/错误位并发布本周期角度
```

CS 必须覆盖完整 16 个时钟，不能在 SPI 数据寄存器写完但最后一位尚未移出时提前拉高。超时、帧错误或角度未更新时不能悄悄复用旧角度；应记录样本序号和有效标志，由控制状态机决定降级或停机。

首版不配置 SPI DMA。KTH7824 每周期只有一个固定 16 bit 帧，DMA 的配置、同步和完成中断开销可能超过轮询传输本身。完成轮询周期数和抖动测量后，如果 DMA 能显著降低控制 ISR 占用，再增加 SPI3 RX/TX Normal DMA。

轮询的优点是事务边界直接、结果立即可用；缺点是约 3 us 传输期间 CPU 等待，占 50 us 控制周期约 6%，还未计算软件开销。DMA 能让 CPU 在移位期间做其他工作，但需要同时管理 TX/RX 完成、CS 拉高时刻、缓冲区所有权和跨周期同步。因此最终选择必须依据 DWT 测得的最坏执行时间和抖动，而不是仅看平均值。

### 10.4 SPI 验证和常见错误

用逻辑分析仪同时采集 CS、SCK、MOSI、MISO：

1. 确认 CS 空闲为高，每帧恰有 16 个时钟。
2. 测量 SCK 约 5.3125 MHz，并确认空闲高、采样边沿符合 Mode 3。
3. 核对 CS setup、hold 和帧间隔满足 KTH7824 数据手册。
4. 缓慢转动电机，检查原始角度连续、回绕位置正确、方向符合定义。
5. 断开或干扰编码器，确认错误会被检测而不是输出看似正常的旧角度。

常见错误包括把 MOSI/MISO 从从机视角理解反、PB9 初始化时产生低脉冲、使用 8 bit 缓冲区完成 16 bit 帧、未等待 BSY 清零就拉高 CS、Mode 0/3 选错仍偶尔读到似是而非的数据，以及在快速 ISR 中无限等待 SPI 标志。

## 11. USART3 和 DMA

CubeMX 操作入口：在 `Connectivity -> USART3` 选择 Asynchronous，启用 TX/RX；在 DMA Settings 分别添加 RX 和 TX 请求，最后在 NVIC Settings 启用 USART3 Global Interrupt 和两个 DMA 通道中断。RX 与 TX 的 DMA 方向和模式不同，必须逐行对照本章配置。

### 11.1 串口和 8-N-1 是什么

USART 异步通信没有单独时钟线，收发两端通过约定相同波特率来判断每一位的时间。USART3 TX 在 PB10，RX 在 PB11；TX/RX 可以同时工作。

`115200, 8-N-1` 表示每秒约 115200 个符号，每帧包含 1 个起始位、8 个数据位、无校验位、1 个停止位。发送一个字节实际至少占 10 bit，因此理论净载荷上限约为 11520 byte/s，实际协议还有帧头、长度、校验和间隔，不能按 115200 byte/s 预算遥测。

双方必须使用相同的波特率、数据位、校验和停止位。接收端没有硬件流控，主机发送速度超过缓冲区消费能力时数据必然丢失，所以命令协议必须限制最大帧长和发送频率。

### 11.2 USART3 基本配置

USART3 配置：

- Baud Rate：115200。
- Word Length：8 bit。
- Stop Bits：1。
- Parity：None。
- Mode：TX/RX。
- Hardware Flow Control：None。
- Oversampling：16。

USART3 RX DMA：

- Direction：Peripheral to Memory。
- Mode：Circular。
- Data Width：Byte。
- Memory Increment：Enable。
- Priority：Low。

USART3 TX DMA：

- Direction：Memory to Peripheral。
- Mode：Normal。
- Data Width：Byte。
- Memory Increment：Enable。
- Priority：Low。

开启 USART3 Global Interrupt，用于 IDLE 检测。串口解析和发送调度放在主循环中，控制 ISR 内禁止 `printf`、阻塞发送和字符串格式化。

RX 使用 Circular，因为主机可能在任何时刻发送连续字节；DMA 写到数组末尾后自动回绕。TX 使用 Normal，因为每次发送一个长度明确的帧，完成后停止，下一帧再重新启动。

`Byte` 宽度与 USART 8 bit 数据匹配。RX 的外设地址始终是接收数据寄存器，所以外设地址不递增；内存地址递增以依次填入数组。TX 相反，DMA 依次读发送数组，但始终写 USART 发送寄存器。

### 11.3 RX Circular DMA + IDLE 如何工作

DMA 负责搬字节，但它不知道一条命令在哪里结束。USART IDLE 表示 RX 线在收到至少一个字节后，持续一个帧时间没有新数据。它适合提醒主循环“现在可能有一批新字节”，但 IDLE 本身不是协议帧边界；真正的完整帧仍应由帧头、长度和校验字段判断。

运行模型如下：

```text
DMA持续写 rxBuffer
-> IDLE中断或周期性主循环读取 DMA 剩余计数 NDTR
-> 计算当前写入索引
-> 处理 [上次读索引, 当前写索引) 的新增字节
-> 到数组末尾时分成两段处理
-> 更新读索引
```

缓冲区大小、最大协议帧长和允许处理间隔当前为 `TBD`，三者必须一起设计。若 DMA 写索引追上尚未消费的读索引，旧数据已经被覆盖，应报告 RX Overflow 并丢弃当前不完整帧，不能拼出一条错误命令。

USART ISR 只应清 IDLE/错误标志、记录写入位置并通知主循环。解析文本、计算校验、执行命令和生成回复都放在主循环。使用 HAL 的 Receive-to-IDLE API 时要先确认它在 Circular DMA 下的回调语义；若直接操作寄存器，则按参考手册规定顺序清除 IDLE 和错误标志，不能靠试读寄存器猜测。

### 11.4 TX DMA 的缓冲区所有权

启动 TX DMA 后，DMA 在完成前一直拥有发送缓冲区。CPU 不得修改或复用这块内存，否则线路上会出现一帧中途变化的数据。TX Complete 事件到达后才能释放缓冲区并调度下一帧。

首版只需一个正在发送的帧和一个明确的 Busy 状态。不要在控制 ISR 中等待 Busy 清除，也不要为了遥测建立无界队列；当发送带宽不足时，应丢弃或降采样非关键遥测，并保留故障信息和命令响应，具体策略由通信协议定义。

### 11.5 串口验证和常见错误

1. 用逻辑分析仪测量一个已知字节，确认 115200、8-N-1 和电平极性。
2. 发送跨越 DMA 数组末尾的数据，确认回绕后字节顺序正确。
3. 一次发送半帧、等待 IDLE、再发送剩余部分，确认解析器不会把半帧当完整命令。
4. 连续发送到超过设计吞吐，确认系统明确报告溢出且电流 ISR 周期不受影响。
5. TX DMA 期间故意请求第二帧，确认不会覆盖正在发送的缓冲区。

常见错误包括把 115200 当作每秒字节数、IDLE 到来就直接执行未校验数据、忽略 DMA 回绕、在 TX 完成前复用数组、在 ISR 中 `printf` 造成递归或长时间阻塞，以及让串口中断优先级高于电流环。

## 12. NVIC 优先级

### 12.1 中断、ISR 和抢占

中断是外设向 CPU 发出的“现在有紧急事件”信号。CPU 暂停当前普通代码，保存现场，跳到 Interrupt Service Routine，即 ISR；ISR 结束后再回到被打断的位置。

NVIC 是管理中断的硬件。抢占优先级决定高优先级 ISR 能否打断低优先级 ISR。在 Cortex-M 中数字越小优先级越高：优先级 0 最高，15 最低。这与“数字越大越重要”的直觉相反。

`NVIC_PRIORITYGROUP_4` 在本项目中把可用优先级位用于抢占优先级，子优先级全部为 0。子优先级只在同一抢占等级的多个中断同时等待时排序，不能让它们互相抢占。

使用 `NVIC_PRIORITYGROUP_4`，全部子优先级设为 0。

| 中断 | 抢占优先级 |
| --- | ---: |
| TIM1 Break / COMP | 0 |
| ADC1_2 控制循环 | 1 |
| SPI3 RX DMA，后续如启用 | 2 |
| ADC2 Regular DMA | 4 |
| USART3 / USART3 DMA | 6 |
| SysTick | 15 |

TIM1 Break 必须能够抢占 ADC 控制 ISR。USART3 和遥测不得抢占快速控制路径。

### 12.2 为什么按这个顺序

- TIM1 Break 为 0：关断和故障捕获最紧急，必须能打断控制计算。
- ADC1_2 为 1：每 50 us 运行一次电流环，延迟和抖动直接影响控制稳定性。
- SPI DMA 预留为 2：若以后启用，只服务角度时序，不得高于硬件关断和电流采样。
- ADC2 Regular DMA 为 4：及时发布母线电压缓冲区，但允许被电流环和角度时序抢占。
- USART3/DMA 为 6：通信允许晚几微秒处理，不应影响电机控制。
- SysTick 为 15：HAL 毫秒节拍最低，不应抢占任何实时控制路径。

同一时刻多个中断到达时，高优先级先执行。一个低优先级 ISR 已在运行时，更高优先级可以抢占它；反方向只能等待。因此高优先级 ISR 必须特别短，否则所有低优先级工作都会被推迟。

### 12.3 ADC1_2 是共享中断

ADC1 和 ADC2 共用 `ADC1_2_IRQHandler`。进入 ISR 后必须读取具体状态标志，确认来源是 ADC1 JEOS，再运行一次控制环并只清除已处理的标志。不要假设“进了 ADC 中断就是 ADC1 电流序列完成”。

本项目不启用 ADC2 注入完成中断，母线 Regular 数据由 DMA处理。若误开多个 ADC 中断源又统一调用控制函数，可能导致一次 PWM 周期运行两次 FOC。

### 12.4 ISR 中允许和禁止的事情

快速 ISR 可以做：读取固定寄存器、简单故障判断、SguanFOC 电流环、写 CCR 预装载值、更新固定大小的计数器和标志。

快速 ISR 禁止做：

- `printf`、字符串格式化或阻塞串口发送。
- 等待 SPI/ADC/DMA 一个没有严格上界的状态。
- 动态内存分配和释放。
- 文件、Flash 擦写或复杂诊断协议解析。
- 任意延时、自动重试或清除未知中断标志。
- 调用可能依赖低优先级 SysTick 推进超时的阻塞 HAL API。

ISR 与主循环共享的单个机器字标志可使用合适的原子访问或短临界区；多字段状态不能只加 `volatile` 就认为是一致快照。应明确谁写、谁读，以及何时发布完整更新。

### 12.5 中断验证

为关键 ISR 分配临时调试 GPIO，在入口置高、出口置低，用示波器统计周期、最长高电平时间和相对 PWM 的抖动。验证时同时制造串口和 DMA 压力，确认 ADC ISR 时序不变；触发 Break，确认它能立即打断 ADC ISR。调试引脚仅用于测量，验证后删除或在发布构建中禁用。

## 13. Project Manager 和代码生成

CubeMX 操作入口：顶部切换到 `Project Manager`，在 Project、Code Generator 和 Advanced Settings 中设置项目名、CMake、驱动文件拆分和代码保留选项；时钟、引脚和外设参数仍在 `Pinout & Configuration` 与 `Clock Configuration` 页面完成。

### 13.1 CubeMX 生成的工程包含什么

Project Manager 决定生成哪种构建系统、驱动文件如何拆分以及用户代码如何保留。这里选择 CMake，使源码、编译选项和链接脚本能在 IDE 之外被明确构建；这不是运行时外设。

CubeMX 生成的初始化函数负责把图形配置写入寄存器，但不会自动按照第 14 章完成安全启动，也不会提供 SguanFOC 状态机、标定、故障锁存或通信协议。这些属于应用代码。

`Generate peripheral initialization as .c/.h pairs` 会把 GPIO、ADC、TIM 等初始化拆到对应文件，便于核对。重新生成时，只有 CubeMX 标记的 `USER CODE BEGIN/END` 区域保证保留；写在生成区域之外的手工修改可能被覆盖。对生成代码的大量手改会让 `.ioc` 与源码失去一致性，因此外设参数应优先回到 CubeMX 修改。

### 13.2 Flash、RAM、栈和堆

推荐配置：

- Toolchain / IDE：CMake。
- C Standard：C11。
- Generate peripheral initialization as `.c/.h` pairs：Enable。
- Keep User Code when re-generating：Enable。
- Copy only necessary library files。
- Minimum Heap Size：`0`。
- Minimum Stack Size：`0x1000`。
- Debug 优化：`-Og`。
- Release 优化：`-O2`。
- 编译：`-ffunction-sections -fdata-sections`。
- 链接：`--gc-sections`。
- 不启用 `-ffast-math`，避免破坏 NaN、Inf 和保护条件语义。

新链接脚本使用完整资源：

```text
FLASH: ORIGIN = 0x08000000, LENGTH = 128K
RAM:   ORIGIN = 0x20000000, LENGTH = 32K
```

首版不预留 ODrive NVM、Bootloader 或其他未实现功能的 Flash 区域。

- Flash 保存程序和只读常量，掉电不丢失。128 KiB 从 `0x08000000` 开始。
- RAM 保存运行时变量、DMA 缓冲区和调用栈，掉电丢失。32 KiB 从 `0x20000000` 开始。
- Stack 保存函数局部变量、返回地址和中断现场。中断嵌套越深、局部数组越大，栈需求越高。
- Heap 供 `malloc/new` 等动态分配使用。裸机实时控制首版不使用动态分配，因此最小 Heap 为 0；若库函数暗中使用堆，链接或运行时必须明确暴露问题，不能静默挤占 RAM。

`Minimum Stack Size=0x1000` 表示初始预留 4096 byte，但这只是预算，不是证明。应从链接 map 文件检查静态 RAM 占用，并通过栈填充/高水位方法在最坏中断嵌套和通信负载下验证余量。DMA 缓冲区必须是生命周期覆盖 DMA 运行期的静态内存，不能指向已经返回的函数局部数组。

链接脚本中的 MCU 型号、Flash/RAM 起始地址和长度必须与 STM32G431CBU6 一致。长度写大可能链接成功却在下载或运行时越过真实存储器，这是严重配置错误。

### 13.3 Debug、Release 和编译选项

Debug 使用 `-Og`，在保留较好调试体验的同时进行基本优化；Release 使用 `-O2` 获得稳定性能。两种构建都必须测试，因为优化会改变执行时间，也可能暴露依赖未定义行为或错误 `volatile` 假设的代码。

`-ffunction-sections -fdata-sections` 把函数和数据放入独立段，链接器 `--gc-sections` 删除没有引用的段，适合清除未使用 HAL 外设代码。应通过 map 文件确认所需中断处理和初始化函数没有因引用错误被删除。

不启用 `-ffast-math`。FOC 虽重视性能，但该选项允许编译器假设 NaN/Inf 不存在并重排浮点运算，可能破坏故障检测、限幅和边界语义。任何数学优化都应在测得控制 ISR 超预算后针对具体瓶颈进行。

### 13.4 生成后的检查

1. 核对 `SystemClock_Config` 得到 170 MHz，ADC 内核为 42.5 MHz。
2. 核对 GPIO Alternate Function、上下拉、输出初值和速度与引脚表一致。
3. 在 TIM1 初始化代码中检查 ARR、PSC、RCR、Dead Time、Break、OSSI/OSSR 和 Automatic Output。
4. 核对 ADC Rank、采样时间、外部触发、JEOS 与 DMA 请求。
5. 核对 DMA Request 映射、方向、Circular/Normal、数据宽度和优先级。
6. 核对 NVIC 中断源和优先级，没有遗留 FreeRTOS、FDCAN、USB、CORDIC、FMAC 或 TIM4。
7. 进行 Debug 和 Release 干净构建，查看警告、ELF 大小和 map 文件。

## 14. 运行时初始化顺序

CubeMX 只生成外设配置，最终固件必须按以下顺序启动：

```text
系统时钟和安全 GPIO
-> 明确关闭 TIM1 MOE
-> DMA 和 USART3
-> OPAMP1/2/3 自校准并启动
-> ADC1/ADC2 单端校准
-> 写入并启动 DAC3
-> 启动 COMP1，确认硬件故障未激活
-> 初始化 SPI3 并验证 KTH7824
-> PWM 关闭状态下校准三相电流零点
-> 启动母线 ADC Regular DMA
-> 启动 ADC1/ADC2 Injected Group
-> 启动 TIM6
-> 启动 TIM1 基本计数和 CH4 采样触发
-> 检查母线、编码器、ADC 零点和故障状态
-> 收到明确的 Arm 命令后才允许使能 TIM1 MOE
```

这不是为了让代码看起来整齐，而是每一步都为下一步建立安全前提。零基础调试时按下面的表逐项通过，不要一次启动所有外设后再猜哪一步出了问题。

| 步骤 | 做什么 | 为什么现在做 | 通过标准 |
| --- | --- | --- | --- |
| 1 | 初始化系统时钟 | 所有定时器、ADC 和通信速率都依赖时钟 | `SystemCoreClock` 和实测节拍均为 170 MHz |
| 2 | 初始化安全 GPIO | 先固定 CS、LED、未使用脚和功率相关引脚默认状态 | 复位与初始化期间六路驱动输入无危险脉冲 |
| 3 | 强制 TIM1 MOE=0 | 后续即使误启动计数或通道，也不允许功率输出 | 调试器读取 MOE 为 0，示波器看到安全电平 |
| 4 | 初始化 DMA、USART3 | 先建立最基本诊断通道，但不让它参与功率控制 | 回环收发、IDLE 和错误计数正常 |
| 5 | OPAMP 自校准并启动 | ADC 测电流前，模拟放大链必须稳定 | 三路输出约在零电流偏置且不饱和 |
| 6 | ADC1/ADC2 单端校准 | 校正 ADC 内部误差，此时还没有外部触发干扰 | 校准 API 成功，ADC 无错误标志 |
| 7 | 计算、写入并启动 DAC3 | COMP 启动前必须先存在有效安全阈值 | 回读码值正确，阈值在允许范围 |
| 8 | 启动 COMP1 | 在允许任何 PWM 前先打通硬件关断链 | 正常输入下无故障，注入阈值可触发 Break |
| 9 | 初始化并读取 KTH7824 | 闭环控制前必须知道转子角度是否有效 | 帧格式、状态位、连续性和超时正常 |
| 10 | 校准三相电流零点 | 必须在 PWM 关闭且确认无相电流时测真实偏置 | 三相均值、噪声和合理范围全部通过 |
| 11 | 启动母线 Regular DMA | 开始持续获得功率级电压和时间戳 | DMA 序号递增，电压与万用表一致 |
| 12 | Arm ADC Injected Group | 让 ADC 等待 TIM1 的硬件触发，尚不输出 PWM | 注入组已就绪，无软件连续转换 |
| 13 | 启动 TIM6 | 开始 5 kHz 母线触发 | DMA 序号持续更新，无 ADC/DMA 错误 |
| 14 | 启动 TIM1 计数与 CH4 | 建立 20 kHz 时间基准和电流采样，但 MOE 仍为 0 | JEOS 每 50 us 一次，ISR 时间在预算内 |
| 15 | 执行最终启动检查 | 把所有独立事实汇总为一次 Arm 判定 | 母线、角度、电流零点、DMA 和故障状态全有效 |
| 16 | 收到 Arm 后设置 MOE | 只有明确请求才能让六路 PWM 到达驱动器 | 输出波形与指令一致，保护仍能立即关断 |

### 14.1 上电、Arm、Fault、Clear Fault 的区别

- 上电：MCU 开始执行，但功率输出必须保持关闭。
- 初始化完成：所有外设可以提供可信数据，仍不等于允许电机转动。
- Arm：操作者明确请求，并且全部安全条件通过后，才设置 MOE。
- Fault：任何硬件保护、采样停更、编码器错误或不变量失败都清除 MOE并锁存原因。
- Clear Fault：只清除已经消失且经过检查的故障锁存，不自动 Arm；需要再次明确 Arm。

这样可以避免设备在故障信号短暂消失、调试器继续运行或通信重新连接后自行恢复输出。

### 14.2 每加一个外设就做一次最小验证

推荐实际 Bring-up 节奏为：只开时钟和 GPIO并下载；通过后加入串口；再加入 OPAMP/ADC 静态读取；再加入 TIM1 但保持 MOE 关闭；最后验证 Break。每一步都保存原始测量值、固件版本、供电条件和示波器截图。若新一步失败，先回到上一已知正常状态定位，不用延时、重复初始化或提高保护阈值让现象暂时消失。

任何初始化失败都必须进入锁存故障状态，并保持 TIM1 MOE 关闭。不得通过默认值、重复启动或自动恢复掩盖初始化错误。

## 15. 分阶段验证门槛

### 阶段 A：生成和编译

- CubeMX 无引脚冲突或时钟错误。
- CMake 可以完成干净构建。
- 链接映射确认目标芯片、Flash 和 RAM 大小正确。
- 构建结果不包含 FreeRTOS、USB、FDCAN、CANopen 或 ODrive。

### 阶段 B：无功率上电

- SWD 下载和复位可靠。
- 实测系统时钟为 170 MHz。
- USART3 DMA 收发和 IDLE 检测稳定。
- 上电、复位和停机时六路驱动输入均处于安全电平。

### 阶段 C：PWM 与保护

- 不连接电机，以低母线电压和限流电源供电。
- 示波器确认三相高低侧极性、中心对齐频率和死区。
- 人工触发 COMP1 后，TIM1 Break 不依赖软件立即清除 MOE。
- Break 不会自动恢复，只有故障消失并收到人工清错命令后才能重新 Arm。

### 阶段 D：模拟采样

- 三相零电流偏置稳定且未饱和。
- 电流比例、方向和三相和误差通过台架电流验证。
- CH4 采样位置避开 MOSFET 切换、死区和 OPAMP 稳定过程。
- 母线电压测量经过万用表标定。

### 阶段 E：编码器

- KTH7824 原始角度覆盖完整 16 bit 范围。
- 方向、回绕、丢帧和静止噪声符合要求。
- 测得 SPI 单帧执行时间和最坏抖动，再决定是否引入 DMA。

只有 PWM、采样、保护和编码器四个阶段全部通过，才允许接入 SguanFOC 电流闭环。主机编译通过不能替代目标板的时序和电气验证。

## 16. 当前未确认项

以下项目必须在功率级上电前关闭：

- 实物 PCB 是否与原理图 V1.0 完全一致。
- FD6288T 输入默认状态、传播延迟和内部死区特性。
- KTH7824 最大 SPI 时钟、帧格式和错误状态位定义。
- 外部晶振型号和频率；首版使用 HSI16 规避该问题。
- 电机实际型号、14 极对参数是否正确。
- 首次调试母线电压、电源限流和允许的相电流。
- 没有制动电阻时的回灌能量处理方式。
