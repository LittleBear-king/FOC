# STM32G4 FOC 项目 — 硬件与软件配置全解 & ODrive v3 对比

> **文档目的**：完整记录本项目的硬件配置、软件架构，并与原始 ODrive v3 平台逐项对比，说清楚为什么选择当前的设计模式。

---

## 目录

1. [硬件配置详解](#1-硬件配置详解)
2. [为什么选择这样的模式](#2-为什么选择这样的模式)
3. [软件配置详解](#3-软件配置详解)
   - [3.9 控制入口与执行流](#39-控制入口与执行流)
4. [原始 ODrive v3 硬件配置](#4-原始-odrive-v3-硬件配置)
5. [两者差距对比](#5-两者差距对比)
6. [关键差异总结表](#6-关键差异总结表)

---

## 1. 硬件配置详解

### 1.1 MCU：STM32G431CBUx

| 参数 | 值 |
|------|-----|
| 型号 | STM32G431CBU3 |
| 内核 | ARM Cortex-M4F，单精度 FPU |
| 封装 | UFQFPN48 |
| Flash | 128 KB |
| SRAM | 32 KB |
| CCMRAM | 10 KB（未使用） |
| 片上 OPAMP | 3 个 |
| 片上比较器 | 2 个 |
| 片上 DAC | 3 个 |
| CORDIC/FMAC | 硬件三角函数/滤波加速器 |

### 1.2 时钟树

```
HSI (16 MHz)
    │
    └── PLL ×85 /4 /2 = 170 MHz ──► SYSCLK
            │                       ├── HCLK  = 170 MHz (/1)
            │                       ├── PCLK1 = 170 MHz (/1)  ← APB1, TIM2-7 时钟
            │                       └── PCLK2 = 170 MHz (/1)  ← APB2, TIM1,8,15-17 时钟
            │
            └── PLL /6 = 28.3 MHz (未使用作系统时钟)
            
    HSI48 (48 MHz) ──► USB 时钟
```

| 时钟节点 | 频率 | 用途 |
|----------|------|------|
| SYSCLK | **170 MHz** | CPU 内核 |
| HCLK | 170 MHz | AHB 总线、存储器 |
| PCLK1 | 170 MHz | APB1 外设（TIM2-7, USART3, SPI3） |
| PCLK2 | 170 MHz | APB2 外设（TIM1/8/15/16/17） |
| 定时器时钟 | 170 MHz | TIM1 PWM 计数器 |
| ADC 时钟 | 42.5 MHz | ADC1/ADC2（SYSCLK /4 异步分频） |
| USB 时钟 | 48 MHz | USB CDC |

> **⚠️ 已知问题**：`board.h` 中 `TIM_1_8_CLOCK_HZ` 定义为 160 MHz，但 CubeMX 实际生成的系统时钟是 170 MHz。计时常量和实际硬件存在 ~6% 偏差，需后续同步修正。

### 1.3 三相 PWM：TIM1

| 参数 | 值 | 说明 |
|------|-----|------|
| 定时器 | TIM1（高级控制定时器） | APB2 |
| 预分频器 | 0 | 计数时钟 = 170 MHz |
| 计数模式 | 中心对齐模式 3 | 上下计数，对称 PWM |
| **ARR（周期）** | **7999** | |
| **PWM 频率** | **170 MHz / (2 × 8000) = 10.625 kHz** | 94 µs 半周期 |
| RCR（重复计数器） | **2** | 每 3 个 PWM 周期产生一次更新事件 |
| 死区时间 | **120 ticks** ≈ 1.41 µs | 死区时钟 = 170 MHz / 2 = 85 MHz |
| 刹车输入 | **COMP1 输出** | 硬件过流自动关断 PWM |
| 刹车极性 | 高电平有效 | |
| 刹车滤波 | 2 个时钟周期 | |
| AOE（自动输出使能） | 禁用 | 由软件在 `apply_pwm_timings()` 中逐周期控制 |

**PWM 输出引脚**：

| 相 | 高侧 | 低侧（互补） |
|----|------|-------------|
| A 相 | PA8 (TIM1_CH1, AF6) | PB13 (TIM1_CH1N, AF6) |
| B 相 | PA9 (TIM1_CH2, AF6) | PB14 (TIM1_CH2N, AF6) |
| C 相 | PA10 (TIM1_CH3, AF6) | PB15 (TIM1_CH3N, AF4) |

**TIM1 CH4** 配置为 PWM2 模式，Pulse = 7998，主输出触发源为 `OC4REF`，用于触发 ADC 注入转换。这使得 ADC 采样时刻精准对齐 PWM 周期的指定位置。

**TIM1 中断优先级**：

| 中断 | NVIC 优先级 | 用途 |
|------|------------|------|
| TIM1_UP_TIM16_IRQn | **5** | PWM 更新 + 编码器采样 + 软触发控制环 |
| TIM1_BRK_TIM15_IRQn | 5 | 刹车/故障处理 |
| TIM1_CC_IRQn | 5 | 捕获比较 |
| TIM1_TRG_COM_TIM17_IRQn | 15 | HAL 时基（SysTick 替代） |

### 1.4 控制环软中断：TIM8_UP

**TIM8 不是真正的硬件定时器**——它被"借用"了一个中断向量号：

```cpp
#define ControlLoop_IRQHandler  TIM8_UP_IRQHandler
#define ControlLoop_IRQn        TIM8_UP_IRQn
```

- **优先级**：6（低于 TIM1_UP 的 5，高于 FreeRTOS syscall 阈值 5）
- **触发方式**：`NVIC->STIR = TIM8_UP_IRQn`（软件触发中断寄存器）
- **为什么不直接放在 TIM1 ISR 里**：控制环包含浮点 FOC 运算、PID、SVPWM，耗时不确定。如果全部放在高优先级 TIM1 ISR 里，会阻塞其他外设中断。两级分离保证采样 jitter 最低。

### 1.5 中断两级架构

```
TIM1 更新事件（硬件）
    │
    ├── TIM1_UP ISR（优先级 5，高）
    │     ├── sampling_cb()          ← 只采样，极快
    │     │     └── encoder.sample_now()
    │     └── NVIC->STIR = TIM8_UP_IRQn   ← 软触发下一级
    │
    └── TIM1_UP ISR 返回
           │
           └── TIM8_UP ISR（优先级 6，低，被软触发）
                 ├── fetch_and_reset_adcs()    ← 读 ADC 电流
                 ├── current_meas_cb()          ← 电流换算
                 ├── control_loop_cb()          ← FOC + PID + SVPWM
                 ├── dc_calib_cb()              ← DC 偏置校准
                 └── pwm_update_cb()            ← 写 CCR 寄存器
```

### 1.6 三相电流检测

**拓扑：真·三分流电阻，片上运放**

| 相 | 运放 | 输入引脚 | 输出引脚 | ADC 通道 | ADC 数据寄存器 |
|----|------|---------|---------|---------|---------------|
| A 相 | OPAMP1 | PA1 (+), PA3 (-) | PA2 | ADC1_IN3 | ADC1 JDR1 |
| B 相 | OPAMP2 | PA7 (+), PA5 (-) | PA6 | ADC2_IN3 | ADC2 JDR1 |
| C 相 | OPAMP3 | PB0 (+), PB2 (-) | PB1 | ADC1_IN12 | ADC1 JDR2 |

**ADC 配置**：

| 参数 | 值 |
|------|-----|
| 分辨率 | 12-bit（0~4095） |
| ADC 时钟 | 42.5 MHz（SYSCLK /4） |
| 注入采样时间 | 6.5 周期 ≈ 153 ns |
| 总转换时间 | 19 周期 ≈ 447 ns |
| 触发源 | TIM1 TRGO（OC4REF 上升沿） |
| 参考电压 | 3.3V |

**电流换算公式**：

```
adc_balanced  = ADC_raw - 2048
amp_out_V     = 3.3 / 4096 × adc_balanced
shunt_V       = amp_out_V / opamp_gain
current       = shunt_V / 0.001Ω   (= shunt_V × 1000)
```

**关键参数**：

| 参数 | 值 | 说明 |
|------|-----|------|
| 分流电阻 | **0.001 Ω**（1 mΩ） | `SHUNT_RESISTANCE` |
| 电流有效范围 | ADC 62~4036 | 对应 0.05V~3.25V 运放输出 |
| 最大电流（默认） | 60 A | `requested_current_range` |
| 过流跳闸点 | 18 A | `current_lim(10A) + current_lim_margin(8A)` |

**DC 偏置校准**：一阶 IIR 滤波器，时间常数 0.2s，需连续采集 1.5s 后有效。每相偏移不得超过 `0.1 × max_allowed_current`。

### 1.7 硬件过流保护链：COMP1 + DAC3

```
分流电阻 → OPAMP3 (Phase C 电流放大)
                │
                ▼
           PB1 ──► COMP1 正输入端
                        │
        DAC3_CH1 ──► COMP1 负输入端（阈值 = 3000/4095 × 3.3V ≈ 2.42V）
                        │
                        ▼ Phase C 电流超过阈值时 COMP1 输出高
                        │
           ┌────────────┼────────────┐
           ▼                         ▼
    TIM1 Break 输入           COMP1_2_3 中断
    （硬件立即关 PWM）          （软件记录故障）
```

- **DAC3 阈值**：3000 → 2.42V，对应约 24.2A（假设增益 20V/V）
- **刹车滤波**：2 个时钟周期 → 23.5 ns
- **从过流到 PWM 关断**：纯硬件路径 < 100 ns

### 1.8 编码器接口：TIM4

| 参数 | 值 |
|------|-----|
| 定时器 | TIM4 |
| 预分频器 | 15（计数时钟 = 170/16 = 10.625 MHz） |
| 模式 | 霍尔传感器模式 |
| 输入滤波 | 10 |
| 最大 CPR | 65535 |

**引脚**：
| 功能 | 引脚 | 复用 |
|------|------|------|
| TIM4_CH1（Hall A / Enc A） | PB6 | AF2 |
| TIM4_CH2（Hall B / Enc B） | PB7 | AF2 |
| TIM4_CH3（Hall C / Enc Z） | PB8 | AF2 |

支持五种编码器模式：增量式（ABZ）、霍尔、Sin/Cos 模拟、SPI 绝对式（5 种子型号：AMS/CUI/AEAT/RLS/MA732）。

### 1.9 SPI3：绝对编码器

| 参数 | 值 |
|------|-----|
| 外设 | SPI3 |
| 模式 | 主模式 |
| 方向 | 单线双向（仅 MOSI，无 MISO 引脚） |
| 数据位 | 4-bit |
| 时钟 | 42.5 MHz（170 MHz /4） |
| 引脚 | PB3 (SCK, AF6), PB5 (MOSI, AF6) |

> **⚠️ 注意**：当前 SPI3 配置 4-bit 数据位且无 MISO 引脚，可能是待验证的中间状态。4-bit 模式通常用于特定编码器的 SPI 帧协议（如 TLE5012 的 16-bit SSC）。完整恢复时需按目标编码器重新配置。

### 1.10 通信接口

| 接口 | 外设 | 引脚 | 状态 |
|------|------|------|------|
| **USB** | USB Device CDC | PA11 (DM), PA12 (DP) | 硬件已初始化，`start_usb_server()` 为桩 |
| **UART** | USART3 | PB10 (TX), PB11 (RX) | 115200/8N1，ASCII 输出可用，协议服务为桩 |
| **CAN** | FDCAN1 | 待定 GPIO | HAL 模块编译关闭，CAN 协议栈为桩 |
| **SWD** | — | PA13 (SWDIO), PA14 (SWCLK) | 调试接口 |

### 1.11 GPIO / LED / 按钮

| 功能 | 引脚 | 逻辑 |
|------|------|------|
| LED1 | PC6 | 低电平点亮 |
| LED2 | PC4 | 高电平点亮 |
| Button1 | PC10 | EXTI 上升沿 |
| Button2 | PC11 | EXTI 上升沿 |
| Button3 | PC13 | EXTI 上升沿 → 清除错误 + 硬件故障 |
| DAC1 输出 | PA4 | 预留调试模拟输出 |

### 1.12 NVM 配置存储

Flash 最后 16 KB 用作配置持久化：

| 区域 | 地址 | 大小 |
|------|------|------|
| 应用代码 | 0x08000000 - 0x0801BFFF | 112 KB |
| NVM 槽位 0 | 0x0801C000 - 0x0801DFFF | 8 KB |
| NVM 槽位 1 | 0x0801E000 - 0x0801FFFF | 8 KB |

**机制**：双槽乒乓交替 + CRC16 + Magic Number 校验。每次保存选择不活跃的槽擦除后写入，Header 含 version/sequence/length/magic。sequence 号大的槽位优先加载。等效写入寿命：2 × 10k = 20k 次。

### 1.13 硬件加速器

| 模块 | 状态 |
|------|------|
| **CORDIC** | 硬件已初始化（DMA1_CH1），FOC 未使用 |
| **FMAC** | 硬件已初始化，未使用 |
| **CRC** | 用于 NVM 的 CRC16 校验 |
| **DMA** | DMA1_CH1 关联 CORDIC_READ，无其他 DMA 流 |

---

## 2. 为什么选择这样的模式

### 2.1 为什么用 STM32G431 而不是 STM32F405？

| 考量 | 选择 |
|------|------|
| **片上模拟外设** | G4 内置 3 个 OPAMP + 2 个 COMP + 3 个 DAC，省掉了 DRV8301 级别的外部芯片 |
| **成本** | G431CBU3 比 F405RGT6 便宜，封装更小（QFN48 vs LQFP64） |
| **数学加速** | CORDIC + FMAC 硬件加速三角函数和滤波，适合 FOC |
| **代价** | Flash 128KB vs 1MB，RAM 32KB vs 192KB——内存严重受限 |

### 2.2 为什么用三分流电阻而不是两分流？

原始 ODrive v3 只有两路电流采样（DRV8301 内置 2 个运放），G4 有三个片上运放，天然支持**真·三分流电阻**：

- **优点**：不需要避开 PWM 边沿的死区计算，SVPWM 调制比可达 100%（两分流方案只能约 75%）
- **代价**：多一个分流电阻和运放外围电路

### 2.3 为什么用两级中断架构？

```
高优先级 ISR → 只采样（编码器 + 触发 ADC）
低优先级 ISR → FOC 运算（Clarke/Park/PID/SVPWM）
```

- **原因 1**：FOC 运算含浮点、条件分支，耗时不确定。放在高优先级 ISR 会导致其他外设中断延迟
- **原因 2**：采样时刻必须精准对齐 PWM 边沿，不能有任何 jitter
- **原因 3**：低优先级 ISR（6）仍高于 FreeRTOS syscall 阈值（5），不能调用 FreeRTOS API——这保证了控制环的硬实时性

### 2.4 为什么用中心对齐 PWM 模式 3？

中心对齐模式的优势：
- SVPWM 的零矢量自然分布到 PWM 周期的两端
- 电流采样可以在 PWM 周期中心进行（远离开关边沿噪声）
- 谐波特性优于边沿对齐模式

模式 3（而非模式 1）的选择：模式 3 在计数器上溢时产生更新事件并设置所有输出，与 TIM1 CH4 的 ADC 触发时序配合更自然。

### 2.5 为什么 COMP1 只监测 C 相而不是三相？

- 这是权衡：硬件比较器只有 1 个通道连接了 DAC3
- 三相电流在正常运行时是对称的，C 相过流通常意味着三相都过流
- 软件层面额外对所有三相做 `Inorm` 检查，弥补硬件单相监测的不足

### 2.6 为什么栅极驱动用软件桩（G4GateDriver）？

`G4GateDriver` 当前是空的桩实现——`config()` 直接 pass-through，无 SPI 通信，无故障寄存器读取。原因：
- 当前硬件使用的是**分立栅极驱动器 + 片上运放**的组合，没有 DRV8301 那样的智能栅极驱动芯片
- 过流保护完全由 COMP1+TIM1 Break 硬件路径实现，不需要软件轮询故障寄存器
- 运放增益由外部电阻网络决定，不需要软件配置

### 2.7 为什么控制频率只有约 3.3 kHz？

```
控制频率 = 170 MHz / (2 × 8000 × 3) = 3.54 kHz
            ↑         ↑       ↑
          时钟    中心对齐  RCR+1
```

- RCR=2 意味着每 3 个 PWM 周期才执行一次控制环
- 这低于典型 FOC 的 8-16 kHz 控制频率
- **原因**：CPU 在 170 MHz 下每个控制周期只有 ~48,000 个时钟周期可用。FOC 全套运算（含浮点 sin/cos/atan2、3 个 PI 环、SVPWM）在这个预算内刚好够用。G4 没有 FPv5 双精度，单精度浮点靠硬件但仍有开销
- **改进方向**：迁移到 CORDIC 硬件加速 sin/cos/atan2 后，有望提升控制频率到 5-10 kHz

### 2.8 为什么 CAN / USB / UART 协议都是桩？

ODrive 原版的 Fibre 通信协议栈（JSON/ASCII 命令解析、端点树、属性反射）依赖于大量的 C++ 模板和 RTTI，在 32KB RAM 的环境下无法完整运行。当前策略是：
- **CAN**：优先恢复，因为它是机器人/多轴系统中最重要的实时通信总线
- **USB/UART**：低优先级，仅在调试时使用 printf 重定向
- 桩函数保留接口签名不变，保证上层代码无需修改

---

## 3. 软件配置详解

### 3.1 控制环执行序列

`control_loop_cb()` 中每个周期按固定顺序执行以下步骤：

```
1. reset 所有 OutputPort       ← 标记数据"陈旧"
2. uart_poll()                  ← 当前为空
3. oscilloscope_.update()       ← 示波器采样（trigger_src = nullptr，禁用）
4. 限位开关更新 (endstop)
5. 系统检查 (do_checks)         ← 过压/欠压/看门狗
6. 热敏电阻更新 (thermistor)
7. 编码器更新 (encoder.update)  ← 从 raw count 算出位置/速度
8. 无感估算器更新 (sensorless)  ← 非线性观测器
9. 控制器更新 (controller)      ← 位置/速度/力矩 PID 级联
10. 开环控制器更新 (open_loop)
11. 电机状态更新 (motor.update) ← 状态机
12. 电流环更新 (current_control)← FOC + PI + SVPWM
13. 通知轴线程 (osSignalSet)
```

每一步都用 `MEASURE_TIME()` 包裹，统计最差执行时间，通过 CAN 对外暴露。

### 3.2 数据流：InputPort / OutputPort

`component.hpp` 中的 `OutputPort<T>` 是本项目的核心数据流抽象：

```cpp
reset()     → age++       // 标记数据"过期"
operator=() → age = 0     // 写入新数据，标记"新鲜"
present()   → age==0 ? 值 : nullopt   // 只有本周期的数据才返回
```

每个控制周期开始时全部 `reset()`，下游通过 `present()` 判断上游是否产生了数据。如果连续多次返回 `nullopt`，说明数据链路断了一环。

### 3.3 轴状态机

`Axis::run_state_machine_loop()` 在每个轴的独立 FreeRTOS 线程中运行，状态通过 `task_chain_` 队列顺序执行：

```
外部请求 → 组装 task_chain_
    │
    ├── MOTOR_CALIBRATION      测量相电阻 + 相电感
    ├── ENCODER_INDEX_SEARCH   找编码器 Z 相脉冲
    ├── ENCODER_OFFSET_CALIBRATION  校准编码器偏置角
    ├── HOMING                 回零
    └── CLOSED_LOOP_CONTROL    闭环运行 ★
           │
           └── 循环执行直到 disarm 或错误
```

状态推进用 `std::rotate` 左移——成功一个就自动进入下一个，失败就全清空回 IDLE。

### 3.4 FOC 算法链路

```
三相电流 Ia,Ib,Ic
    │
    ├── DC Offset 去除
    │
    ├── Clarke 变换 (等幅值形式)
    │     Iα = Ia
    │     Iβ = (Ib - Ic) / √3
    │
    ├── Park 变换（相位提前补偿）
    │     Id =  cos(θ) × Iα + sin(θ) × Iβ
    │     Iq = -sin(θ) × Iα + cos(θ) × Iβ
    │
    ├── PI 电流控制（dq 坐标系）
    │     Vd_out = PI(Id_ref - Id) + 前馈
    │     Vq_out = PI(Iq_ref - Iq) + 前馈
    │     饱和处理：调制比上限 0.8 × √3/2 = 0.693
    │
    ├── 反 Park 变换（相位提前补偿）
    │     Vα = cos(θ') × Vd - sin(θ') × Vq
    │     Vβ = sin(θ') × Vd + cos(θ') × Vq
    │
    └── SVPWM（六扇区空间矢量调制）
         → 三路 PWM 占空比 (tA, tB, tC)
         → 写入 TIM1 CCR1/2/3
```

### 3.5 控制模式

| 模式 | 级联结构 |
|------|---------|
| **力矩控制** | 输入 → 电流设定 → PI 电流环 → SVPWM |
| **速度控制** | 输入 → PI 速度环 → 力矩设定 → PI 电流环 → SVPWM |
| **位置控制** | 输入 → P 位置环 → 速度设定 → PI 速度环 → PI 电流环 → SVPWM |
| **轨迹控制** | 梯形速度规划器 → 位置设定 → ... |

### 3.6 保护功能

| 保护 | 机制 | 响应时间 |
|------|------|---------|
| **硬件过流** | COMP1 + TIM1 Break | < 100 ns |
| **软件过流** | `Inorm² > (Ilim + Imargin)²` 每周期检查 | < 282 µs |
| **过压** | `Vbus > 1.07 × 24V = 25.68V` | < 282 µs |
| **欠压** | `Vbus < 0V`（默认关闭） | < 282 µs |
| **看门狗** | `watchdog_timeout × current_meas_hz` 倒计数 | 可配置 |
| **转速保护** | `vel_estimate > vel_limit × 1.2` | < 282 µs |
| **飞车检测** | `P_mech < -10W && P_elec > +10W`（180° 偏置错位） | < 282 µs |
| **栈溢出** | `vApplicationStackOverflowHook` → disarm + 死循环 | 瞬时 |

### 3.7 FreeRTOS 任务布局

| 任务/中断 | 优先级 | 栈大小 | 功能 |
|----------|--------|--------|------|
| **TIM1_UP ISR** | NVIC 5 | — | 采样 + 触发控制环 |
| **TIM8_UP ISR** | NVIC 6 | — | FOC 控制环 |
| **Axis 线程** | osPriorityHigh | 2048 B | 状态机 |
| **DefaultTask** | osPriorityNormal | 2048 B | 启动初始化 |
| **USB 线程** | — | 512 B | USB CDC |
| **UART 线程** | — | 512 B | 串口通信 |
| **CAN 线程** | — | — | CAN 总线（桩） |
| **Analog 线程** | osPriorityLow | 1024 B | 100Hz 模拟采样 |

**FreeRTOS 堆**：12 KB（`configTOTAL_HEAP_SIZE = 12 × 1024`），heap_4 算法。

### 3.8 配置持久化：ConfigManager

```
save 流程（两趟）：
  1. prepare_store()     第一趟：只量尺寸 + 算 CRC
  2. write() × N         不写 Flash，只累加 offset
  3. start_store()       检查容量 → NVM_start_write
  4. write() × N         第二趟：真正写 Flash
  5. finish_store()      写 CRC + NVM_commit

load 流程：
  1. start_load()        NVM_init → 选最优槽位
  2. read() × N          顺序反序列化 + 累加 CRC
  3. finish_load()       比对 CRC，不一致则拒绝
```

---

### 3.9 控制入口与执行流

项目只有一个活跃的运行时路径（ODrive 路径），按**启动 → 中断 → 任务 → 控制**三层展开。

#### 第一层：启动链

```
上电复位
    │
    ├── early_start_checks()         ← main.cpp:642   (DFU cookie 检查)
    │
    ├── main()                       ← main.cpp:688   硬件主入口
    │     ├── system_init()          ← board.cpp:280  (时钟 + HAL)
    │     ├── config_manager.start_load()              (选 NVM 最优槽位)
    │     ├── config_read_all()      ← main.cpp:126   (从 Flash 加载配置到 struct)
    │     ├── config_manager.finish_load()             (CRC 校验)
    │     ├── config_apply_all()     ← main.cpp:185   (配置生效到硬件)
    │     └── board_init()           ← board.cpp:~300
    │           ├── NVIC 优先级：TIM1_UP=5, ControlLoop=6
    │           ├── OPAMP/COMP/DAC 校准和启动
    │           └── start_timers()   ← board.cpp:342  (TIM1 PWM + ADC 注入)
    │
    └── osKernelStart() → FreeRTOS 调度器启动
                              │
                              └── rtos_main()            ← main.cpp:564
                                    ├── MX_USB_DEVICE_Init()
                                    ├── start_general_purpose_adc()
                                    ├── start_adc_pwm()   ← 启用 TIM1 中断
                                    ├── start_analog_thread()  ← 100Hz 后台任务
                                    ├── 等待 2s DC 校准收敛
                                    └── axis[0].start_thread() ← 启动轴状态机线程
```

#### 第二层：硬实时 ISR 链（控制循环核心，每 ~282µs 一拍）

```
TIM1 更新事件（硬件 PWM 周期边界）
    │
    ├── TIM1_UP_TIM16_IRQHandler        ← stm32g4xx_it.c
    │     └── odrive_tim1_update_irqhandler()   ← board.cpp:371  ★ 入口 A
    │           ├── counting_down?
    │           │     ├── NO  → odrv.sampling_cb()  (只采样，极快)
    │           │     │          └── encoder.sample_now() ← encoder.cpp:477
    │           │     └── YES → TIM1 CCR = 50%   (安全 fallback)
    │           └── NVIC->STIR = ControlLoop_IRQn    ← 软触发下级
    │
    └── ControlLoop_IRQHandler (TIM8_UP)   ← board.cpp:414  ★ 入口 B
          ├── fetch_and_reset_adcs()        ← 读三相 ADC JDR 寄存器
          ├── motors[0].current_meas_cb()   ← motor.cpp:600  ★ 入口 C
          │     ├── 扣 DC 偏置
          │     ├── Inorm 过流检查
          │     └── 电流送入 control_law_.on_measurement()
          ├── odrv.control_loop_cb()        ← main.cpp:404  ★ 入口 D
          │     ├── MEASURE_TIME(control_loop_misc)
          │     │     ├── reset 所有 OutputPort（数据新鲜度门卫）
          │     │     ├── do_fast_checks()  （过压/欠压）
          │     │     └── oscilloscope_.update()
          │     ├── MEASURE_TIME(control_loop_checks)  ← 看门狗/错误锁存
          │     ├── MEASURE_TIME(encoder_update)       ← 位置/速度 PLL
          │     ├── MEASURE_TIME(sensorless_estimator) ← 非线性观测器
          │     ├── MEASURE_TIME(controller_update)    ← 位置/速度/力矩 PID
          │     ├── MEASURE_TIME(motor_update)         ← 电机状态机
          │     └── MEASURE_TIME(current_controller)   ← FOC + PI + SVPWM
          ├── motors[0].dc_calib_cb()       ← motor.cpp:667  ★ 入口 E
          │     └── IIR 追踪三相 DC 偏置（τ=0.2s）
          └── motors[0].pwm_update_cb()     ← motor.cpp:686  ★ 入口 F
                └── control_law_->get_output() → TIM1 CCR1/2/3
```

#### 第三层：FreeRTOS 任务链

```
rtos_main 创建的后台任务：
    │
    ├── axis[0].start_thread()                   ← axis.cpp:99  ★ 入口 G
    │     └── Axis::run_state_machine_loop()      ← axis.cpp:456
    │           ├── 组装 task_chain（按 requested_state_）
    │           ├── switch (current_state_)
    │           │     ├── MOTOR_CALIBRATION → 测电阻+电感
    │           │     ├── ENCODER_OFFSET_CALIBRATION → 偏置角校准
    │           │     ├── CLOSED_LOOP_CONTROL → 闭环运行
    │           │     └── IDLE → 空转等请求
    │           └── std::rotate 左移推进 / fill UNDEFINED 清空
    │
    ├── analog_thread (osPriorityLow, 100Hz)      ← low_level.cpp  ★ 入口 H
    │     ├── poll_regular_channels()
    │     │     ├── ADC1_IN11 (模拟输入) 软件轮询
    │     │     └── ADC2_IN1 (VBUS 电压) 软件轮询
    │     └── odrive_background_task_1ms()        ← board.cpp:500
    │           ├── TIM1 break 故障检查
    │           └── set_status_led()
    │
    ├── USB/UART/CAN 通信任务 (桩，当前不做事)
    │
    └── FreeRTOS 钩子：
          ├── vApplicationIdleHook()              ← main.cpp:305  ★ 入口 I
          │     └── 采样系统统计（栈高水位/堆/优先级）
          └── vApplicationStackOverflowHook()     ← main.cpp:293
                └── 全部 disarm + 死循环
```

#### 关键入口函数速查表

| # | 函数 | 文件:行号 | 角色 | 上下文 |
|---|------|----------|------|--------|
| A | `odrive_tim1_update_irqhandler()` | [board.cpp:371](Odriver/Port/Board/board.cpp#L371) | PWM 定时器 ISR，编码器采样 + 软触发控制环 | TIM1 硬件中断 (NVIC 5) |
| B | `ControlLoop_IRQHandler()` | [board.cpp:414](Odriver/Port/Board/board.cpp#L414) | 控制环 ISR 顶层调度 | TIM8 软件触发中断 (NVIC 6) |
| C | `Motor::current_meas_cb()` | [motor.cpp:600](Odriver/MotorControl/motor.cpp#L600) | ADC→电流换算，过流检查，送入控制律 | B 中调用 |
| D | `ODrive::control_loop_cb()` | [main.cpp:404](Odriver/Port/Application/product_main.cpp#L404) | 12 步控制环编排，所有子模块更新 | B 中调用 |
| E | `Motor::dc_calib_cb()` | [motor.cpp:667](Odriver/MotorControl/motor.cpp#L667) | DC 偏置 IIR 追踪 | B 中调用 |
| F | `Motor::pwm_update_cb()` | [motor.cpp:686](Odriver/MotorControl/motor.cpp#L686) | 从控制律取 PWM 占空比，写 CCR | B 中调用 |
| G | `Axis::run_state_machine_loop()` | [axis.cpp:456](Odriver/MotorControl/axis.cpp#L456) | 校准→闭环状态机 | 独立 FreeRTOS 线程 |
| H | `odrive_background_task_1ms()` | [board.cpp:500](Odriver/Port/Board/board.cpp#L500) | 慢速 ADC 轮询，LED，故障轮询 | analog 线程中调用 |
| I | `vApplicationIdleHook()` | [main.cpp:305](Odriver/Port/Application/product_main.cpp#L305) | 系统健康统计采集 | FreeRTOS idle 钩子 |

#### 控制流总览图

```
                    main() [启动]
                       │
                ┌──────┴──────┐
                ▼              ▼
          硬件 ISR          FreeRTOS 任务
       (硬件定时驱动)      (调度器驱动)
                │              │
      odrive_tim1_update  ┌───┼───┬──────────┐
           (NVIC 5)       │   │   │          │
             │            ▼   ▼   ▼          ▼
        sampling_cb    Axis  Analog CAN    USB/UART
             │         线程   线程   线程    线程
        NVIC->STIR  (状态机)(100Hz)(桩)     (桩)
             │
      ControlLoop_IRQ
           (NVIC 6)
             │
      ┌──────┼──────┬──────┐
      ▼      ▼      ▼      ▼
    current control dc_calib pwm
    _meas   _loop           _update
     _cb     _cb    _cb      _cb
```

**桩掉的 CAN/USB/UART 入口虽然函数调用存在但当前不做任何事**。`uart_poll()` 为空函数，`start_usb_server()` 为空函数，CAN `start_server()` 返回 false。

---

## 4. 原始 ODrive v3 硬件配置

### 4.1 MCU：STM32F405RGT6

| 参数 | 值 |
|------|-----|
| 内核 | ARM Cortex-M4F |
| 最大频率 | 168 MHz |
| Flash | 1 MB |
| SRAM | 192 KB（112 + 16 + 64 CCM） |
| 片上 OPAMP | **无** |
| 片上比较器 | **无** |
| 片上 DAC | **无** |
| 封装 | LQFP64 |

### 4.2 栅极驱动器：TI DRV8301

- **通信**：SPI3（PC10/PC11/PC12），16-bit 数据，~10 MHz
- **内置运放**：2 个分流放大器，可编程增益 10/20/40/80 V/V
- **过流保护**：内部比较器，跳闸点 ≈ 150A（100°C 时），锁存关断模式
- **故障检测**：nFAULT 引脚 + SPI 状态寄存器（14 种故障类型）
- **PWM 模式**：6x PWM（独立高/低侧控制）
- **放大器输出摆幅**：±1.35V（中点 1.65V）

### 4.3 电流检测：两分流电阻

- 分流电阻：**0.5 mΩ**（非 1 mΩ）
- 拓扑：两相电流测量，第三相由 `Ic = -(Ia + Ib)` 计算
- 限制：需避开 PWM 开关边沿，调制比上限约 75%

### 4.4 PWM

| 参数 | ODrive v3 值 |
|------|-------------|
| 定时器 | TIM1（F405 168 MHz） |
| PWM 频率 | ~20 kHz |
| 控制频率 | ~8 kHz |
| 两轴 | TIM1 (M0) + TIM8 (M1) |

### 4.5 通信

| 接口 | 状态 |
|------|------|
| **USB** | USB OTG FS，全功能 Fibre 协议（JSON/ASCII/CBOR） |
| **CAN** | bxCAN1（PB8 RX, PB9 TX），CAN Simple 协议 |
| **UART** | USART3（PB10 TX, PB11 RX），ASCII 协议 |
| **I2C** | I2C1，外设扩展 |

### 4.6 NVM

- 两个 128 KB Flash 扇区（Sector 10 和 11）
- 乒乓方案 + 位图分配表
- 支持增量追加写入，扇区满后才擦除

### 4.7 编码器

- 两个独立编码器接口：TIM3 (M0) + TIM4 (M1)
- 支持增量/霍尔/SPI 绝对式
- Z 相索引脉冲由独立 GPIO 捕获

---

## 5. 两者差距对比

### 5.1 硬件层面

```
原始 ODrive v3 (F405 + DRV8301):

  STM32F405         DRV8301          MOSFET 桥
  ┌────────┐      ┌──────────┐      ┌────────┐
  │ TIM1 ──┼─────►│ 6x PWM   │─────►│ 6 MOSFET│──► 电机
  │        │      │          │      └────────┘
  │ ADC1 ◄─┼──────┤ 2x AMP   │◄── 2 个分流电阻
  │ ADC2 ◄─┼──┐   │          │
  │        │  │   │ SPI 配置  │◄── SPI3
  │        │  │   │ nFAULT ───┼──► GPIO 中断
  │        │  │   │ COMP OCP  │──► TIM1 Break (可选)
  └────────┘  │   └──────────┘
              │   外部比较器/分压
              └── Vbus 测量

STM32G4 (本项目):

  STM32G431            分立栅极驱动       MOSFET 桥
  ┌────────────┐      ┌──────────┐      ┌────────┐
  │ TIM1 ──────┼─────►│ 6x Gate  │─────►│ 6 MOSFET│──► 电机
  │            │      └──────────┘      └────────┘
  │ OPAMP1 ────┼─── A 相电流 ← 1# 分流电阻
  │ OPAMP2 ────┼─── B 相电流 ← 2# 分流电阻
  │ OPAMP3 ────┼─── C 相电流 ← 3# 分流电阻
  │            │           │
  │ ADC1 ◄─────┼─── A+C 相 │
  │ ADC2 ◄─────┼─── B 相   │
  │            │           │
  │ COMP1 ◄────┼─── C 相过流比较
  │ DAC3 ──────┼──► 过流阈值
  │            │
  │ TIM4 ◄─────┼─── Hall/Encoder
  └────────────┘
```

**核心变化**：DRV8301 的所有功能被 STM32G4 的片上模拟外设替代了。

### 5.2 软件层面

| 模块 | ODrive v3 (F405) | 本项目 (G431) | 状态 |
|------|-----------------|---------------|------|
| **栅极驱动** | `Drv8301` 类：SPI 配置增益、读故障寄存器 | `G4GateDriver`：空桩 | ⚠️ 桩 |
| **电流检测** | 2 分流，DRV8301 内置运放，增益可编程 | 3 分流，片上运放，增益由外部电阻定 | ✅ 已适配 |
| **过流保护** | DRV8301 内部比较器 + nFAULT 引脚 | COMP1 + DAC3 + TIM1 Break | ✅ 已适配 |
| **PWM** | TIM1, 168MHz, ~20kHz, RCR=1 | TIM1, 170MHz, ~10.6kHz, RCR=2 | ⚠️ 降频 |
| **控制频率** | ~8 kHz | ~3.3 kHz | ⚠️ 降频 |
| **编码器** | TIM3(M0) + TIM4(M1) + GPIO Z pulse | TIM4（单轴），无独立 Z pulse | ⚠️ 简化 |
| **CAN** | bxCAN1, CAN Simple 协议完整 | FDCAN1 硬件存在，协议栈桩 | ❌ 未实现 |
| **USB** | 全功能 Fibre 协议（JSON/ASCII/CBOR） | 硬件初始化，协议栈桩 | ❌ 未实现 |
| **UART** | ASCII 协议完整 | printf 可用，协议栈桩 | ❌ 未实现 |
| **NVM** | 2 × 128KB 扇区，位图追加写 | 2 × 8KB 槽位，整槽擦写 | ⚠️ 适配但容量小 |
| **CORDIC** | 不存在 | 硬件存在但 FOC 未用 | ⚠️ 未使用 |
| **两轴** | 支持 | 单轴（`AXIS_COUNT=1`） | ❌ 未实现 |
| **刹车电阻** | PWM 控制完整 | 桩函数 | ❌ 未实现 |
| **LED** | v4 RGB 呼吸灯，v3 GPIO 开关 | GPIO 开关（v3 兼容） | ✅ 已实现 |
| **系统监控** | 任务栈/堆/优先级统计 | 同上，每 idle 周期更新 | ✅ 已实现 |

### 5.3 内存约束

这是最关键的差异：

| | ODrive v3 | 本项目 |
|------|-----------|--------|
| Flash 总量 | 1 MB | 128 KB |
| Flash 可用（扣 NVM） | ~744 KB | 112 KB |
| RAM 总量 | 192 KB | 32 KB |
| CCM RAM | 64 KB | 10 KB |
| FreeRTOS 堆 | 可设很大 | 仅 12 KB |
| **当前 RAM 使用率** | 低 | **97.71%**（32016/32768） |

**因为内存极度紧张而做的取舍**：
- Fibre 协议栈（端点树 + 属性反射）编译但功能裁剪
- 示波器缓冲区从 4096 样本可能还需进一步压缩
- 防齿槽 torque 表被移除
- 很多功能预留了接口但实现为桩

---

## 6. 关键差异总结表

| 维度 | ODrive v3 | 本项目 | 影响 |
|------|-----------|--------|------|
| **MCU** | STM32F405RGT6 | STM32G431CBU3 | — |
| **CPU 频率** | 168 MHz | 170 MHz | 相当 |
| **Flash/RAM** | 1MB/192KB | 128KB/32KB | **严重受限** |
| **栅极驱动** | DRV8301 (SPI 智能芯片) | 分立栅极驱动 | 简化，无 SPI 配置 |
| **电流检测** | 2 分流 (DRV8301 AMP) | 3 分流 (片上 OPAMP) | **更优** |
| **过流保护** | DRV8301 内部 | COMP1+ DAC3+ Break | 相当 |
| **运放增益** | 可编程 10/20/40/80 | 固定（外部电阻） | 不够灵活 |
| **PWM 频率** | ~20 kHz | ~10.6 kHz | 较低 |
| **控制频率** | ~8 kHz | ~3.3 kHz | **明显更低** |
| **轴数** | 2 | 1 | 功能减半 |
| **CAN** | bxCAN, 协议完整 | FDCAN, 桩 | **不可用** |
| **USB/UART** | 协议完整 | 桩 | **调试困难** |
| **NVM** | 256 KB 扇区追加写 | 16 KB 双槽整擦 | 容量小 |
| **编码器 Z 脉冲** | 专用 GPIO 捕获 | 无独立引脚 | 功能受限 |
| **刹车电阻** | 完整 PWM 控制 | 桩 | **不可用** |
| **硬件加速** | 无 | CORDIC/FMAC/CRC | **未利用** |

---

## 附录：快速参考

### 关键文件索引

| 文件 | 内容 |
|------|------|
| `Odriver/Port/Board/board.h` | 硬件常量（时钟、PWM、ADC、引脚映射） |
| `Odriver/Port/Board/board.cpp` | 硬件初始化、ISR、ADC 采样、控制环 |
| `Odriver/Port/g4_gate_driver.hpp` | 栅极驱动桩 |
| `Odriver/Port/Application/product_main.cpp` | 入口、配置管理、控制环回调 |
| `Odriver/MotorControl/foc.cpp` | Clarke/Park/SVPWM/电流 PI |
| `Odriver/MotorControl/controller.cpp` | 位置-速度-力矩级联控制 |
| `Odriver/MotorControl/motor.cpp` | 电机校准、ARM/DISARM、电流测量 |
| `Odriver/MotorControl/encoder.cpp` | 编码器采样、速度估计、校准 |
| `Odriver/MotorControl/axis.cpp` | 状态机、lock-in spin、Homing |
| `Odriver/MotorControl/component.hpp` | InputPort/OutputPort 数据流原语 |
| `Odriver/MotorControl/task_timer.hpp` | 性能测量 MEASURE_TIME |
| `Core/Src/tim.c` | CubeMX TIM1/TIM4/TIM17 配置 |
| `Core/Src/adc.c` | CubeMX ADC1/ADC2 配置 |
| `Core/Src/opamp.c` | CubeMX OPAMP1/2/3 配置 |
| `Core/Src/comp.c` | CubeMX COMP1 配置 |
| `Core/Src/dac.c` | CubeMX DAC1/DAC3 配置 |
| `Odriver/Port/Storage/nvm_g4_flash.c` | G4 NVM 实现 |
| `Odriver/MotorControl/nvm_config.hpp` | ConfigManager 高层封装 |

### 关键调试变量

```
odrv.n_evt_sampling_          ← 采样事件计数
odrv.n_evt_control_loop_      ← 控制环事件计数
odrive_board_adc_debug.*       ← ADC 调试结构
motors[0].current_meas_        ← 当前测量电流
motors[0].DC_calib_            ← DC 偏置校准值
motors[0].n_evt_current_measurement_  ← 电流测量计数
task_times_.*.max_length_      ← 各子模块最差执行时间
```
