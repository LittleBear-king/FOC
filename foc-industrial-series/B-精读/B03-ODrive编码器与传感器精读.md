# ODrive编码器与传感器逐行源码精读

> **文档目标**：逐行解读ODrive固件中所有编码器与传感器相关源码，涵盖增量ABZ、Hall、SPI绝对值、Sincos四种编码器类型的完整数据流，以及限位开关、无传感器估算器的实现细节。
> **源码版本**：ODrive v0.5.x firmware  
> **目标MCU**：STM32F405RG @ 168MHz (Cortex-M4F + FPU)  
> **控制频率**：8kHz (encoder.update()每个控制周期调用一次)  
> **源码文件**：encoder.cpp (843行), encoder.hpp (154行), endstop.cpp (32行), endstop.hpp (47行), sensorless_estimator.cpp (108行), sensorless_estimator.hpp (31行), odrive-interface.yaml (encoder相关行1208-1249, 1582-1601)

---

## 目录

- [1. 编码器在FOC系统中的架构定位](#1-编码器在foc系统中的架构定位)
- [2. Encoder类整体架构与数据流](#2-encoder类整体架构与数据流)
- [3. 编码器模式枚举与MODE_FLAG_ABS设计](#3-编码器模式枚举与mode_flag_abs设计)
- [4. 配置系统：Config_t与自定义Setter](#4-配置系统config_t与自定义setter)
- [5. 增量编码器(INCREMENTAL)：TIMx正交解码](#5-增量编码器incrementaltimx正交解码)
- [6. Z相索引脉冲：index search与对齐机制](#6-z相索引脉冲index-search与对齐机制)
- [7. Hall传感器：6步换向解码与角度映射](#7-hall传感器6步换向解码与角度映射)
- [8. Hall极性校准：60°/120°排列自动识别](#8-hall极性校准60120排列自动识别)
- [9. Hall相位校准：边沿相位递归平均](#9-hall相位校准边沿相位递归平均)
- [10. Sincos编码器：ADC采样与atan2解算](#10-sincos编码器adc采样与atan2解算)
- [11. SPI绝对值编码器架构：仲裁器与DMA](#11-spi绝对值编码器架构仲裁器与dma)
- [12. AMS AS5047P/AS5048A协议逐bit解析](#12-ams-as5047pas5048a协议逐bit解析)
- [13. CUI AMT23xx协议与奇偶校验](#13-cui-amt23xx协议与奇偶校验)
- [14. RLS Orbis与MA732协议解析](#14-rls-orbis与ma732协议解析)
- [15. 编码器PLL：锁相环位置/速度估计](#15-编码器pll锁相环位置速度估计)
- [16. PLL增益计算与稳定性分析](#16-pll增益计算与稳定性分析)
- [17. 位置插值：亚计数精度相位估计](#17-位置插值亚计数精度相位估计)
- [18. offset calibration：偏移校准完整流程](#18-offset-calibration偏移校准完整流程)
- [19. direction find：编码器方向自动检测](#19-direction-find编码器方向自动检测)
- [20. run_index_search：Z相索引搜索](#20-run_index_searchz相索引搜索)
- [21. 编码器错误检测体系](#21-编码器错误检测体系)
- [22. sample_now()：统一采样入口](#22-sample_now统一采样入口)
- [23. update()：编码器主更新函数完整解读](#23-update编码器主更新函数完整解读)
- [24. 限位开关(Endstop)与传感器融合](#24-限位开关endstop与传感器融合)
- [25. 无传感器估算器(SensorlessEstimator)](#25-无传感器估算器sensorlessestimator)
- [26. 与VESC/MESC/SimpleFOC编码器实现横向对比](#26-与vescmescsimplefoc编码器实现横向对比)
- [27. STM32G431移植改进方案](#27-stm32g431移植改进方案)
- [28. 独立可运行代码段](#28-独立可运行代码段)

---


## 1. 编码器在FOC系统中的架构定位

### 1.1 在控制回路中的位置

编码器是整个FOC闭环系统的"眼睛"。在ODrive的架构中，Encoder对象属于每个Axis，位于控制回路的核心路径上：

```
┌─────────────────────────────────────────────────────────────────┐
│                       ODrive 单轴控制回路                         │
│                                                                 │
│  ┌──────────┐   ┌───────────┐   ┌──────────┐   ┌─────────────┐ │
│  │ Encoder  │──▶│Controller │──▶│  Motor   │──▶│   Motor     │ │
│  │(位置/速度)│   │  (PID)    │   │(扭矩设定) │   │(Phase/PWM)  │ │
│  └──────────┘   └───────────┘   └──────────┘   └─────────────┘ │
│       ▲              ▲                              │          │
│       │              │                              ▼          │
│       │         ┌────┴────┐                   ┌──────────┐    │
│       └─────────│ 相电流   │◀──────────────────│   ADC    │    │
│                │ 传感器   │                   │ (电流采样) │    │
│                └─────────┘                   └──────────┘    │
│                                                                 │
│  ┌──────────┐   ┌──────────────┐   ┌──────────────────────┐   │
│  │ Endstop  │   │Sensorless    │   │    MechanicalBrake   │   │
│  │(限位开关) │   │Estimator     │   │    (机械刹车)         │   │
│  └──────────┘   │(无传感器估算)  │   └──────────────────────┘   │
│                 └──────────────┘                                │
└─────────────────────────────────────────────────────────────────┘
```

### 1.2 中断层级与执行上下文

```
中断优先级 (数值越小优先级越高):
  NVIC_PRIO_LEVEL_0  ←  PWM/ADC 中断 (sampling_cb)
  NVIC_PRIO_LEVEL_1  ←  控制回路中断 (control_loop_cb) ← encoder.sample_now() 在这里
  NVIC_PRIO_LEVEL_2  ←  通信中断 (USB/UART/CAN)
  ...                ←  FreeRTOS 线程 ← encoder.update() 在这里 (通过Axis线程)
```

> **关键约束**：`sampling_cb()` 运行在最高优先级中断中，不能调用任何FreeRTOS API。`sample_now()`在TIM8更新中断（PRIO_LEVEL_1）中调用，而`update()`在Axis状态机线程中运行。两者通过`shadow_count_`、`tim_cnt_sample_`等成员变量共享数据，需要CRITICAL_SECTION保护。

### 1.3 编码器的核心职责

| 职责 | 函数 | 执行上下文 | 频率 |
|------|------|-----------|------|
| 原始传感器采样 | `sample_now()` | Timer中断 (LEVEL_1) | 8kHz |
| 位置/速度估计更新 | `update()` | Axis FreeRTOS线程 | 8kHz |
| 偏移校准 | `run_offset_calibration()` | 校准线程 | 一次性 |
| 方向检测 | `run_direction_find()` | 校准线程 | 一次性 |
| 索引搜索 | `run_index_search()` | 校准线程 | 一次性 |
| Hall极性校准 | `run_hall_polarity_calibration()` | 校准线程 | 一次性 |
| Hall相位校准 | `run_hall_phase_calibration()` | 校准线程 | 一次性 |
| PLL增益更新 | `update_pll_gains()` | 配置变更时 | 按需 |
| 预校准检查 | `check_pre_calibrated()` | 配置变更时 | 按需 |
| 健康检查 | `do_checks()` | 控制循环 | 8kHz |

### 1.4 输出端口 (OutputPort) 体系

ODrive使用InputPort/OutputPort信号线系统连接各组件。Encoder对外暴露5个输出端口：

| 端口名 | 类型 | 单位 | 含义 | 消费者 |
|--------|------|------|------|--------|
| `phase_` | OutputPort<float> | rad | 电气相位角 | Controller.PID, Motor.FOC |
| `phase_vel_` | OutputPort<float> | rad/s | 电气角速度 | Controller, Motor |
| `pos_estimate_` | OutputPort<float> | turn | 位置估计(圈) | 外部监测 |
| `vel_estimate_` | OutputPort<float> | turn/s | 速度估计(圈/秒) | 外部监测 |
| `pos_circular_` | OutputPort<float> | turn | 多圈累计位置 | Controller(环形模式) |

---


## 2. Encoder类整体架构与数据流

### 2.1 构造函数：硬件依赖注入

```cpp
// 文件: Firmware/MotorControl/encoder.hpp:57-59
Encoder(TIM_HandleTypeDef* timer, Stm32Gpio index_gpio,
        Stm32Gpio hallA_gpio, Stm32Gpio hallB_gpio, Stm32Gpio hallC_gpio,
        Stm32SpiArbiter* spi_arbiter);
```

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:6-13
Encoder::Encoder(TIM_HandleTypeDef* timer, Stm32Gpio index_gpio,
                 Stm32Gpio hallA_gpio, Stm32Gpio hallB_gpio, Stm32Gpio hallC_gpio,
                 Stm32SpiArbiter* spi_arbiter) :
        timer_(timer), index_gpio_(index_gpio),
        hallA_gpio_(hallA_gpio), hallB_gpio_(hallB_gpio), hallC_gpio_(hallC_gpio),
        spi_arbiter_(spi_arbiter)
{
}
```

> **逐行解读①**：构造函数采用**依赖注入模式**——所有硬件资源（Timer、GPIO、SPI仲裁器）通过构造函数参数传入，而非在Encoder内部硬编码。这使得Encoder成为与具体硬件引脚解耦的组件，便于单元测试和不同硬件版本的移植。
>
> **逐行解读②**：正交编码器接口并不要求必须使用高级定时器；STM32F405的多路定时器都可配置为Encoder模式。ODrive在该硬件版本中为两个Axis分别分配了两个增量编码器定时器：M0使用TIM3，M1使用TIM4；而TIM1和TIM8主要负责两路电机的三相PWM输出。
>
> **逐行解读③**：Hall传感器的A/B/C三路各自独立GPIO，分别传入。这使得Hall传感器的引脚配置可以灵活调整，无需修改Encoder类代码。

### 2.2 setup()：编码器初始化

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:36-67
void Encoder::setup() {
    HAL_TIM_Encoder_Start(timer_, TIM_CHANNEL_ALL);  // 启动定时器Encoder模式
    set_idx_subscribe();                              // 订阅Z相索引GPIO中断

    mode_ = config_.mode;

    spi_task_.config = {
        .Mode = SPI_MODE_MASTER,
        .Direction = SPI_DIRECTION_2LINES,
        .DataSize = SPI_DATASIZE_16BIT,
        .CLKPolarity = (mode_ == MODE_SPI_ABS_AEAT || mode_ == MODE_SPI_ABS_MA732)
                        ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW,
        .CLKPhase = SPI_PHASE_2EDGE,
        .NSS = SPI_NSS_SOFT,
        .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16,
        .FirstBit = SPI_FIRSTBIT_MSB,
        .TIMode = SPI_TIMODE_DISABLE,
        .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
        .CRCPolynomial = 10,
    };

    if (mode_ == MODE_SPI_ABS_MA732) {
        abs_spi_dma_tx_[0] = 0x0000;  // MA732需要特殊的命令字
    }

    if(mode_ & MODE_FLAG_ABS){
        abs_spi_cs_pin_init();

        if (axis_->controller_.config_.anticogging.pre_calibrated) {
            axis_->controller_.anticogging_valid_ = true;
        }
    }
}
```

> **逐行解读①**：`HAL_TIM_Encoder_Start(timer_, TIM_CHANNEL_ALL)`——启动STM32的定时器Encoder模式。该模式自动对TI1和TI2两个通道的正交信号进行4倍频解码，硬件自动增减CNT寄存器。
>
> **逐行解读②**：SPI配置中`CLKPolarity`根据编码器类型区分——AEAT-8800和MA732使用`SPI_POLARITY_HIGH`（CPOL=1），其余使用`SPI_POLARITY_LOW`（CPOL=0）。这是不同厂商编码器的硬件差异。
>
> **逐行解读③**：`MA732`的DMA发送缓冲初始化为`0x0000`而其他为`0xFFFF`——MA732的命令字格式不同。
>
> **逐行解读④**：`MODE_FLAG_ABS`位掩码判断——一行代码即可判断是否绝对值编码器类型，触发SPI CS初始化。

### 2.3 主要成员变量分类图谱

```cpp
// 文件: Firmware/MotorControl/encoder.hpp:86-146
// ═══ 第1组: 硬件资源 ═══
TIM_HandleTypeDef* timer_;          // STM32定时器句柄（TIM1或TIM8）
Stm32Gpio index_gpio_;             // Z相索引GPIO
Stm32Gpio hallA_gpio_, hallB_gpio_, hallC_gpio_;  // Hall传感器3路GPIO
Stm32SpiArbiter* spi_arbiter_;     // SPI总线仲裁器（多编码器共享SPI）
Stm32Gpio abs_spi_cs_gpio_;        // SPI绝对编码器片选引脚
uint32_t abs_spi_cr1, abs_spi_cr2; // SPI CR1/CR2寄存器备份
uint16_t abs_spi_dma_tx_[1];       // SPI DMA发送缓冲（1个16bit字）
uint16_t abs_spi_dma_rx_[1];       // SPI DMA接收缓冲（1个16bit字）
Stm32SpiArbiter::SpiTask spi_task_;// SPI任务描述符

// ═══ 第2组: 状态标志 ═══
bool index_found_ = false;          // Z相索引脉冲是否已捕获
bool is_ready_ = false;             // 编码器是否已校准完成
bool pos_estimate_valid_ = false;   // 位置估计是否有效
bool vel_estimate_valid_ = false;   // 速度估计是否有效
bool abs_spi_pos_updated_ = false;  // SPI绝对值位置是否有新数据

// ═══ 第3组: 核心计数器 ═══
int32_t shadow_count_ = 0;          // 32位扩展计数（总累计计数）
int32_t count_in_cpr_ = 0;         // 圈内计数 [0, cpr)
int32_t pos_abs_ = 0;              // SPI绝对值原始位置(锁存)
int16_t tim_cnt_sample_ = 0;       // TIMx->CNT采样快照

// ═══ 第4组: PLL估计量 ═══
float pos_estimate_counts_ = 0.0f;  // PLL位置估计 [counts]
float pos_cpr_counts_ = 0.0f;       // PLL圈内位置 [counts]
float delta_pos_cpr_counts_ = 0.0f; // 鉴相器输出(调试用)
float vel_estimate_counts_ = 0.0f;  // PLL速度估计 [counts/s]
float pll_kp_ = 0.0f;              // PLL比例增益 [1/s]
float pll_ki_ = 0.0f;              // PLL积分增益 [1/s²]

// ═══ 第5组: 相位输出 ═══
float interpolation_ = 0.0f;        // 亚计数插值 [0.0, 1.0)
OutputPort<float> phase_ = 0.0f;        // 电气相位 [rad]
OutputPort<float> phase_vel_ = 0.0f;    // 电气速度 [rad/s]
OutputPort<float> pos_estimate_ = 0.0f;  // 位置估计 [turn]
OutputPort<float> vel_estimate_ = 0.0f;  // 速度估计 [turn/s]
OutputPort<float> pos_circular_ = 0.0f;  // 多圈累计位置 [turn]

// ═══ 第6组: 各模式专用变量 ═══
uint8_t hall_state_ = 0x0;      // Hall传感器状态 [bit0=HallA, bit1=HallB, bit2=HallC]
float sincos_sample_s_ = 0.0f;  // Sin通道ADC采样值 (归一化)
float sincos_sample_c_ = 0.0f;  // Cos通道ADC采样值 (归一化)
float spi_error_rate_ = 0.0f;   // SPI通信错误率（低通滤波后）
float calib_scan_response_ = 0.0f; // 校准扫描响应(调试用)
```

### 2.4 数据流总览

```
                        ┌──────────────────┐
                        │   sample_now()   │  ← TIM8_UP中断中调用 (8kHz)
                        │  (硬件采样统一入口)  │
                        └───┬──────────────┘
                            │
          ┌─────────────────┼─────────────────────┐
          │                 │                     │
    ┌─────▼─────┐   ┌──────▼──────┐   ┌─────────▼──────────┐
    │INCREMENTAL│   │    HALL     │   │ SINCOS / SPI_ABS   │
    │ TIMx->CNT │   │ GPIOx->IDR  │   │ ADC / DMA-SPI      │
    │ 读HW计数器 │   │ 读Hall状态   │   │ 读SinCos电压/SPI值  │
    └─────┬─────┘   └──────┬──────┘   └─────────┬──────────┘
          │                │                     │
          ▼                ▼                     ▼
    tim_cnt_sample_   hall_state_       sincos_sample_s_/c_
    (int16_t)         (uint8_t)         pos_abs_ (int32_t)
          │                │                     │
          └────────────────┼─────────────────────┘
                           │
                    ┌──────▼──────┐
                    │  update()   │  ← Axis线程中调用 (8kHz)
                    │ (状态估计更新) │
                    └──────┬──────┘
                           │
              ┌────────────┼────────────┐
              │            │            │
        ┌─────▼─────┐ ┌───▼────┐ ┌────▼─────┐
        │ delta_enc │ │  PLL  │ │  Phase   │
        │ 增量计算   │ │ 锁相环 │ │ 插值+偏移 │
        │ mod(Δ,cpr)│ │kpk/kii│ │interpolat│
        └───────────┘ └───┬────┘ └────┬─────┘
                          │           │
                          ▼           ▼
                   vel_estimate_  phase_
                   pos_estimate_  phase_vel_
```

---

## 3. 编码器模式枚举与MODE_FLAG_ABS设计

### 3.1 模式定义与YAML接口

```yaml
# 文件: Firmware/odrive-interface.yaml:1582-1601
ODrive.Encoder.Mode:
  values:
    INCREMENTAL:          # value: 0 (默认)
    HALL:                 # value: 1
    SINCOS:               # value: 2
    SPI_ABS_CUI:          # value: 0x100  兼容CUI AMT23xx
    SPI_ABS_AMS:          # value: 0x101  兼容AMS AS5047P, AS5048A/AS5048B
    SPI_ABS_AEAT:         # value: 0x102  支持AEAT-8800
    SPI_ABS_RLS:          # value: 0x103  支持RLS Orbis Encoders
    SPI_ABS_MA732:        # value: 0x104  MagAlpha MA732磁编码器
```

> **关键设计**：YAML中的`value:`字段直接映射到C++枚举值。代码生成器（`interface_generator_stub.py`）读取YAML后生成C++头文件中的枚举定义。绝对值编码器的值从0x100开始，这是MODE_FLAG_ABS设计的基础。

### 3.2 MODE_FLAG_ABS位掩码设计

```cpp
// 文件: Firmware/MotorControl/encoder.hpp:15
static constexpr uint32_t MODE_FLAG_ABS = 0x100;
```

> **设计精要**：ODrive使用了一个精巧的设计——绝对值编码器模式的枚举值统一从0x100开始，设置MODE_FLAG_ABS=0x100作为位掩码。这使得代码中可以用简单的位运算判断编码器类型：

```cpp
// 用法1: setup()中判断是否初始化SPI CS引脚 (encoder.cpp:60)
if(mode_ & MODE_FLAG_ABS){
    abs_spi_cs_pin_init();
}

// 用法2: update()中强制对齐圈内计数 (encoder.cpp:766)
if(mode_ & MODE_FLAG_ABS)
    count_in_cpr_ = pos_abs_latched;

// 用法3: abs_spi_start_transaction()中判断是否需要SPI传输 (encoder.cpp:529)
if (mode_ & MODE_FLAG_ABS){
    if (Stm32SpiArbiter::acquire_task(&spi_task_)) {
        spi_task_.ncs_gpio = abs_spi_cs_gpio_;
        // ...
    }
}
```

### 3.3 设计模式分析

```
枚举值空间布局:
  0x000 ─ INCREMENTAL  ─── 非绝对值区域
  0x001 ─ HALL         ─── 非绝对值区域 (mode_ & 0x100 == 0)
  0x002 ─ SINCOS       ─── 非绝对值区域
  ──────────────────────── MODE_FLAG_ABS = 0x100 分界线
  0x100 ─ SPI_ABS_CUI  ─── 绝对值区域
  0x101 ─ SPI_ABS_AMS  ─── 绝对值区域 (mode_ & 0x100 != 0)
  0x102 ─ SPI_ABS_AEAT ─── 绝对值区域
  0x103 ─ SPI_ABS_RLS  ─── 绝对值区域
  0x104 ─ SPI_ABS_MA732─── 绝对值区域
```

> **设计优势**：
> - 新增绝对值编码器类型只需递增枚举值（如0x105, 0x106...），无需修改判断逻辑
> - 无需维护额外的`bool is_absolute`变量，节省内存且保持单一真理来源
> - 位运算判断（`mode_ & MODE_FLAG_ABS`）比switch-case或if-else链更高效
> - 非绝对值编码器（0~2）不受影响，向后兼容

### 3.4 模式汇总表

| 枚举值 | 名称 | 数值 | 编码器类型 | 采样方式 | 分辨率 | 典型器件 |
|--------|------|------|-----------|---------|--------|---------|
| 0 | INCREMENTAL | 0x000 | ABZ增量编码器 | TIMx正交解码 | 4×CPR | CUI AMT102, 通用ABZ |
| 1 | HALL | 0x001 | 3路霍尔传感器 | GPIO数字读取 | 6步/电周期 | 通用Hall | 
| 2 | SINCOS | 0x002 | Sin/Cos模拟编码器 | ADC采样+atan2 | 理论∞(ADC限制) | 通用SinCos |
| 0x100 | SPI_ABS_CUI | 0x100 | CUI AMT23xx绝对值 | SPI+DMA | 14bit(16384) | AMT232B |
| 0x101 | SPI_ABS_AMS | 0x101 | AMS AS5047P/AS5048A | SPI+DMA | 14bit(16384) | AS5047P, AS5048A |
| 0x102 | SPI_ABS_AEAT | 0x102 | Broadcom AEAT-8800 | SPI+DMA | 14bit | AEAT-8800-Q24 |
| 0x103 | SPI_ABS_RLS | 0x103 | RLS Orbis绝对值 | SPI+DMA | 14bit(16384) | Orbis系列 |
| 0x104 | SPI_ABS_MA732 | 0x104 | MPS MagAlpha MA732 | SPI+DMA | 14bit | MA732 |

---


## 4. 配置系统：Config_t与自定义Setter

### 4.1 Config_t完整定义

```cpp
// 文件: Firmware/MotorControl/encoder.hpp:19-55
struct Config_t {
    Mode mode = MODE_INCREMENTAL;
    float calib_range = 0.02f;              // CPR校准容差
    float calib_scan_distance = 16.0f * M_PI; // 校准扫描距离 [rad electrical]
    float calib_scan_omega = 4.0f * M_PI;   // 校准扫描速度 [rad/s electrical]
    float bandwidth = 1000.0f;              // PLL带宽 [rad/s]
    int32_t phase_offset = 0;               // 编码器计数→电气相位偏移
    float phase_offset_float = 0.0f;        // 亚计数相位偏移
    int32_t cpr = (2048 * 4);               // 每转计数 (默认CUI AMT102)
    float index_offset = 0.0f;              // Z相索引偏移[turn]
    bool use_index = false;                 // 是否使用Z相索引
    bool pre_calibrated = false;            // 是否已预校准
    int32_t direction = 0;                  // 编码器相对于电机方向(0=未知)
    bool use_index_offset = true;           // 是否应用索引偏移
    bool enable_phase_interpolation = true; // 是否启用亚计数插值
    bool find_idx_on_lockin_only = false;   // 仅在lockin扫描时检测Z相
    bool ignore_illegal_hall_state = false; // 忽略非法Hall状态(000/111)
    uint8_t hall_polarity = 0;              // Hall极性配置
    bool hall_polarity_calibrated = false;  // Hall极性是否已校准
    std::array<float, 6> hall_edge_phcnt = hall_edge_defaults;
    uint16_t abs_spi_cs_gpio_pin = 1;       // SPI CS引脚编号
    uint16_t sincos_gpio_pin_sin = 3;       // Sin ADC引脚编号
    uint16_t sincos_gpio_pin_cos = 4;       // Cos ADC引脚编号

    // ═══ 自定义Setter (Custom Setter Pattern) ═══
    Encoder* parent = nullptr;
    void set_use_index(bool value) { use_index = value; parent->set_idx_subscribe(); }
    void set_find_idx_on_lockin_only(bool value) { find_idx_on_lockin_only = value; parent->set_idx_subscribe(); }
    void set_abs_spi_cs_gpio_pin(uint16_t value) { abs_spi_cs_gpio_pin = value; parent->abs_spi_cs_pin_init(); }
    void set_pre_calibrated(bool value) { pre_calibrated = value; parent->check_pre_calibrated(); }
    void set_bandwidth(float value) { bandwidth = value; parent->update_pll_gains(); }
};
```

### 4.2 自定义Setter设计模式

> **模式说明**：ODrive使用"Config带parent指针+自定义setter"模式实现配置变更时的副作用触发。当Python端通过fibre协议设置配置项时，实际调用的是自定义setter而非直接写字段。这允许配置变更自动触发相应的硬件操作。

```
Python端: odrv0.axis0.encoder.config.bandwidth = 500.0
    │
    ▼ fibre协议 (属性设置请求)
Config_t::set_bandwidth(500.0f)    ← 自定义setter被调用
    ├── bandwidth = value;          ← ① 存储新值
    └── parent->update_pll_gains(); ← ② 触发PLL增益重新计算
            │
            ▼
    Encoder::update_pll_gains()
    ├── pll_kp_ = 2.0f * bandwidth;
    ├── pll_ki_ = 0.25f * pll_kp_²;
    └── 稳定性检查...
```

### 4.3 自定义Setter详细分析

| Setter | 触发操作 | 原因 |
|--------|---------|------|
| `set_use_index()` | `parent->set_idx_subscribe()` | 使能/禁用Z相GPIO中断订阅 |
| `set_find_idx_on_lockin_only()` | `parent->set_idx_subscribe()` | 改变索引检测模式需要重新配置中断 |
| `set_abs_spi_cs_gpio_pin()` | `parent->abs_spi_cs_pin_init()` | 更改CS引脚后需重新初始化GPIO |
| `set_pre_calibrated()` | `parent->check_pre_calibrated()` | 预校准标志变化需重新评估就绪状态 |
| `set_bandwidth()` | `parent->update_pll_gains()` | 带宽变化直接导致PLL增益重算 |

### 4.4 默认值分析

| 参数 | 默认值 | 设计依据 |
|------|--------|---------|
| `mode` | MODE_INCREMENTAL | 增量编码器是最通用的类型 |
| `cpr` | 2048×4=8192 | CUI AMT102增量编码器的默认分辨率 |
| `bandwidth` | 1000.0 rad/s | 对应约159Hz，适合大多数电机应用 |
| `calib_scan_distance` | 16π ≈ 50.3 rad(elec) | 约8个电周期，足够CPR检测 |
| `calib_scan_omega` | 4π ≈ 12.57 rad/s | 2Hz电频率，低速安全 |
| `calib_range` | 0.02 (2%) | CPR检测容差 |
| `hall_edge_phcnt` | {0,1,2,3,4,5} | 均匀分布的6步换向默认值 |

### 4.5 apply_config()：配置生效入口

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:19-34
bool Encoder::apply_config(ODriveIntf::MotorIntf::MotorType motor_type) {
    config_.parent = this;          // 建立parent回指

    update_pll_gains();             // 初始PLL增益计算

    if (config_.pre_calibrated) {
        if (config_.mode == Encoder::MODE_HALL && config_.hall_polarity_calibrated)
            is_ready_ = true;
        if (config_.mode == Encoder::MODE_SINCOS)
            is_ready_ = true;
        if (motor_type == Motor::MOTOR_TYPE_ACIM)
            is_ready_ = true;
    }

    return true;
}
```

> **逐行解读①**：`config_.parent = this`——关键的一步，建立Config_t到Encoder对象的反向引用，使得自定义setter能调用Encoder的方法。
>
> **逐行解读②**：预校准模式下，Hall需要极性已校准才就绪；Sincos无需额外校准直接可用；ACIM（交流感应电机）不需要精确编码器对准直接可用。

---

## 5. 增量编码器(INCREMENTAL)：TIMx正交解码

### 5.1 STM32 TIMx Encoder模式硬件原理

STM32F405高级定时器(TIM1/TIM8)内置硬件正交编码器接口：

```
                    ┌──────────────────────────────┐
                    │    STM32 TIMx Encoder Mode     │
                    │                                │
    Encoder A ─────▶│ TI1 ──┬── 边沿检测 ──┐        │
                    │       │              │        │
    Encoder B ─────▶│ TI2 ──┼── 边沿检测 ──┤        │
                    │       │              │        │
                    │    ┌──▼──────────────▼──┐     │
                    │    │  正交解码状态机     │     │
                    │    │  4倍频 + 方向判断   │     │
                    │    └────────┬───────────┘     │
                    │             │                 │
                    │             ▼                 │
                    │    ┌────────────────┐        │
                    │    │  TIMx->CNT     │        │
                    │    │  16bit 增减计数 │        │
                    │    └────────────────┘        │
                    └──────────────────────────────┘
```

> **4倍频原理**：正交编码器的A/B相在一个完整周期内产生4个边沿（A上升沿、B上升沿、A下降沿、B下降沿），STM32的Encoder模式对所有4个边沿进行计数，因此有效分辨率 = 物理线数 × 4。

### 5.2 sample_now()中的增量编码器采样

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:477-506
void Encoder::sample_now() {
    switch (mode_) {
        case MODE_INCREMENTAL: {
            tim_cnt_sample_ = (int16_t)timer_->Instance->CNT;  // 快照16bit计数器
        } break;
        // ... 其他模式 ...
    }
}
```

> **逐行解读①**：采样极其简洁——仅一行代码`tim_cnt_sample_ = (int16_t)timer_->Instance->CNT`。这是采样函数必须在最高优先级中断中调用（PRIO_LEVEL_1）的原因——延迟采样会导致计数丢失。
>
> **逐行解读②**：读取的是16bit原始值。STM32 TIMx->CNT是16位寄存器，硬件自动完成正交解码和方向判断。软件只需定期采走16bit快照。

### 5.3 update()中16→32bit计数扩展

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:657-662 (update()中MODE_INCREMENTAL分支)
case MODE_INCREMENTAL: {
    //TODO: use count_in_cpr_ instead as shadow_count_ can overflow
    //or use 64 bit
    int16_t delta_enc_16 = (int16_t)tim_cnt_sample_ - (int16_t)shadow_count_;
    delta_enc = (int32_t)delta_enc_16; //sign extend
} break;
```

> **逐行解读①**：`delta_enc_16 = (int16_t)tim_cnt_sample_ - (int16_t)shadow_count_`——利用16位减法自动处理模2¹⁶溢出。例如CNT从65535跳到0（正转+1），(int16_t)0 - (int16_t)(-1) = 0 - (-1) = +1，正确！
>
> **逐行解读②**：`delta_enc = (int32_t)delta_enc_16`——符号扩展到32位。ODrive维护32位的shadow_count_作为"无限"计数器，每个控制周期将16位增量累加到32位总计数值。
>
> **逐行解读③**：TODO注释指出了一个潜在隐患——shadow_count_长期运行可能溢出32位（以8000cps增量计算，约6天溢出）。文中建议使用count_in_cpr_代替或改用64位。

### 5.4 增量编码器完整数据流

```
TIMx硬件自动工作 (每个正交脉冲):
  A相 ─┐
       ├─ 边沿检测+方向判断 → CNT自动++或--
  B相 ─┘
  
  每8kHz控制周期:
  ┌─────────────────────────────────────────────────────┐
  │ sample_now():  tim_cnt_sample_ = (int16_t)CNT      │
  │     ↓                                               │
  │ update():                                            │
  │   delta_enc_16 = tim_cnt_sample_ - (int16_t)shadow_ │
  │   delta_enc = (int32_t)delta_enc_16   // 符号扩展     │
  │   shadow_count_ += delta_enc         // 累加到32bit  │
  │   count_in_cpr_ += delta_enc                        │
  │   count_in_cpr_ = mod(count_in_cpr_, cpr)           │
  │     ↓                                               │
  │   PLL用shadow_count_做位置/速度估计                   │
  └─────────────────────────────────────────────────────┘
```

### 5.5 编码器分辨率计算

| 物理CPR | 4倍频后 | 每转脉冲数 | 典型编码器 |
|---------|--------|----------|-----------|
| 48 | 192 | 192 PPR | 低成本ABZ |
| 256 | 1024 | 1024 PPR | 通用增量 |
| 500 | 2000 | 2000 PPR | 中端增量 |
| 1024 | 4096 | 4096 PPR | 高精度增量 |
| 2048 | 8192 | 8192 PPR | CUI AMT102 (默认) |
| 4096 | 16384 | 16384 PPR | 高线数差分 |

> **注意**：`cpr`参数应设置为**4倍频后**的值。例如AMT102默认设置为1024PPR×4=4096？不对，源码默认`cpr = (2048 * 4) = 8192`，对应AMT102的2048线物理分辨率。

---


## 6. Z相索引脉冲：index search与对齐机制

### 6.1 Z相索引的硬件原理

Z相（Index）是增量编码器的第三通道，每转产生一个脉冲。ODrive通过GPIO中断捕获该脉冲：

```
编码器A/B/Z三相波形:
  A: ┌─┐┌─┐┌─┐┌─┐┌─┐┌─┐┌─┐┌─┐
     ┘ └┘ └┘ └┘ └┘ └┘ └┘ └┘ └
  B:  ┌─┐┌─┐┌─┐┌─┐┌─┐┌─┐┌─┐┌─
     ─┘ └┘ └┘ └┘ └┘ └┘ └┘ └┘ └
  Z: ──────────────────┐  ┌────
                       └──┘  ↑
                        单脉冲/转
```

### 6.2 enc_index_cb()：Z相中断回调

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:87-108
void Encoder::enc_index_cb() {
    if (config_.use_index) {
        set_circular_count(0, false);                   // ① 重置圈内计数为0
        if (config_.use_index_offset)
            set_linear_count((int32_t)(config_.index_offset * config_.cpr));  // ② 应用索引偏移
        if (config_.pre_calculated) {
            is_ready_ = true;                           // ③ 预校准模式：立即就绪
            if(axis_->controller_.config_.anticogging.pre_calibrated){
                axis_->controller_.anticogging_valid_ = true;
            }
        } else {
            // ④ 非预校准：使之前校准失效
            is_ready_ = false;
        }
        index_found_ = true;
    }

    // ⑤ 禁用中断（仅触发一次）
    index_gpio_.unsubscribe();
}
```

> **逐行解读①**：`set_circular_count(0, false)`——将圈内计数归零。`update_offset=false`因为在index search期间不应修改已校准的偏移量。
>
> **逐行解读②**：`set_linear_count(index_offset * cpr)`——如果配置了Z相偏移（机械安装偏角），在Z相脉冲时设置绝对位置。
>
> **逐行解读③**：预校准模式下，Z相捕获即表示编码器就绪。这对于使用备用电池的绝对值编码器特别重要。
>
> **逐行解读④**：非预校准模式下，Z相捕获后使is_ready_=false，因为后续还需要offset calibration来确定相位关系。
>
> **逐行解读⑤**：关键设计——Z相中断**只触发一次**，捕获后立即取消订阅。这是为了防止后续误触发导致的计数跳变。

### 6.3 set_circular_count()：圈内计数设置

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:158-172
void Encoder::set_circular_count(int32_t count, bool update_offset) {
    uint32_t prim = cpu_enter_critical();   // 进入临界区

    if (update_offset) {
        config_.phase_offset += count - count_in_cpr_;
        config_.phase_offset = mod(config_.phase_offset, config_.cpr);
    }

    count_in_cpr_ = mod(count, config_.cpr);
    pos_cpr_counts_ = (float)count_in_cpr_;

    cpu_exit_critical(prim);                // 退出临界区
}
```

> **逐行解读①**：`cpu_enter_critical()`——禁用所有中断。此函数可能在中断上下文(enc_index_cb)或线程上下文(run_offset_calibration)中调用，临界区保护count_in_cpr_和phase_offset的一致性。
>
> **逐行解读②**：`update_offset`参数用于offset calibration流程——校准时将新计算的偏移量同步更新到圈内计数。

### 6.4 set_linear_count()：绝对位置设置

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:141-154
void Encoder::set_linear_count(int32_t count) {
    uint32_t prim = cpu_enter_critical();

    // ① 先更新软件状态
    shadow_count_ = count;
    pos_estimate_counts_ = (float)count;
    tim_cnt_sample_ = count;

    // ② 最后写硬件寄存器
    timer_->Instance->CNT = count;

    cpu_exit_critical(prim);
}
```

> **逐行解读①**：更新顺序至关重要——先更新所有软件状态变量，**最后**才写硬件CNT寄存器。这样在临界区退出后，采样函数读取的是与软件状态一致的硬件值。
>
> **逐行解读②**：直接写CNT寄存器——对于增量编码器，这会将16位定时器计数器强制设置为指定值。注意这是16位写入，高16位由shadow_count_维护。

### 6.5 set_idx_subscribe()：Z相中断订阅管理

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:110-118
void Encoder::set_idx_subscribe(bool override_enable) {
    if (config_.use_index && (override_enable || !config_.find_idx_on_lockin_only)) {
        if (!index_gpio_.subscribe(true, false, enc_index_cb_wrapper, this)) {
            odrv.misconfigured_ = true;
        }
    } else if (!config_.use_index || config_.find_idx_on_lockin_only) {
        index_gpio_.unsubscribe();
    }
}
```

> **逐行解读①**：`subscribe(true, false, ...)`——第一个true=上升沿触发，第二个false=不使能下拉。Z相脉冲通常是上升沿有效。
>
> **逐行解读②**：`find_idx_on_lockin_only`模式——只在lockin spin期间订阅中断（由run_index_search()设置override_enable=true），平常取消订阅以避免误触发。

---

## 7. Hall传感器：6步换向解码与角度映射

### 7.1 Hall传感器原理

三路Hall传感器(HA, HB, HC)以120°电角度间隔安装，产生3位数字信号：

```
Hall信号与转子位置的关系:
      HA ───┐         ┌─────────┐         ┌─────
            └─────────┘         └─────────┘
      HB ───────┐         ┌─────────┐         ┌───
                └─────────┘         └─────────┘
      HC ─────────┐         ┌─────────┐         ┌─
                  └─────────┘         └─────────┘

Hall code: 001  011  010  110  100  101  001  011...
Sector:     0    1    2    3    4    5    0    1...
电角度:     0°  60°  120° 180° 240° 300° 360°...
```

### 7.2 GPIO端口采样架构

```cpp
// 文件: Firmware/MotorControl/encoder.hpp:122-123
static const constexpr GPIO_TypeDef* ports_to_sample[] = { GPIOA, GPIOB, GPIOC };
uint16_t port_samples_[sizeof(ports_to_sample) / sizeof(ports_to_sample[0])];
```

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:508-510 (sample_now()末尾)
// Sample all GPIO digital input data registers
for (size_t i = 0; i < sizeof(ports_to_sample) / sizeof(ports_to_sample[0]); ++i) {
    port_samples_[i] = ports_to_sample[i]->IDR;
}
```

> **逐行解读①**：ODrive在每次`sample_now()`中一次性快照GPIOA/B/C三个端口的**全部16位IDR寄存器**。这种"全端口快照"方式确保Hall A/B/C三路信号在同一时刻被采样（如果它们在同一端口），避免因采样时间差导致的非法Hall状态误报。
>
> **逐行解读②**：`ports_to_sample[]`只包含GPIOA/B/C三个端口，因为ODrive v3.x板上的Hall传感器引脚分布在这些端口上。

### 7.3 decode_hall_samples()：从IDR快照提取Hall状态

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:522-526
void Encoder::decode_hall_samples() {
    hall_state_ = (read_sampled_gpio(hallA_gpio_) ? 1 : 0)
                | (read_sampled_gpio(hallB_gpio_) ? 2 : 0)
                | (read_sampled_gpio(hallC_gpio_) ? 4 : 0);
}
```

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:513-520
bool Encoder::read_sampled_gpio(Stm32Gpio gpio) {
    for (size_t i = 0; i < sizeof(ports_to_sample) / sizeof(ports_to_sample[0]); ++i) {
        if (ports_to_sample[i] == gpio.port_) {
            return port_samples_[i] & gpio.pin_mask_;
        }
    }
    return false;
}
```

> **逐行解读①**：编码规则——Hall A→bit0(权重1)，Hall B→bit1(权重2)，Hall C→bit2(权重4)。产生3位编码000~111。
>
> **逐行解读②**：`read_sampled_gpio()`从先前快照的端口IDR中提取特定位，而非直接读GPIO。这确保了Hall三路处于同一采样时刻。

### 7.4 decode_hall()：6步换向状态机

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:465-475
static bool decode_hall(uint8_t hall_state, int32_t* hall_cnt) {
    switch (hall_state) {
        case 0b001: *hall_cnt = 0; return true;
        case 0b011: *hall_cnt = 1; return true;
        case 0b010: *hall_cnt = 2; return true;
        case 0b110: *hall_cnt = 3; return true;
        case 0b100: *hall_cnt = 4; return true;
        case 0b101: *hall_cnt = 5; return true;
        default: return false;  // 非法状态: 0b000, 0b111
    }
}
```

### 7.5 6步换向状态转移表

| 电角度 | Hall编码(二进制) | hall_cnt | 扇区 | A+ | B+ | C+ |
|--------|-----------------|----------|------|----|----|-----|
| 0°~60° | 0b001 (1) | 0 | Sector 0 | HIGH | LOW | LOW |
| 60°~120° | 0b011 (3) | 1 | Sector 1 | HIGH | HIGH | LOW |
| 120°~180° | 0b010 (2) | 2 | Sector 2 | LOW | HIGH | LOW |
| 180°~240° | 0b110 (6) | 3 | Sector 3 | LOW | HIGH | HIGH |
| 240°~300° | 0b100 (4) | 4 | Sector 4 | LOW | LOW | HIGH |
| 300°~360° | 0b101 (5) | 5 | Sector 5 | HIGH | LOW | HIGH |
| (非法) | 0b000 (0) | N/A | 错误 | - | - | - |
| (非法) | 0b111 (7) | N/A | 错误 | - | - | - |

> **关键理解**：Hall编码遵循Gray码序列（每次只有1位变化），这降低了噪声导致误码的概率。0b000和0b111是非法状态，因为三相不可能同时为低或同时为高（假定上拉/下拉一致）。

### 7.6 update()中Hall模式的处理分支

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:664-718
case MODE_HALL: {
    decode_hall_samples();
    if (sample_hall_states_) {
        states_seen_count_[hall_state_]++;
    }
    if (config_.hall_polarity_calibrated) {
        int32_t hall_cnt;
        if (decode_hall((hall_state_ ^ config_.hall_polarity), &hall_cnt)) {
            // ... 相位校准逻辑 (见第9节) ...
            
            delta_enc = hall_cnt - count_in_cpr_;
            delta_enc = mod(delta_enc, 6);
            if (delta_enc > 3)
                delta_enc -= 6;
        } else {
            if (!config_.ignore_illegal_hall_state) {
                set_error(ERROR_ILLEGAL_HALL_STATE);
                return false;
            }
        }
    }
} break;
```

> **逐行解读①**：`hall_state_ ^ config_.hall_polarity`——用异或操作翻转指定Hall通道的极性。这是极性校准的结果——如果检测到60°排列，翻转一个通道即可转为120°排列。
>
> **逐行解读②**：`delta_enc = mod(delta_enc, 6)`并在>3时减6——将Hall状态变化映射到[-3, +3]范围的增量，正确处理6→0的回绕。
>
> **逐行解读③**：`ignore_illegal_hall_state`——允许用户忽略非法状态。在噪声环境下，偶尔的000/111状态可能无害，但默认会报错。

---

## 8. Hall极性校准：60°/120°排列自动识别

### 8.1 校准问题背景

Hall传感器可以以60°或120°电角度间隔排列。两种排列产生的有效状态不同：

```
120°排列 (ODrive默认假设):
  有效状态: 001, 011, 010, 110, 100, 101
  缺失状态: 000, 111

60°排列:
  有效状态: 001, 010, 100, 101, 110, 011 (顺序不同!)
  缺失状态: 000, 111

实际上，60°排列的6个有效状态正好是120°排列的6个状态，
只是顺序不同。或者说：60°排列 = 120°排列 + 翻转某个Hall通道。
```

### 8.2 run_hall_polarity_calibration()完整实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:210-269
bool Encoder::run_hall_polarity_calibration() {
    Axis::LockinConfig_t lockin_config = axis_->config_.calibration_lockin;
    lockin_config.finish_distance = lockin_config.vel * 3.0f; // 运行3秒
    lockin_config.finish_on_distance = true;
    lockin_config.finish_on_enc_idx = false;
    lockin_config.finish_on_vel = false;

    auto loop_cb = [this](bool const_vel) {
        if (const_vel)
            sample_hall_states_ = true;
        return true;
    };

    config_.hall_polarity_calibrated = false;
    states_seen_count_.fill(0);              // ① 清零状态计数
    bool success = axis_->run_lockin_spin(lockin_config, false, loop_cb);
    sample_hall_states_ = false;

    if (success) {
        std::bitset<8> state_seen;
        std::bitset<8> state_confirmed;
        for (int i = 0; i < 8; i++) {
            if (states_seen_count_[i] > 0)
                state_seen[i] = true;
            if (states_seen_count_[i] > 50)
                state_confirmed[i] = true;
        }
        if (!(state_seen == state_confirmed)) {   // ② 确认一致性
            set_error(ERROR_ILLEGAL_HALL_STATE);
            return false;
        }

        uint8_t states = state_seen.to_ulong();
        uint8_t hall_polarity = 0;
        auto flip_detect = [](uint8_t states, unsigned int idx)->bool {
            return (~states & 0xFF) == (1<<(0+idx) | 1<<(7-idx));
        };
        if (flip_detect(states, 0)) {            // ③ 检测60°排列
            hall_polarity = 0b000;
        } else if (flip_detect(states, 1)) {
            hall_polarity = 0b001;
        } else if (flip_detect(states, 2)) {
            hall_polarity = 0b010;
        } else if (flip_detect(states, 3)) {
            hall_polarity = 0b100;
        } else {
            set_error(ERROR_ILLEGAL_HALL_STATE);
            return false;
        }
        config_.hall_polarity = hall_polarity;
        config_.hall_polarity_calibrated = true;
    }

    return success;
}
```

### 8.3 flip_detect算法详解

> **算法的核心洞察**：
> - 120°排列产生6个有效状态，缺失2个状态
> - 60°排列也产生6个有效状态，但缺失不同的2个状态
> - 如果翻转Hall C通道，60°排列的有效状态集会变成120°排列的有效状态集
> - `flip_detect`通过检查缺失状态对来判断是否需要翻转某个通道

```
flip_detect 逻辑:
  输入: states (实际观察到的8个状态位掩码), idx (通道索引)
  计算: ~states & 0xFF → 缺失的状态位掩码
  检查: 缺失的状态是否恰好是 (1<<idx) 和 (1<<(7-idx))

idx=0: 检查是否缺失0b000(bit0)和0b111(bit7) → 通道A翻转
idx=1: 检查是否缺失0b001(bit1)和0b110(bit6) → 通道B翻转
idx=2: 检查是否缺失0b010(bit2)和0b101(bit5) → 通道C翻转
idx=3: 检查是否缺失0b100(bit4)和0b011(bit3) → 通道A+B+C综合
```

> **逐行解读③**：`hall_polarity`值编码了需要翻转的通道——bit0=翻转A, bit1=翻转B, bit2=翻转C。这个值在`decode_hall()`中通过异或操作应用：`hall_state_ ^ config_.hall_polarity`。

### 8.4 极性校准决策表

| 缺失状态对 | hall_polarity | 翻转通道 | 典型场景 |
|-----------|---------------|---------|---------|
| 000, 111 | 0b000 | 无需翻转 | 标准120°排列 |
| 001, 110 | 0b001 | 翻转Hall A | Hall A接线反了 |
| 010, 101 | 0b010 | 翻转Hall B | Hall B接线反了 |
| 011, 100 | 0b100 | 翻转Hall C | Hall C接线反了或60°排列 |

---


## 9. Hall相位校准：边沿相位递归平均

### 9.1 校准目标

Hall传感器只能提供6个离散扇区（每扇区60°电角度），分辨率极低。Hall相位校准的目标是确定每个扇区边沿对应的高精度电气相位，以便在`hall_model()`中进行线性插值。

### 9.2 run_hall_phase_calibration()完整实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:271-323
bool Encoder::run_hall_phase_calibration() {
    Axis::LockinConfig_t lockin_config = axis_->config_.calibration_lockin;
    lockin_config.finish_distance = lockin_config.vel * 30.0f; // 运行30秒!
    lockin_config.finish_on_distance = true;
    lockin_config.finish_on_enc_idx = false;
    lockin_config.finish_on_vel = false;

    auto loop_cb = [this](bool const_vel) {
        if (const_vel)
            sample_hall_phase_ = true;
        return true;
    };

    calibrate_hall_phase_ = true;
    config_.hall_edge_phcnt.fill(0.0f);          // ① 清零边沿相位表
    hall_phase_calib_seen_count_.fill(0);        // ② 清零边沿计数
    bool success = axis_->run_lockin_spin(lockin_config, false, loop_cb);
    if (error_ & ERROR_ILLEGAL_HALL_STATE)
        success = false;

    if (success) {
        // ③ 检测旋转方向
        float delta_phase = 0.0f;
        for (int i = 0; i < 6; i++) {
            int next_i = (i == 5) ? 0 : i+1;
            delta_phase += wrap_pm_pi(config_.hall_edge_phcnt[next_i] - config_.hall_edge_phcnt[i]);
        }
        // ④ 修正反向旋转
        if (delta_phase < 0.0f) {
            config_.direction = -1;
            for (int i = 0; i < 6; i++)
                config_.hall_edge_phcnt[i] = wrap_pm_pi(-config_.hall_edge_phcnt[i]);
        } else {
            config_.direction = 1;
        }
        // ⑤ 归一化边沿时序
        float offset = config_.hall_edge_phcnt[0];
        for (int i = 0; i < 6; i++) {
            float& phcnt = config_.hall_edge_phcnt[i];
            phcnt = fmodf_pos((6.0f / (2.0f * M_PI)) * (phcnt - offset), 6.0f);
        }
    } else {
        config_.hall_edge_phcnt = hall_edge_defaults;  // ⑥ 失败回退到默认
    }

    calibrate_hall_phase_ = false;
    return success;
}
```

> **逐行解读①**：`hall_edge_phcnt`——6元素数组，存储每个Hall边沿对应的电气相位值。校准前全部清零。
>
> **逐行解读②**：运行30秒的lockin spin——相比极性校准的3秒，相位校准需要更多样本来平均。
>
> **逐行解读③**：通过累加相邻边沿相位差判断旋转方向。正值=正转（与编码器同向），负值=反转。
>
> **逐行解读④**：反向时将所有边沿相位取反（`wrap_pm_pi(-x)`），使相位从0→2π正向增加。
>
> **逐行解读⑤**：归一化——将第一个边沿偏移至0，然后缩放使6个边沿均匀分布在[0, 6)区间。`fmodf_pos`保证非负。
>
> **逐行解读⑥**：失败时回退到默认值{0,1,2,3,4,5}——假设理想均匀分布。

### 9.3 update()中的边沿相位采集逻辑

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:673-699 (update()中Hall分支)
if (calibrate_hall_phase_) {
    if (sample_hall_phase_ && last_hall_cnt_.has_value()) {
        int mod_hall_cnt = mod(hall_cnt - last_hall_cnt_.value(), 6);
        size_t edge_idx;
        if (mod_hall_cnt == 0) { goto skip; }     // 无变化
        else if (mod_hall_cnt == 1) {              // 正向边沿
            edge_idx = hall_cnt;
        } else if (mod_hall_cnt == 5) {            // 反向边沿
            edge_idx = last_hall_cnt_.value();
        } else {
            set_error(ERROR_ILLEGAL_HALL_STATE);   // 跳变>1步
            return false;
        }

        auto maybe_phase = axis_->open_loop_controller_.phase_.any();
        if (maybe_phase) {
            float phase = maybe_phase.value();
            hall_phase_calib_seen_count_[edge_idx]++;
            float& edge_phase = config_.hall_edge_phcnt[edge_idx];
            if (hall_phase_calib_seen_count_[edge_idx] == 1)
                edge_phase = phase;               // 首次赋值
            else {
                // 递归循环平均 (circularly wrapped recursive average)
                edge_phase += (phase - edge_phase) / hall_phase_calib_seen_count_[edge_idx];
                edge_phase = wrap_pm_pi(edge_phase);
            }
        }
    }
skip:
    last_hall_cnt_ = hall_cnt;
    return true; // Skip all velocity and phase estimation
}
```

> **逐行解读①**：`edge_idx`——关键设计。正向时用新扇区索引作为边沿索引，反向时用旧扇区索引。这保证了无论旋转方向，edge_idx始终指向同一个物理边沿。
>
> **逐行解读②**：**递归循环平均算法**——`E_new = E_old + (phase - E_old) / N`。这是在线计算算术平均的经典方法，无需存储所有历史样本。使用`wrap_pm_pi`处理±π环绕。
>
> **逐行解读③**：`goto skip`——无Hall变化时跳过所有速度/相位估计，直接返回。在校准期间，Hall模式不用PLL估计速度。

### 9.4 hall_model()：边沿插值位置估计

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:630-649
int32_t Encoder::hall_model(float internal_pos) {
    int32_t base_cnt = (int32_t)std::floor(internal_pos);

    float pos_in_range = fmodf_pos(internal_pos, 6.0f);
    int pos_idx = (int)pos_in_range;
    if (pos_idx == 6) pos_idx = 5; // rounding error guard
    int next_i = (pos_idx == 5) ? 0 : pos_idx+1;

    float below_edge = config_.hall_edge_phcnt[pos_idx];
    float above_edge = config_.hall_edge_phcnt[next_i];

    if (wrap_pm(pos_in_range - below_edge, 6.0f) < 0.0f)
        return base_cnt - 1;     // 低于below边沿
    else if (wrap_pm(pos_in_range - above_edge, 6.0f) > 0.0f)
        return base_cnt + 1;     // 高于above边沿
    return base_cnt;             // 在边沿之间
}
```

> **逐行解读**：hall_model()是PLL中encoder_model的具体实现。它将连续位置`internal_pos`映射到最近的整数Hall计数。使用校准后的`hall_edge_phcnt`边沿表来确定位置落在哪个Hall扇区。

---

## 10. Sincos编码器：ADC采样与atan2解算

### 10.1 Sincos编码器原理

Sincos（正余弦）编码器输出两路模拟电压：V_sin = A·sin(θ) 和 V_cos = A·cos(θ)。通过atan2计算角度：

```
θ = atan2(V_sin - V_offset, V_cos - V_offset)

ODrive实现:
  S = get_adc_relative_voltage(sin_pin) - 0.5   →归一化到[-0.5, 0.5]
  C = get_adc_relative_voltage(cos_pin) - 0.5
  θ = fast_atan2(S, C)
```

### 10.2 sample_now()中的Sincos采样

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:487-489
case MODE_SINCOS: {
    sincos_sample_s_ = get_adc_relative_voltage(get_gpio(config_.sincos_gpio_pin_sin)) - 0.5f;
    sincos_sample_c_ = get_adc_relative_voltage(get_gpio(config_.sincos_gpio_pin_cos)) - 0.5f;
} break;
```

> **逐行解读①**：`get_adc_relative_voltage()`——将ADC原始读数转换为相对于VREF的电压值[0, 1]。减去0.5将信号中心归零到[-0.5, 0.5]。
>
> **逐行解读②**：Sin/Cos引脚通过`config_.sincos_gpio_pin_sin/cos`配置（默认引脚3和4），这是ODrive板上专用的ADC输入通道。

### 10.3 update()中的Sincos位置计算

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:720-729
case MODE_SINCOS: {
    float phase = fast_atan2(sincos_sample_s_, sincos_sample_c_);
    int fake_count = (int)(1000.0f * phase);
    //CPR = 6283 = 2pi * 1k

    delta_enc = fake_count - count_in_cpr_;
    delta_enc = mod(delta_enc, 6283);
    if (delta_enc > 6283/2)
        delta_enc -= 6283;
} break;
```

> **逐行解读①**：`fast_atan2(s, c)`——ODrive使用`arm_atan2_f32`（CMSIS-DSP库的快速atan2实现），相比标准atan2更快但在精度上略有折衷。
>
> **逐行解读②**：`fake_count = (int)(1000.0f * phase)`——将相位[0, 2π]映射到[0, 6283]的伪计数空间。6283 ≈ 2π × 1000，将2π周期量化为6283个计数。这不是物理编码器线数，而是内部统一化处理的手段。
>
> **逐行解读③**：`mod(delta_enc, 6283)`然后折半处理——标准的角度差环绕处理，确保delta_enc在[-3141, 3141]范围内。

### 10.4 Sincos编码器参数

| 参数 | 值 | 说明 |
|------|-----|------|
| CPR (等效) | 6283 | 2π × 1000，内部伪计数分辨率 |
| 实际分辨率 | ADC位数限制 | STM32F4 ADC为12bit |
| 采样方式 | ADC注入通道 | 与控制周期同步 |
| 角度计算 | fast_atan2 (CMSIS-DSP) | 硬件浮点加速 |
| 默认Sin引脚 | GPIO pin 3 | 可配置 |
| 默认Cos引脚 | GPIO pin 4 | 可配置 |

> **注意**：Sincos模式在`apply_config()`中若`pre_calibrated=true`则直接设置`is_ready_=true`，因为模拟编码器不需要offset calibration。

---

## 11. SPI绝对值编码器架构：仲裁器与DMA

### 11.1 架构概览

ODrive使用SPI总线连接绝对值编码器。由于多个外设（M0编码器、M1编码器、可能的外部SPI设备）共享同一SPI总线，ODrive实现了一个SPI仲裁器：

```
                     ┌──────────────────────┐
                     │   Stm32SpiArbiter     │
                     │   (SPI总线仲裁器)      │
                     │                      │
                     │  transfer_async()    │
                     │  acquire_task()      │
                     │  release_task()      │
                     └──────┬───────────────┘
                            │ SPIx
              ┌─────────────┼─────────────┐
              │             │             │
        ┌─────▼─────┐ ┌────▼─────┐ ┌─────▼─────┐
        │  M0 Enc   │ │  M1 Enc  │ │  Other... │
        │  SPI_ABS  │ │  SPI_ABS │ │           │
        │  CS: pin1 │ │  CS: pin2│ │           │
        └───────────┘ └──────────┘ └───────────┘
```

### 11.2 abs_spi_start_transaction()：发起SPI传输

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:528-545
bool Encoder::abs_spi_start_transaction() {
    if (mode_ & MODE_FLAG_ABS){
        if (Stm32SpiArbiter::acquire_task(&spi_task_)) {   // ① 获取SPI总线
            spi_task_.ncs_gpio = abs_spi_cs_gpio_;          // ② 配置片选
            spi_task_.tx_buf = (uint8_t*)abs_spi_dma_tx_;
            spi_task_.rx_buf = (uint8_t*)abs_spi_dma_rx_;
            spi_task_.length = 1;                           // ③ 单次16bit传输
            spi_task_.on_complete = [](void* ctx, bool success) {
                ((Encoder*)ctx)->abs_spi_cb(success);       // ④ 完成回调
            };
            spi_task_.on_complete_ctx = this;
            spi_task_.next = nullptr;
            
            spi_arbiter_->transfer_async(&spi_task_);      // ⑤ 异步启动传输
        } else {
            return false;                                   // ⑥ 仲裁失败
        }
    }
    return true;
}
```

> **逐行解读①**：`acquire_task()`——尝试获取SPI总线使用权。如果另一个编码器的传输正在进行中，会返回false。这是一个非阻塞的尝试获取。
>
> **逐行解读②**：`ncs_gpio`——硬件片选引脚。SPI仲裁器在传输期间自动控制CS信号（拉低→传输→拉高）。
>
> **逐行解读③**：`length = 1`——每次只传输1个16bit字。大多数绝对值编码器的位置寄存器都是单个16bit值。
>
> **逐行解读④**：Lambda回调——将C风格的完成回调转发到C++成员函数`abs_spi_cb`。
>
> **逐行解读⑤**：`transfer_async()`——异步DMA传输。函数立即返回，SPI传输在后台通过DMA完成。完成后触发`on_complete`回调。
>
> **逐行解读⑥**：仲裁失败不报错——因为这只是表示"这次控制周期没轮到"，下次重试即可。

### 11.3 abs_spi_cb()：SPI传输完成回调

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:562-612
void Encoder::abs_spi_cb(bool success) {
    uint16_t pos;

    if (!success) {
        goto done;                   // ① 传输失败→跳过
    }

    switch (mode_) {
        case MODE_SPI_ABS_AMS: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            if (ams_parity(rawVal) || ((rawVal >> 14) & 1)) {
                goto done;           // ② 校验失败→跳过
            }
            pos = rawVal & 0x3fff;
        } break;

        case MODE_SPI_ABS_CUI: {
            uint16_t rawVal = abs_spi_dma_rx_[0];
            if (cui_parity(rawVal)) {
                goto done;           // ③ 校验失败→跳过
            }
            pos = rawVal & 0x3fff;
        } break;

        case MODE_SPI_ABS_RLS: {
            pos = (abs_spi_dma_rx_[0] >> 2) & 0x3fff;  // ④ RLS: 右移2bit
        } break;

        case MODE_SPI_ABS_MA732: {
            pos = (abs_spi_dma_rx_[0] >> 2) & 0x3fff;  // ⑤ MA732: 同RLS
        } break;

        default: {
           set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
           goto done;
        } break;
    }

    pos_abs_ = pos;
    abs_spi_pos_updated_ = true;      // ⑥ 标记新数据就绪
    if (config_.pre_calibrated) {
        is_ready_ = true;             // ⑦ 预校准→立即就绪
    }

done:
    Stm32SpiArbiter::release_task(&spi_task_);  // ⑧ 释放SPI总线
}
```

> **逐行解读①**：传输失败分支——如果DMA报告错误（超时、CRC错误等），直接跳转到释放总线。
>
> **逐行解读②**：AMS协议校验——`ams_parity()`检查偶校验，`(rawVal>>14)&1`检查bit14错误标志。
>
> **逐行解读③**：CUI协议校验——`cui_parity()`检查自定义校验。
>
> **逐行解读④⑤**：RLS和MA732编码器的数据都在bit[15:2]位置，右移2位后取低14位。
>
> **逐行解读⑥**：`abs_spi_pos_updated_ = true`——标志新位置数据就绪。update()函数会检查此标志。
>
> **逐行解读⑦**：预校准模式——绝对值编码器一旦获得有效位置即可就绪（因为绝对位置天然知道偏移关系）。
>
> **逐行解读⑧**：`release_task()`——无论成功与否，都释放SPI总线给其他使用者。

### 11.4 setup()中的SPI配置详情

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:42-54
spi_task_.config = {
    .Mode = SPI_MODE_MASTER,
    .Direction = SPI_DIRECTION_2LINES,
    .DataSize = SPI_DATASIZE_16BIT,        // 16位数据帧
    .CLKPolarity = (mode_ == MODE_SPI_ABS_AEAT || mode_ == MODE_SPI_ABS_MA732)
                    ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW,  // CPOL
    .CLKPhase = SPI_PHASE_2EDGE,           // CPHA=1 (第2边沿采样)
    .NSS = SPI_NSS_SOFT,                   // 软件控制片选
    .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16,  // f_SPI = 168MHz/16 = 10.5MHz
    .FirstBit = SPI_FIRSTBIT_MSB,          // 高位先传
    .TIMode = SPI_TIMODE_DISABLE,          // 非TI模式
    .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
    .CRCPolynomial = 10,
};
```

### 11.5 SPI编码器时钟极性差异

| 编码器 | CPOL | CPHA | 特殊要求 |
|--------|------|------|---------|
| AMS AS5047P/AS5048A | 0 (LOW) | 1 (2EDGE) | 标准SPI模式1 |
| CUI AMT23xx | 0 (LOW) | 1 (2EDGE) | 标准SPI模式1 |
| AEAT-8800 | 1 (HIGH) | 1 (2EDGE) | CPOL=1 |
| RLS Orbis | 0 (LOW) | 1 (2EDGE) | 标准SPI模式1 |
| MA732 | 1 (HIGH) | 1 (2EDGE) | CPOL=1, tx=0x0000 |

---

## 12. AMS AS5047P/AS5048A协议逐bit解析

### 12.1 AMS协议数据帧格式

```
AMS AS5047P/AS5048A SPI读取帧 (16bit):
  ┌──────┬──────┬──────────────────────┐
  │bit15 │bit14 │ bit[13:0]            │
  ├──────┼──────┼──────────────────────┤
  │ PAR  │ ERR  │  POS[13:0]           │
  │(偶校验)│(错误) │  14bit绝对位置       │
  └──────┴──────┴──────────────────────┘

PAR: 整个16bit数据的偶校验 (偶数个1则PAR=0)
ERR: 错误标志 (1=错误: 磁场过弱/过强, 失步等)
POS: 14bit绝对位置值 [0, 16383]
```

### 12.2 ams_parity()偶校验实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:547-553
uint8_t ams_parity(uint16_t v) {
    v ^= v >> 8;    // 折叠高8位到低8位
    v ^= v >> 4;    // 折叠高4位到低4位
    v ^= v >> 2;    // 折叠高2位到低2位
    v ^= v >> 1;    // 折叠高位到最低位
    return v & 1;   // 返回最低位 = XOR of all bits
}
```

> **逐行解读**：这是经典的并行XOR树实现。通过5次移位+XOR操作，将16bit的所有位的XOR结果归约到bit0。返回值0=偶数个1（偶校验正确），返回值1=奇数个1（偶校验失败）。

### 12.3 AMS解码流程

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:570-577
case MODE_SPI_ABS_AMS: {
    uint16_t rawVal = abs_spi_dma_rx_[0];
    // 检查偶校验是否正确 AND 错误标志是否清零
    if (ams_parity(rawVal) || ((rawVal >> 14) & 1)) {
        goto done;       // 任一检查失败→丢弃数据
    }
    pos = rawVal & 0x3fff;  // 提取低14位位置
} break;
```

> **逐行解读①**：双条件校验——`ams_parity(rawVal)`检查数据传输完整性，`(rawVal>>14)&1`检查AMS芯片内部状态（磁场异常等）。两条件用`||`连接，任一失败即丢弃。
>
> **逐行解读②**：`pos = rawVal & 0x3fff`——屏蔽bit[15:14]，仅取位置数据。0x3fff = 16383，覆盖14bit。

### 12.4 AMS编码器规格

| 参数 | AS5047P | AS5048A |
|------|---------|---------|
| 分辨率 | 14bit (16384 CPR) | 14bit (16384 CPR) |
| 最大转速 | 28000 RPM | 30000 RPM |
| 接口 | SPI (标准4线) | SPI / I2C |
| 校验 | 偶校验 + ERR标志 | 偶校验 + ERR标志 |
| 延迟 | < 100μs | < 100μs |

---


## 13. CUI AMT23xx协议与奇偶校验

### 13.1 CUI协议数据帧格式

```
CUI AMT23xx SPI读取帧 (16bit):
  ┌──────┬──────┬──────────────────────┐
  │bit15 │bit14 │ bit[13:0]            │
  ├──────┼──────┼──────────────────────┤
  │ K1   │ K0   │  POS[13:0]           │
  │(校验)│(校验)│  14bit绝对位置         │
  └──────┴──────┴──────────────────────┘

K1 = ~(bit[15:12]的高位xor结果)
K0 = ~(bit[11:0]的低位xor结果)
```

### 13.2 cui_parity()校验实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:555-560
uint8_t cui_parity(uint16_t v) {
    v ^= v >> 8;     // 折叠高8位到低8位
    v ^= v >> 4;     // 折叠高4位到低4位
    v ^= v >> 2;     // 折叠高2位到低2位
    return ~v & 3;   // 反相后取低2位
}
```

> **逐行解读①**：CUI的校验算法与AMS不同——它使用了反转XOR。`~v & 3`返回的是bit[1:0]的**反相**值。正确数据应返回0（校验通过）。
>
> **逐行解读②**：K1和K0是数据位xor结果的反相。当`cui_parity(rawVal)`返回非0时，表示校验失败。

### 13.3 CUI解码流程

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:579-586
case MODE_SPI_ABS_CUI: {
    uint16_t rawVal = abs_spi_dma_rx_[0];
    if (cui_parity(rawVal)) {
        goto done;           // 校验失败→丢弃
    }
    pos = rawVal & 0x3fff;   // 提取14bit位置
} break;
```

### 13.4 CUI AMT23xx编码器规格

| 参数 | 值 |
|------|-----|
| 分辨率 | 14bit (16384 CPR) |
| 接口 | SPI |
| 可编程零位 | 支持 (通过SPI命令) |
| 校验方式 | 反转XOR (K1/K0) |
| 默认配置CPR | CUI AMT232B: 16384 |

---

## 14. RLS Orbis与MA732协议解析

### 14.1 RLS Orbis协议

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:588-591
case MODE_SPI_ABS_RLS: {
    uint16_t rawVal = abs_spi_dma_rx_[0];
    pos = (rawVal >> 2) & 0x3fff;
} break;
```

> **逐行解读**：RLS Orbis编码器的位置数据在bit[15:2]，需要右移2位。没有内置校验位，因此不做数据完整性检查。

```
RLS Orbis SPI读取帧 (16bit):
  ┌──────────────────────────┬──────┐
  │ bit[15:2]                │bit[1:0]│
  ├──────────────────────────┼──────┤
  │  POS[13:0]               │  ?   │
  │  14bit绝对位置            │ (忽略)│
  └──────────────────────────┴──────┘
```

### 14.2 MA732协议

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:593-596
case MODE_SPI_ABS_MA732: {
    uint16_t rawVal = abs_spi_dma_rx_[0];
    pos = (rawVal >> 2) & 0x3fff;
} break;
```

> **逐行解读**：MA732的数据格式与RLS相同——bit[15:2]为14bit位置。但MA732需要特殊的SPI命令字（setup()中将`abs_spi_dma_tx_[0]`设为0x0000），且CPOL=HIGH。

### 14.3 SPI绝对值编码器对比

| 特性 | AMS AS5047P | CUI AMT23xx | AEAT-8800 | RLS Orbis | MA732 |
|------|------------|-------------|-----------|-----------|-------|
| 分辨率 | 14bit | 14bit | 14bit | 14bit | 14bit |
| 校验 | 偶校验+ERR | 反转XOR | 无 | 无 | 无 |
| CPOL | 0 | 0 | 1 | 0 | 1 |
| 数据偏移 | 0 | 0 | 0 | 右移2 | 右移2 |
| TX命令字 | 0xFFFF | 0xFFFF | 0xFFFF | 0xFFFF | 0x0000 |
| 最大SPI时钟 | 10MHz | 10MHz | 8MHz | 8MHz | 25MHz |

### 14.4 SPI错误率低通滤波

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:736-746 (update()中SPI_ABS分支)
if (abs_spi_pos_updated_ == false) {
    // 没有新数据 → 增加错误率
    spi_error_rate_ += current_meas_period * (1.0f - spi_error_rate_);
    if (spi_error_rate_ > 0.05f) {
        set_error(ERROR_ABS_SPI_COM_FAIL);
        return false;
    }
} else {
    // 有新数据 → 降低错误率
    spi_error_rate_ += current_meas_period * (0.0f - spi_error_rate_);
}
```

> **逐行解读①**：**一阶低通滤波器**——`spi_error_rate_`是SPI通信失败率的指数移动平均(EMA)。时间常数=1/current_meas_period。
>
> **逐行解读②**：错误率超过5%阈值→设置`ERROR_ABS_SPI_COM_FAIL`错误。这个设计容忍偶尔的SPI通信失败（如仲裁冲突、噪声干扰），但持续失败会报警。

---

## 15. 编码器PLL：锁相环位置/速度估计

### 15.1 PLL系统框图

```
                     ┌──────────────────────────────────┐
                     │          2nd-order PLL            │
                     │                                   │
  shadow_count_ ────▶│   ┌─────────┐                     │
  (观测值)           │   │ 鉴相器   │  delta_pos_counts   │
                     │──▶│(PD)     │────┐                │
                     │   └─────────┘    │                │
                     │                  ▼                │
  pos_estimate_ ◀────│   ┌──────────────────────┐       │
                     │   │  环路滤波器 (PI)      │       │
                     │   │  pll_kp_ (比例)      │       │
                     │   │  pll_ki_ (积分) ──────┤       │
                     │   └──────────┬───────────┘       │
                     │              │                    │
                     │   ┌──────────▼───────────┐       │
                     │   │  VCO (速度积分器)     │       │
                     │   │  pos += vel * dt     │       │
                     │   └──────────────────────┘       │
                     │              │                    │
  vel_estimate_ ◀────│              ▼                    │
                     │        pos_estimate_counts_       │
                     └──────────────────────────────────┘
```

### 15.2 PLL数学模型

```
连续时间传递函数:
                    pll_kp * s + pll_ki
  H(s) = ─────────────────────────────────
          s² + pll_kp * s + pll_ki

离散化 (前向欧拉):
  pos_pred = pos + vel * dt                    (预测)
  delta = observed - model(pred)               (鉴相)
  pos = pred + dt * pll_kp * delta             (比例修正)
  vel = vel + dt * pll_ki * delta              (积分修正)
```

### 15.3 PLL在update()中的实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:772-797
//// run pll (for now pll is in units of encoder counts)
// Predict current pos
pos_estimate_counts_ += current_meas_period * vel_estimate_counts_;
pos_cpr_counts_      += current_meas_period * vel_estimate_counts_;

// Encoder model
auto encoder_model = [this](float internal_pos)->int32_t {
    if (config_.mode == MODE_HALL)
        return hall_model(internal_pos);
    else
        return (int32_t)std::floor(internal_pos);
};

// discrete phase detector
float delta_pos_counts = (float)(shadow_count_ - encoder_model(pos_estimate_counts_));
float delta_pos_cpr_counts = (float)(count_in_cpr_ - encoder_model(pos_cpr_counts_));
delta_pos_cpr_counts = wrap_pm(delta_pos_cpr_counts, (float)(config_.cpr));
delta_pos_cpr_counts_ += 0.1f * (delta_pos_cpr_counts - delta_pos_cpr_counts_); // debug

// pll feedback
pos_estimate_counts_ += current_meas_period * pll_kp_ * delta_pos_counts;
pos_cpr_counts_ += current_meas_period * pll_kp_ * delta_pos_cpr_counts;
pos_cpr_counts_ = fmodf_pos(pos_cpr_counts_, (float)(config_.cpr));
vel_estimate_counts_ += current_meas_period * pll_ki_ * delta_pos_cpr_counts;

// snap to zero vel at very low speeds
bool snap_to_zero_vel = false;
if (std::abs(vel_estimate_counts_) < 0.5f * current_meas_period * pll_ki_) {
    vel_estimate_counts_ = 0.0f;
    snap_to_zero_vel = true;
}
```

> **逐行解读①**：**预测步骤**——`pos += vel * dt`。用上一周期估计的速度预测当前位置。这是PLL的前馈路径。
>
> **逐行解读②**：**encoder_model**——lambda函数，将浮点位置映射到整数计数。Hall模式使用hall_model()（边沿插值），其他模式使用floor()。
>
> **逐行解读③**：**鉴相器**——实际计数减预测位置。`delta_pos_counts`用于绝对位置估计，`delta_pos_cpr_counts`用于圈内位置（带CPR环绕处理）。
>
> **逐行解读④**：**比例反馈**——`pos += dt * pll_kp * delta`。先修正位置估计，比例项将位置拉向观测值。
>
> **逐行解读⑤**：**积分反馈**——`vel += dt * pll_ki * delta`。积分项修正速度估计，消除稳态误差。
>
> **逐行解读⑥**：**零速检测**——当速度低于`0.5*dt*pll_ki_`时强制归零。这防止了静止时的速度抖动（limit cycle），使位置估计更稳定。
>
> **逐行解读⑦**：调试用的`delta_pos_cpr_counts_`经过EMA平滑（系数0.1），便于在odrivetool中观测鉴相器输出。

### 15.4 两种位置估计的用途

| 估计量 | 类型 | 用途 |
|--------|------|------|
| `pos_estimate_counts_` | 绝对位置(32bit扩展) | 总圈数追踪，长行程定位 |
| `pos_cpr_counts_` | 圈内位置(mod CPR) | 电气换向，相位计算 |
| `vel_estimate_counts_` | 速度(基于cpr) | 速度闭环，相位插值 |

---

## 16. PLL增益计算与稳定性分析

### 16.1 update_pll_gains()完整实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:120-128
void Encoder::update_pll_gains() {
    pll_kp_ = 2.0f * config_.bandwidth;           // ① 比例增益
    pll_ki_ = 0.25f * (pll_kp_ * pll_kp_);       // ② 积分增益 (临界阻尼)

    // ③ 离散时间稳定性检查
    if (!(current_meas_period * pll_kp_ < 1.0f)) {
        set_error(ERROR_UNSTABLE_GAIN);
    }
}
```

> **逐行解读①**：`pll_kp = 2 * bandwidth`——对于二阶PLL，比例增益设定为2倍带宽。这是标准PLL设计实践，使系统响应速度匹配期望带宽。
>
> **逐行解读②**：`pll_ki = 0.25 * pll_kp²`——**临界阻尼**条件。对于二阶系统，ζ=1（临界阻尼）时，`ki = 0.25 * kp²`。这样可以避免振荡同时保持最快响应。
>
> **逐行解读③**：`dt * kp < 1.0`——离散时间稳定性条件。前向欧拉离散化的稳定域要求`|1 - dt*kp| < 1`，即`0 < dt*kp < 2`。ODrive使用更保守的`dt*kp < 1`。

### 16.2 PLL增益公式推导

```
连续时间二阶PLL闭环传递函数:
                    kp*s + ki
  H(s) = ─────────────────────────
          s² + kp*s + ki

特征方程: s² + kp*s + ki = 0

临界阻尼条件 (ζ=1):
  kp² - 4*ki = 0  →  ki = kp²/4 = 0.25 * kp²

带宽近似 (对于ζ=1):
  ω_bw ≈ 0.5 * kp  →  kp ≈ 2 * ω_bw
```

### 16.3 稳定性边界计算

| bandwidth (rad/s) | pll_kp | pll_ki | dt*kp | 是否稳定 |
|-------------------|--------|--------|-------|---------|
| 100 | 200 | 10000 | 0.025 | ✅ |
| 500 | 1000 | 250000 | 0.125 | ✅ |
| 1000 | 2000 | 1,000,000 | 0.25 | ✅ |
| 2000 | 4000 | 4,000,000 | 0.5 | ✅ |
| 4000 | 8000 | 16,000,000 | 1.0 | ⚠️ 边界 |
| 8000 | 16000 | 64,000,000 | 2.0 | ❌ 不稳定 |

> **注意**：`dt = current_meas_period = 125μs = 1/8000`。稳定性边界约在bandwidth=4000 rad/s (≈637Hz)。超过此值触发`ERROR_UNSTABLE_GAIN`。

### 16.4 与SensorlessEstimator中PLL的对比

```cpp
// 文件: Firmware/MotorControl/sensorless_estimator.cpp:25-27
// 完全相同的增益计算公式!
float pll_kp = 2.0f * config_.pll_bandwidth;
float pll_ki = 0.25f * (pll_kp * pll_kp);
```

> **设计一致性**：Encoder和SensorlessEstimator使用完全相同的PLL增益公式。代码中有TODO注释提到两者存在代码重复，理想情况下应提取为共享的PLL组件。

### 16.5 PLL增益调参建议

| 应用场景 | 推荐bandwidth | 响应特性 |
|---------|-------------|---------|
| 低速高精度定位 | 100-300 rad/s | 慢响应，低噪声 |
| 通用伺服控制 | 500-1000 rad/s | 平衡 |
| 高速/高动态 | 1000-2000 rad/s | 快响应，高带宽 |
| 极限性能 | 2000-3000 rad/s | 最高带宽，轻微噪声 |

---


## 17. 位置插值：亚计数精度相位估计

### 17.1 插值状态机

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:811-829
//// run encoder count interpolation
int32_t corrected_enc = count_in_cpr_ - config_.phase_offset;

// if we are stopped, make sure we don't randomly drift
if (snap_to_zero_vel || !config_.enable_phase_interpolation) {
    interpolation_ = 0.5f;                         // 状态0: 静止/禁用→居中
// reset interpolation if encoder edge comes
} else if (delta_enc > 0) {
    interpolation_ = 0.0f;                         // 状态1: 正向边沿→0
} else if (delta_enc < 0) {
    interpolation_ = 1.0f;                         // 状态2: 反向边沿→1
} else {
    // Interpolate (predict) between encoder counts using vel_estimate
    interpolation_ += current_meas_period * vel_estimate_counts_;  // 状态3: 插值
    // don't allow interpolation indicated position outside of [enc, enc+1)
    if (interpolation_ > 1.0f) interpolation_ = 1.0f;
    if (interpolation_ < 0.0f) interpolation_ = 0.0f;
}
float interpolated_enc = corrected_enc + interpolation_;
```

> **逐行解读①**：**插值状态机**——interpolation_有4个状态：静止居中(0.5)、正向边沿归零(0.0)、反向边沿归一(1.0)、正常插值预测(0→1连续变化)。
>
> **逐行解读②**：**物理含义**——`interpolation_`表示在相邻两个编码器计数之间的亚计数位置。[0,1)区间内，0=刚经过前一个计数边沿，1=即将到达下一个计数边沿。
>
> **逐行解读③**：**静止策略**——电机停止时将插值固定在0.5（两个计数正中间）。这避免了静止时因微小速度估计噪声导致的插值漂移。
>
> **逐行解读④**：**边沿复位**——每当检测到编码器计数变化（delta_enc≠0），将插值重置到对应边沿。这确保了插值不会因累积误差而与实际计数脱节。
>
> **逐行解读⑤**：**速度预测插值**——`interpolation_ += dt * vel_estimate_counts_`。假设匀速运动，用速度估计预测在计数周期内的位置。clamp在[0, 1]防止越界。
>
> **逐行解读⑥**：**同步性检查**——TODO注释提到"At high velocities the first phase in this count may very well not be at the edge"——高速时计数边沿与相位的关系偏离理想假设。

### 17.2 位移→电气相位转换

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:831-839
//// compute electrical phase
float elec_rad_per_enc = axis_->motor_.config_.pole_pairs * 2 * M_PI * (1.0f / (float)(config_.cpr));
float ph = elec_rad_per_enc * (interpolated_enc - config_.phase_offset_float);
     
if (is_ready_) {
    phase_ = wrap_pm_pi(ph) * config_.direction;
    phase_vel_ = (2*M_PI) * *vel_estimate_.present() * axis_->motor_.config_.pole_pairs * config_.direction;
}
```

> **逐行解读①**：`elec_rad_per_enc`——每个编码器计数对应的电气弧度。公式：`pole_pairs × 2π / cpr`。例如：7对极电机，cpr=8192，则`7×2π/8192 ≈ 0.00537 rad/count`。
>
> **逐行解读②**：相位计算——`ph = elec_rad_per_enc × (interpolated_enc - phase_offset_float)`。`phase_offset_float`是校准得到的亚计数偏移。
>
> **逐行解读③**：方向校正——`phase_ = wrap_pm_pi(ph) * direction`。direction=±1处理编码器与电机可能反向安装的情况。
>
> **逐行解读④**：速度转换——`phase_vel_ = 2π × vel_estimate × pole_pairs × direction`。将机械速度[turn/s]转换为电气速度[rad/s]。
>
> **逐行解读⑤**：安全性——仅在`is_ready_=true`时输出相位和速度。校准未完成前不输出，防止错误数据进入控制回路。

---

## 18. offset calibration：偏移校准完整流程

### 18.1 校准问题定义

```
校准目标: 确定编码器的电气0位与电机A相电气0位之间的偏移角。

如果不校准:
  编码器读数为0时 ←→ 电机磁场可能在任何位置
  → 后续的Park/Clarke变换使用错误的相位
  → 电流矢量与实际磁场不对齐
  → 转矩输出错误甚至反转

校准后的效果:
  count_in_cpr_ - phase_offset = 电机电气0位对应的编码器计数
```

### 18.2 run_offset_calibration()完整流程分析

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:328-463
bool Encoder::run_offset_calibration() {
    const float start_lock_duration = 1.0f;

    // ① 前置条件检查
    if (config_.use_index && !index_found_) {
        set_error(ERROR_INDEX_NOT_FOUND_YET);
        return false;
    }
    if (config_.mode == MODE_HALL && !config_.hall_polarity_calibrated) {
        set_error(ERROR_HALL_NOT_CALIBRATED_YET);
        return false;
    }

    // ② 同步 shadow_count_ 和 count_in_cpr_
    shadow_count_ = count_in_cpr_;

    // ③ 配置开环控制器参数
    CRITICAL_SECTION() {
        axis_->open_loop_controller_.Idq_setpoint_ = {0.0f, 0.0f};
        axis_->open_loop_controller_.Vdq_setpoint_ = {0.0f, 0.0f};
        axis_->open_loop_controller_.phase_ = 0.0f;
        axis_->open_loop_controller_.phase_vel_ = 0.0f;

        float max_current_ramp = axis_->motor_.config_.calibration_current 
                                 / start_lock_duration * 2.0f;
        axis_->open_loop_controller_.max_current_ramp_ = max_current_ramp;
        axis_->open_loop_controller_.max_voltage_ramp_ = max_current_ramp;
        axis_->open_loop_controller_.max_phase_vel_ramp_ = INFINITY;
        axis_->open_loop_controller_.target_current_ = 
            axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL 
            ? axis_->motor_.config_.calibration_current : 0.0f;
        axis_->open_loop_controller_.target_voltage_ = 
            axis_->motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL 
            ? 0.0f : axis_->motor_.config_.calibration_current;
        axis_->open_loop_controller_.target_vel_ = 0.0f;
        axis_->open_loop_controller_.total_distance_ = 0.0f;
        axis_->open_loop_controller_.phase_ = 
        axis_->open_loop_controller_.initial_phase_ = 
            wrap_pm_pi(0 - config_.calib_scan_distance / 2.0f);

        // ④ 连接信号线 (InputPort/OutputPort)
        axis_->motor_.current_control_.Idq_setpoint_src_.connect_to(
            &axis_->open_loop_controller_.Idq_setpoint_);
        axis_->motor_.current_control_.Vdq_setpoint_src_.connect_to(
            &axis_->open_loop_controller_.Vdq_setpoint_);
        axis_->motor_.current_control_.phase_src_.connect_to(
            &axis_->open_loop_controller_.phase_);
        axis_->acim_estimator_.rotor_phase_src_.connect_to(
            &axis_->open_loop_controller_.phase_);
        axis_->motor_.phase_vel_src_.connect_to(
            &axis_->open_loop_controller_.phase_vel_);
        axis_->motor_.current_control_.phase_vel_src_.connect_to(
            &axis_->open_loop_controller_.phase_vel_);
        axis_->acim_estimator_.rotor_phase_vel_src_.connect_to(
            &axis_->open_loop_controller_.phase_vel_);
    }
    axis_->wait_for_control_iteration();
    
    axis_->motor_.arm(&axis_->motor_.current_control_);

    // ⑤ 锁定阶段 (1秒)
    for (size_t i = 0; i < (size_t)(start_lock_duration * 1000.0f); ++i) {
        if (!axis_->motor_.is_armed_) return false;
        if (axis_->requested_state_ != Axis::AXIS_STATE_UNDEFINED) {
            axis_->motor_.disarm();
            return false;
        }
        osDelay(1);
    }

    // ⑥ 正向扫描
    int32_t init_enc_val = shadow_count_;
    uint32_t num_steps = 0;
    int64_t encvaluesum = 0;

    CRITICAL_SECTION() {
        axis_->open_loop_controller_.target_vel_ = config_.calib_scan_omega;
        axis_->open_loop_controller_.total_distance_ = 0.0f;
    }

    while ((axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED) 
           && axis_->motor_.is_armed_) {
        bool reached_target_dist = 
            axis_->open_loop_controller_.total_distance_.any().value_or(-INFINITY) 
            >= config_.calib_scan_distance;
        if (reached_target_dist) break;
        encvaluesum += shadow_count_;
        num_steps++;
        osDelay(1);
    }

    // ⑦ 方向检测与CPR检查
    if (shadow_count_ > init_enc_val + 8)
        config_.direction = 1;
    else if (shadow_count_ < init_enc_val - 8)
        config_.direction = -1;
    else {
        set_error(ERROR_NO_RESPONSE);
        axis_->motor_.disarm();
        return false;
    }

    float elec_rad_per_enc = axis_->motor_.config_.pole_pairs * 2 * M_PI 
                             * (1.0f / (float)(config_.cpr));
    float expected_encoder_delta = config_.calib_scan_distance / elec_rad_per_enc;
    calib_scan_response_ = std::abs(shadow_count_ - init_enc_val);
    if (std::abs(calib_scan_response_ - expected_encoder_delta) 
        / expected_encoder_delta > config_.calib_range) {
        set_error(ERROR_CPR_POLEPAIRS_MISMATCH);
        axis_->motor_.disarm();
        return false;
    }

    // ⑧ 反向扫描
    CRITICAL_SECTION() {
        axis_->open_loop_controller_.target_vel_ = -config_.calib_scan_omega;
    }

    while ((axis_->requested_state_ == Axis::AXIS_STATE_UNDEFINED) 
           && axis_->motor_.is_armed_) {
        bool reached_target_dist = 
            axis_->open_loop_controller_.total_distance_.any().value_or(INFINITY) 
            <= 0.0f;
        if (reached_target_dist) break;
        encvaluesum += shadow_count_;
        num_steps++;
        osDelay(1);
    }

    if (!axis_->motor_.is_armed_) return false;
    axis_->motor_.disarm();

    // ⑨ 计算偏移量
    config_.phase_offset = encvaluesum / num_steps;
    int32_t residual = encvaluesum - ((int64_t)config_.phase_offset 
                       * (int64_t)num_steps);
    config_.phase_offset_float = (float)residual / (float)num_steps + 0.5f;
    // add 0.5 to center-align state to phase

    is_ready_ = true;
    return true;
}
```

### 18.3 校准流程时序图

```
  Phase
   ↑
   │  ┌────────────────────────────────────────────┐
   │  │ ① 锁定阶段 (1s)    │ ② 正向扫描            │
   │  │ Id=calib_current   │ vel=calib_scan_omega  │
   │  │ 转子对齐到-8π      │ 扫描+8π电角度          │
   │  │                    │ encvaluesum累加        │
   │  ├────────────────────┼───────────────────────┤
   │  │                    │                       │
   │──┼────────────────────┼───────────────────────┼──→ time
   │  │                    │           │           │
   │  │                    │           │ ③ 反向扫描 │
   │  │                    │           │ vel=-omega │
   │  │                    │           │ 扫描-8π    │
   │  └────────────────────┴───────────┴───────────┘
   │
   │  ④ 计算:
   │     phase_offset = Σenc / N
   │     phase_offset_float = residual/N + 0.5
```

> **逐行解读①**：**前置条件**——如果配置了Z相索引但未找到→报ERROR_INDEX_NOT_FOUND_YET；Hall模式但极性未校准→报ERROR_HALL_NOT_CALIBRATED_YET。
>
> **逐行解读②**：**同步计数**——`shadow_count_ = count_in_cpr_`。校准使用shadow_count_计算偏移，但偏移最终应用于count_in_cpr_。因此在校准前同步两者。
>
> **逐行解读③**：**开环控制器配置**——ODrive的offset calibration不使用编码器反馈来控制电机，而是使用开环电压/电流控制驱动电机恒速旋转，编码器仅作为被动观测器记录位置。
>
> **逐行解读④**：**信号线重连**——将电流控制器的相位/速度/电流设定值全部连接到开环控制器，旁路正常的编码器→控制器→电机闭环路径。这是一种"开环驱动+编码器观测"的校准策略。
>
> **逐行解读⑤**：**锁定阶段**——1秒的直流锁定(DC Lock-in)。注入恒定的Id电流（通常为额定电流的10-20%），将转子拉到已知位置（-calib_scan_distance/2 = -8π ≈ -25.1 rad elec）。这对齐了电机磁场与开环控制器的初始相位。
>
> **逐行解读⑥**：**正向扫描**——以`calib_scan_omega`(默认4π rad/s)恒速扫描`calib_scan_distance`(默认16π rad)电角度。期间每1ms累加一次编码器读数。总扫描时间约4秒。
>
> **逐行解读⑦**：**CPR检查**——验证实际编码器计数变化量是否与预期一致。预期值 = `calib_scan_distance / elec_rad_per_enc`。误差超过`calib_range`(默认2%)→报ERROR_CPR_POLEPAIRS_MISMATCH。
>
> **逐行解读⑧**：**反向扫描**——以相同速度反向扫描回起始位置。双向扫描的目的是消除摩擦/齿槽效应导致的偏差。
>
> **逐行解读⑨**：**偏移计算**——
> - `phase_offset = Σenc / N`：整数部分=所有采样点的编码器读数平均值
> - `phase_offset_float = residual/N + 0.5`：亚计数部分，+0.5使相位居中对齐到计数中心
> - 双向扫描的对称性使摩擦力导致的系统误差在平均中被消除

### 18.4 校准参数推荐

| 参数 | 默认值 | 用途 | 调整建议 |
|------|--------|------|---------|
| calib_scan_distance | 16π ≈ 50.3 rad(el) | 扫描电角度范围 | 增大可提高CPR检测精度 |
| calib_scan_omega | 4π ≈ 12.57 rad/s | 扫描电速度 | 低速=更准确，但更慢 |
| calib_range | 0.02 (2%) | CPR检测容差 | 放宽=容忍更大误差 |
| calibration_current | 10 (A) | 锁定和对齐电流 | 通常为额定电流10-20% |

---

## 19. direction find：编码器方向自动检测

### 19.1 run_direction_find()实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:183-207
bool Encoder::run_direction_find() {
    int32_t init_enc_val = shadow_count_;

    Axis::LockinConfig_t lockin_config = axis_->config_.calibration_lockin;
    lockin_config.finish_distance = lockin_config.vel * 3.0f; // 运行3秒
    lockin_config.finish_on_distance = true;
    lockin_config.finish_on_enc_idx = false;
    lockin_config.finish_on_vel = false;
    bool success = axis_->run_lockin_spin(lockin_config, false);

    if (success) {
        // 检查响应和方向
        if (shadow_count_ > init_enc_val + 8) {
            config_.direction = 1;       // 电机与编码器同向
        } else if (shadow_count_ < init_enc_val - 8) {
            config_.direction = -1;      // 电机与编码器反向
        } else {
            config_.direction = 0;       // 编码器无响应
        }
    }

    return success;
}
```

> **逐行解读①**：方向检测与offset calibration的方向检测逻辑一致——用lockin spin开环驱动电机恒速旋转，比较编码器计数变化方向与电机驱动方向。
>
> **逐行解读②**：阈值±8——因为lockin spin需要一定时间建立稳定速度，初期可能有微小抖动。±8的阈值过滤掉这些抖动。
>
> **逐行解读③**：`direction=0`——编码器无响应时设置为0。后续offset calibration会重新检测并设置正确的direction。

### 19.2 方向检测的三种结果

| 结果 | direction值 | 含义 | 
|------|-----------|------|
| 同向 | 1 | 电机正转↔编码器正转，无需翻转 |
| 反向 | -1 | 电机正转↔编码器反转，需在相位输出时翻转 |
| 无响应 | 0 | 编码器未连接或故障 |

---

## 20. run_index_search：Z相索引搜索

### 20.1 完整实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:174-181
bool Encoder::run_index_search() {
    config_.use_index = true;     // ① 使能索引功能
    index_found_ = false;         // ② 重置标志
    set_idx_subscribe();          // ③ 订阅GPIO中断

    bool success = axis_->run_lockin_spin(axis_->config_.calibration_lockin, false);
    return success;
}
```

> **逐行解读①**：`config_.use_index = true`——使能索引功能，这会导致`set_idx_subscribe()`订阅Z相GPIO中断。
>
> **逐行解读②**：`index_found_ = false`——重置索引找到标志。lockin spin期间若捕获到Z相脉冲，`enc_index_cb()`会将此标志设为true。
>
> **逐行解读③**：`set_idx_subscribe()`——订阅Z相GPIO的上升沿中断。在lockin spin期间，电机旋转使索引脉冲触发中断。
>
> **逐行解读④**：lockin spin结束后，通过`index_found_`判断是否成功。如果`find_idx_on_lockin_only=true`，lockin结束后中断会被取消订阅（防止误触发）。

### 20.2 索引搜索流程图

```
run_index_search()
  │
  ├── use_index = true
  ├── index_found_ = false  
  ├── set_idx_subscribe() → 订阅Z相GPIO中断
  │
  ├── run_lockin_spin() → 电机恒速旋转
  │     │
  │     ├── 控制循环中... 
  │     │   encoder.update() 正常运行
  │     │
  │     └── Z相脉冲触发 → enc_index_cb()
  │           ├── set_circular_count(0, false)
  │           ├── set_linear_count(index_offset * cpr)
  │           ├── index_found_ = true
  │           └── 取消中断订阅 (只触发一次)
  │
  └── return success (index_found_现在为true)
```

---


## 21. 编码器错误检测体系

### 21.1 错误码定义 (odrive-interface.yaml)

```yaml
# 文件: Firmware/odrive-interface.yaml:1208-1249
flags:
  UNSTABLE_GAIN:                  # PLL增益不稳定
  CPR_POLEPAIRS_MISMATCH:         # CPR vs 极对数不匹配
    doc: |
      Confirm you have entered the correct count per rotation (CPR) for
      your encoder. The ODrive uses your supplied value for the motor 
      pole pairs to measure the CPR. So you should also double check 
      this value.
      If your encoder cpr and motor pole pair settings are correct,
      this error can be caused because motor cogging makes the motor
      move less or more than commanded.
      Note that the AMT encoders are configurable using the micro-
      switches on the encoder PCB and so you may need to check that
      these are in the right positions. If your encoder lists its pulse
      per rotation (PPR) multiply that number by four to get CPR.
  NO_RESPONSE:                    # 编码器无响应
    doc: |
      Confirm that your encoder is plugged into the right pins on the
      ODrive board.
  UNSUPPORTED_ENCODER_MODE:       # 不支持的编码器模式
  ILLEGAL_HALL_STATE:             # 非法Hall状态(000或111)
    doc: |
      Hall effect encoder only have 6 valid states out of 8 (2^3) 
      possible states. An invalid state can be caused by noise or a 
      hardware fault. If you get this error and you are sure that your 
      electrical connections are correct, add 22nF capacitors between 
      the encoder A,B,Z pins and ground to filter out noise.
  INDEX_NOT_FOUND_YET:            # Z相索引未找到
    doc: |
      Check that your encoder is a model that has an index pulse. If
      your encoder does not have a wire connected to pin Z on your
      ODrive then it does not output an index pulse.
  ABS_SPI_TIMEOUT:                # SPI绝对值编码器超时
  ABS_SPI_COM_FAIL:               # SPI通信失败(错误率>5%)
  ABS_SPI_NOT_READY:              # SPI绝对值编码器未就绪
  HALL_NOT_CALIBRATED_YET:        # Hall极性尚未校准
```

### 21.2 错误触发机制

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:69-74
void Encoder::set_error(Error error) {
    vel_estimate_valid_ = false;      // ① 使速度估计无效
    pos_estimate_valid_ = false;      // ② 使位置估计无效
    error_ |= error;                  // ③ 累积错误标志
    axis_->error_ |= Axis::ERROR_ENCODER_FAILED;  // ④ 向上传播到Axis
}
```

> **逐行解读①-②**：错误发生后立即将位置和速度估计标记为无效。这防止错误数据进入控制回路导致电机失控。
>
> **逐行解读③**：`error_ |= error`——使用位或操作累积多个错误。`error_`是枚举的位掩码组合。
>
> **逐行解读④**：错误向上传播——编码器错误同时设置Axis级别的`ERROR_ENCODER_FAILED`标志。Axis的`do_checks()`检查所有子系统错误。

### 21.3 错误触发场景汇总

| 错误码 | 触发条件 | 检测位置 | 严重程度 |
|--------|---------|---------|---------|
| UNSTABLE_GAIN | `dt*pll_kp >= 1.0` | `update_pll_gains()` | 致命(无法运行) |
| CPR_POLEPAIRS_MISMATCH | 实际CPR偏差 > calib_range | `run_offset_calibration()` | 致命(校准失败) |
| NO_RESPONSE | 编码器计数变化 < 8 | `run_offset_calibration()` | 致命(编码器未连接) |
| UNSUPPORTED_ENCODER_MODE | mode不是已知值 | `sample_now()`, `update()` | 致命(配置错误) |
| ILLEGAL_HALL_STATE | Hall=0b000或0b111 | `update()` Hall分支 | 可恢复(噪声) |
| INDEX_NOT_FOUND_YET | use_index=true但index_found_=false | `run_offset_calibration()` | 阻塞(需先index search) |
| ABS_SPI_COM_FAIL | spi_error_rate_ > 0.05 | `update()` SPI分支 | 致命(SPI通信异常) |
| HALL_NOT_CALIBRATED_YET | Hall模式但极性未校准 | `run_offset_calibration()` | 阻塞(需先Hall校准) |

### 21.4 错误恢复策略

```
Encoder错误状态机:
  ERROR_NONE ──── set_error() ───→ ERROR_XXX
       ▲                              │
       │                              │
       └──── 需要重新校准或重启 ───────┘
       
  大多数错误需要:
  1. 检查硬件连接
  2. 重新运行相关校准程序
  3. 或重启ODrive
```

---

## 22. sample_now()：统一采样入口

### 22.1 完整实现

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:477-511
void Encoder::sample_now() {
    switch (mode_) {
        case MODE_INCREMENTAL: {
            tim_cnt_sample_ = (int16_t)timer_->Instance->CNT;
        } break;

        case MODE_HALL: {
            // do nothing: samples already captured in general GPIO capture
        } break;

        case MODE_SINCOS: {
            sincos_sample_s_ = get_adc_relative_voltage(
                get_gpio(config_.sincos_gpio_pin_sin)) - 0.5f;
            sincos_sample_c_ = get_adc_relative_voltage(
                get_gpio(config_.sincos_gpio_pin_cos)) - 0.5f;
        } break;

        case MODE_SPI_ABS_AMS:
        case MODE_SPI_ABS_CUI:
        case MODE_SPI_ABS_AEAT:
        case MODE_SPI_ABS_RLS:
        case MODE_SPI_ABS_MA732:
        {
            abs_spi_start_transaction();  // 发起异步SPI传输
        } break;

        default: {
           set_error(ERROR_UNSUPPORTED_ENCODER_MODE);
        } break;
    }

    // 统一GPIO端口采样 (所有模式都执行)
    for (size_t i = 0; i < sizeof(ports_to_sample) / sizeof(ports_to_sample[0]); ++i) {
        port_samples_[i] = ports_to_sample[i]->IDR;
    }
}
```

> **逐行解读①**：**增量模式**——最简采样，仅需1行。硬件在后台自动完成正交解码。
>
> **逐行解读②**：**Hall模式**——不做任何操作！因为Hall状态在函数末尾的GPIO统一采样中已经获取。
>
> **逐行解读③**：**Sincos模式**——2次ADC转换+电压归一化。`get_adc_relative_voltage()`读取ADC值并转为电压比。
>
> **逐行解读④**：**SPI绝对值模式**——5个SPI模式走同一分支。`abs_spi_start_transaction()`是非阻塞的：发起DMA传输后立即返回，SPI传输在后台完成。真正的数据在`abs_spi_cb()`回调中处理。
>
> **逐行解读⑤**：**GPIO统一采样**——无论哪种模式，每周期都读取GPIOA/B/C的IDR寄存器。Hall传感器依赖此快照。

### 22.2 各模式采样时序

| 模式 | 采样操作 | 耗时 | 是否阻塞 |
|------|---------|------|---------|
| INCREMENTAL | 读16bit寄存器 | < 100ns | 否 |
| HALL | (由GPIO统一采样完成) | < 200ns | 否 |
| SINCOS | 2×ADC读取+电压转换 | ~2μs | 否 |
| SPI_ABS_* | 发起DMA传输 | ~500ns | 否(DMA后台完成) |

> **关键设计**：所有采样操作都是非阻塞的或者极短耗时的。这是硬实时要求——`sample_now()`在PRIO_LEVEL_1中断中运行，必须保证确定性执行时间。

---

## 23. update()：编码器主更新函数完整解读

### 23.1 函数签名与总体结构

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:651-842
bool Encoder::update() {
    // ─── 步骤1: delta_enc 计算 (各模式不同) ───
    int32_t delta_enc = 0;
    int32_t pos_abs_latched = pos_abs_; // LATCH (原子读取)
    
    switch (mode_) {
        case MODE_INCREMENTAL: { /* 16→32bit扩展 */ } break;
        case MODE_HALL:        { /* Hall解码+校准 */ } break;
        case MODE_SINCOS:      { /* atan2+伪计数 */ } break;
        case MODE_SPI_ABS_*:   { /* SPI错误率+增量 */ } break;
        default:               { /* 错误 */ } break;
    }
    
    // ─── 步骤2: 计数更新 ───
    shadow_count_ += delta_enc;
    count_in_cpr_ += delta_enc;
    count_in_cpr_ = mod(count_in_cpr_, config_.cpr);
    if(mode_ & MODE_FLAG_ABS)
        count_in_cpr_ = pos_abs_latched;
    
    // ─── 步骤3: PLL锁相环 ───
    float pos_cpr_counts_last = pos_cpr_counts_;
    // 预测 → 鉴相 → 比例反馈 → 积分反馈 → 零速检测
    
    // ─── 步骤4: 输出转换 ───
    pos_estimate_ = pos_estimate_counts_ / cpr;
    vel_estimate_ = vel_estimate_counts_ / cpr;
    // pos_circular_ 多圈累计
    
    // ─── 步骤5: 相位插值 ───
    // 插值状态机 → interpolated_enc
    
    // ─── 步骤6: 电气相位计算 ───
    float elec_rad_per_enc = pole_pairs * 2π / cpr;
    float ph = elec_rad_per_enc * (interpolated_enc - phase_offset_float);
    if (is_ready_) {
        phase_ = wrap_pm_pi(ph) * direction;
        phase_vel_ = 2π * vel_estimate * pole_pairs * direction;
    }
    
    return true;
}
```

### 23.2 update()完整调用序列图

```
update() 每次被调用时 (8kHz):
  
  ┌─ ① 读取锁存值 ─────────────────────────────────┐
  │  pos_abs_latched = pos_abs_ (原子32bit读)       │
  ├─ ② delta_enc计算 (Switch on mode_) ─────────────┤
  │  INCREMENTAL: 16→32bit符号扩展                  │
  │  HALL:        decode_hall + modulo 6           │
  │  SINCOS:      fast_atan2 + 6283取模             │
  │  SPI_ABS:     mod(delta, cpr) + 错误率滤波       │
  ├─ ③ 更新计数器 ──────────────────────────────────┤
  │  shadow_count_ += delta_enc                    │
  │  count_in_cpr_ = mod(count_in_cpr_+delta, cpr) │
  │  if ABS: count_in_cpr_ = pos_abs_latched       │
  ├─ ④ PLL估计 ────────────────────────────────────┤
  │  预测: pos += vel * dt                         │
  │  鉴相: delta = observed - model(pred)           │
  │  比例: pos += dt * kp * delta                  │
  │  积分: vel += dt * ki * delta                  │
  │  零速: snap_to_zero if |vel| < threshold       │
  ├─ ⑤ 输出转换 ────────────────────────────────────┤
  │  pos_estimate_ = pos_counts / cpr  [turn]      │
  │  vel_estimate_ = vel_counts / cpr  [turn/s]    │
  │  pos_circular_ += mod(delta_cpr/cpr, 1.0)      │
  ├─ ⑥ 插值状态机 ──────────────────────────────────┤
  │  静止: interpolation_ = 0.5                    │
  │  正向边沿: interpolation_ = 0.0                 │
  │  反向边沿: interpolation_ = 1.0                 │
  │  正常: interpolation_ += vel * dt              │
  ├─ ⑦ 相位输出 ────────────────────────────────────┤
  │  ph = elec_rad_per_enc * (interpolated - offset)│
  │  phase_ = wrap_pm_pi(ph) * direction           │
  │  phase_vel_ = 2π * vel * pole_pairs * direction │
  └──────────────────────────────────────────────────┘
```

### 23.3 update()中的pos_circular_多圈位置

```cpp
// 文件: Firmware/MotorControl/encoder.cpp:803-809
float pos_circular = pos_circular_.any().value_or(0.0f);
pos_circular += wrap_pm((pos_cpr_counts_ - pos_cpr_counts_last) / (float)config_.cpr, 1.0f);
pos_circular = fmodf_pos(pos_circular, axis_->controller_.config_.circular_setpoint_range);
pos_circular_ = pos_circular;
```

> **逐行解读**：`pos_circular_`是一个不断累积的多圈位置（turn单位），不受CPR环绕限制。每次update()累加圈内位置变化量，然后用`fmodf_pos`限制在`circular_setpoint_range`内。用于环形位置控制（如多圈定位）。

---

## 24. 限位开关(Endstop)与传感器融合

### 24.1 Endstop类结构

```cpp
// 文件: Firmware/MotorControl/endstop.hpp:1-47
class Endstop {
   public:
    struct Config_t {
        float offset = 0;
        uint32_t debounce_ms = 50;
        uint16_t gpio_num = 0;
        bool enabled = false;
        bool is_active_high = false;

        // custom setters
        Endstop* parent = nullptr;
        void set_gpio_num(uint16_t value) { gpio_num = value; parent->apply_config(); }
        void set_enabled(uint32_t value) { enabled = value; parent->apply_config(); }
        void set_debounce_ms(uint32_t value) { debounce_ms = value; parent->apply_config(); }
    };

    bool endstop_state_ = false;
    
    constexpr bool get_state() { return endstop_state_; }
    constexpr bool rose() { return (endstop_state_ != last_state_) && endstop_state_; }
    constexpr bool fell() { return (endstop_state_ != last_state_) && !endstop_state_; }

   private:
    bool last_state_ = false;
    bool pin_state_ = false;
    Timer<float> debounceTimer_;
};
```

### 24.2 Endstop::update()：去抖动实现

```cpp
// 文件: Firmware/MotorControl/endstop.cpp:4-21
void Endstop::update() {
    debounceTimer_.update();
    last_state_ = endstop_state_;
    if (config_.enabled) {
        bool last_pin_state = pin_state_;

        pin_state_ = get_gpio(config_.gpio_num).read();

        // 如果引脚状态发生改变，重置定时器
        if (pin_state_ != last_pin_state)
            debounceTimer_.reset();

        if (debounceTimer_.expired())
            endstop_state_ = config_.is_active_high ? pin_state_ : !pin_state_;
    } else {
        endstop_state_ = false;
    }
}
```

> **逐行解读①**：**去抖动机制**——每当GPIO电平变化时，重置debounceTimer_。只有在debounceTimer_超时（默认50ms）后才确认新的逻辑状态。这有效过滤了机械开关的接触弹跳。
>
> **逐行解读②**：**两阶段状态**——pin_state_是原始GPIO电平，endstop_state_是去抖动后的逻辑状态。`is_active_high`决定逻辑状态与电平的对应关系。
>
> **逐行解读③**：**边沿检测**——`rose()`和`fell()`通过比较`endstop_state_`和`last_state_`来检测上升沿和下降沿。

### 24.3 限位开关参数配置

| 参数 | 默认值 | 说明 |
|------|--------|------|
| gpio_num | 0 | GPIO引脚编号 |
| enabled | false | 是否使能 |
| is_active_high | false | 高电平有效？(false=低电平有效) |
| debounce_ms | 50 | 去抖动时间(ms) |
| offset | 0 | 限位触发位置偏移 |

### 24.4 与Encoder的协作

```
Axis::run_state_machine_loop()
  │
  ├── encoder.update()     ← 位置/速度估计
  ├── endstop.update()      ← 限位开关状态
  │     │
  │     ├── endstop.get_state()  ← 是否触发
  │     ├── endstop.rose()       ← 刚触发(上升沿)
  │     └── endstop.fell()       ← 刚释放(下降沿)
  │
  └── controller.update()  ← 控制回路
        │
        └── if endstop.rose() → stop motor / homing
```

---


## 25. 无传感器估算器(SensorlessEstimator)

### 25.1 算法来源

```cpp
// 文件: Firmware/MotorControl/sensorless_estimator.cpp:13-16
// Algorithm based on paper: Sensorless Control of Surface-Mount 
// Permanent-Magnet Synchronous Motors Based on a Nonlinear Observer
// http://cas.ensmp.fr/~praly/Telechargement/Journaux/
//   2010-IEEE_TPEL-Lee-Hong-Nam-Ortega-Praly-Astolfi.pdf
// In particular, equation 8 (and by extension eqn 4 and 6).
```

> **论文信息**：Lee, Hong, Nam, Ortega, Praly, Astolfi — "Sensorless Control of Surface-Mount Permanent-Magnet Synchronous Motors Based on a Nonlinear Observer", IEEE TPEL 2010。

### 25.2 非线性观测器核心算法

```cpp
// 文件: Firmware/MotorControl/sensorless_estimator.cpp:13-108
bool SensorlessEstimator::update() {
    // PLL gains as a function of bandwidth
    float pll_kp = 2.0f * config_.pll_bandwidth;
    float pll_ki = 0.25f * (pll_kp * pll_kp);  // Critically damped

    // Stability check
    if (!(current_meas_period * pll_kp < 1.0f)) {
        error_ |= ERROR_UNSTABLE_GAIN;
        axis_->error_ |= Axis::ERROR_SENSORLESS_ESTIMATOR_FAILED;
        reset();
        return false;
    }

    auto current_meas = axis_->motor_.current_meas_;
    if (!axis_->motor_.is_armed_) {
        current_meas = {0.0f, 0.0f};  // 未上电时假��电流为0
    }
    if (!current_meas.has_value()) {
        error_ |= ERROR_UNKNOWN_CURRENT_MEASUREMENT;
        axis_->error_ |= Axis::ERROR_SENSORLESS_ESTIMATOR_FAILED;
        reset();
        return false;
    }

    // ─── Clarke变换: Iabc → Iαβ ───
    float I_alpha_beta[2] = {
        current_meas->phA,
        one_by_sqrt3 * (current_meas->phB - current_meas->phC)};

    // ─── αβ坐标系磁链观测 ───
    float eta[2];
    for (int i = 0; i <= 1; ++i) {
        // y = 总磁链驱动电压 (eqn 4)
        float y = -axis_->motor_.config_.phase_resistance * I_alpha_beta[i] 
                  + V_alpha_beta_memory_[i];
        // 磁链动态 (预测)
        float x_dot = y;
        // 积分到当前时间步
        flux_state_[i] += x_dot * current_meas_period;

        // eta = 估计的永磁体磁链 (eqn 6)
        eta[i] = flux_state_[i] - axis_->motor_.config_.phase_inductance 
                 * I_alpha_beta[i];
    }

    // ─── 非线性观测器 (eqn 8) ───
    float pm_flux_sqr = config_.pm_flux_linkage * config_.pm_flux_linkage;
    float est_pm_flux_sqr = eta[0] * eta[0] + eta[1] * eta[1];
    float bandwidth_factor = 1.0f / pm_flux_sqr;
    float eta_factor = 0.5f * (config_.observer_gain * bandwidth_factor) 
                       * (pm_flux_sqr - est_pm_flux_sqr);

    // 应用观测器作用到磁链估计
    for (int i = 0; i <= 1; ++i) {
        float x_dot = eta_factor * eta[i];
        flux_state_[i] += x_dot * current_meas_period;
        eta[i] = flux_state_[i] - axis_->motor_.config_.phase_inductance 
                 * I_alpha_beta[i];
    }

    // ─── 存储Vαβ供下一周期使用 ───
    V_alpha_beta_memory_[0] = axis_->motor_.current_control_.final_v_alpha_;
    V_alpha_beta_memory_[1] = axis_->motor_.current_control_.final_v_beta_;

    // ─── PLL跟踪转子角度 ───
    float phase_vel = phase_vel_.previous().value_or(0.0f);
    pll_pos_ = wrap_pm_pi(pll_pos_ + current_meas_period * phase_vel);
    float phase = fast_atan2(eta[1], eta[0]);
    float delta_phase = wrap_pm_pi(phase - pll_pos_);
    pll_pos_ = wrap_pm_pi(pll_pos_ + current_meas_period * pll_kp * delta_phase);
    phase_vel += current_meas_period * pll_ki * delta_phase;

    // ─── 输出 ───
    phase_ = phase;
    phase_vel_ = phase_vel;
    vel_estimate_ = phase_vel / (std::max((float)axis_->motor_.config_.pole_pairs, 
                    1.0f) * 2.0f * M_PI);

    return true;
}
```

### 25.3 算法流程图

```
SensorlessEstimator::update() 执行流程:

  I_abc (三相电流)
     │
     ├── Clarke变换 → I_αβ
     │
     ├── 磁链预测: x_dot = -R·I + V_prev
     │   flux_state += x_dot·dt
     │
     ├── 计算eta: eta = flux - L·I
     │
     ├── 非线性观测器修正 (eqn 8):
     │   factor = 0.5·gain·(|Ψ_pm|² - |eta|²) / |Ψ_pm|²
     │   flux_state += factor·eta·dt
     │
     ├── 重新计算eta (修正后)
     │
     ├── PLL: fast_atan2(eta_β, eta_α) → 转子角度
     │
     └── 输出: phase_, phase_vel_, vel_estimate_
```

### 25.4 SensorlessEstimator配置参数

```cpp
// 文件: Firmware/MotorControl/sensorless_estimator.hpp:8-12
struct Config_t {
    float observer_gain = 1000.0f;        // 观测器增益 [rad/s]
    float pll_bandwidth = 1000.0f;        // PLL带宽 [rad/s]
    float pm_flux_linkage = 1.58e-3f;     // 永磁体磁链 [V/(rad/s)]
    // pm_flux_linkage = 5.51328895422 / (<pole pairs> * <rpm/v>)
};
```

### 25.5 SensorlessEstimator状态变量

| 变量 | 类型 | 含义 |
|------|------|------|
| `flux_state_[2]` | float[2] | αβ轴磁链状态 [Vs] |
| `V_alpha_beta_memory_[2]` | float[2] | 上一周期电压 [V] |
| `pll_pos_` | float | PLL跟踪位置 [rad] |
| `phase_` | OutputPort<float> | 估计电气相位 [rad] |
| `phase_vel_` | OutputPort<float> | 估计电气速度 [rad/s] |
| `vel_estimate_` | OutputPort<float> | 估计机械速度 [turn/s] |

### 25.6 与Encoder PLL的代码重复

```cpp
// 文件: Firmware/MotorControl/sensorless_estimator.cpp:23
// TODO: the PLL part has some code duplication with the encoder PLL
```

> **已知问题**：SensorlessEstimator中的PLL实现与Encoder中的PLL是独立实现的，存在代码重复。理想情况下应提取为共享的PLL组件。

---

## 26. 与VESC/MESC/SimpleFOC编码器实现横向对比

### 26.1 功能矩阵对比

| 特性 | ODrive | VESC | MESC | SimpleFOC |
|------|--------|------|------|-----------|
| **MCU** | STM32F405 | STM32F405 | STM32G431 | 任意(Arduino) |
| **增量编码器** | TIM硬件4×解码 | TIM硬件4×解码 | TIM硬件4×解码 | 软件中断解码 |
| **Hall传感器** | ✅ 6步+PLL插值 | ✅ 6步 | ✅ 6步 | ✅ 6步 |
| **SPI绝对值** | ✅ 5种协议 | ✅ AS5047 | ❌ | ✅ AS5047/AS5600 |
| **Sincos** | ✅ ADC+atan2 | ❌ | ❌ | ❌ |
| **PLL** | 2阶临界阻尼 | 2阶PI | 1阶+低通 | 无PLL(直接微分) |
| **偏移校准** | 开环双向扫描 | 电流注入+对齐 | 单步对齐 | 手动对齐 |
| **Hall校准** | 极性与相位 | 无自动校准 | 无自动校准 | 无自动校准 |
| **Z相索引** | GPIO中断 | GPIO中断 | EXTI中断 | 软件轮询 |
| **限位开关** | ✅ 去抖动 | ✅ | ❌ | ✅ |
| **无传感器** | 非线性观测器 | 磁链观测器 | 高频注入 | 无 |
| **相位插值** | ✅ δt·vel预测 | ✅ 简单线性 | 无 | 无 |
| **SPI仲裁** | ✅ 多设备仲裁 | 单设备 | N/A | N/A |

### 26.2 VESC编码器实现对比

```
VESC (Benjamin Vedder):
  增量编码器: 类似ODrive——STM32 TIMx Encoder模式，硬件4×解码
  PLL: 也是2阶PLL，但增益计算公式不同 (手动整定)
  校准: 使用直流电流注入将转子对齐到A相，读编码器值作为offset
        → 比ODrive简单但精度略低
  SPI: 支持AS5047P，直接用HAL_SPI_TransmitReceive (阻塞式)
```

### 26.3 MESC编码器实现对比

```
MESC (STM32G431):
  增量编码器: 类似ODrive——TIMx Encoder模式
  主要区别: 使用G4系列的硬件特性
    - HRTIM替代TIM1高级定时器
    - CORDIC加速器可加速atan2计算
  校准: 仅需单步对齐 (没有双向扫描)，对摩擦敏感
  SPI: 不支持SPI绝对值编码器
```

### 26.4 SimpleFOC编码器实现对比

```
SimpleFOC (Arduino):
  增量编码器: 纯软件实现——在引脚变化中断中手动判断A/B相序
    优势: 不依赖硬件TIM外设，跨平台
    劣势: 高速时中断开销大（>10000 RPM时可能丢失脉冲）
  PLL: 无PLL——直接对位置微分得到速度
    简单但噪声大，需要额外低通滤波
  SPI: 支持AS5047/AS5048/AS5600，使用Arduino SPI库
  Hall: 基本6步换向，无自动校准
```

### 26.5 各实现的PLL精度对比

| 实现 | PLL类型 | 稳态误差 | 动态跟踪 | 噪声抑制 |
|------|--------|---------|---------|---------|
| ODrive | 2阶临界阻尼 | 0 (积分项) | 优秀 | 良好 |
| VESC | 2阶PI | 0 | 良好 | 良好 |
| MESC | 1阶+LPF | 有 | 一般 | 良好 |
| SimpleFOC | 直接微分+LPF | 有 | 差 | 差(有相位延迟) |

---

## 27. STM32G431移植改进方案

### 27.1 硬件差异总览

| 特性 | STM32F405 | STM32G431 | 移植影响 |
|------|-----------|-----------|---------|
| 内核 | Cortex-M4F @168MHz | Cortex-M4F @170MHz | 基本兼容 |
| 高级定时器 | TIM1, TIM8 | TIM1, TIM8, TIM20 | 可保留TIM1/8映射 |
| HRTIM | ❌ | ✅ HRTIM1 | 可替代TIM1做PWM |
| ADC | 3×12bit ADC | 2×12bit ADC + 5×12bit | ADC通道需重新映射 |
| CORDIC | ❌ | ✅ 硬件CORDIC | 可加速atan2/sincos |
| SPI | 3×SPI | 3×SPI | 兼容 |
| DMA | 2×DMA(8流) | 2×DMA(16通道) | 需调整DMA通道映射 |
| CCM RAM | ✅ 64KB | ❌ (但有CCM-SRAM 10KB) | 内存布局需调整 |
| GPIO | 144引脚 | 64/48引脚 | GPIO映射需重新分配 |
| FPU | 单精度 | 单精度 | 兼容 |

### 27.2 编码器相关移植要点

#### 27.2.1 TIMx Encoder模式

```cpp
// 移植注意事项:
// 1. TIM1/TIM8在G4上依然支持Encoder模式，可以直接迁移
// 2. 如果使用HRTIM替代TIM1做PWM，Encoder可以继续使用TIM1/8
// 3. 检查AFR (Alternate Function Register) 映射

// G431上的TIMx Encoder配置
void encoder_tim_setup_stm32g431() {
    // TIM1_CH1 → Encoder A, TIM1_CH2 → Encoder B
    // AFR配置与F4系列不同，需查阅G4数据手册
    // 中断优先级使用G4的NVIC配置
}
```

#### 27.2.2 CORDIC加速atan2

```cpp
// STM32G431的CORDIC硬件加速器可以取代fast_atan2:
// 
// ODrive当前: fast_atan2(sincos_sample_s_, sincos_sample_c_)
//             → arm_atan2_f32 (CMSIS-DSP, 200+ cycles)
//
// G431 CORDIC: 硬件单周期操作
//   CORDIC->CSR = mode_atan2 | precision_24bit | ...
//   CORDIC->WDATA = {sin_val, cos_val}  // 32bit packed
//   result = CORDIC->RDATA               // angle in q1.31 format
//
// 预期加速: 200+ cycles → ~20 cycles (含寄存器写入开销)
// 适用于: MODE_SINCOS的atan2计算 + SensorlessEstimator的atan2
```

#### 27.2.3 ADC通道重新映射

```cpp
// G431的ADC与F405差异:
// - F405: ADC1/2/3各有16通道
// - G431: ADC1(14ch) + ADC2(16ch) + ADC5(6ch)
//
// Sincos编码器的Sin/Cos引脚需要重新分配:
// 原F405: config_.sincos_gpio_pin_sin = 3, cos = 4
// G431:   需根据可用ADC通道重新选择
```

#### 27.2.4 SPI DMA配置

```cpp
// G431的DMA与F405差异:
// - F405: DMA1_StreamX, DMA2_StreamX
// - G431: DMA1_ChannelX, DMA2_ChannelX (不同的命名体系)
//
// abs_spi_start_transaction()中的DMA传输需调整:
// 原代码: spi_task_使用Stm32SpiArbiter抽象层
// 如果仲裁器实现是硬件无关的，可能无需修改
```

### 27.3 移植优先级建议

| 优先级 | 任务 | 工作估算 | 风险 |
|--------|------|---------|------|
| P0 | TIMx Encoder模式验证 | 1天 | 低 |
| P0 | GPIO端口映射 | 2天 | 中 |
| P1 | SPI绝对值编码器适配 | 2天 | 中 |
| P1 | ADC通道重新映射 | 1天 | 中 |
| P2 | CORDIC集成替代fast_atan2 | 1天 | 低 |
| P2 | Hall传感器GPIO调整 | 0.5天 | 低 |
| P3 | HRTIM可选替代TIM1 | 3天 | 高 |

---

## 28. 独立可运行代码段

### 28.1 增量编码器16→32bit扩展 (可独立使用)

```c
// standalone_encoder_extend.h
// 使用TIMx硬件Encoder模式的增量编码器计数扩展
// 无需ODrive框架，可在任何STM32项目中使用

#include <stdint.h>

typedef struct {
    int32_t shadow_count;      // 32位扩展计数
    int16_t last_tim_cnt;      // 上次TIM->CNT快照
    TIM_TypeDef* tim;          // 定时器外设
} EncoderIncremental;

void encoder_incremental_init(EncoderIncremental* enc, TIM_TypeDef* tim) {
    enc->shadow_count = 0;
    enc->last_tim_cnt = 0;
    enc->tim = tim;
}

int32_t encoder_incremental_update(EncoderIncremental* enc) {
    int16_t current_cnt = (int16_t)enc->tim->CNT;
    int16_t delta = current_cnt - (int16_t)enc->last_tim_cnt;
    enc->last_tim_cnt = current_cnt;
    enc->shadow_count += (int32_t)delta;
    return enc->shadow_count;
}
```

### 28.2 2阶PLL位置/速度估计 (可独立使用)

```c
// standalone_pll.h
// 与ODrive完全相同的2阶临界阻尼PLL实现
// 可用于任何需要从编码器计数估计位置/速度的场景

typedef struct {
    float pos_estimate;      // 位置估计 [count]
    float vel_estimate;      // 速度估计 [count/s]
    float kp;                // 比例增益
    float ki;                // 积分增益
    float dt;                // 采样周期 [s]
} PLL2ndOrder;

void pll_init(PLL2ndOrder* pll, float bandwidth, float dt) {
    pll->pos_estimate = 0.0f;
    pll->vel_estimate = 0.0f;
    pll->kp = 2.0f * bandwidth;
    pll->ki = 0.25f * pll->kp * pll->kp;  // critical damping
    pll->dt = dt;
    
    // 稳定性检查
    if (pll->dt * pll->kp >= 1.0f) {
        // 不稳定! 降低bandwidth
    }
}

void pll_update(PLL2ndOrder* pll, float observed_count) {
    // 预测
    pll->pos_estimate += pll->dt * pll->vel_estimate;
    
    // 鉴相
    float delta = observed_count - floorf(pll->pos_estimate);
    
    // 比例+积分反馈
    pll->pos_estimate += pll->dt * pll->kp * delta;
    pll->vel_estimate += pll->dt * pll->ki * delta;
    
    // 零速检测
    if (fabsf(pll->vel_estimate) < 0.5f * pll->dt * pll->ki) {
        pll->vel_estimate = 0.0f;
    }
}
```

### 28.3 Hall传感器解码 (可独立使用)

```c
// standalone_hall.h
// ODrive的Hall传感器6步换向解码，独立实现

#include <stdint.h>
#include <stdbool.h>

// Hall状态→扇区映射 (120°排列)
bool hall_decode(uint8_t hall_state, int* sector) {
    switch (hall_state) {
        case 0b001: *sector = 0; return true;
        case 0b011: *sector = 1; return true;
        case 0b010: *sector = 2; return true;
        case 0b110: *sector = 3; return true;
        case 0b100: *sector = 4; return true;
        case 0b101: *sector = 5; return true;
        default: return false;  // 非法状态 000/111
    }
}

// Hall状态读取 (3路GPIO)
uint8_t hall_read_state(bool ha, bool hb, bool hc) {
    return (ha ? 1 : 0) | (hb ? 2 : 0) | (hc ? 4 : 0);
}

// Hall电角度估算 (假设理想均匀分布)
float hall_electrical_angle(int sector) {
    return (float)sector * (M_PI / 3.0f) + (M_PI / 6.0f);  // 扇区中心角
}
```

### 28.4 SPI绝对值编码器AMS协议解析 (可独立使用)

```c
// standalone_ams.h
// AMS AS5047P/AS5048A SPI协议解析，独立实现

#include <stdint.h>
#include <stdbool.h>

// 偶校验 (与ODrive ams_parity完全相同)
uint8_t ams_parity(uint16_t v) {
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1;
}

// 解析AMS位置数据
bool ams_parse_position(uint16_t raw_value, uint16_t* position) {
    // 检查偶校验
    if (ams_parity(raw_value)) {
        return false;  // 校验失败
    }
    // 检查错误标志 (bit14)
    if ((raw_value >> 14) & 1) {
        return false;  // 磁场异常
    }
    // 提取14bit位置
    *position = raw_value & 0x3fff;
    return true;
}

// CUI AMT23xx校验 (与ODrive cui_parity完全相同)
uint8_t cui_parity(uint16_t v) {
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    return ~v & 3;
}

// 解析CUI位置数据
bool cui_parse_position(uint16_t raw_value, uint16_t* position) {
    if (cui_parity(raw_value)) {
        return false;  // 校验失败
    }
    *position = raw_value & 0x3fff;
    return true;
}

// 解析RLS/MA732位置数据
bool rls_ma732_parse_position(uint16_t raw_value, uint16_t* position) {
    *position = (raw_value >> 2) & 0x3fff;
    return true;
}
```

### 28.5 限位开关去抖动 (可独立使用)

```c
// standalone_endstop.h
// 基于硬件定时器的GPIO去抖动实现

typedef struct {
    bool state;              // 去抖动后的逻辑状态
    bool last_pin_state;     // 上次原始引脚状态
    bool is_active_high;     // 高电平有效?
    uint32_t debounce_ms;    // 去抖动时间(ms)
    uint32_t debounce_timer; // 去抖动定时器
} Endstop;

void endstop_update(Endstop* ep, bool pin_state, uint32_t dt_ms) {
    if (pin_state != ep->last_pin_state) {
        ep->debounce_timer = 0;  // 状态改变→重置定时器
    }
    ep->last_pin_state = pin_state;
    
    ep->debounce_timer += dt_ms;
    if (ep->debounce_timer >= ep->debounce_ms) {
        ep->state = ep->is_active_high ? pin_state : !pin_state;
    }
}
```

---

## 附录A：编码器CPR快速参考

| 编码器型号 | 类型 | PPR (物理) | CPR (4×倍频) | ODrive mode |
|-----------|------|-----------|-------------|-------------|
| CUI AMT102-V | 增量 | 2048 | 8192 | INCREMENTAL |
| CUI AMT103-V | 增量 | 可编程(48-4096) | PPR×4 | INCREMENTAL |
| CUI AMT232B | 绝对值(SPI) | N/A | 16384 | SPI_ABS_CUI |
| AMS AS5047P | 绝对值(SPI) | N/A | 16384 | SPI_ABS_AMS |
| AMS AS5048A | 绝对值(SPI) | N/A | 16384 | SPI_ABS_AMS |
| RLS Orbis | 绝对值(SPI) | N/A | 16384 | SPI_ABS_RLS |
| Broadcom AEAT-8800 | 绝对值(SPI) | N/A | 16384 | SPI_ABS_AEAT |
| MPS MA732 | 绝对值(SPI) | N/A | 16384 | SPI_ABS_MA732 |
| 通用ABZ 1000线 | 增量 | 1000 | 4000 | INCREMENTAL |
| 通用ABZ 2500线 | 增量 | 2500 | 10000 | INCREMENTAL |
| Tamagawa SinCos | 模拟SinCos | N/A | 6283 (内部) | SINCOS |

## 附录B：PLL带宽换算表

| bandwidth (rad/s) | bandwidth (Hz) | pll_kp | pll_ki | dt*kp | 备注 |
|-------------------|---------------|--------|--------|-------|------|
| 100 | 15.9 | 200 | 10,000 | 0.025 | 超低带宽 |
| 314 | 50 | 628 | 98,596 | 0.079 | 低带宽 |
| 500 | 79.6 | 1000 | 250,000 | 0.125 | 中低带宽 |
| 628 | 100 | 1256 | 394,384 | 0.157 | 中等带宽 |
| 1000 | 159.2 | 2000 | 1,000,000 | 0.25 | ODrive默认 |
| 2000 | 318.3 | 4000 | 4,000,000 | 0.5 | 高带宽 |
| 3000 | 477.5 | 6000 | 9,000,000 | 0.75 | 超高带宽 |
| 4000 | 636.6 | 8000 | 16,000,000 | 1.0 | 边界(不稳定) |

## 附录C：Hall编码器6步换向真值表

| Sector | HA | HB | HC | Hall编码 | 电角度范围 | A+导通 | B+导通 | C+导通 |
|--------|----|----|-----|---------|----------|--------|--------|--------|
| 0 | 1 | 0 | 0 | 0b001 | 0°-60° | HIGH | LOW | LOW |
| 1 | 1 | 1 | 0 | 0b011 | 60°-120° | HIGH | HIGH | LOW |
| 2 | 0 | 1 | 0 | 0b010 | 120°-180° | LOW | HIGH | LOW |
| 3 | 0 | 1 | 1 | 0b110 | 180°-240° | LOW | HIGH | HIGH |
| 4 | 0 | 0 | 1 | 0b100 | 240°-300° | LOW | LOW | HIGH |
| 5 | 1 | 0 | 1 | 0b101 | 300°-360° | HIGH | LOW | HIGH |
| ERR | 0 | 0 | 0 | 0b000 | N/A | - | - | - |
| ERR | 1 | 1 | 1 | 0b111 | N/A | - | - | - |

---

> **全文完。** 本文档涵盖ODrive固件中所有编码器与传感器相关源码（encoder.cpp 843行、encoder.hpp 154行、endstop.cpp 32行、endstop.hpp 47行、sensorless_estimator.cpp 108行、sensorless_estimator.hpp 31行），共计1215行固件源码的完整解读。

