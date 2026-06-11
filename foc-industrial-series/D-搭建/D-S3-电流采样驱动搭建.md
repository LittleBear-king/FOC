# D-S3 — 电流采样驱动搭建

> **目标**：从零搭建 FOC 的电流采样驱动层——ADC 注入组同步采样、相电流重构、偏置校准、过采样降噪，完成从"ADC 读数"到"dq 电流"的全链路代码。
> **前置条件**：已完成 [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)，具备 Python 电机模型和 C 电流环共享库；已完成 [D01-数学基础库搭建](D01-数学基础库搭建.md)。
> **参考源码**：ODrive `Firmware/Drivers/STM32/stm32_adc.cpp`；ST MCSDK `r3_2_f30x_pwm_curr_fdbk.c`；ODrive `Firmware/MotorControl/low_level.cpp` 的 `get_current()` 函数。
> **目标平台**：STM32G431 / STM32G474 (Cortex-M4F + FPU + HRTIM + 5MSPS ADC + OPAMP)
> **交付物**：`current_sense.h` / `current_sense.c` (ADC 驱动 + 电流重构), `adc_offset_cal.h` /  `.c`, Python SIL 验证脚本
> **预计耗时**：4～5 天（含理解 ADC 采样的物理原理、C 编码、偏置校准算法、SIL 验证）
> **代码行数参考**：~1500 行 C 代码 + ~800 行 Python 测试

---

## 目录

1. [为什么电流采样是 FOC 落地最难的第一道坎](#1-为什么电流采样是foc落地最难的第一道坎)
2. [电流采样的物理链路](#2-电流采样的物理链路)
3. [第一部分：ADC 注入组硬件配置](#3-第一部分adc-注入组硬件配置)
   - [3.1 OPAMP 增益配置](#31-opamp-增益配置)
   - [3.2 ADC + HRTIM 触发时序](#32-adc--hrtim-触发时序)
   - [3.3 注入组 HAL 初始化代码](#33-注入组-hal-初始化代码)
   - [3.4 规则组 + DMA 循环模式](#34-规则组--dma-循环模式)
4. [第二部分：ADC 偏置自动校准](#4-第二部分adc-偏置自动校准)
   - [4.1 偏置漂移的来源](#41-偏置漂移的来源)
   - [4.2 滑动窗口平均校准](#42-滑动窗口平均校准)
   - [4.3 温度补偿偏置](#43-温度补偿偏置)
5. [第三部分：相电流重构](#5-第三部分相电流重构)
   - [5.1 三电阻/双电阻/单电阻方案对比](#51-三电阻双电阻单电阻方案对比)
   - [5.2 双电阻重构算法](#52-双电阻重构算法)
   - [5.3 Clarke 变换（幅值恒定）](#53-clarke-变换幅值恒定)
6. [第四部分：过采样与噪声抑制](#6-第四部分过采样与噪声抑制)
   - [6.1 ADC 过采样原理](#61-adc-过采样原理)
   - [6.2 硬件过采样 vs 软件滑动平均](#62-硬件过采样-vs-软件滑动平均)
   - [6.3 电流环抖动降噪](#63-电流环抖动降噪)
7. [第五部分：SIL 验证——ADC 仿真模型](#7-第五部分sil-仿真验证adc仿真模型)
8. [第六部分：上板实测检查清单](#8-第六部分上板实测检查清单)

---

## 1. 为什么电流采样是 FOC 落地最难的第一道坎

> **核心论点**：SIL 仿真中，电流是一个理想浮点数；真实硬件上，它要穿越分流电阻→差分走线→OPAMP→ADC→读数寄存器→偏置校准→物理量换算，**每一步都引入误差**。这条链路上任何一个环节出错——增益算错、偏置未校准、触发时机不对——最后都会表现为"电流环震荡""电机啸叫"，而新手往往从 PI 参数去找原因。

SIL 到实物的鸿沟在电流采样上最尖锐：

| 环节 | SIL 中 | 实物中 | 典型坑 |
|------|--------|--------|--------|
| 电流值 | `motor.i_dq` 浮点数 | 分流电阻 0.5mΩ→OPAMP→ADC→uint16 | 增益算错 10%，电流环全偏 |
| 采样时刻 | 任意时刻 | 必须在 PWM 谷底（避开开关噪声） | 触发早 1μs，噪声大 10 倍 |
| 三相平衡 | 数学保证 Ia+Ib+Ic=0 | PCB 走线不对称、OPAMP 差异 | 零序电流 ≠ 0，dq 轴耦合 |
| 零点 | 恒为 0 | OPAMP 偏置 ±20LSB，温漂 ~2LSB/°C | 偏置未校准，低速转矩脉动 |
| 噪声 | 无 | MOSFET 开关耦合、地弹 | 12-bit 有效位数可能只剩 9-bit |

---

## 2. 电流采样的物理链路

```
┌─────────────────── 功率回路 ─────────────────────┐
│                                                    │
│  Vbus ──┬── Q1 ──── Phase A ──── Q2 ──┬── GND     │
│         │               │              │           │
│         │         ┌──── Motor ────┐    │           │
│         ├── Q3 ───│── Phase B ───│── Q4 ─┤         │
│         │         │              │    │           │
│         └── Q5 ───┴── Phase C ───┴── Q6 ┘         │
│                                                    │
│  ┌──────────────── 信号调理 ────────────────────┐  │
│  │                                               │  │
│  │  Rshunt (0.5mΩ) ─── Kelvin 差分走线 ─── OPAMP │  │
│  │        │                    │            │     │  │
│  │    电压信号             阻抗匹配       放大×20  │  │
│  │   ±250mV @50A         → 0~3.3V 到 ADC 引脚    │  │
│  └───────────────────────────────────────────────┘  │
│                         ↓                           │
│  ┌──────────────── ADC ──────────────────────────┐  │
│  │  ADC_INJ1 (Phase A) ────┐                    │  │
│  │  ADC_INJ2 (Phase B) ────┤ 注入组 (Injected)   │  │
│  │  ADC_INJ3 (Phase C) ────┘ ← HRTIM CMP4 触发  │  │
│  │  ADC_REG4 (Vbus )  ────┐                    │  │
│  │  ADC_REG5 (Temp )  ────┤ 规则组 (Regular)    │  │
│  │                         └── DMA 循环搬运      │  │
│  └───────────────────────────────────────────────┘  │
│                         ↓                           │
│  ┌──────────────── 软件 ──────────────────────────┐  │
│  │  读数 → 偏置校准 → 增益换算 → Clarke → dq      │  │
│  └───────────────────────────────────────────────┘  │
```

---

## 3. 第一部分：ADC 注入组硬件配置

### 3.1 OPAMP 增益配置

> **关键公式**：V_adc = (I_phase × R_shunt) × G_opamp + V_ref
> 若 R_shunt = 0.5mΩ, I_max = ±50A, V_ref = 1.65V (ADC 半量程), 目标 V_adc 范围 0.3V~3.0V：
> G_opamp = (3.0V - 1.65V) / (50A × 0.0005Ω) = 1.35V / 0.025V = 54 → 取标准值 **50×**

```c
// current_sense.h — OPAMP & ADC 配置常量
#pragma once
#include <stdint.h>
#include <stdbool.h>

/* ── 硬件参数 (需根据实际电路调整) ── */
#define CS_SHUNT_RESISTANCE_OHM     0.0005f   // 分流电阻 0.5mΩ
#define CS_OPAMP_GAIN               50.0f     // OPAMP 放大倍数
#define CS_ADC_REF_VOLTAGE          3.3f      // ADC 参考电压
#define CS_ADC_RESOLUTION           4096.0f   // 12-bit ADC
#define CS_CURRENT_MAX_AMPS         50.0f     // 最大测量电流

/* 推导参数 */
#define CS_VOLTS_PER_AMP   (CS_SHUNT_RESISTANCE_OHM * CS_OPAMP_GAIN)
#define CS_ADC_COUNTS_PER_AMP   (CS_VOLTS_PER_AMP * CS_ADC_RESOLUTION / CS_ADC_REF_VOLTAGE)
// 0.0005 × 50 × 4096 / 3.3 ≈ 31.0 counts/A

#define CS_ADC_MIDPOINT    2048   // 1.65V 对应的 ADC 读数

/* ── 偏置校准 ── */
#define CS_OFFSET_SAMPLES      1024   // 校准采样数
#define CS_OFFSET_MAX_DRIFT     10    // 偏置漂移允许范围 (LSB)

/* ── 电流传感器状态 ── */
typedef struct {
    float offset_a;       // Phase A 偏置 (ADC counts)
    float offset_b;       // Phase B 偏置
    float offset_c;       // Phase C 偏置
    float ia;             // Phase A 电流 (A)
    float ib;             // Phase B 电流 (A)
    float ic;             // Phase C 电流 (A)
    float i_alpha;        // α 轴电流
    float i_beta;         // β 轴电流
    float vbus;           // 母线电压 (V)
    float temperature;    // 温度 (°C)
    bool  offset_calibrated;
    bool  fault_oc;       // 硬件过流标记
} CurrentSense_t;
```

STM32G4 OPAMP 配置 (CubeMX 或 HAL):

```c
// adc_config.c — OPAMP 初始化 (信号链: OPAMP1 → ADC1_IN1)
void MX_OPAMP1_Init(void)
{
    OPAMP_HandleTypeDef hopamp1 = {0};
    hopamp1.Instance = OPAMP1;

    /*
     * PGA 模式 (Programmable Gain Amplifier):
     *   - 非反相输入: OPAMP1_VINP (PA0 专用模拟引脚)
     *   - 增益: 50× (R2/R1 内部电阻网络)
     *   - 输出接 ADC1_IN1 内部直连 (VOUT on PA1, 但内部亦可直接路由)
     *
     * OPAMP_CSR:
     *   VM_SEL[1:0] = PGA mode (01)
     *   PGA_GAIN[3:0] = 50 (内部电阻比 49.5k/1k)
     *   VP_SEL[1:0] = OPAMP1_VINP (00)
     */
    hopamp1.Init.PowerMode = OPAMP_POWERMODE_NORMAL;
    hopamp1.Init.Mode = OPAMP_PGA_MODE;
    hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;  // PA0
    hopamp1.Init.InternalOutput = ENABLE;  // 内部输出到 ADC
    hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
    hopamp1.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0;
    hopamp1.Init.PgaGain = OPAMP_PGA_GAIN_50;
    hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
    HAL_OPAMP_Init(&hopamp1);
}
```

### 3.2 ADC + HRTIM 触发时序

> **关键原则**：三相电流必须在 PWM 载波谷底（下管全开）同时采样，这是实现无偏置电流重构的硬件保证。

```
HRTIM Timer D 三角载波:
         CMP4 ──────────────────── 触发 ADC 注入组
        ╱    ╲                   ╱
       ╱      ╲                 ╱
      ╱        ╲               ╱          ← CMP4 在谷底触发
─────╱──────────╲─────────────╱──────────────
    │            │           │
    │←── 注入采样窗口 ──→│           │
    │   ~1.06μs (三相)    │           │
    │                     │           │
    │   ┌─ Ia ─┐          │           │
    │   │ Ib   │          │           │
    │   └─ Ic ─┘          │           │
    │                     │           │
  SVPWM 更新                SVPWM 更新
  (CMP4 之后)              (下一个周期)

  三相上管:
  A: ████████░░░░░░░░░░░░░░████████░░░░░░  ← 上管 PWM
  B: ████░░░░░░░░████████████░░░░░░░░████
  C: ████████████░░░░░░████████████████░░░░
                  ↑
              谷底: 下管全开, 上管全关
              此时采样避开开关噪声!
```

### 3.3 注入组 HAL 初始化代码

```c
// adc_config.c — 注入组 + 规则组 完整初始化
#include "stm32g4xx_hal.h"
#include "current_sense.h"

ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;  // 双电机/三相 >3 时使用
DMA_HandleTypeDef hdma_adc1;

/* DMA 规则组缓冲区: Vbus, Temp, Pot, 预留 */
#define ADC_REG_CHANNELS  4
volatile uint16_t adc_reg_buf[ADC_REG_CHANNELS];

void MX_ADC1_Init(void)
{
    ADC_MultiModeTypeDef       multimode = {0};
    ADC_InjectionConfTypeDef   inj_cfg = {0};
    ADC_ChannelConfTypeDef     ch_cfg = {0};

    /* Step 1: 时钟 */
    __HAL_RCC_ADC12_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* Step 2: ADC1 基础配置 */
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV2;  // 85MHz
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.GainCompensation      = 0;
    hadc1.Init.ScanConvMode          = ADC_SCAN_ENABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.ContinuousConvMode    = ENABLE;          // 规则组连续
    hadc1.Init.NbrOfConversion       = ADC_REG_CHANNELS;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.Overrun               = ADC_OVR_DATA_PRESERVED;
    hadc1.Init.OversamplingMode      = DISABLE;
    HAL_ADC_Init(&hadc1);

    /* Step 3: 规则组通道配置 */
    ch_cfg.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;  // 宽松, 精度优先
    ch_cfg.SingleDiff   = ADC_SINGLE_ENDED;
    ch_cfg.OffsetNumber = ADC_OFFSET_NONE;
    ch_cfg.Offset       = 0;

    ch_cfg.Rank         = ADC_REGULAR_RANK_1;  ch_cfg.Channel = ADC_CHANNEL_4;   // Vbus
    HAL_ADC_ConfigChannel(&hadc1, &ch_cfg);
    ch_cfg.Rank         = ADC_REGULAR_RANK_2;  ch_cfg.Channel = ADC_CHANNEL_5;   // NTC
    HAL_ADC_ConfigChannel(&hadc1, &ch_cfg);
    ch_cfg.Rank         = ADC_REGULAR_RANK_3;  ch_cfg.Channel = ADC_CHANNEL_6;   // Pot
    HAL_ADC_ConfigChannel(&hadc1, &ch_cfg);
    ch_cfg.Rank         = ADC_REGULAR_RANK_4;  ch_cfg.Channel = ADC_CHANNEL_8;   // CPU temp
    HAL_ADC_ConfigChannel(&hadc1, &ch_cfg);

    /* Step 4: 注入组通道配置 — 这是核心 */
    inj_cfg.InjectedSamplingTime  = ADC_SAMPLETIME_2CYCLES_5;  // 快速采样
    inj_cfg.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJECCONV_HRTIM_TRG1;
    inj_cfg.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONVEDGE_RISING;
    inj_cfg.InjectedSequenceLength   = 3;         /* 3 相电流 */
    inj_cfg.InjectedDiscontinuousConvMode = DISABLE;
    inj_cfg.AutoInjectedConv         = DISABLE;
    inj_cfg.QueueInjectedContext     = DISABLE;

    /*
     * 注入通道列表 (按采样顺序):
     *   Rank 1: ADC_CHANNEL_1  → Phase A current (OPAMP1 output)
     *   Rank 2: ADC_CHANNEL_2  → Phase B current (OPAMP2 output)
     *   Rank 3: ADC_CHANNEL_3  → Phase C current (OPAMP3 output)
     *
     * 数据寄存器:
     *   JDR1 ← Phase A,  JDR2 ← Phase B,  JDR3 ← Phase C
     */
    inj_cfg.InjectedRank       = ADC_INJECTED_RANK_1;
    inj_cfg.InjectedChannel    = ADC_CHANNEL_1;
    HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj_cfg);
    inj_cfg.InjectedRank       = ADC_INJECTED_RANK_2;
    inj_cfg.InjectedChannel    = ADC_CHANNEL_2;
    HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj_cfg);
    inj_cfg.InjectedRank       = ADC_INJECTED_RANK_3;
    inj_cfg.InjectedChannel    = ADC_CHANNEL_3;
    HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj_cfg);

    /* Step 5: 注入组中断使能 (JEOC = 注入序列转换完成) */
    __HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_JEOC);
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1, 0);  // 高优先级
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);

    /* Step 6: DMA 配置 (规则组 → SRAM) */
    hdma_adc1.Instance = DMA1_Channel1;
    hdma_adc1.Init.Request = DMA_REQUEST_ADC1;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_adc1);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    /* Step 7: 启动 */
    HAL_ADCEx_InjectedStart(&hadc1);          // 注入组: 由 HRTIM 触发
    HAL_ADC_Start_DMA(&hadc1,
        (uint32_t*)adc_reg_buf, ADC_REG_CHANNELS);  // 规则组: DMA 循环
}
```

### 3.4 注入组转换完成中断

```c
// adc_isr.c — ADC 注入组完成中断
volatile uint16_t g_adc_injected_raw[3];  // Ia, Ib, Ic raw

void ADC1_2_IRQHandler(void)
{
    if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOC)) {
        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);

        /* 读取注入组数据 (必须在中断中完成, 否则被下次触发覆盖!) */
        g_adc_injected_raw[0] = hadc1.Instance->JDR1;  // Phase A
        g_adc_injected_raw[1] = hadc1.Instance->JDR2;  // Phase B
        g_adc_injected_raw[2] = hadc1.Instance->JDR3;  // Phase C
    }
}
```

---

## 4. 第二部分：ADC 偏置自动校准

### 4.1 偏置漂移的来源

> **核心公式**：I_actual = (ADC_reading - ADC_offset) × (V_ref / 4096) / (R_shunt × G_opamp)
> 若 ADC_offset 误差 10 LSB → 电流误差 ≈ 10 / 31 = **0.32A**，低速时这已超过转矩精度要求。

偏置来源：
1. OPAMP 输入失调电压 (±5mV typ, ±15mV max) → ADC 偏置 ±6~19 LSB
2. ADC 自身偏移 (±5LSB)
3. 温漂：OPAMP 失调温度系数 ~5μV/°C，30°C 温差 → ±150μV → ±0.2LSB（可忽略）
4. 参考电压漂移：Vref 精度 ±1% → 系统增益误差

### 4.2 滑动窗口平均校准

```c
// adc_offset_cal.c — 偏置自校准
#include "current_sense.h"

typedef struct {
    float   sum[3];          // 累加器 [A, B, C]
    float   sum_sq[3];       // 平方和 (计算标准差)
    int32_t count;
    float   offset[3];       // 校准结果
    float   std_dev[3];      // 噪声标准差
    bool    done;
} OffsetCalibration_t;

static OffsetCalibration_t g_oc = {0};

/*
 * 校准条件:
 *   - 电机未使能 (PWM 输出但下管全开或三相全关)
 *   - OPAMP 已上电并稳定 (>1ms)
 *   - 无负载电流
 *
 * 采集 CS_OFFSET_SAMPLES 个样本, 取均值作为偏置。
 * 同时计算标准差衡量噪声水平——若 >5 LSB 说明 PCB layout 有问题。
 */
void offset_cal_start(void)
{
    g_oc = (OffsetCalibration_t){0};
}

bool offset_cal_update(const uint16_t raw_adc[3])
{
    if (g_oc.done) return true;

    for (int i = 0; i < 3; i++) {
        float val = (float)raw_adc[i];
        g_oc.sum[i]     += val;
        g_oc.sum_sq[i]  += val * val;
    }
    g_oc.count++;

    if (g_oc.count >= CS_OFFSET_SAMPLES) {
        float inv_n = 1.0f / (float)g_oc.count;
        for (int i = 0; i < 3; i++) {
            float mean = g_oc.sum[i] * inv_n;
            float variance = g_oc.sum_sq[i] * inv_n - mean * mean;
            g_oc.offset[i]  = mean;
            g_oc.std_dev[i] = (variance > 0.0f) ? sqrtf(variance) : 0.0f;
        }
        g_oc.done = true;
    }
    return g_oc.done;
}

bool offset_cal_is_done(void) { return g_oc.done; }
float offset_cal_get_offset(int phase) { return g_oc.offset[phase]; }
float offset_cal_get_noise(int phase)  { return g_oc.std_dev[phase]; }
```

### 4.3 温度补偿偏置

```c
// 运行时的温度跟踪 (简化: 线性插值)
float current_sense_get_offset_temp_comp(int phase, float cpu_temp)
{
    static float offset_at_25c[3] = {0};
    static float drift_per_c[3]   = {0};   // LSB/°C, 需实测标定

    if (phase >= 3) return 0.0f;
    return offset_at_25c[phase] + drift_per_c[phase] * (cpu_temp - 25.0f);
}
```

---

## 5. 第三部分：相电流重构

### 5.1 三电阻 / 双电阻 / 单电阻方案对比

| 方案 | 电阻数 | OPAMP数 | 优点 | 缺点 |
|------|--------|---------|------|------|
| 三电阻 | 3 shunt | 3 | 全时域三相电流，最佳精度 | BOM 成本高，PCB 面积大 |
| 双电阻 | 2 shunt | 2 | 成本适中 | 需 Ia+Ib+Ic=0 推算 Ic；边界区不可测 |
| 单电阻 | 1 shunt | 1 | 最低成本 | 需分时采样复杂重构，噪声大 |

本项目采用 **双电阻** 方案（ODrive v3 也是此方案）：采样 Phase A 和 Phase B 电流，Phase C 由 KCL 推算。

### 5.2 双电阻重构算法

```c
// current_sense.c — 相电流重构核心
#include "current_sense.h"
#include <math.h>

/* 全局电流传感器实例 */
static CurrentSense_t g_cs = {0};

/*
 * current_sense_update() — 在控制 ISR 中调用 (PWM 频率)
 *
 * 数据流:
 *   raw ADC (JDR1/2/3) → 偏置校准 → 增益换算 (A) → Clarke (αβ) → 可选 Park (dq)
 *
 * @param raw_adc[3]   注入组 ADC 读数
 * @param theta_e      电角度 (rad) — 可选, 不需要 dq 时传 0
 */
void current_sense_update(const uint16_t raw_adc[3], float theta_e)
{
    CurrentSense_t *cs = &g_cs;

    /* Step 1: 偏置校准 → ADC 读数值 (相对中点) */
    float adc_a = (float)raw_adc[0] - cs->offset_a;
    float adc_b = (float)raw_adc[1] - cs->offset_b;
    float adc_c = (float)raw_adc[2] - cs->offset_c;

    /*
     * Step 2: 增益换算 → 电流 (安培)
     *
     *   实际电流 = (ADC_offset / ADC_range) × (V_ref) / (R_shunt × G_opamp)
     *
     *   合并为单一系数:
     *   I = adc_counts × (V_ref / 4096) / (R_shunt × G)
     *     = adc_counts / CS_ADC_COUNTS_PER_AMP
     *
     *   验证: V_ref=3.3V, Rshunt=0.5mΩ, G=50
     *     CS_VOLTS_PER_AMP = 0.0005×50 = 0.025 V/A
     *     CS_ADC_COUNTS_PER_AMP = 0.025×4096/3.3 ≈ 31.03 counts/A
     *     +1A → +31 counts, -1A → -31 counts ✓
     */
    cs->ia = adc_a / CS_ADC_COUNTS_PER_AMP;
    cs->ib = adc_b / CS_ADC_COUNTS_PER_AMP;

    /*
     * Step 3: 双电阻推算 Phase C
     *
     *   KCL: ia + ib + ic = 0  →  ic = -(ia + ib)
     *
     *   这个推算有两个前提:
     *   1. 三相采样同步 (HRTIM CMP4 在谷底触发注入组保证了这点)
     *   2. 电机绕组为星形连接 (Y型)，无中线
     */
    cs->ic = -(cs->ia + cs->ib);

    /* Step 4: Clarke 变换 → αβ (幅值恒定) */
    current_sense_clarke(cs);

    /* Step 5: Park 变换 → dq (如果提供了电角度) */
    if (theta_e != 0.0f || true) {
        current_sense_park(cs, theta_e);
    }

    /* Step 6: 母线电压换算 */
    cs->vbus = (float)adc_reg_buf[0] * CS_ADC_REF_VOLTAGE / CS_ADC_RESOLUTION
             * 11.0f;  // 分压比 (假设 10:1 分压器, Vbus = V_adc × 11)

    /* Step 7: 温度换算 (NTC 热敏电阻) */
    cs->temperature = ntc_to_celsius(adc_reg_buf[1]);
}

/* ── Clarke 变换 (幅值恒定) ── */
static void current_sense_clarke(CurrentSense_t *cs)
{
    //       [    1      -1/2      -1/2  ]
    // K_c = [    0     √3/2     -√3/2  ]
    //       [  1/√2     1/√2      1/√2 ]  (零序, 通常省略)

    static const float INV_SQRT3 = 0.577350269f;  // 1/√3

    cs->i_alpha = cs->ia;
    cs->i_beta  = INV_SQRT3 * (cs->ia + 2.0f * cs->ib);
    // 等价于: i_beta = (ia + 2*ib) / √3
}

/* ── Park 变换 ── */
static void current_sense_park(CurrentSense_t *cs, float theta_e)
{
    float sin_t = arm_sin_f32(theta_e);
    float cos_t = arm_cos_f32(theta_e);

    cs->id =  cs->i_alpha * cos_t + cs->i_beta * sin_t;
    cs->iq = -cs->i_alpha * sin_t + cs->i_beta * cos_t;
}
```

### 5.3 三电阻重构（可选，更高精度）

```c
// 三电阻方案 — 不需要推算, 直接转换三相
void current_sense_update_3shunt(const uint16_t raw_adc[3], float theta_e)
{
    CurrentSense_t *cs = &g_cs;

    cs->ia = (raw_adc[0] - cs->offset_a) / CS_ADC_COUNTS_PER_AMP;
    cs->ib = (raw_adc[1] - cs->offset_b) / CS_ADC_COUNTS_PER_AMP;
    cs->ic = (raw_adc[2] - cs->offset_c) / CS_ADC_COUNTS_PER_AMP;

    // Clarke (三相 → αβ, 幅值恒定)
    cs->i_alpha = (2.0f/3.0f) * (cs->ia - 0.5f * cs->ib - 0.5f * cs->ic);
    cs->i_beta  = (2.0f/3.0f) * (SQRT3_2 * cs->ib - SQRT3_2 * cs->ic);

    // Park
    // ...
}
```

---

## 6. 第四部分：过采样与噪声抑制

### 6.1 ADC 过采样原理

> SNR 每增加 1-bit 需要 4× 采样数。过采样 16× 可将 12-bit → 14-bit 有效分辨率。

```c
// 软件过采样 (在控制 ISR 中, 利用多周期累积)
typedef struct {
    float   sum[3];
    int32_t count;
} OversampleAccum_t;

static OversampleAccum_t g_os = {0};
static uint32_t g_os_ratio = 4;  // 4× 过采样 → +1-bit

void current_sense_oversample_accum(const float ia, const float ib, const float ic)
{
    g_os.sum[0] += ia;
    g_os.sum[1] += ib;
    g_os.sum[2] += ic;
    g_os.count++;

    if (g_os.count >= (int32_t)g_os_ratio) {
        float inv_n = 1.0f / (float)g_os.count;
        g_cs.ia = g_os.sum[0] * inv_n;
        g_cs.ib = g_os.sum[1] * inv_n;
        g_cs.ic = g_os.sum[2] * inv_n;
        // 重置累加器
        g_os = (OversampleAccum_t){0};
    }
}
```

### 6.2 硬件过采样 vs 软件滑动平均

| 方法 | 实现 | 延迟 | 效果 |
|------|------|------|------|
| **STM32G4 硬件过采样** | ADC 硬件自动累加 2×/4×/…/256× | 0 (硬件) | +1～4-bit，无 CPU 开销 |
| **软件滑动平均** | ISR 中 FIR/IIR 滤波 | 取决于窗口大小 | 灵活，可调截止频率 |
| **中值滤波** | 排序取中值 | 窗口大小 | 抑制脉冲噪声效果好 |

### 6.3 电流环抖动降噪

> 若 ADC 读数在相邻周期间出现周期性尖峰（通常是 PWM 开关噪声耦合），可在采样时刻加小范围抖动（Dithering），将确定性噪声"扩散"为随机噪声，再用过采样/滤波消除。

```c
// HRTIM CMP4 抖动: 每个 PWM 周期给 ADC 触发点 ±(0~3 个 HRTIM tick)
// 这对 SVPWM 调制本身影响可忽略 (< 0.1%)
void adc_trigger_dither_enable(void)
{
    // 在每次电流环 ISR 中微调 CMP4:
    static int dither_seq[8] = {0, 2, -1, 3, -2, 1, -3, 0};
    static int dither_idx = 0;
    hhrtim1.Instance->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_D].CMP4R
        = ADC_TRIG_CMP + dither_seq[dither_idx];
    dither_idx = (dither_idx + 1) & 0x7;
}
```

---

## 7. 第五部分：SIL 仿真验证——ADC 仿真模型

在 Python 中构建一个带噪声、偏置、量化误差的 ADC 仿真模型，验证电流重构链路的正确性。

```python
#!/usr/bin/env python3
# tests/test_current_sense_sil.py
"""
SIL 验证: ADC 仿真模型 + 电流重构全链路
对比: 理想电流 (PMSM 模型) vs 经过 ADC→重构→Clarke→Park 后的电流
"""

import numpy as np
import ctypes
import os
import matplotlib.pyplot as plt

# ── ADC 仿真参数 ──
V_REF       = 3.3       # V
ADC_BITS    = 12
ADC_MAX     = 2**ADC_BITS - 1  # 4095
R_SHUNT     = 0.0005    # Ω
G_OPAMP     = 50.0
V_MID       = V_REF / 2.0  # 1.65V
OFFSET_LSB  = 15        # 模拟 OPAMP 输入失调 ~12mV
NOISE_LSB   = 2.5       # 模拟 ADC 噪声 RMS

# ── ADC 仿真函数 ──
def current_to_adc(i_actual, offset_lsb=0.0, noise_lsb=0.0):
    """
    真实电流 → ADC 读数 (含非理想效应)

    Args:
        i_actual:  真实相电流 [A]
        offset_lsb: 偏置误差 [LSB]
        noise_lsb:  噪声标准差 [LSB]
    Returns:
        adc_counts (0~4095)
    """
    # 电压 = 电流 × 分流电阻 × 增益 + 中点偏置
    v_sense = i_actual * R_SHUNT * G_OPAMP + V_MID
    # ADC 量化 + 偏置 + 噪声
    adc = v_sense / V_REF * ADC_MAX
    adc += offset_lsb + np.random.normal(0, noise_lsb)
    return np.clip(np.round(adc), 0, ADC_MAX)

def adc_to_current(adc_counts, offset_cal):
    """ADC 读数 → 电流 [A] (经过偏置校准)"""
    return (adc_counts - offset_cal) / ADC_MAX * V_REF / (R_SHUNT * G_OPAMP)

# ── 电流重构 (双电阻 Clarke) ──
def reconstruct_currents(ia_raw, ib_raw, offset_a, offset_b):
    ia = adc_to_current(ia_raw, offset_a)
    ib = adc_to_current(ib_raw, offset_b)
    ic = -(ia + ib)  # KCL
    # Clarke (幅值恒定)
    i_alpha = ia
    i_beta  = (ia + 2*ib) / np.sqrt(3)
    return ia, ib, ic, i_alpha, i_beta

# ── 测试 1: 偏置校准精度 ──
def test_offset_calibration():
    print("=" * 60)
    print("TEST 1: 偏置校准精度")
    print("=" * 60)

    np.random.seed(42)
    n_samples = 1024

    # 电机未使能 → 相电流 = 0
    i_true = np.zeros(n_samples)

    # 生成 ADC 读数 (含偏置 + 噪声)
    adc_raw = current_to_adc(i_true,
                             offset_lsb=OFFSET_LSB,
                             noise_lsb=NOISE_LSB)

    # 滑动平均校准
    offset_cal = np.mean(adc_raw)
    offset_error = offset_cal - ADC_MAX/2  # 理想中点 2048

    print(f"  理想中点:        {ADC_MAX/2:.1f} LSB")
    print(f"  校准偏置:         {offset_cal:.2f} LSB")
    print(f"  偏置校准误差:     {offset_error:.3f} LSB")
    print(f"  等效电流误差:     {offset_error / ADC_MAX * V_REF / (R_SHUNT*G_OPAMP)*1000:.2f} mA")

    # 噪声水平
    noise_std = np.std(adc_raw)
    print(f"  ADC 噪声 RMS:     {noise_std:.2f} LSB")
    print(f"  等效电流噪声:     {noise_std / ADC_MAX * V_REF / (R_SHUNT*G_OPAMP)*1000:.2f} mA RMS")

    threshold = 20.0  # mA
    assert abs(offset_error / ADC_MAX * V_REF / (R_SHUNT*G_OPAMP)*1000) < threshold, \
        f"FAIL: 偏置校准误差 {abs(offset_error / ADC_MAX * V_REF / (R_SHUNT*G_OPAMP)*1000):.1f}mA > {threshold}mA"
    print("  => PASS ✓\n")

# ── 测试 2: 全范围线性度 ──
def test_linearity():
    print("=" * 60)
    print("TEST 2: 全范围线性度")
    print("=" * 60)

    i_range = np.linspace(-50, 50, 1000)  # ±50A
    adc = current_to_adc(i_range, offset_lsb=0, noise_lsb=0)
    i_meas = adc_to_current(adc, ADC_MAX/2)

    error = i_meas - i_range
    max_error = np.max(np.abs(error))
    print(f"  量程:              ±50A")
    print(f"  ADC 范围:          {adc[0]:.0f} ~ {adc[-1]:.0f} LSB")
    print(f"  最大线性误差:      {max_error*1000:.1f} mA")
    print(f"  量化步长:          {50*2 / ADC_MAX * 1000:.1f} mA/LSB")

    # 量化误差不应超过 ±1.5 LSB
    assert max_error < 1.5 * 50*2 / ADC_MAX, "FAIL: 量化误差过大"
    print("  => PASS ✓\n")

# ── 测试 3: 三相平衡性 (KCL) ──
def test_kcl_balance():
    print("=" * 60)
    print("TEST 3: 三相平衡性 (Ia + Ib + Ic == 0)")
    print("=" * 60)

    np.random.seed(123)
    n = 5000
    i_a_true = 20 * np.sin(np.linspace(0, 20*np.pi, n))
    i_b_true = 20 * np.sin(np.linspace(0, 20*np.pi, n) - 2*np.pi/3)
    i_c_true = 20 * np.sin(np.linspace(0, 20*np.pi, n) + 2*np.pi/3)

    adc_a = current_to_adc(i_a_true, offset_lsb=OFFSET_LSB, noise_lsb=NOISE_LSB/2)
    adc_b = current_to_adc(i_b_true, offset_lsb=OFFSET_LSB, noise_lsb=NOISE_LSB/2)

    ia, ib, ic, _, _ = reconstruct_currents(adc_a, adc_b,
                                              ADC_MAX/2 + OFFSET_LSB,
                                              ADC_MAX/2 + OFFSET_LSB)

    kcl_error = ia + ib + ic
    rms_error = np.sqrt(np.mean(kcl_error**2))
    max_error = np.max(np.abs(kcl_error))

    print(f"  KCL RMS 误差:      {rms_error*1000:.1f} mA")
    print(f"  KCL 最大误差:      {max_error*1000:.1f} mA")
    print(f"  相对误差:          {rms_error/20*100:.2f}%")

    assert rms_error < 0.05, f"FAIL: KCL RMS 误差 {rms_error*1000:.1f}mA"
    print("  => PASS ✓\n")

# ── 测试 4: dq 变换一致性 ──
def test_dq_transform():
    print("=" * 60)
    print("TEST 4: αβ → dq 变换一致性")
    print("=" * 60)

    # 稳态时 dq 电流应为常数
    theta = np.linspace(0, 4*np.pi, 1000)
    i_d_true = 0.5   # 恒定 Id
    i_q_true = 10.0  # 恒定 Iq

    # 逆 Park: dq → αβ
    i_alpha = i_d_true * np.cos(theta) - i_q_true * np.sin(theta)
    i_beta  = i_d_true * np.sin(theta) + i_q_true * np.cos(theta)

    # 模拟 ADC
    i_a = i_alpha  # Clarke 逆
    i_b = -0.5 * i_alpha + np.sqrt(3)/2 * i_beta

    adc_a = current_to_adc(i_a, offset_lsb=0, noise_lsb=0.5)
    adc_b = current_to_adc(i_b, offset_lsb=0, noise_lsb=0.5)

    ia, ib, _, i_alpha_m, i_beta_m = reconstruct_currents(
        adc_a, adc_b, ADC_MAX/2, ADC_MAX/2)

    # Park
    id_m =  i_alpha_m * np.cos(theta) + i_beta_m * np.sin(theta)
    iq_m = -i_alpha_m * np.sin(theta) + i_beta_m * np.cos(theta)

    id_error = np.mean(np.abs(id_m - i_d_true))
    iq_error = np.mean(np.abs(iq_m - i_q_true))

    print(f"  Id 设定: {i_d_true}A,  实测均值: {np.mean(id_m):.3f}A,  误差: {id_error*1000:.1f}mA")
    print(f"  Iq 设定: {i_q_true}A, 实测均值: {np.mean(iq_m):.3f}A, 误差: {iq_error*1000:.1f}mA")

    assert id_error < 0.02 and iq_error < 0.02, "FAIL: dq 变换误差过大"
    print("  => PASS ✓\n")

# ── 测试 5: 过采样效果 ──
def test_oversampling():
    print("=" * 60)
    print("TEST 5: 过采样降噪效果")
    print("=" * 60)

    i_const = 10.0
    single_samples = []
    os4_samples = []
    os16_samples = []

    for _ in range(1000):
        # 单次
        adc = current_to_adc(np.array([i_const]*4), noise_lsb=2.0)
        single_samples.append(adc_to_current(adc[0], ADC_MAX/2))

        # 4× 过采样
        os4_samples.append(adc_to_current(np.mean(adc), ADC_MAX/2))

        # 16× 过采样
        adc16 = current_to_adc(np.array([i_const]*16), noise_lsb=2.0)
        os16_samples.append(adc_to_current(np.mean(adc16), ADC_MAX/2))

    std_single = np.std(single_samples)
    std_os4    = np.std(os4_samples)
    std_os16   = np.std(os16_samples)

    print(f"  无过采样噪声:      {std_single*1000:.1f} mA RMS")
    print(f"  4× 过采样噪声:     {std_os4*1000:.1f} mA RMS  ({std_single/std_os4:.2f}× 改善)")
    print(f"  16× 过采样噪声:    {std_os16*1000:.1f} mA RMS ({std_single/std_os16:.2f}× 改善)")

    # 4× 过采样应至少改善 1.5×
    assert std_os4 < std_single * 0.7, "FAIL: 过采样改善不足"
    print("  => PASS ✓\n")


if __name__ == '__main__':
    test_offset_calibration()
    test_linearity()
    test_kcl_balance()
    test_dq_transform()
    test_oversampling()
    print("所有测试通过 ✓")
```

---

## 8. 第六部分：上板实测检查清单

| # | 检查项 | 方法 | 期望结果 |
|---|--------|------|---------|
| 1 | OPAMP 输出电压 | 万用表测量 ADC 引脚 | 电机静止时 = Vref/2 = 1.65V ± 50mV |
| 2 | ADC 注入组触发 | 在 ISR 中 toggle GPIO，示波器看 | 每 PWM 周期触发一次，抖动 < 100ns |
| 3 | 偏置校准完成 | 串口打印 offset 和 std_dev | std_dev < 5 LSB (低噪声) 或 < 20 LSB (可接受) |
| 4 | 零速电流噪声 | 电机使能但 Id=Iq=0，记录 ia 时间序列 | RMS < 50mA (Id=Iq=0 时无转矩) |
| 5 | KCL 验证 | 记录 ia+ib+ic，统计 RMS | RMS < 30mA (双电阻重构准确) |
| 6 | 电流环阶跃响应 | 给定 Iq=1A，示波器看相电流 | 实际 Iq 跟随，误差 < 5% |
| 7 | 满量程测试 | Iq 从 0→40A 斜坡 | 线性度 < 1%，无饱和/截断 |
| 8 | 温度漂移 | 运行 30 分钟后重新检查偏置 | 偏置漂移 < 20 LSB |

---

## 9. 常见问题与排查

### 9.1 电机使能但三相电流全为 0 或固定值

- **排查**：先查 OPAMP 是否使能（OPAMP CSR 的 OPAEN 位），再查 ADC 注入组是否被触发
- **验证**：用示波器看 ADC 引脚，电机转动时应有正弦波形

### 9.2 电流波形畸变，低速时有"阶梯感"

- **原因**：死区效应（Dead-time effect）导致 SVPWM 输出与理想值偏差
- **解决**：在 D02 的 `nonideal_inverter` 函数中已做了死区建模，在 D-S6 中会有更详细的硬件补偿方案

### 9.3 ADC 注入组数据被覆盖（读到上一周期的值）

- **原因**：JEOC 中断处理太慢，下一个触发已到
- **解决**：确保 ISR 中只做最小操作（读 JDR→存 buffer），计算放到低优先级 ISR 或线程中

### 9.4 三相电流噪声差异大（A 相噪声 3 LSB，B 相 15 LSB）

- **原因**：PCB layout 不对称，B 相走线靠近 PWM 开关节点
- **解决**：检查 Kelvin 走线，确保差分对等长等距；加屏蔽或重新 layout

---

> **下一步**：电流采样驱动完成后，继续阅读 [D-S4-FreeRTOS中断任务协同设计](D-S4-FreeRTOS中断任务协同设计.md)，将电流采样 ISR 与控制环、RTOS 线程正确集成。
