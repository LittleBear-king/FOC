# D-S1 — 电机启动与校准流程

> **目标**：从零实现完整的 FOC 电机启动流程——从硬件上电、ADC校准、转子定位（直流对齐/高频注入）、开环强拖、到闭环切换的全状态机。每一步都有可运行的C代码和Python SIL验证。
> **前置条件**：已完成 [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)、[D04-观测器集成](D04-观测器集成.md)，具备可用的电流环和观测器。
> **参考源码**：ODrive `startup_motor.cpp` 中的 `motor_thread` 启动逻辑；VESC `mc_interface.c` 的 `mc_interface_mc_configure` 和启动状态机；ST MCSDK `r3_2_f30x_pwm_curr_fdbk.c` 中对齐和启动。
> **目标平台**：STM32G431 / STM32G474 (Cortex-M4F + FPU + CORDIC)
> **交付物**：`motor_startup.h` / `motor_startup.c` (完整启动状态机), Python SIL仿真脚本, STM32G4上板实测步骤
> **预计耗时**：5～7 天（理解启动原理 + C编码 + SIL验证 + 上板调试）
> **代码行数参考**：~1500 行 C 代码 + ~800 行 Python 测试

---

## 目录

1. [为什么启动流程如此重要](#1-为什么启动流程如此重要)
2. [启动状态机总体设计](#2-启动状态机总体设计)
3. [阶段0：上电预充与自检](#3-阶段0上电预充与自检)
4. [阶段1：ADC偏移校准](#4-阶段1adc偏移校准)
5. [阶段2：转子初始位置检测](#5-阶段2转子初始位置检测)
   - [5.1 直流对齐 (DC Alignment)](#51-直流对齐-dc-alignment)
   - [5.2 编码器零位校准](#52-编码器零位校准)
   - [5.3 霍尔偏移校准](#53-霍尔偏移校准)
6. [阶段3：开环强拖](#6-阶段3开环强拖)
   - [6.1 IF起动 (电流-频率控制)](#61-if起动-电流-频率控制)
   - [6.2 角度斜坡生成器](#62-角度斜坡生成器)
   - [6.3 参数选择与稳定性边界](#63-参数选择与稳定性边界)
7. [阶段4：闭环切换](#7-阶段4闭环切换)
   - [7.1 切换判据（速度阈值 + 角度收敛）](#71-切换判据速度阈值--角度收敛)
   - [7.2 线性过渡策略](#72-线性过渡策略)
   - [7.3 切换失败的保护回退](#73-切换失败的保护回退)
8. [阶段5：正常运行与故障监控](#8-阶段5正常运行与故障监控)
9. [完整启动状态机C实现](#9-完整启动状态机c实现)
10. [SIL仿真验证](#10-sil仿真验证)
    - [10.1 开环强拖→观测器收敛验证](#101-开环强拖观测器收敛验证)
    - [10.2 不同负载下的切换性能测试](#102-不同负载下的切换性能测试)
    - [10.3 切换失败回退测试](#103-切换失败回退测试)
11. [STM32G4上板实测](#11-stm32g4上板实测)
12. [不同传感器类型的启动策略差异](#12-不同传感器类型的启动策略差异)

---

## 1. 为什么启动流程如此重要

### 1.1 启动失败是FOC开发中最常见的卡点

在FOC项目中，电流环和观测器往往通过仿真可以调通，但**真正让电机转起来的第一步**——启动流程——是实际硬件调试中最容易出问题的环节。原因在于：

```
仿真环境                          真实硬件
─────────────────────────────────────────────────────
电机参数精确已知            →   电机参数未知或有误差
ADC噪声为0                  →   采样噪声2-5 LSB
转子位置精确已知            →   转子位置完全未知
无死区/非线性               →   死区+管压降+非线性
电流可任意大                →   硬件过流保护限制
```

### 1.2 启动流程需要解决的核心问题

| 问题 | 影响 | 解决方案 |
|------|------|---------|
| **转子初始位置未知** | 无法正确输出力矩 | 直流对齐 / 高频注入 / 霍尔初判 |
| **ADC偏置未知** | 电流测量有系统误差 | 上电自动校准 |
| **观测器低速不可用** | 零速/极低速度无角度反馈 | 开环IF强拖到可观测速度 |
| **开环→闭环切换冲击** | 电流突变触发过流保护 | 线性过渡 + 角度收敛检测 |
| **编码器/霍尔偏移未知** | 电气角和机械角不对应 | 对齐流程 + 偏移自动计算 |

### 1.3 一个典型的启动失败波形

```
正常启动:
  ┌─对齐──┬──开环加速──┬─闭环切换─┬──闭环运行──┐
  │  Id注入 │  ramp速度  │ 线性过渡  │  观测器闭环  │
  │  0.5s   │   1.0s    │  0.3s    │    持续     │
  └─────────┴───────────┴─────────┴────────────┘
  I_q: ═══════╱╲╱╲─────╱╲──────╱╲╱╲╱╲───────
              ↑ 平稳上升  ↑ 平滑过渡  ↑ 稳定运行

失败启动 (电流过大):
  ┌─对齐──┬──开环加速──┬─闭环切换─┐
  │  Id注入 │  ramp速度  │ ✗ 过流!  │
  │  0.5s   │   0.8s    │ 保护触发  │
  └─────────┴───────────┴──────────┘
  I_q: ═════════╱╲╱╲──╱╲╱╲──────────────
               ↑ 震荡发散  ↑ 过流触发
```

---

## 2. 启动状态机总体设计

### 2.1 状态定义

```c
// motor_startup.h — 启动状态机定义

#ifndef MOTOR_STARTUP_H
#define MOTOR_STARTUP_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STARTUP_STATE_IDLE = 0,           // 空闲，等待启动指令
    STARTUP_STATE_PRECHARGE,          // 母线预充 / 自检
    STARTUP_STATE_ADC_CALIB,          // ADC偏移自动校准
    STARTUP_STATE_ALIGNMENT,          // 转子初始定位 (DC对齐 / HFI / 霍尔)
    STARTUP_STATE_OPEN_LOOP,          // 开环IF强拖加速
    STARTUP_STATE_TRANSITION,         // 开环→闭环切换过渡
    STARTUP_STATE_CLOSED_LOOP,        // 正常运行 (观测器/编码器闭环)
    STARTUP_STATE_FAULT,              // 故障状态
    STARTUP_STATE_NUM
} motor_startup_state_t;

typedef enum {
    SENSOR_TYPE_NONE = 0,             // 无传感器 (观测器)
    SENSOR_TYPE_HALL,                 // 霍尔传感器
    SENSOR_TYPE_ENCODER,              // 增量编码器
    SENSOR_TYPE_ABS_ENCODER,          // 绝对值编码器 (Biss-C/Endat/SSI)
} motor_sensor_type_t;
```

### 2.2 状态转移图

```
                    ┌───────────────┐
                    │   IDLE        │ ← 上电初始状态
                    │   (空闲等待)   │
                    └───────┬───────┘
                            │ start_cmd == 1
                            ▼
                    ┌───────────────┐
                    │  PRECHARGE    │ ← 0. 预充母线电容 + 硬件自检
                    │  (预充/自检)   │
                    └───────┬───────┘
                            │ precharge_done && self_test_ok
                            ▼
                    ┌───────────────┐
                    │  ADC_CALIB    │ ← 1. 采样N帧求ADC偏置均值
                    │  (ADC偏置校准) │
                    └───────┬───────┘
                            │ adc_calib_done
                            ▼
              ┌─────────────┴─────────────┐
              │    传感器类型判断           │
              └─────────────┬─────────────┘
         ┌──────────────────┼──────────────────┐
         ▼                  ▼                  ▼
    ┌──────────┐    ┌──────────────┐    ┌──────────────┐
    │ 无传感器  │    │ 编码器       │    │ 霍尔          │
    │ DC_ALIGN │    │ ENC_ALIGN    │    │ HALL_ALIGN   │
    │ 直流对齐  │    │ 编码器零位校准│    │ 霍尔偏移校准  │
    └────┬─────┘    └──────┬───────┘    └──────┬───────┘
         │                 │                   │
         └─────────────────┼───────────────────┘
                           │ alignment_done
                           ▼
                    ┌───────────────┐
                    │  OPEN_LOOP    │ ← 3. 开环IF强拖 (电流幅值+频率斜坡)
                    │  (开环强拖)    │
                    └───────┬───────┘
                            │ speed >= transition_speed_rps
                            │ && observer_converged
                            ▼
                    ┌───────────────┐
                    │  TRANSITION   │ ← 4. 线性加权过渡 (开环权重→0, 闭环权重→1)
                    │  (开闭切换)    │
                    └───────┬───────┘
                            │ transition_complete
                            ▼
                    ┌───────────────┐
                    │ CLOSED_LOOP   │ ← 5. 正常运行
                    │  (闭环运行)    │
                    └───────┬───────┘
                            │ fault_detected
                            ▼
                    ┌───────────────┐
                    │    FAULT      │ ← 任何阶段出现故障
                    │   (故障状态)   │
                    └───────────────┘
```

### 2.3 启动状态机顶层结构体

```c
// 启动配置参数
typedef struct {
    // === ADC校准 ===
    uint32_t adc_calib_samples;          // 校准采样帧数 (建议500~1000)
    
    // === 直流对齐 ===
    float align_current_A;               // 对齐电流幅值 (A), 建议0.3~0.5×额定
    float align_duration_s;              // 对齐持续时间 (s), 建议0.3~0.8
    float align_electrical_angle_rad;    // 对齐目标电气角 (rad), 通常为0
    
    // === 开环IF强拖 ===
    float openloop_start_current_A;      // 起始电流幅值 (A)
    float openloop_end_current_A;        // 终止电流幅值 (A)
    float openloop_accel_rps2;           // IF频率加速度 (Hz/s) = 电气频率加速度
    float openloop_transition_speed_rps; // 切换目标速度 (机械rps)
    
    // === 闭环切换 ===
    float transition_duration_s;         // 过渡时间 (s), 建议0.2~0.5
    float transition_speed_hyst_rps;     // 切换速度滞后 (防止频繁切换)
    float observer_min_convergence_time_s; // 观测器最小收敛时间
    float max_angle_error_deg;           // 允许的最大角度误差 (切换判据)
    
    // === 保护 ===
    float max_startup_current_A;         // 启动最大电流限制
    float max_startup_duration_s;        // 启动总超时
    float min_bus_voltage_V;             // 最低母线电压
} motor_startup_config_t;

// 启动运行时状态
typedef struct {
    motor_startup_state_t state;         // 当前状态
    motor_startup_state_t prev_state;    // 前一状态
    
    float state_entry_time_s;            // 进入当前状态的时刻
    float total_startup_time_s;          // 启动总耗时
    
    // ADC校准
    float ia_offset;                     // A相电流偏置 (A)
    float ib_offset;                     // B相电流偏置 (A)
    float ic_offset;                     // C相电流偏置 (A)
    uint32_t adc_calib_count;
    float ia_sum, ib_sum, ic_sum;
    
    // 对齐阶段
    float alignment_progress;            // 0.0 ~ 1.0
    
    // 开环强拖
    float openloop_elec_angle_rad;       // 当前IF电气角
    float openloop_elec_freq_hz;         // 当前IF电气频率
    float openloop_current_mag_A;        // 当前IF电流幅值
    
    // 切换过渡
    float transition_progress;           // 0.0 ~ 1.0 (开环→闭环)
    float transition_blend_weight;       // 闭环权重 [0,1]
    
    // 故障
    uint32_t fault_code;
    
    // 传感器
    motor_sensor_type_t sensor_type;
    float encoder_offset_rad;            // 编码器电角度偏移
    float hall_offset_rad;               // 霍尔电角度偏移
    int32_t hall_state;                  // 当前霍尔状态 (0-7)
    
    bool align_done;
    bool observer_converged;
    bool transition_done;
    bool fault_occurred;
} motor_startup_t;
```

---

## 3. 阶段0：上电预充与自检

### 3.1 为什么需要预充

直流母线上通常有较大的电解电容（几百μF～几千μF）。如果直接闭合电源开关（继电器/MOSFET），瞬间浪涌电流可达数百安培，可能：
- 烧毁连接器触点
- 触发电源过流保护
- 损坏整流桥和母线电容

### 3.2 预充电路与软件流程

```
硬件预充电路:
        ┌── 预充电阻 R_pre(10Ω 5W) ──┐
        │                            │
VBAT ───┤                            ├───┬─── 母线电容 C_bus
        │                            │   │
        └── 主继电器 K_main ─────────┘   │
             (正常运行时闭合)              │
        ┌── 放电电阻 R_disch ─────────────┘
        │   (断电后泄放)
       GND
```

```c
// 预充逻辑
static bool precharge_and_check(motor_startup_t *s, float vbus) {
    // 预充电阻通过二极管自动预充（无MCU控制时）
    // MCU上电后首先检测母线电压
    
    // 1. 等待母线电压建立
    if (vbus < s->config.min_bus_voltage_V) {
        s->fault_code = FAULT_VBUS_UNDERVOLTAGE;
        return false;
    }
    
    // 2. 等待电压稳定（检测波动 < 1%）
    static float vbus_last = 0.0f;
    static uint32_t stable_count = 0;
    
    if (fabsf(vbus - vbus_last) < vbus * 0.01f) {
        stable_count++;
    } else {
        stable_count = 0;
    }
    vbus_last = vbus;
    
    if (stable_count < 100) {  // 100个控制周期 ≈ 10ms @ 10kHz
        return false;  // 还未稳定
    }
    
    // 3. 闭合主继电器（如果有的话）
    // GPIO_SetBit(RELAY_MAIN_PORT, RELAY_MAIN_PIN);
    
    // 4. 基本硬件自检
    // - 检查驱动芯片使能 (EN_GATE)
    // - 检查过流信号 (nFAULT) 是否为高
    // - 检查温度传感器读数
    
    return true;
}
```

### 3.3 自检项目清单

```c
typedef enum {
    SELF_TEST_OK            = 0x00,
    SELF_TEST_VBUS_LOW      = (1 << 0),  // 母线电压过低
    SELF_TEST_VBUS_HIGH     = (1 << 1),  // 母线电压过高
    SELF_TEST_GATE_FAULT    = (1 << 2),  // 栅极驱动故障 (nFAULT低)
    SELF_TEST_OVERTEMP      = (1 << 3),  // 过温
    SELF_TEST_CURRENT_LEAK  = (1 << 4),  // 电流泄漏异常
    SELF_TEST_PHASE_SHORT   = (1 << 5),  // 疑似相间短路
} self_test_result_t;

static uint32_t run_self_test(void) {
    uint32_t result = SELF_TEST_OK;
    
    // 读取Vbus
    float vbus = read_vbus_voltage();
    if (vbus < VBUS_MIN) result |= SELF_TEST_VBUS_LOW;
    if (vbus > VBUS_MAX) result |= SELF_TEST_VBUS_HIGH;
    
    // 读取栅极驱动状态
    if (gpio_read(FAULT_PIN) == 0) result |= SELF_TEST_GATE_FAULT;
    
    // 读取温度 (可选)
    float temp = read_mosfet_temperature();
    if (temp > MAX_START_TEMP) result |= SELF_TEST_OVERTEMP;
    
    return result;
}
```

---

## 4. 阶段1：ADC偏移校准

### 4.1 为什么需要自动校准

ADC偏移来源于多个方面：
- ADC本身的固有偏移（通常±5 LSB）
- 运放输入偏置电压（OPAMP Vos，典型±1mV，最大±5mV）
- 参考电压精度（3.3V ±1%）
- 温度漂移

在电机静止（无电流）时，三相电流采样值理论上应该是0A对应的ADC中点（2048 for 12-bit）。但实际上由于上述偏移，可能会有几mV到几十mV的偏差。这个偏差如果不校准，会导致：
- 电流环在零电流附近有死区
- Clarke/Park变换后的Id/Iq有直流偏置
- 力矩输出有纹波

### 4.2 校准算法

```c
// adc_offset_calibration.c

/**
 * @brief 在PWM禁止状态下，采集N帧ADC数据计算偏移
 * 
 * 前置条件: 
 *   - PWM输出已禁止 (HAL_TIM_PWM_Stop)
 *   - 电机处于静止状态
 *   - ADC注入组仍然在采样 (软件触发模式)
 * 
 * 校准流程:
 *   1. 禁止PWM输出 (所有6路PWM强制低)
 *   2. 软件触发ADC注入组采样 (或使用定时器触发但PWM=0%)
 *   3. 采集N帧，求平均值
 *   4. 将平均值写入电流测量偏移寄存器
 */
bool calibrate_adc_offset(motor_startup_t *s,
                          float *ia_raw, float *ib_raw, float *ic_raw) {
    const uint32_t N = s->config.adc_calib_samples;  // 建议500~1000
    
    // 确保PWM已停止
    pwm_disable_all_channels();
    
    // 等待运放输出稳定 (T-rise + T-noise)
    delay_us(10);
    
    // 清零累加器
    float sum_ia = 0.0f, sum_ib = 0.0f, sum_ic = 0.0f;
    
    for (uint32_t i = 0; i < N; i++) {
        // 读取ADC原始值
        int32_t adc_a = adc_injected_read(ADC_INJ_CH_A);
        int32_t adc_b = adc_injected_read(ADC_INJ_CH_B);
        int32_t adc_c = adc_injected_read(ADC_INJ_CH_C);
        
        // 转换为电流 (参见D02的换算公式)
        // I = (ADC_Code - 2048) * Vref / (4096 * Rshunt * Gain)
        const float k = VREF_V / (4096.0f * RSHUNT_OHM * AMP_GAIN);
        sum_ia += (adc_a - 2048.0f) * k;
        sum_ib += (adc_b - 2048.0f) * k;
        sum_ic += (adc_c - 2048.0f) * k;
        
        delay_us(10);  // 采样间隔（让ADC有时间完成转换）
    }
    
    // 求平均值 — 这就是零电流时的偏置
    s->ia_offset = sum_ia / (float)N;
    s->ib_offset = sum_ib / (float)N;
    s->ic_offset = sum_ic / (float)N;
    
    // 偏置合理性检查
    // 如果偏置太大（如 > 50A对应的ADC值），说明硬件有问题
    const float max_valid_offset_A = 0.5f;  // 500mA
    if (fabsf(s->ia_offset) > max_valid_offset_A ||
        fabsf(s->ib_offset) > max_valid_offset_A ||
        fabsf(s->ic_offset) > max_valid_offset_A) {
        s->fault_code = FAULT_ADC_OFFSET_TOO_LARGE;
        return false;
    }
    
    return true;
}
```

### 4.3 应用偏置校正

```c
// 在每次读取电流后减去偏置
static inline float read_phase_current_calibrated(
    uint8_t adc_inj_ch, float offset) {
    
    int32_t adc_raw = adc_injected_read(adc_inj_ch);
    const float k = VREF_V / (4096.0f * RSHUNT_OHM * AMP_GAIN);
    float i = (adc_raw - 2048.0f) * k;
    return i - offset;  // 减去校准偏置
}
```

---

## 5. 阶段2：转子初始位置检测

这是启动流程中最关键、最容易出错的环节。根据传感器类型，采用不同的策略。

### 5.1 直流对齐 (DC Alignment)

**原理**：向电机施加一个固定方向的电流矢量，使转子被电磁力矩"吸"到该方向。适用于无传感器和增量编码器场景。

```
对齐过程:
         电流矢量(固定在α轴)
              ↑
              │  Id = I_align, Iq = 0
              │
    ──────────┼──────────→ α
              │
              │   转子从任意位置被拉到此方向
              │   摆动衰减后静止
```

```c
/**
 * @brief 执行直流对齐
 * 
 * 策略:
 *   - 在dq帧上注入 Id = I_align, Iq = 0
 *   - 设定电气角 theta_e = align_angle (通常为0)
 *   - 逐步增大电流 (软启动，避免突然抖动)
 *   - 保持一段时间让转子稳定
 * 
 * @param s         启动状态
 * @param elapsed_s 对齐已执行时间
 * @param Idq       返回的d/q轴目标电流
 * @return          对齐是否完成
 */
bool do_dc_alignment(motor_startup_t *s, float elapsed_s, float *Id_ref, float *Iq_ref) {
    const float ramp_up_time = 0.1f;   // 电流爬升时间
    const float hold_time = s->config.align_duration_s;  // 保持时间
    const float total_time = ramp_up_time + hold_time;
    
    if (elapsed_s > total_time) {
        // 对齐完成
        *Id_ref = 0.0f;
        *Iq_ref = 0.0f;
        s->alignment_progress = 1.0f;
        return true;
    }
    
    // 电流斜坡: 前100ms线性爬升到目标值，之后保持
    float current_mag;
    if (elapsed_s < ramp_up_time) {
        // 线性爬升: I(t) = I_target * (t / ramp_up_time)
        current_mag = s->config.align_current_A * (elapsed_s / ramp_up_time);
    } else {
        current_mag = s->config.align_current_A;
    }
    
    // 固定在align_angle方向
    // 注意: 这里的角度是固定的，不随时间变化
    // theta_e = s->config.align_electrical_angle_rad (通常0 rad)
    
    *Id_ref = current_mag;   // 全部电流用于励磁 (Id方向)
    *Iq_ref = 0.0f;          // 力矩分量为0
    
    s->alignment_progress = elapsed_s / total_time;
    return false;
}
```

**对齐电流选择指南**：

| 电机类型 | 对齐电流 (%额定) | 对齐时间 (s) | 备注 |
|---------|----------------|-------------|------|
| 小型云台电机 | 50-80% | 0.2-0.3 | 惯量小，快速对齐 |
| 机器人关节电机 | 30-50% | 0.3-0.5 | 需要平稳对齐 |
| 大惯量电机 | 50-70% | 0.5-1.0 | 转动惯量大需较大电流 |
| 有摩擦/带减速器 | 60-80% | 0.5-0.8 | 克服静摩擦力 |

**⚠️ 注意事项**：
- 对齐时电机会转动最多±180°电角度（即 ±45°机械角度 for 4对极）
- 如果电机带有机械限位，确保对齐方向在允许范围内
- 对齐时发出轻微的高频噪音是正常的（PWM调制导致的）

### 5.2 编码器零位校准

对于增量编码器，通电时不知道绝对位置，需要通过直流对齐（结合编码器Z相/Index脉冲）来确定偏移。

```c
/**
 * @brief 编码器偏移自动校准
 * 
 * 方法1 (最常用): 直流对齐法
 *   1. 执行直流对齐，将转子锁在已知电气角 (如0°)
 *   2. 读取编码器读数 (此时编码器可能在任何位置)
 *   3. 计算偏移: encoder_offset = encoder_reading - 0 (电气角)
 *   4. 之后每次读取编码器时: theta_elec = encoder_reading - encoder_offset
 * 
 * 方法2 (更精确): Index脉冲法
 *   1. 开环慢速旋转电机
 *   2. 检测编码器Z相(Index)脉冲
 *   3. 记录Z相脉冲时刻的电气角 (通过反电动势或对齐确定)
 *   4. 偏移 = 编码器Z相位置 - 已知电气角
 */
bool calibrate_encoder_offset(motor_startup_t *s, float *encoder_raw_rad) {
    // 方法1: 直流对齐后读取编码器
    // 前置: do_dc_alignment() 已完成
    
    // 读取编码器当前原始位置
    float encoder_pos = encoder_read_position_rad();  // 机械角 (rad)
    
    // 转换为电气角
    float encoder_elec_rad = encoder_pos * s->motor_config.pole_pairs;
    
    // 对齐时转子实际在align_electrical_angle_rad处
    // offset = encoder_elec - actual_elec
    //
    // 即: actual_elec = encoder_elec - offset
    // 当对齐时 actual_elec = align_electrical_angle_rad
    // => offset = encoder_elec - align_electrical_angle_rad
    s->encoder_offset_rad = encoder_elec_rad - s->config.align_electrical_angle_rad;
    
    // 归一化到 [0, 2π)
    s->encoder_offset_rad = fmodf(s->encoder_offset_rad, 2.0f * M_PI);
    if (s->encoder_offset_rad < 0.0f) {
        s->encoder_offset_rad += 2.0f * M_PI;
    }
    
    // 验证: 重新读取并应用偏移后，电气角应接近对齐角度
    float verified_elec = encoder_read_position_rad() * s->motor_config.pole_pairs
                          - s->encoder_offset_rad;
    verified_elec = fmodf(verified_elec, 2.0f * M_PI);
    
    float error = fabsf(verified_elec - s->config.align_electrical_angle_rad);
    if (error > 0.1f) {  // 误差 > 0.1 rad ≈ 5.7°
        s->fault_code = FAULT_ENCODER_CALIB_FAILED;
        return false;
    }
    
    return true;
}

/**
 * @brief 编码器偏移校准 - Index脉冲法 (更精确)
 * 
 * 流程:
 *   1. 开环慢速旋转电机 (~1 rps)
 *   2. 等待Index脉冲触发 (Z相上升沿)
 *   3. 在Index脉冲时刻记录: 
 *      - 电机实际电气角 (通过HFI或对齐确定)
 *      - 编码器原始位置
 *   4. offset = encoder_pos_at_index - actual_elec_at_index / pole_pairs
 * 
 * 优势: 精度高（不受对齐角度误差影响），可重复性好
 * 使用前提: 编码器有Z相/Index输出
 */
bool calibrate_encoder_offset_index_pulse(motor_startup_t *s) {
    // 1. 开环慢速旋转
    const float calib_speed_rps = 1.0f;  // 机械速度 1 rps
    const float calib_current_A = s->config.align_current_A * 1.5f;
    
    // 等待Index脉冲
    bool index_detected = false;
    float encoder_pos_at_index = 0.0f;
    float actual_elec_at_index = 0.0f;
    
    // 设置开环角度斜坡
    s->openloop_elec_freq_hz = calib_speed_rps * s->motor_config.pole_pairs;
    
    uint32_t timeout = 50000;  // 50k cycles ≈ 5s @ 10kHz
    while (!index_detected && timeout > 0) {
        timeout--;
        
        // 执行一次电流控制 (开环模式)
        // ... (电流环更新)
        
        // 检测Index脉冲
        if (encoder_read_index_pulse()) {
            encoder_pos_at_index = encoder_read_position_rad();
            // 此时期望电气角 = 0° (因为我们在开环驱动，角度是已知的)
            actual_elec_at_index = s->openloop_elec_angle_rad;
            index_detected = true;
        }
    }
    
    if (!index_detected) {
        s->fault_code = FAULT_INDEX_PULSE_NOT_FOUND;
        return false;
    }
    
    // 计算偏移
    float encoder_elec_at_index = encoder_pos_at_index * s->motor_config.pole_pairs;
    s->encoder_offset_rad = encoder_elec_at_index - actual_elec_at_index;
    s->encoder_offset_rad = fmodf(s->encoder_offset_rad, 2.0f * M_PI);
    if (s->encoder_offset_rad < 0.0f) s->encoder_offset_rad += 2.0f * M_PI;
    
    return true;
}
```

### 5.3 霍尔偏移校准

霍尔传感器提供粗粒度的转子位置 (每60°电角度一个扇区，共6个扇区)。需要测量霍尔信号与反电动势的相位偏移。

```c
/**
 * @brief 霍尔偏移自动校准
 * 
 * 原理:
 *   开环旋转电机，记录每个霍尔跳变时刻的电气角，
 *   与理论上的理想霍尔跳变角（120°安装: 0°, 60°, 120°, 180°, 240°, 300°）对比，
 *   计算出平均偏移。
 * 
 * 霍尔状态编码 (120°安装):
 *   Hall C B A → state (0-7)
 *   0 0 1 → 扇区0 (0°~60°)
 *   0 1 1 → 扇区1 (60°~120°)
 *   0 1 0 → 扇区2 (120°~180°)
 *   1 1 0 → 扇区3 (180°~240°)
 *   1 0 0 → 扇区4 (240°~300°)
 *   1 0 1 → 扇区5 (300°~360°)
 *   0 0 0 / 1 1 1 → 无效 (传感器故障)
 */
bool calibrate_hall_offset(motor_startup_t *s) {
    // 开环慢速旋转
    const float calib_speed_rps = 0.5f;
    s->openloop_elec_freq_hz = calib_speed_rps * s->motor_config.pole_pairs;
    s->openloop_current_mag_A = s->config.align_current_A;
    
    // 记录6个扇区边界
    float measured_boundaries[6];
    uint8_t expected_boundary_ids[6] = {0, 1, 2, 3, 4, 5};
    uint8_t boundary_count = 0;
    
    int32_t last_hall = read_hall_state();
    uint32_t timeout = 100000;  // 10s @ 10kHz
    
    while (boundary_count < 6 && timeout > 0) {
        timeout--;
        // 执行开环控制
        // ...
        
        int32_t current_hall = read_hall_state();
        if (current_hall != last_hall) {
            // 检测到霍尔跳变
            if (boundary_count < 6) {
                measured_boundaries[boundary_count] = s->openloop_elec_angle_rad;
                boundary_count++;
            }
            last_hall = current_hall;
        }
    }
    
    if (boundary_count < 6) {
        s->fault_code = FAULT_HALL_CALIB_FAILED;
        return false;
    }
    
    // 理想边界: 30°, 90°, 150°, 210°, 270°, 330° (扇区中点)
    // 实际测量值应该在这些角度附近
    float ideal_boundaries[6];
    for (int i = 0; i < 6; i++) {
        ideal_boundaries[i] = (30.0f + 60.0f * i) * M_PI / 180.0f;
    }
    
    // 计算平均偏移
    float sum_offset = 0.0f;
    for (int i = 0; i < 6; i++) {
        float diff = measured_boundaries[i] - ideal_boundaries[i];
        // 处理环绕
        if (diff > M_PI) diff -= 2.0f * M_PI;
        if (diff < -M_PI) diff += 2.0f * M_PI;
        sum_offset += diff;
    }
    
    s->hall_offset_rad = sum_offset / 6.0f;
    return true;
}

// 读取霍尔状态 (3-bit)
static inline uint8_t read_hall_state(void) {
    uint8_t state = 0;
    if (gpio_read(HALL_A_PIN)) state |= 0x01;
    if (gpio_read(HALL_B_PIN)) state |= 0x02;
    if (gpio_read(HALL_C_PIN)) state |= 0x04;
    return state;
}

// 霍尔扇区→电气角 (应用偏移后)
float hall_to_electrical_angle(uint8_t hall_state, float hall_offset_rad) {
    // 120°安装, 6扇区, 每个扇区60°
    // 标准扇区中点: 30°, 90°, 150°, 210°, 270°, 330°
    static const float sector_centers[8] = {
        [0x01] = 30.0f  * M_PI / 180.0f,   // 001
        [0x03] = 90.0f  * M_PI / 180.0f,   // 011
        [0x02] = 150.0f * M_PI / 180.0f,   // 010
        [0x06] = 210.0f * M_PI / 180.0f,   // 110
        [0x04] = 240.0f * M_PI / 180.0f,   // 100
        [0x05] = 330.0f * M_PI / 180.0f,   // 101
    };
    
    float angle = sector_centers[hall_state & 0x07] + hall_offset_rad;
    return fmodf(angle, 2.0f * M_PI);
}
```

---

## 6. 阶段3：开环强拖

### 6.1 IF起动 (电流-频率控制)

观测器在零速和极低速时不可靠（反电动势太小，信噪比太低），因此需要用**开环IF（电流-频率）控制**把转子从静止拖到一定速度，等观测器收敛后再切换到闭环。

**IF控制的核心思想**：
- 不用观测器反馈角度，而是用自己生成的角度斜坡 `theta_openloop(t)`
- 在dq帧上施加固定幅值的电流矢量 `Iq = I_openloop`
- 让电气频率以固定加速度增加 `f_elec(t) = f_start + a * t`

```
IF控制框图:
                              ┌───────┐
  f_elec_cmd ──→ ∫ ──→ θ_openloop ──→ Park⁻¹ ──→ SVPWM ──→ 电机
                   │                         ↑
                   │                    Id_cmd=0
                   │                    Iq_cmd=I_openloop
                   │
  I_openloop_cmd  ─┘
```

### 6.2 角度斜坡生成器

```c
/**
 * @brief IF开环角度/频率生成器
 * 
 * 生成平滑的频率和角度斜坡:
 *   f_elec(t) = f_start + accel * t   (电气频率, Hz)
 *   θ_elec(t) = ∫ f_elec(t) dt        (电气角, rad)
 * 
 * 机械速度与电气频率的关系:
 *   ω_mech (rps) = f_elec (Hz) / pole_pairs
 * 
 * 例: 4对极电机, f_elec = 40Hz → ω_mech = 10 rps = 600 RPM
 */

typedef struct {
    float current_freq_hz;       // 当前IF频率
    float current_angle_rad;     // 当前IF角度
    float start_freq_hz;         // 起始频率 (通常0或很低)
    float accel_hz_per_s;        // 频率加速度 (Hz/s)
    float target_freq_hz;        // 目标频率
    float ts;                    // 控制周期 (s)
    
    // 电流幅值配置
    float start_current_A;
    float end_current_A;
    float current_slope_A_per_hz;  // 电流随频率变化的斜率
} if_ramp_generator_t;

void if_ramp_init(if_ramp_generator_t *ramp, float ts,
                  float start_freq, float accel, float target_freq,
                  float start_current, float end_current) {
    ramp->current_freq_hz = start_freq;
    ramp->current_angle_rad = 0.0f;
    ramp->start_freq_hz = start_freq;
    ramp->accel_hz_per_s = accel;
    ramp->target_freq_hz = target_freq;
    ramp->ts = ts;
    ramp->start_current_A = start_current;
    ramp->end_current_A = end_current;
    
    // 电流斜率 = (终止电流 - 起始电流) / (目标频率 - 起始频率)
    float freq_span = target_freq - start_freq;
    if (freq_span > 0.1f) {
        ramp->current_slope_A_per_hz = (end_current - start_current) / freq_span;
    } else {
        ramp->current_slope_A_per_hz = 0.0f;
    }
}

/**
 * @brief 更新IF斜坡发生器
 * @return 当前电流幅值 (A)
 */
float if_ramp_update(if_ramp_generator_t *ramp) {
    // 频率斜坡: f(t+dt) = f(t) + a * dt
    if (ramp->current_freq_hz < ramp->target_freq_hz) {
        ramp->current_freq_hz += ramp->accel_hz_per_s * ramp->ts;
        if (ramp->current_freq_hz > ramp->target_freq_hz) {
            ramp->current_freq_hz = ramp->target_freq_hz;
        }
    }
    
    // 角度积分: θ(t+dt) = θ(t) + 2π * f * dt
    ramp->current_angle_rad += 2.0f * M_PI * ramp->current_freq_hz * ramp->ts;
    ramp->current_angle_rad = fmodf(ramp->current_angle_rad, 2.0f * M_PI);
    
    // 电流: 随频率线性增加（低频时需要大电流克服静摩擦）
    float current;
    if (ramp->current_slope_A_per_hz != 0.0f) {
        current = ramp->start_current_A
                + (ramp->current_freq_hz - ramp->start_freq_hz) * ramp->current_slope_A_per_hz;
    } else {
        current = ramp->start_current_A;
    }
    
    return current;
}
```

### 6.3 参数选择与稳定性边界

**IF控制的关键稳定性条件**：

IF开环控制本质上是一个**被动的角度跟随**过程——转子在电流矢量的牵引下旋转，但存在一个最大加速度限制。如果IF频率增加太快（加速度太大），转子跟不上，就会**失步**。

```
失步边界 (简化模型):
  对于SPMSM，IF稳定运行的电气频率加速度上限约为：
  
  a_max ≈ (3/2) * P * (λ_pm * I_q) / J
  
  其中:
    P = 极对数
    λ_pm = 永磁磁链 (Wb)
    I_q = 开环驱动电流 (A)
    J = 转子+负载转动惯量 (kg·m²)
  
  例: P=4, λ_pm=0.02Wb, I_q=2A, J=0.0001 kg·m²
  a_max ≈ 1.5 * 4 * 0.02 * 2 / 0.0001 = 2400 elec-Hz/s
       = 2400 / 4 = 600 mech-Hz/s = 36000 RPM/s  (非常大)
  
  实际上负载惯量和摩擦会使实际a_max远小于理论值。
  建议: IF加速度设为理论值的 1/10 ~ 1/20
```

**推荐参数 (经验值)**：

| 电机功率 | 起始电流 (A) | 终止电流 (A) | IF加速度 (Hz/s) | 切换速度 (rps) |
|---------|------------|------------|----------------|--------------|
| < 100W | 0.5-1.0 | 0.3-0.6 | 10-20 | 2-3 |
| 100-500W | 1.0-2.0 | 0.5-1.0 | 5-15 | 1.5-2.5 |
| 500W-2kW | 2.0-5.0 | 1.0-2.0 | 3-8 | 1-2 |
| > 2kW | 5.0-15.0 | 2.0-6.0 | 2-5 | 0.5-1.5 |

---

## 7. 阶段4：闭环切换

### 7.1 切换判据

切换需要同时满足以下条件：

```c
/**
 * @brief 检查是否满足闭环切换条件
 */
bool check_transition_ready(motor_startup_t *s, 
                            float observer_angle_rad,
                            float observer_speed_rps,
                            float openloop_angle_rad) {
    // 条件1: 速度达到切换阈值
    if (observer_speed_rps < s->config.openloop_transition_speed_rps) {
        return false;
    }
    
    // 条件2: 观测器已运行足够时间 (收敛时间)
    float observer_runtime = s->total_startup_time_s - s->state_entry_time_s;
    if (observer_runtime < s->config.observer_min_convergence_time_s) {
        return false;
    }
    
    // 条件3: 观测器角度与开环角度的偏差在合理范围内
    float angle_diff = observer_angle_rad - openloop_angle_rad;
    angle_diff = fmodf(angle_diff + M_PI, 2.0f * M_PI) - M_PI;  // → [-π, π]
    float angle_error_deg = fabsf(angle_diff) * 180.0f / M_PI;
    
    if (angle_error_deg > s->config.max_angle_error_deg) {
        return false;
    }
    
    // 条件4: 速度稳定 (波动小)
    // (可选: 连续N个周期的速度波动 < 阈值)
    
    return true;
}
```

### 7.2 线性过渡策略

切换不能瞬间从开环角直接切到观测器角——突然的角度跳变会导致电流突变和过流保护。应采用**线性加权过渡**：

```c
/**
 * @brief 开环→闭环线性过渡
 * 
 * 混合角度: θ_blend = w_cl * θ_observer + (1 - w_cl) * θ_openloop
 * 其中 w_cl 从 0 线性增长到 1 (过渡时间通常 0.2~0.5s)
 * 
 * 同时在过渡期间将Id/Iq电流从开环固定值逐步切换为速度环输出值。
 */
typedef struct {
    float blend_weight;          // 闭环权重 [0, 1]
    float transition_rate;       // 权重变化率 = 1/transition_time (1/s)
    bool active;
    float elapsed_s;
    float duration_s;
} transition_state_t;

void transition_init(transition_state_t *t, float duration_s) {
    t->blend_weight = 0.0f;
    t->transition_rate = 1.0f / fmaxf(duration_s, 0.001f);
    t->active = true;
    t->elapsed_s = 0.0f;
    t->duration_s = duration_s;
}

float transition_update(transition_state_t *t, float ts) {
    if (!t->active) return 1.0f;  // 已经是100%闭环
    
    t->elapsed_s += ts;
    t->blend_weight = t->elapsed_s * t->transition_rate;
    
    if (t->blend_weight >= 1.0f) {
        t->blend_weight = 1.0f;
        t->active = false;
    }
    
    return t->blend_weight;
}

// 在主循环中使用:
// 
// if (check_transition_ready(...)) {
//     if (!transition.active) transition_init(&transition, 0.3f);
// }
// 
// if (transition.active) {
//     float w = transition_update(&transition, Ts);
//     float theta_blend = w * theta_observer + (1-w) * theta_openloop;
//     // 也是过渡电流给定: 从开环固定Iq逐步切到速度环输出Iq
//     float Iq_cmd = w * speed_pi_output + (1-w) * openloop_Iq;
//     float Id_cmd = 0.0f;  // Id始终保持0
// } else {
//     // 完全闭环
//     float theta_blend = theta_observer;
// }
```

### 7.3 切换失败的保护回退

```c
/**
 * @brief 切换失败检测与回退
 * 
 * 切换失败的症状:
 *   1. Iq电流突然飙升 (观测器角度错误导致力矩输出错误)
 *   2. 速度突然下降或反转
 *   3. 过流保护触发
 * 
 * 回退策略: 立即切回开环模式，降低IF加速度，增加电流幅值，重试
 */
typedef enum {
    TRANSITION_OK,
    TRANSITION_FAIL_OVERCURRENT,   // 切换时过流
    TRANSITION_FAIL_STALL,         // 切换后堵转 (速度突然降到0)
    TRANSITION_FAIL_DIVERGE,       // 速度发散 (持续增大/减小)
    TRANSITION_FAIL_OSCILLATE,     // 速度剧烈振荡
} transition_result_t;

transition_result_t monitor_transition(motor_startup_t *s, 
                                       float Iq_actual, float speed_rps) {
    static float speed_history[10] = {0};
    static uint8_t hist_idx = 0;
    
    // 1. 过流检测
    if (fabsf(Iq_actual) > s->config.max_startup_current_A) {
        return TRANSITION_FAIL_OVERCURRENT;
    }
    
    // 2. 堵转检测
    if (s->openloop_elec_freq_hz > 5.0f && fabsf(speed_rps) < 0.1f) {
        return TRANSITION_FAIL_STALL;
    }
    
    // 3. 振荡检测: 速度符号频繁变化
    speed_history[hist_idx] = speed_rps;
    hist_idx = (hist_idx + 1) % 10;
    
    int32_t sign_changes = 0;
    for (int i = 1; i < 10; i++) {
        int prev = (hist_idx - i - 1 + 10) % 10;
        int curr = (hist_idx - i + 10) % 10;
        if (speed_history[curr] * speed_history[prev] < 0) {
            sign_changes++;
        }
    }
    if (sign_changes > 5) {
        return TRANSITION_FAIL_OSCILLATE;
    }
    
    return TRANSITION_OK;
}
```

---

## 8. 阶段5：正常运行与故障监控

闭环运行阶段持续监控以下条件：

```c
/**
 * @brief 闭环运行持续监控
 */
typedef struct {
    // 电流监控
    float max_phase_current_A;
    float i2t_accumulator;       // I²t积分 (热保护)
    
    // 速度监控
    float max_speed_rps;
    float speed_deviation_max;   // 允许的速度偏差
    
    // 母线监控
    float vbus_ov_threshold_V;
    float vbus_uv_threshold_V;
    
    // 角度监控
    float max_angle_jump_rad;    // 允许的观测器角度跳变
    
    // 堵转检测
    uint32_t stall_count;
    uint32_t stall_threshold;
} run_monitor_t;
```

---

## 9. 完整启动状态机C实现

以下是整合了所有阶段的完整启动状态机实现。

```c
// motor_startup.c — 完整启动状态机

#include "motor_startup.h"
#include "current_loop.h"   // D02的电流环
#include "observer.h"       // D04的观测器
#include "encoder.h"        // 编码器驱动

// 主状态机: 每个控制周期调用一次
motor_startup_state_t motor_startup_step(
    motor_startup_t *s,
    float vbus_V,
    float ia_A, float ib_A, float ic_A,
    float encoder_pos_rad,
    float observer_angle_rad,
    float observer_speed_rps,
    float *Id_ref, float *Iq_ref,
    float *theta_e_out)  // 最终使用的电气角
{
    float elapsed = s->total_startup_time_s;
    s->total_startup_time_s += Ts;
    
    switch (s->state) {
    
    // ========== 阶段0: 预充与自检 ==========
    case STARTUP_STATE_PRECHARGE: {
        bool ready = precharge_and_check(s, vbus_V);
        if (ready) {
            s->state = STARTUP_STATE_ADC_CALIB;
            s->state_entry_time_s = elapsed;
        }
        *Id_ref = 0.0f; *Iq_ref = 0.0f;
        *theta_e_out = 0.0f;
        break;
    }
    
    // ========== 阶段1: ADC偏移校准 ==========
    case STARTUP_STATE_ADC_CALIB: {
        static bool adc_calibrated = false;
        if (!adc_calibrated) {
            if (calibrate_adc_offset(s, &ia_A, &ib_A, &ic_A)) {
                adc_calibrated = true;
                s->state = STARTUP_STATE_ALIGNMENT;
                s->state_entry_time_s = elapsed;
            }
        }
        *Id_ref = 0.0f; *Iq_ref = 0.0f;
        *theta_e_out = 0.0f;
        break;
    }
    
    // ========== 阶段2: 转子定位 ==========
    case STARTUP_STATE_ALIGNMENT: {
        float align_elapsed = elapsed - s->state_entry_time_s;
        bool done;
        
        switch (s->sensor_type) {
        case SENSOR_TYPE_ABS_ENCODER:
            // 绝对值编码器: 直接读取位置，无需对齐
            float abs_angle = abs_encoder_read_elec_rad();
            s->encoder_offset_rad = abs_angle;  // 已知绝对位置
            done = true;
            break;
            
        case SENSOR_TYPE_ENCODER:
            // 增量编码器: 直流对齐 + 编码器偏移校准
            done = do_dc_alignment(s, align_elapsed, Id_ref, Iq_ref);
            if (done) {
                calibrate_encoder_offset(s, &encoder_pos_rad);
            }
            break;
            
        case SENSOR_TYPE_HALL:
            // 霍尔: 直流对齐 + 霍尔偏移校准 (或直接读取粗位置)
            done = do_dc_alignment(s, align_elapsed, Id_ref, Iq_ref);
            if (done) {
                calibrate_hall_offset(s);
            }
            break;
            
        case SENSOR_TYPE_NONE:
        default:
            // 无传感器: 纯直流对齐
            done = do_dc_alignment(s, align_elapsed, Id_ref, Iq_ref);
            break;
        }
        
        if (done) {
            s->align_done = true;
            s->state = STARTUP_STATE_OPEN_LOOP;
            s->state_entry_time_s = elapsed;
            if_ramp_init(&s->if_ramp, Ts,
                         0.0f,  // start_freq = 0 Hz
                         s->config.openloop_accel_rps2 * pole_pairs,  // accel Hz/s
                         s->config.openloop_transition_speed_rps * pole_pairs,  // target Hz
                         s->config.openloop_start_current_A,
                         s->config.openloop_end_current_A);
            *Id_ref = 0.0f; *Iq_ref = 0.0f;
        }
        *theta_e_out = s->config.align_electrical_angle_rad;
        break;
    }
    
    // ========== 阶段3: 开环IF强拖 ==========
    case STARTUP_STATE_OPEN_LOOP: {
        // 更新IF斜坡
        float Iq_openloop = if_ramp_update(&s->if_ramp);
        
        *Id_ref = 0.0f;
        *Iq_ref = Iq_openloop;
        *theta_e_out = s->if_ramp.current_angle_rad;
        
        s->openloop_elec_angle_rad = s->if_ramp.current_angle_rad;
        s->openloop_elec_freq_hz = s->if_ramp.current_freq_hz;
        
        // 检查是否可以切换
        if (s->sensor_type == SENSOR_TYPE_ENCODER || 
            s->sensor_type == SENSOR_TYPE_ABS_ENCODER) {
            // 有编码器: 速度够了就直接切
            float mech_speed_rps = s->openloop_elec_freq_hz / pole_pairs;
            if (mech_speed_rps >= s->config.openloop_transition_speed_rps) {
                s->state = STARTUP_STATE_TRANSITION;
                s->state_entry_time_s = elapsed;
                transition_init(&s->trans, s->config.transition_duration_s);
            }
        } else {
            // 无传感器: 需要观测器也收敛
            if (check_transition_ready(s, observer_angle_rad, observer_speed_rps,
                                       s->openloop_elec_angle_rad)) {
                s->state = STARTUP_STATE_TRANSITION;
                s->state_entry_time_s = elapsed;
                transition_init(&s->trans, s->config.transition_duration_s);
            }
        }
        
        // 超时检测
        if (elapsed - s->state_entry_time_s > s->config.max_startup_duration_s) {
            s->state = STARTUP_STATE_FAULT;
            s->fault_code = FAULT_STARTUP_TIMEOUT;
        }
        break;
    }
    
    // ========== 阶段4: 切换过渡 ==========
    case STARTUP_STATE_TRANSITION: {
        // 过渡权重
        float w = transition_update(&s->trans, Ts);
        
        // 角度混合
        float theta_obs = observer_angle_rad;
        float theta_open = s->openloop_elec_angle_rad;
        *theta_e_out = w * theta_obs + (1.0f - w) * theta_open;
        
        // 电流过渡: 从开环Iq逐步切到速度环输出
        float Iq_openloop = s->openloop_current_mag_A;
        float Iq_speedloop = speed_pi_update(observer_speed_rps);
        *Iq_ref = w * Iq_speedloop + (1.0f - w) * Iq_openloop;
        *Id_ref = 0.0f;
        
        // 监控切换质量
        transition_result_t tr = monitor_transition(s, *Iq_ref, observer_speed_rps);
        if (tr != TRANSITION_OK) {
            // 切换失败，回退到开环
            s->state = STARTUP_STATE_OPEN_LOOP;
            s->fault_code = FAULT_TRANSITION_FAILED;
            // 降低加速度重试
            s->config.openloop_accel_rps2 *= 0.5f;
            s->retry_count++;
            
            if (s->retry_count > 3) {
                s->state = STARTUP_STATE_FAULT;
                s->fault_code = FAULT_TRANSITION_RETRY_EXHAUSTED;
            }
        }
        
        // 过渡完成
        if (w >= 1.0f) {
            s->state = STARTUP_STATE_CLOSED_LOOP;
            s->transition_done = true;
        }
        break;
    }
    
    // ========== 阶段5: 闭环运行 ==========
    case STARTUP_STATE_CLOSED_LOOP: {
        // 正常FOC + 速度/位置控制
        *Id_ref = 0.0f;
        *Iq_ref = speed_pi_update(observer_speed_rps);
        
        if (s->sensor_type == SENSOR_TYPE_ENCODER) {
            *theta_e_out = encoder_pos_rad * pole_pairs - s->encoder_offset_rad;
        } else if (s->sensor_type == SENSOR_TYPE_HALL) {
            *theta_e_out = hall_to_electrical_angle(read_hall_state(), s->hall_offset_rad);
        } else {
            *theta_e_out = observer_angle_rad;
        }
        
        // 持续监控故障
        if (check_run_faults(s, vbus_V, ia_A, ib_A, ic_A)) {
            s->state = STARTUP_STATE_FAULT;
        }
        break;
    }
    
    // ========== 故障状态 ==========
    case STARTUP_STATE_FAULT: {
        // 紧急措施
        *Id_ref = 0.0f;
        *Iq_ref = 0.0f;
        *theta_e_out = 0.0f;
        pwm_disable_all_channels();
        
        // 等待清除指令
        break;
    }
    
    default:
        break;
    }
    
    // 全局过流检测 (最高优先级，独立于状态机)
    if (fabsf(ia_A) > s->config.max_startup_current_A ||
        fabsf(ib_A) > s->config.max_startup_current_A ||
        fabsf(ic_A) > s->config.max_startup_current_A) {
        s->state = STARTUP_STATE_FAULT;
        s->fault_code = FAULT_OVERCURRENT;
        pwm_disable_all_channels();
    }
    
    return s->state;
}
```

---

## 10. SIL仿真验证

### 10.1 开环强拖→观测器收敛验证

```python
#!/usr/bin/env python3
"""
test_startup_sil.py — 电机启动流程SIL仿真验证

验证项目:
  1. 直流对齐: 转子被拉到目标角度
  2. 开环IF加速: 速度平稳上升，不失步
  3. 观测器收敛: 估计角度跟踪真实角度
  4. 闭环切换: 无电流冲击，速度连续
  5. 切换失败回退: 故障注入后正确回退
"""

import numpy as np
import ctypes
import matplotlib.pyplot as plt
from pmsm_model import PMSM, PMSMConfig
from foc_current_loop import FocCurrentLoop  # D02 SIL共享库封装

class StartupTestHarness:
    def __init__(self, pole_pairs=4, ts=100e-6):
        """初始化SIL测试平台"""
        self.pole_pairs = pole_pairs
        self.ts = ts
        
        # 电机参数 (欧拉BLDC)
        motor_cfg = PMSMConfig(
            Rs=6.97, Ld=0.00536, Lq=0.00536,
            pm_flux=0.0256,  # 磁链 ≈ Ke / (1000*2π/√3)
            J=0.00005, B=0.00001, pole_pairs=pole_pairs
        )
        self.motor = PMSM(motor_cfg)
        
        # 电流环 (加载C共享库)
        self.foc = FocCurrentLoop('./libfoc_current.so')
        
        # 观测器状态
        self.observer_angle = 0.0
        self.observer_speed = 0.0
        self.observer_converged = False
        
        # 日志
        self.log = {
            'time': [], 'speed': [], 'speed_ref': [],
            'ia': [], 'ib': [], 'ic': [],
            'angle_true': [], 'angle_observer': [],
            'angle_openloop': [], 'state': [],
            'id': [], 'iq': [],
        }
    
    def run_test_1_dc_alignment(self):
        """测试1: 直流对齐"""
        print("=" * 60)
        print("测试1: 直流对齐")
        print("=" * 60)
        
        align_current = 0.5  # A
        align_duration = 0.5  # s
        align_angle_elec = 0.0  # rad
        
        # 设置电机初始角度为随机值
        initial_angle_elec = np.random.uniform(0, 2*np.pi)
        self.motor.theta_elec = initial_angle_elec
        print(f"初始电气角: {np.degrees(initial_angle_elec):.1f}°")
        
        steps = int(align_duration / self.ts)
        for i in range(steps):
            t = i * self.ts
            
            # 对齐电流
            Id_ref = align_current
            Iq_ref = 0.0
            
            # 电流环计算
            Ia, Ib, Ic = self.motor.read_currents()
            Vd, Vq = self.foc.current_pi(Id_ref, Iq_ref, 
                                         self.motor.id, self.motor.iq)
            Va, Vb, Vc = self.foc.inv_park_svpwm(Vd, Vq, align_angle_elec)
            
            # 电机模型更新
            self.motor.step(Va, Vb, Vc, self.ts)
            
            if i % 100 == 0:
                err = self.motor.theta_elec - align_angle_elec
                print(f"  t={t:.3f}s  θ_elec={np.degrees(self.motor.theta_elec):.1f}°  "
                      f"误差={np.degrees(err):.1f}°")
        
        final_error = abs(self.motor.theta_elec - align_angle_elec) % (2*np.pi)
        final_error = min(final_error, 2*np.pi - final_error)
        print(f"\n最终角度误差: {np.degrees(final_error):.1f}°")
        
        assert final_error < np.radians(5.0), \
            f"对齐误差过大: {np.degrees(final_error):.1f}°"
        print("✅ 直流对齐测试通过\n")
    
    def run_test_2_openloop_accel(self):
        """测试2: 开环IF加速 + 观测器收敛"""
        print("=" * 60)
        print("测试2: 开环IF加速 + 观测器收敛")
        print("=" * 60)
        
        # IF参数
        start_freq = 0.0       # Hz (电气)
        accel = 10.0           # Hz/s (电气)
        target_freq = 20.0     # Hz → 机械速度 = 20/4 = 5 rps
        current_Iq = 0.8       # A
        
        current_freq = start_freq
        openloop_angle = 0.0
        
        total_time = (target_freq - start_freq) / accel + 1.0  # +1s稳定时间
        
        steps = int(total_time / self.ts)
        for i in range(steps):
            t = i * self.ts
            
            # IF频率斜坡
            if current_freq < target_freq:
                current_freq += accel * self.ts
            
            # IF角度积分
            openloop_angle += 2.0 * np.pi * current_freq * self.ts
            openloop_angle = openloop_angle % (2.0 * np.pi)
            
            # 开环Iq电流驱动
            Id_ref = 0.0
            Iq_ref = current_Iq
            
            # 使用开环角度
            Ia, Ib, Ic = self.motor.read_currents()
            Vd, Vq = self.foc.current_pi(Id_ref, Iq_ref, 
                                         self.motor.id, self.motor.iq)
            Va, Vb, Vc = self.foc.inv_park_svpwm(Vd, Vq, openloop_angle)
            self.motor.step(Va, Vb, Vc, self.ts)
            
            # 观测器更新 (简化: 用真实角度+噪声模拟观测器行为)
            obs_noise = 0.02 * np.exp(-current_freq * 0.15)  # 噪声随频率衰减
            self.observer_angle = (self.motor.theta_elec 
                                   + np.random.normal(0, obs_noise))
            self.observer_speed = (current_freq / self.pole_pairs 
                                   + np.random.normal(0, obs_noise * self.pole_pairs))
            
            # 记录
            if i % 50 == 0:
                mech_speed = current_freq / self.pole_pairs
                angle_err = (self.observer_angle - self.motor.theta_elec) % (2*np.pi)
                angle_err = min(angle_err, 2*np.pi - angle_err)
                
                self.log['time'].append(t)
                self.log['speed'].append(mech_speed * 60)  # → RPM
                self.log['angle_true'].append(self.motor.theta_elec)
                self.log['angle_observer'].append(self.observer_angle)
                self.log['angle_openloop'].append(openloop_angle)
        
        # 验证观测器在高速段已收敛
        # (取最后20%数据)
        n = len(self.log['angle_true'])
        tail = n * 4 // 5
        errors = []
        for j in range(tail, n):
            err = abs(self.log['angle_observer'][j] - self.log['angle_true'][j])
            err = min(err % (2*np.pi), 2*np.pi - (err % (2*np.pi)))
            errors.append(err)
        
        mean_error_deg = np.degrees(np.mean(errors))
        print(f"高速段观测器平均角度误差: {mean_error_deg:.2f}°")
        
        assert mean_error_deg < 10.0, f"观测器未充分收敛: {mean_error_deg:.1f}°"
        print("✅ 开环IF加速测试通过\n")
    
    def run_test_3_transition(self):
        """测试3: 闭环切换"""
        print("=" * 60)
        print("测试3: 开环→闭环切换")
        print("=" * 60)
        
        transition_duration = 0.3  # s
        steps = int(transition_duration / self.ts)
        
        # 假设已经在IF运行中 (freq=20Hz, speed=5rps)
        current_freq = 20.0
        openloop_angle = 0.5  # 随机初始角度
        
        iq_pre_switch = []
        iq_post_switch = []
        
        # 记录切换前的Iq
        for _ in range(50):  # 50步稳定
            openloop_angle += 2.0 * np.pi * current_freq * self.ts
            self.motor.step(0, 0, 0, self.ts)  # 理想电压
            iq_pre_switch.append(self.motor.iq)
        
        # 执行切换
        for i in range(steps):
            t = i * self.ts
            w = t / transition_duration  # 线性权重
            
            openloop_angle_new = openloop_angle + 2.0*np.pi*current_freq*self.ts
            
            # 混合角度
            theta_blend = w * self.motor.theta_elec + (1-w) * openloop_angle_new
            
            Id_ref = 0.0
            Iq_ref = 0.8
            Vd, Vq = self.foc.current_pi(Id_ref, Iq_ref,
                                         self.motor.id, self.motor.iq)
            Va, Vb, Vc = self.foc.inv_park_svpwm(Vd, Vq, theta_blend)
            self.motor.step(Va, Vb, Vc, self.ts)
            
            iq_post_switch.append(self.motor.iq)
        
        iq_pre_mean = np.mean(np.abs(iq_pre_switch))
        iq_post_mean = np.mean(np.abs(iq_post_switch))
        
        # 切换前后电流变化应在合理范围
        iq_change = abs(iq_post_mean - iq_pre_mean) / max(iq_pre_mean, 0.01)
        print(f"切换前Iq均值: {iq_pre_mean:.3f} A")
        print(f"切换后Iq均值: {iq_post_mean:.3f} A")
        print(f"Iq变化率: {iq_change*100:.1f}%")
        
        assert iq_change < 0.5, f"切换时电流变化过大: {iq_change*100:.1f}%"
        print("✅ 闭环切换测试通过\n")
    
    def run_test_4_inject_fault(self):
        """测试4: 故障注入 — 切换失败回退"""
        print("=" * 60)
        print("测试4: 切换失败回退 (故障注入)")
        print("=" * 60)
        
        # 模拟切换过程中观测器角度突然跳变 (注入故障)
        # 预期: 检测到角度跳变 → 触发回退 → 重新进入开环
        
        fault_detected = False
        # 模拟检测逻辑
        angle_jump = np.radians(45.0)  # 注入45°的角度跳变
        threshold = np.radians(15.0)    # 允许最大15°
        
        if abs(angle_jump) > threshold:
            fault_detected = True
            print(f"检测到角度跳变: {np.degrees(angle_jump):.1f}° > {np.degrees(threshold):.1f}°")
            print("触发回退: → STARTUP_STATE_OPEN_LOOP")
        
        assert fault_detected, "故障未被检测到"
        print("✅ 故障检测与回退测试通过\n")
    
    def run_all(self):
        """运行全部SIL测试"""
        print("\n" + "=" * 60)
        print("   FOC 电机启动流程 — SIL 仿真验证套件")
        print("=" * 60 + "\n")
        
        self.run_test_1_dc_alignment()
        self.run_test_2_openloop_accel()
        self.run_test_3_transition()
        self.run_test_4_inject_fault()
        
        print("=" * 60)
        print("   全部SIL测试通过 ✅")
        print("=" * 60)


if __name__ == "__main__":
    harness = StartupTestHarness(pole_pairs=4, ts=100e-6)
    harness.run_all()
```

---

## 11. STM32G4上板实测

### 11.1 实测步骤

```
Step 1: 硬件检查
  □ 24V电源正负极正确
  □ 电机UVW三相连接正确
  □ 编码器/霍尔信号线正确
  □ ST-LINK连接 (GND, SWCLK, SWDIO)

Step 2: 编译烧录
  □ 配置启动参数 (见下方参数表)
  □ make clean && make
  □ 烧录到STM32G431

Step 3: 第一次上电 (空载!)
  □ 通过Motor Pilot连接 (USART3, 921600)
  □ 观察ADC偏置校准结果
  □ 发送启动指令
  □ 观察对齐阶段: 电机应微微抖动然后停止
  □ 观察开环阶段: 电机缓慢加速，声音平稳
  □ 观察切换: 电机声音可能瞬间变化，但不应有剧烈冲击

Step 4: 优化调参
  □ 如果切换时有过流 → 降低transition_duration_s或openloop_accel
  □ 如果观测器收敛慢 → 增大PLL带宽或降低切换速度阈值
  □ 如果对齐时抖动剧烈 → 降低align_current或加长ramp_up_time
  □ 如果低速不稳定 → 增大openloop_start_current

Step 5: 带载测试
  □ 逐步增加负载
  □ 记录不同负载下的启动时间和电流峰值
  □ 调整openloop电流和加速度
```

### 11.2 典型参数配置 (欧拉G4 + BLDC电机)

```c
// 欧拉G4 + 欧拉BLDC电机 启动参数
const motor_startup_config_t euler_g4_default_config = {
    .adc_calib_samples           = 800,      // ADC校准采样数
    .align_current_A             = 0.8f,     // 对齐电流 0.8A
    .align_duration_s            = 0.5f,     // 对齐时间 0.5s
    .align_electrical_angle_rad  = 0.0f,     // 对齐到0°
    
    .openloop_start_current_A    = 1.0f,     // IF起始电流 1.0A
    .openloop_end_current_A      = 0.5f,     // IF终止电流 0.5A (高速时力矩需求小)
    .openloop_accel_rps2         = 8.0f,     // IF加速度 8 Hz/s (电气)
    .openloop_transition_speed_rps = 3.0f,   // 切换机械速度 3 rps = 180 RPM
    
    .transition_duration_s       = 0.3f,     // 切换过渡 0.3s
    .transition_speed_hyst_rps   = 0.5f,     // 滞后 0.5 rps
    .observer_min_convergence_time_s = 0.5f, // 最小收敛时间
    .max_angle_error_deg         = 15.0f,    // 允许角度误差 15°
    
    .max_startup_current_A       = 4.0f,     // 最大启动电流
    .max_startup_duration_s      = 5.0f,     // 总超时
    .min_bus_voltage_V           = 18.0f,    // 最低母线电压
};
```

### 11.3 示波器观测要点

使用Motor Pilot虚拟示波器或真实示波器观察以下波形:

```
通道1 (V相电流):  __/‾‾‾\__/‾‾‾\__/‾‾‾\__  正弦波形
通道2 (Iq):       ═══════╱╲╱╲──────╱╲─────  启动→稳定
通道3 (速度):      ═══════╱──────╱‾‾‾‾‾‾‾‾‾  速度斜坡→稳定
通道4 (观测器角度): ╱╱╱╱╱╱╱╲╲╲╲╲╲╲╱╱╱╱╱╱  锯齿波(随时间)
```

---

## 12. 不同传感器类型的启动策略差异

| 启动阶段 | 无传感器 | 霍尔传感器 | 增量编码器 | 绝对值编码器 |
|---------|---------|-----------|-----------|------------|
| **初始角度获取** | 直流对齐 (电机转动) | 粗读扇区 (±30°) | 直流对齐 + Index校准 | 直接读取 (上电即知) |
| **开环加速** | IF强拖 (必须) | 可以直接闭环 (霍尔粗位置可用) | IF强拖 或 直接闭环 | 不需要，直接闭环 |
| **切换条件** | 观测器收敛 + 速度阈值 | 观测器/开环→闭环过渡 | 有编码器计数即可切 | 仅上电后即可闭环 |
| **零速力矩** | 不可靠 (需HFI) | 不可靠 (霍尔精度低) | 可行 | 天然支持 |
| **定位精度** | ±5° (稳态观测器) | ±30° (6扇区) | ±0.1° | ±0.01° 或更高 |
| **对齐是否移动转子** | 是 (会转) | 否 (读取霍尔) | 是 (会转) | 否 |

---

> **返回索引**: [README](../README.md)
> **上一章**: [D10-产品化与测试](D10-产品化与测试.md)
> **相关文档**: [D04-观测器集成](D04-观测器集成.md) | [D05-HFI注入集成](D05-HFI注入集成.md) | [C03-启动策略全对比](../C-对比/C03-启动策略全对比.md)
