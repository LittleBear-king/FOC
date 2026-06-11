# D-S7 — 双电机同步控制

> **目标**：基于D02/D03的电流环和级联控制器API，实现STM32G4 HRTIM驱动的双电机FOC控制——包括HRTIM六通道PWM映射、双ADC分时采样、双轴控制时序和同步插补。
> **前置条件**：已完成 [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)、[D03-速度位置环搭建](D03-速度位置环搭建.md)、[D-S3-电流采样驱动搭建](D-S3-电流采样驱动搭建.md)，手头有可用的 `CurrentLoop_t`、`CascadeController_t` 和HRTIM/ADC双电机配置。
> **参考源码**：ODrive `Firmware/MotorControl/odrive_main.h` (双轴ODrive结构); VESC `mc_interface.c` (多电机管理)
> **目标平台**：STM32G473CET6 (LQFP48, flatmcu方案) / STM32G474VET6 (LQFP100)
> **交付物**：`dual_axis.h` / `dual_axis.c` (双轴调度器), HRTIM双电机配置代码, Python SIL双轴仿真
> **预计耗时**：3～5天
> **代码行数参考**：~1200行C代码 + ~600行Python测试

---

## 目录

1. [双电机FOC的硬件约束](#1-双电机foc的硬件约束)
2. [HRTIM六通道PWM映射](#2-hrtim六通道pwm映射)
3. [双ADC分时采样时序](#3-双adc分时采样时序)
4. [双轴控制调度器设计](#4-双轴控制调度器设计)
5. [双轴同步插补](#5-双轴同步插补)
6. [共用母线能量管理](#6-共用母线能量管理)
7. [完整双轴初始化代码](#7-完整双轴初始化代码)
8. [SIL双轴联合仿真](#8-sil双轴联合仿真)

---

## 1. 双电机FOC的硬件约束

### 1.1 为什么要双轴一体控制

机器人关节典型应用：一个关节有两个电机（差动驱动或双编码器冗余），两轴必须共享同一个控制周期和时钟基准。硬件上需要从一个MCU同时驱动2台PMSM。

### 1.2 flatmcu方案 (STM32G473 LQFP48) 引脚约束

> 48脚封装驱动双电机是flatmcu的核心设计挑战——每个电机需要6路PWM + 3路电流ADC = 共计12路PWM + 6路ADC + 2路编码器SPI。

| 功能 | 电机0 (AXIS0) | 电机1 (AXIS1) | 备注 |
|------|-------------|-------------|------|
| PWM A(H) | PA8 (HRTIM_TA1) | PA10 (HRTIM_TC1) | HRTIM Timer A/C |
| PWM A(L) | PA9 (HRTIM_TA2) | PA11 (HRTIM_TC2) | 互补输出+死区 |
| PWM B(H) | PB12 (HRTIM_TB1) | PD10 (HRTIM_TD1) | HRTIM Timer B/D |
| PWM B(L) | PB13 (HRTIM_TB2) | PD11 (HRTIM_TD2) | 互补输出+死区 |
| PWM C(H) | PB14 (HRTIM_TE1) | PD12 (HRTIM_TF1) | HRTIM Timer E/F |
| PWM C(L) | PB15 (HRTIM_TE2) | PD13 (HRTIM_TF2) | 互补输出+死区 |
| 电流 Ia | PA0 (ADC1_IN1) | PC0 (ADC1_IN10) | OPAMP1/4 |
| 电流 Ib | PA1 (ADC1_IN2) | PC1 (ADC2_IN11) | OPAMP2/5 |
| 电流 Ic | PA2 (ADC2_IN3) | PC2 (ADC2_IN12) | OPAMP3/6 |
| Vbus | PA4 (ADC1_IN4) | — | 双轴共用 |
| 编码器SPI | PA5/PA6/PA7 (SPI1) | PB3/PB4/PB5 (SPI3) | BiSS-C/SSI |
| 刹车输入 | PB0 (COMP1) | PB2 (COMP3) | 硬件比较器直连HRTIM EEV |

### 1.3 控制周期约束

双电机FOC在20kHz PWM下每轴只有25μs计算时间（50μs周期的一半给另一轴）。ST实测 `CurrentLoop_Step()` 在STM32G4 @170MHz下约4.8μs（含Clarke/Park/PI/SVPWM），两轴合计9.6μs，相当充裕。

```
50μs PWM周期
│←─── Axis0 计算 ───→│←─── Axis1 计算 ───→│←── 通信 ──→│
│    ~5μs             │    ~5μs             │   余量     │
0                     25μs                  50μs
```

---

## 2. HRTIM六通道PWM映射

### 2.1 直接使用D02 CurrentLoop_t的占空比输出

D02的 `CurrentLoop_Step()` 输出三个占空比 `duty_a, duty_b, duty_c` (0~1)。双轴场景下，只需把两组占空比分别写到HRTIM的六个Timer比较寄存器。

```c
// dual_axis.h — 双轴控制调度器
#ifndef DUAL_AXIS_H
#define DUAL_AXIS_H

#include "current_loop.h"       // D02: CurrentLoop_t, MotorParams_t, CurrentLoop_Step()
#include "cascade_controller.h" // D03: CascadeController_t

#include <stdint.h>
#include <stdbool.h>

#define DUAL_AXIS_MAX_MOTORS 2

typedef enum {
    AXIS_0 = 0,
    AXIS_1 = 1,
} AxisID_t;

/*
 * DualAxis_Config — 双轴硬件映射配置
 *
 * 每个轴指定自己的HRTIM Timer、ADC实例、编码器SPI句柄。
 * 这是双轴代码与D02/D03单轴代码之间的桥梁——单轴的
 * CurrentLoop_Step() 不关心自己属于哪个轴，DualAxis层负责
 * 把输出占空比路由到正确的HRTIM寄存器。
 */
typedef struct {
    /* HRTIM映射 */
    HRTIM_HandleTypeDef  *hhrtim;          // 共用HRTIM实例

    /* 哪个HRTIM Timer驱动这个轴的三相 */
    /* Timer A+B+E → Motor0; Timer C+D+F → Motor1 (flatmcu映射) */
    uint32_t              timer_a;         // HRTIM_TIMERID_TIMER_A (Motor0) or _C (Motor1)
    uint32_t              timer_b;         // HRTIM_TIMERID_TIMER_B or _D
    uint32_t              timer_c;         // HRTIM_TIMERID_TIMER_E or _F

    /* ADC句柄 */
    ADC_HandleTypeDef    *hadc_current;    // 电流采样的ADC (如ADC1)
    ADC_HandleTypeDef    *hadc_aux;        // 辅助ADC (如ADC2, 双ADC同步模式)

    /* 编码器SPI */
    SPI_HandleTypeDef    *hspi_encoder;

    /* 控制参数 */
    float                 current_meas_hz; // 电流采样频率 (如8000Hz)
} AxisHWConfig_t;

/*
 * AxisRuntime — 单个轴的运行时状态
 *
 * 持有D02/D03的现有结构体实例，加上轴特定的运行时数据。
 * 注意: CurrentLoop_t 和 CascadeController_t 的API完全不修改，
 *        双轴代码只负责"创建两份实例 + 正确路由硬件"。
 */
typedef struct {
    AxisID_t         id;

    /* ── D02/D03 现有结构体实例 ── */
    MotorParams_t    motor_params;         // 电机参数 (每轴独立)
    CurrentLoop_t    current_loop;         // 电流环状态 (D02)
    CascadeController_t cascade_ctrl;      // 级联控制器 (D03)

    /* ── 硬件映射 ── */
    const AxisHWConfig_t *hw;

    /* ── 测量值 (由ADC ISR填充) ── */
    float Ia_raw;                          // 三相电流原始值 [A]
    float Ib_raw;
    float Ic_raw;

    /* ── 编码器估计 (由编码器模块填充) ── */
    float theta_elec;                      // 电角度 [rad]
    float omega_elec;                      // 电角速度 [rad/s]
    float pos_estimate;                    // 机械位置 [turn]
    float vel_estimate;                    // 机械速度 [turn/s]

    /* ── 命令引用 (由通信任务写入, 控制ISR读取) ── */
    float cmd_pos;                         // 位置命令 [turn]
    float cmd_vel;                         // 速度命令 [turn/s]
    float cmd_torque;                      // 力矩命令 [Nm]
    bool  cmd_updated;
    uint8_t control_mode;                  // 0=力矩, 1=速度, 2=位置

    /* ── 故障标志 ── */
    bool  fault_active;
    uint32_t fault_code;

} AxisRuntime_t;

/*
 * DualAxis — 双轴系统顶层
 */
typedef struct {
    AxisRuntime_t    axis[DUAL_AXIS_MAX_MOTORS];
    uint8_t          active_axes;          // 实际使用的轴数 (1 or 2)
    float            Vbus;                 // 共用母线电压

    /* 同步控制 */
    bool             sync_enabled;         // 使能双轴同步插补
    float            sync_ratio;           // 轴1:轴0速度比 (如 -1 表示镜像)
} DualAxis_t;
```

### 2.2 占空比写HRTIM — 从D02输出到硬件寄存器

```c
// dual_axis.c — 双轴控制实现
#include "dual_axis.h"
#include <string.h>

/*
 * dual_axis_init — 初始化双轴系统
 *
 * 为每个轴创建独立的 MotorParams_t 和 CurrentLoop_t 实例，
 * 调用D02的 CurrentLoop_Init()。
 */
void dual_axis_init(DualAxis_t *da,
                    const MotorParams_t *params_axis0,
                    const MotorParams_t *params_axis1,
                    const AxisHWConfig_t *hw0,
                    const AxisHWConfig_t *hw1)
{
    memset(da, 0, sizeof(DualAxis_t));
    da->active_axes = 2;

    /* ── Axis 0 ── */
    da->axis[0].id = AXIS_0;
    da->axis[0].motor_params = *params_axis0;
    da->axis[0].hw = hw0;
    CurrentLoop_Init(&da->axis[0].current_loop, &da->axis[0].motor_params);

    /* ── Axis 1 ── */
    da->axis[1].id = AXIS_1;
    da->axis[1].motor_params = *params_axis1;
    da->axis[1].hw = hw1;
    CurrentLoop_Init(&da->axis[1].current_loop, &da->axis[1].motor_params);
}

/*
 * dual_axis_set_current_gains — 设置电流环PI增益 (透传到D02 API)
 */
void dual_axis_set_current_gains(DualAxis_t *da, AxisID_t id,
                                 float Kp_d, float Ki_d,
                                 float Kp_q, float Ki_q)
{
    CurrentLoop_SetGains(&da->axis[id].current_loop, Kp_d, Ki_d, Kp_q, Ki_q);
}

/*
 * axis_control_step — 单个轴的控制计算
 *
 * 这是双轴调度器的核心——每个控制周期对指定轴调用一次。
 * 内部调用D02的 CurrentLoop_Step() 和D03的控制逻辑。
 *
 * 返回: 三相占空比 duty_a/b/c (0~1)
 */
static void axis_control_step(AxisRuntime_t *axis, float Vbus,
                              float *duty_a, float *duty_b, float *duty_c)
{
    /* Step 1: 更新母线电压 (每轴独立) */
    axis->motor_params.Vbus = Vbus;

    /* Step 2: 根据控制模式确定Id_ref, Iq_ref */
    float Id_ref = 0.0f;
    float Iq_ref = 0.0f;

    if (axis->control_mode == 0) {
        /* 力矩模式: Iq_ref = cmd_torque / (1.5 * pole_pairs * psi_f) */
        float Kt = 1.5f * axis->motor_params.pole_pairs * axis->motor_params.psi_f;
        Iq_ref = (Kt > 1e-12f) ? axis->cmd_torque / Kt : 0.0f;
    }

    /* Step 3: 调用D02的电流环 (单轴、标准API) */
    CurrentLoop_Step(&axis->current_loop,
                     Id_ref, Iq_ref,
                     axis->Ia_raw, axis->Ib_raw,
                     axis->theta_elec, axis->omega_elec,
                     duty_a, duty_b, duty_c);
}

/*
 * dual_axis_control_isr — 双轴控制ISR (在HRTIM ADC中断上下文中调用)
 *
 * 这是实际ISR中调用的入口。每50μs调用一次 (20kHz)，交替处理两个轴。
 *
 * 时序:
 *   T=0μs:    ADC注入组触发 → 双轴三相电流同步采样
 *   T=1μs:    ADC EOC中断 → 读取Axis0结果
 *   T=1.5μs:  调用 axis_control_step(Axis0) → 计算占空比
 *   T=7μs:    写Axis0占空比到 HRTIM CMP寄存器
 *   T=10μs:   读取Axis1结果 (如果是双ADC同步模式则已在T=1μs时完成)
 *   T=10.5μs: 调用 axis_control_step(Axis1)
 *   T=16μs:   写Axis1占空比到 HRTIM CMP寄存器
 *   T=16.5μs: 返回
 *
 * 总ISR耗时: ~17μs，占50μs控制周期的34%，余量充足。
 */
void dual_axis_control_isr(DualAxis_t *da)
{
    float duty_a, duty_b, duty_c;

    /* ── Axis 0 ── */
    axis_control_step(&da->axis[0], da->Vbus, &duty_a, &duty_b, &duty_c);
    /* 写入HRTIM Timer A, B, E的比较寄存器 */
    __HAL_HRTIM_SETCOMPARE(da->axis[0].hw->hhrtim,
                           da->axis[0].hw->timer_a, HRTIM_COMPAREUNIT_2,  // CMP2 = duty (RST点)
                           (uint16_t)(duty_a * 8500.0f));  // 20kHz @170MHz → 8500 ticks
    __HAL_HRTIM_SETCOMPARE(da->axis[0].hw->hhrtim,
                           da->axis[0].hw->timer_b, HRTIM_COMPAREUNIT_2,
                           (uint16_t)(duty_b * 8500.0f));
    __HAL_HRTIM_SETCOMPARE(da->axis[0].hw->hhrtim,
                           da->axis[0].hw->timer_c, HRTIM_COMPAREUNIT_2,
                           (uint16_t)(duty_c * 8500.0f));

    /* ── Axis 1 ── */
    axis_control_step(&da->axis[1], da->Vbus, &duty_a, &duty_b, &duty_c);
    __HAL_HRTIM_SETCOMPARE(da->axis[1].hw->hhrtim,
                           da->axis[1].hw->timer_a, HRTIM_COMPAREUNIT_2,
                           (uint16_t)(duty_a * 8500.0f));
    __HAL_HRTIM_SETCOMPARE(da->axis[1].hw->hhrtim,
                           da->axis[1].hw->timer_b, HRTIM_COMPAREUNIT_2,
                           (uint16_t)(duty_b * 8500.0f));
    __HAL_HRTIM_SETCOMPARE(da->axis[1].hw->hhrtim,
                           da->axis[1].hw->timer_c, HRTIM_COMPAREUNIT_2,
                           (uint16_t)(duty_c * 8500.0f));
}
```

---

## 3. 双ADC分时采样时序

### 3.1 HRTIM双触发配置

双电机需要在PWM谷底同时采样2×3=6路电流。flatmcu方案使用HRTIM Timer D CMP4触发ADC1注入组（采样Axis0三相），同时ADC1 Master模式触发ADC2注入组（采样Axis1三相）。

```c
/*
 * dual_adc_init — 双ADC同步注入采样配置
 *
 * 配置目标:
 *   ADC1 (Master): 注入组3通道, Ia0/Ib0/Ic0, 由HRTIM Timer D CMP4触发
 *   ADC2 (Slave):  注入组3通道, Ia1/Ib1/Ic1, 由ADC1的注入转换结束触发 (JSQRx)
 *
 * 注意: 这是对D-S3单ADC配置的双轴扩展。
 *        不去重复D-S3的完整ADC配置代码，这里只给出双轴差异部分。
 */
void dual_adc_init(ADC_HandleTypeDef *hadc1, ADC_HandleTypeDef *hadc2)
{
    ADC_MultiModeTypeDef multimode = {0};

    /* ── 双ADC同步模式: 注入组同时触发 ── */
    /* ADC1 Master, ADC2 Slave: 规则组同时转换 + 注入组同时转换 */
    multimode.Mode = ADC_DUALMODE_REGSIMULT_INJECSIMULT;
    /* 双ADC数据打包: 32-bit格式, ADC1[15:0] | ADC2[15:0] */
    multimode.DualModeData = ADC_DUALMODEDATAFORMAT_32_10_BITS;
    /* 两ADC的注入组均被外部触发 */
    multimode.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_1CYCLE;
    HAL_ADCEx_MultiModeConfigChannel(hadc1, &multimode);

    /* ── ADC1注入组: Axis0 Ia(IN1), Ib(IN2), Ic(IN3) ── */
    /* ── ADC2注入组: Axis1 Ia(IN10), Ib(IN11), Ic(IN12) ── */
    /* (参考D-S3的完整注入组配置, 此处省略重复的通道配置代码) */
}
```

### 3.2 ADC EOC中断中读取双轴电流

```c
/*
 * dual_adc_eoc_isr — ADC注入转换完成中断
 *
 * 在HRTIM CMP4触发后~1μs进入。ADC1注入组的3个通道已完成，
 * ADC2因同步模式也同时完成。一次性读取所有6路电流。
 */
void dual_adc_eoc_isr(DualAxis_t *da,
                      ADC_HandleTypeDef *hadc1, ADC_HandleTypeDef *hadc2)
{
    /* ── 读取Axis0三相ADC原始值 ── */
    uint16_t adc0_ia = HAL_ADCEx_InjectedGetValue(hadc1, ADC_INJECTED_RANK_1);
    uint16_t adc0_ib = HAL_ADCEx_InjectedGetValue(hadc1, ADC_INJECTED_RANK_2);
    uint16_t adc0_ic = HAL_ADCEx_InjectedGetValue(hadc1, ADC_INJECTED_RANK_3);

    /* ── 读取Axis1三相ADC原始值 ── */
    uint16_t adc1_ia = HAL_ADCEx_InjectedGetValue(hadc2, ADC_INJECTED_RANK_1);
    uint16_t adc1_ib = HAL_ADCEx_InjectedGetValue(hadc2, ADC_INJECTED_RANK_2);
    uint16_t adc1_ic = HAL_ADCEx_InjectedGetValue(hadc2, ADC_INJECTED_RANK_3);

    /* ── 转换为实际电流值 (参见D-S3第4节) ── */
    /* 公式: I_phase = (ADC_raw - offset) * (Vref / 4095) / (R_shunt * OPAMP_gain) */
    da->axis[0].Ia_raw = adc_to_amps(adc0_ia, da->axis[0].motor_params);
    da->axis[0].Ib_raw = adc_to_amps(adc0_ib, da->axis[0].motor_params);
    da->axis[0].Ic_raw = adc_to_amps(adc0_ic, da->axis[0].motor_params);

    da->axis[1].Ia_raw = adc_to_amps(adc1_ia, da->axis[1].motor_params);
    da->axis[1].Ib_raw = adc_to_amps(adc1_ib, da->axis[1].motor_params);
    da->axis[1].Ic_raw = adc_to_amps(adc1_ic, da->axis[1].motor_params);
}
```

---

## 4. 双轴控制调度器设计

### 4.1 控制ISR的真实入口

实际部署时，双轴控制ISR有两个时序选择：

**方案A (交替计算)**：每个PWM周期只计算一个轴，两轴交替。适合计算量大的场景。

**方案B (同周期计算)**：每个PWM周期同时计算两轴。要求双ADC同步完成。本文采用方案B。

```c
/*
 * HAL_ADCEx_InjectedConvCpltCallback — 注入组转换完成回调
 *
 * 这是双轴FOC控制ISR的真实入口点。
 * 由ADC注入组转换完成中断触发 (HRTIM CMP4 → ADC触发 → 转换完成 → 此回调)。
 *
 * 中断优先级: NVIC Priority 1 (仅次于硬件故障刹车 Priority 0)
 * 执行时间: <20μs (含双轴 CurrentLoop_Step)
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    /* 只处理ADC1的回调 (因为是Master) */
    if (hadc->Instance != ADC1)
        return;

    extern DualAxis_t g_dual_axis;
    extern ADC_HandleTypeDef hadc2;

    /* Step 1: 读取双轴ADC (已在dual_adc_eoc_isr中实现) */
    dual_adc_eoc_isr(&g_dual_axis, hadc, &hadc2);

    /* Step 2: 双轴电流环计算 + 写HRTIM比较寄存器 */
    dual_axis_control_isr(&g_dual_axis);
}
```

### 4.2 上板验证检查点

| 检查项 | 方法 | 验收标准 |
|--------|------|---------|
| HRTIM六通道均有输出 | 示波器逐个测TA1/TA2/TB1/TB2... | 每个通道有50%占空比方波 (初始化默认) |
| 死区时间正确 | 测TA1上升沿和TA2下降沿间距 | 300ns ± 20ns |
| ADC注入组触发 | GPIO toggle在ISR入口 → 示波器测 | 频率=20kHz, 脉冲宽度<20μs |
| 双轴占空比独立 | Axis0给30%, Axis1给70% → 示波器比较 | 两轴不同占空比证明路由正确 |
| COMP硬件刹车 | 短路刹车引脚到GND → 测PWM输出 | PWM立即全部低电平, 延迟<100ns |

---

## 5. 双轴同步插补

### 5.1 位置同步

当两轴需要协调运动（如SCARA机器人臂），需要位置同步。最简单有效的方法：在同一ISR中为两轴计算相同的轨迹参考。

```c
/*
 * dual_axis_sync_step — 双轴同步轨迹步进
 *
 * 在同一ISR中为两轴计算位置参考，使用同一个时间基准。
 * Axis1的位置参考 = Axis0位置参考 × sync_ratio。
 *
 * 例如 sync_ratio = -1.0: Axis1镜像跟随Axis0
 *       sync_ratio =  2.0: Axis1两倍速
 */
void dual_axis_sync_step(DualAxis_t *da, float pos_cmd0, float traj_time)
{
    /* ── Axis0轨迹计算 ── */
    /* (简化: 使用梯形轨迹规划器, D03第5节) */
    float pos0, vel0;
    trap_traj_step(&da->axis[0], pos_cmd0, &pos0, &vel0);
    da->axis[0].cascade_ctrl.input_pos  = pos0;
    da->axis[0].cascade_ctrl.input_vel  = vel0;
    da->axis[0].cascade_ctrl.input_pos_updated = true;
    da->axis[0].control_mode = 2;  // 位置模式

    /* ── Axis1轨迹: 与Axis0使用同一个时间基准 ── */
    da->axis[1].cascade_ctrl.input_pos  = pos0 * da->sync_ratio;
    da->axis[1].cascade_ctrl.input_vel  = vel0 * da->sync_ratio;
    da->axis[1].cascade_ctrl.input_pos_updated = true;
    da->axis[1].control_mode = 2;
}
```

---

## 6. 共用母线能量管理

### 6.1 回馈制动与母线电压监控

双轴共用DC-Link时，一台电机减速回馈的能量可能被另一台电机消耗。如果回馈功率超过消耗功率，母线电压泵升。需要监控Vbus并在过压时开启制动电阻或限制回馈电流。

```c
/*
 * dual_axis_bus_management — 母线管理 (在控制ISR末尾调用)
 *
 * 如果Vbus超过阈值，限制两轴的q轴电流参考（禁止回馈）。
 */
void dual_axis_bus_management(DualAxis_t *da)
{
    const float VBUS_OV_WARN   = 55.0f;  // 48V系统过压警告
    const float VBUS_OV_FAULT  = 60.0f;  // 48V系统过压故障

    if (da->Vbus > VBUS_OV_FAULT) {
        /* 硬件故障: 立即禁用两轴PWM输出 */
        /* (通过HRTIM Burst模式或直接关断输出) */
        da->axis[0].fault_active = true;
        da->axis[0].fault_code |= 0x0001;  // VBUS_OV
        da->axis[1].fault_active = true;
        da->axis[1].fault_code |= 0x0001;
        return;
    }

    if (da->Vbus > VBUS_OV_WARN) {
        /* 软限制: 不允许两轴q轴电流为负 (禁止回馈) */
        /* 在 axis_control_step 的 Iq_ref 计算中加入限制 */
    }
}
```

---

## 7. 完整双轴初始化代码

```c
// main.c — 双轴FOC初始化 (完整)
#include "dual_axis.h"
#include "current_loop.h"
#include "cascade_controller.h"

DualAxis_t g_dual_axis;

int main(void)
{
    HAL_Init();
    SystemClock_Config();  // 170MHz, PLL sourced

    /* ── Step 1: HRTIM初始化 (6 Timer, 12输出) ── */
    MX_HRTIM1_Init();  // 参见D09第3节, 使用Timer A/B/C/D/E/F全部6个

    /* ── Step 2: 双ADC初始化 ── */
    MX_ADC1_Init();     // Master, 注入组3通道 (Axis0)
    MX_ADC2_Init();     // Slave,  注入组3通道 (Axis1)
    dual_adc_init(&hadc1, &hadc2);

    /* ── Step 3: 硬件映射配置 ── */
    AxisHWConfig_t hw0 = {
        .hhrtim        = &hhrtim1,
        .timer_a       = HRTIM_TIMERID_TIMER_A,
        .timer_b       = HRTIM_TIMERID_TIMER_B,
        .timer_c       = HRTIM_TIMERID_TIMER_E,
        .hadc_current  = &hadc1,
        .hadc_aux      = &hadc2,
        .hspi_encoder  = &hspi1,
        .current_meas_hz = 20000.0f,
    };
    AxisHWConfig_t hw1 = {
        .hhrtim        = &hhrtim1,
        .timer_a       = HRTIM_TIMERID_TIMER_C,
        .timer_b       = HRTIM_TIMERID_TIMER_D,
        .timer_c       = HRTIM_TIMERID_TIMER_F,
        .hadc_current  = &hadc2,
        .hadc_aux      = &hadc1,
        .hspi_encoder  = &hspi3,
        .current_meas_hz = 20000.0f,
    };

    /* ── Step 4: 电机参数 (示例: 两台T-Motor AK80-6) ── */
    MotorParams_t params0 = {
        .Rs = 0.25f, .Ld = 0.00018f, .Lq = 0.00018f,
        .psi_f = 0.008f, .pole_pairs = 21.0f,
        .Vbus = 48.0f, .Ts = 0.00005f,
        .mod_max = 0.693f,
    };
    MotorParams_t params1 = params0;  // 相同电机

    /* ── Step 5: 双轴初始化 ── */
    dual_axis_init(&g_dual_axis, &params0, &params1, &hw0, &hw1);

    /* ── Step 6: 设置电流环PI增益 ── */
    /* 目标带宽2kHz: Kp=bandwidth*L, Ki=bandwidth*R */
    float bw = 2000.0f * 6.283185307f;  // 12566 rad/s
    dual_axis_set_current_gains(&g_dual_axis, AXIS_0,
        bw * params0.Ld, bw * params0.Rs,
        bw * params0.Lq, bw * params0.Rs);
    dual_axis_set_current_gains(&g_dual_axis, AXIS_1,
        bw * params1.Ld, bw * params1.Rs,
        bw * params1.Lq, bw * params1.Rs);

    /* ── Step 7: 使能HRTIM输出 + ADC注入触发 ── */
    HAL_HRTIM_WaveformOutputStart(&hhrtim1,
        HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2 | HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2 |
        HRTIM_OUTPUT_TC1 | HRTIM_OUTPUT_TC2 | HRTIM_OUTPUT_TD1 | HRTIM_OUTPUT_TD2 |
        HRTIM_OUTPUT_TE1 | HRTIM_OUTPUT_TE2 | HRTIM_OUTPUT_TF1 | HRTIM_OUTPUT_TF2);
    HAL_HRTIM_WaveformCounterStart(&hhrtim1,
        HRTIM_TIMERID_MASTER | HRTIM_TIMERID_TIMER_A | HRTIM_TIMERID_TIMER_B |
        HRTIM_TIMERID_TIMER_C | HRTIM_TIMERID_TIMER_D | HRTIM_TIMERID_TIMER_E |
        HRTIM_TIMERID_TIMER_F);
    HAL_ADCEx_InjectedStart_IT(&hadc1);

    /* ── Step 8: 主循环 — 通信任务处理 ── */
    while (1) {
        /* CANopen/EtherCAT 处理 (D07) */
        /* 安全监控 (D08) */
        /* 日志输出 */
    }
}
```

---

## 8. SIL双轴联合仿真

### 8.1 Python双轴仿真

```python
#!/usr/bin/env python3
"""
dual_axis_sil.py — 双轴FOC SIL联合仿真

仿真两台PMSM在同一Vbus下独立运行，验证双轴控制逻辑。
复用D02的PMSM电机模型和D03的CascadeController。
"""
import numpy as np
import matplotlib.pyplot as plt

class DualAxisSim:
    def __init__(self, params_axis0, params_axis1, ts=50e-6):
        self.ts = ts
        # 两台电机模型
        self.motor0 = PMSM(params_axis0, ts)
        self.motor1 = PMSM(params_axis1, ts)
        # 共用母线
        self.Vbus = params_axis0['Vbus']

        # 两轴独立PWM占空比
        self.duty0 = [0.5, 0.5, 0.5]
        self.duty1 = [0.5, 0.5, 0.5]

        # 同步比
        self.sync_ratio = 1.0

    def step(self, pos_cmd0, pos_cmd1=None):
        """一个控制周期: 计算两轴的占空比并更新电机状态"""
        if pos_cmd1 is None:
            pos_cmd1 = pos_cmd0 * self.sync_ratio

        # Axis0: 运行级联控制器
        torque0 = self.cascade_ctrl0.step(pos_cmd0,
            self.motor0.theta_mech, self.motor0.omega_mech)
        Iq_ref0 = torque0 / (1.5 * self.motor0.pole_pairs * self.motor0.psi_f)
        Id_ref0 = 0.0
        self.duty0 = self.foc0.step(Id_ref0, Iq_ref0,
            self.motor0.Ia, self.motor0.Ib,
            self.motor0.theta_elec, self.motor0.omega_elec)

        # Axis1: 同上
        torque1 = self.cascade_ctrl1.step(pos_cmd1,
            self.motor1.theta_mech, self.motor1.omega_mech)
        Iq_ref1 = torque1 / (1.5 * self.motor1.pole_pairs * self.motor1.psi_f)
        self.duty1 = self.foc1.step(0.0, Iq_ref1,
            self.motor1.Ia, self.motor1.Ib,
            self.motor1.theta_elec, self.motor1.omega_elec)

        # 更新电机状态
        self.motor0.update(self.duty0, self.Vbus)
        self.motor1.update(self.duty1, self.Vbus)

    def run_test(self, duration=2.0):
        """运行双轴联合仿真"""
        N = int(duration / self.ts)
        t = np.zeros(N)
        theta0, theta1 = np.zeros(N), np.zeros(N)
        omega0, omega1 = np.zeros(N), np.zeros(N)
        iq0, iq1 = np.zeros(N), np.zeros(N)

        for k in range(N):
            t[k] = k * self.ts
            # 两轴独立的位置命令
            pos_cmd0 = 10.0 if k > N * 0.2 else 0.0  # 0.2s后启动Axis0
            pos_cmd1 = 10.0 if k > N * 0.4 else 0.0  # 0.4s后启动Axis1

            self.step(pos_cmd0, pos_cmd1)

            theta0[k] = self.motor0.theta_mech
            theta1[k] = self.motor1.theta_mech
            omega0[k] = self.motor0.omega_mech
            omega1[k] = self.motor1.omega_mech
            iq0[k] = self.motor0.Iq
            iq1[k] = self.motor1.Iq

        return t, theta0, theta1, omega0, omega1, iq0, iq1

if __name__ == '__main__':
    params = {
        'Rs': 0.25, 'Ld': 0.00018, 'Lq': 0.00018,
        'psi_f': 0.008, 'pole_pairs': 21.0, 'Vbus': 48.0,
    }
    sim = DualAxisSim(params, params)
    t, th0, th1, om0, om1, iq0, iq1 = sim.run_test(2.0)

    fig, ax = plt.subplots(3, 1, figsize=(10, 8))
    ax[0].plot(t, th0, label='Axis0 position')
    ax[0].plot(t, th1, label='Axis1 position')
    ax[0].set_ylabel('Position [turn]')
    ax[0].legend()

    ax[1].plot(t, om0, label='Axis0 speed')
    ax[1].plot(t, om1, label='Axis1 speed')
    ax[1].set_ylabel('Speed [turn/s]')
    ax[1].legend()

    ax[2].plot(t, iq0, label='Axis0 Iq')
    ax[2].plot(t, iq1, label='Axis1 Iq')
    ax[2].set_ylabel('Iq [A]')
    ax[2].set_xlabel('Time [s]')
    ax[2].legend()

    plt.tight_layout()
    plt.savefig('dual_axis_sil.png')
    print("Dual-axis SIL simulation complete → dual_axis_sil.png")
```

---

## 上板检查清单

| 步骤 | 操作 | 预期结果 |
|------|------|---------|
| 1 | 编译下载固件，不接电机，开启HRTIM输出 | 6路PWM均为50%占空比 (初始化默认) |
| 2 | 用示波器测TA1→TA2→TB1→TB2→TC1→TC2→TD1→TD2→TE1→TE2→TF1→TF2 | 每个通道均有PWM波形，上下管互补+死区 |
| 3 | 使能ADC中断，在ISR入口toggle GPIO | 示波器显示50μs周期的脉冲 |
| 4 | 接一台电机到Axis0，设置 `active_axes=1` | 电机正常转动 (单轴模式) |
| 5 | 接两台电机，`active_axes=2`，Axis0和Axis1分别控制 | 两轴独立运动 |
| 6 | 设定sync_ratio=-1，同时命令Axis0 | Axis1镜像反向跟随 |
| 7 | 负载测试：堵转Axis0，看Vbus是否泵升 | 过压保护触发，Axis1不受影响 |
