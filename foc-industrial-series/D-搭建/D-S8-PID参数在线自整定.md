# D-S8 — PID参数在线自整定

> **目标**：基于D02/D03的 `CurrentLoop_t`、`VelController_t` 和 `MotorParams_t` API，实现电流环→速度环逐级自动整定——直接在目标硬件上运行、不依赖外部PC，结果通过 `CurrentLoop_SetGains()` 和 `VelController_SetGains()` 写入控制器。
> **前置条件**：已完成 [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)、[D03-速度位置环搭建](D03-速度位置环搭建.md)、[D-S1-电机启动与校准流程](D-S1-电机启动与校准流程.md)、[D-S2-电机参数自辨识与调试实战](D-S2-电机参数自辨识与调试实战.md)，具备可用的 `CurrentLoop_t`、`VelController_t`、`MotorParams_t`。
> **参考源码**：ODrive `Firmware/MotorControl/controller.cpp` 的 `auto_calibration`；ST MCSDK Motor Profiler
> **目标平台**：STM32G431 / STM32G474 (Cortex-M4F + FPU)
> **交付物**：`autotune.h` / `autotune.c`，直接调用 `CurrentLoop_SetGains()` 和 `VelController_SetGains()`
> **预计耗时**：3～5天
> **代码行数参考**：~800行C代码 + ~500行Python测试

---

## 目录

1. [自整定策略与前提](#1-自整定策略与前提)
2. [电流环自整定：继电器反馈法](#2-电流环自整定继电器反馈法)
3. [速度环自整定：转动惯量辨识 + 对称最优法](#3-速度环自整定转动惯量辨识--对称最优法)
4. [完整自整定状态机](#4-完整自整定状态机)
5. [控制ISR中的集成](#5-控制isr中的集成)
6. [Python SIL验证](#6-python-sil验证)
7. [上板检查清单](#7-上板检查清单)

---

## 1. 自整定策略与前提

### 1.1 为什么用继电器反馈法

电流环 PI 整定的标准方法是带宽法：`Kp = ωc × L`，`Ki = ωc × R`。但 L 和 R 不能保证精确已知——D-S2 辨识的参数有误差，不同负载下 L 也会变化（磁饱和）。

**继电器反馈法**直接在被控对象上做实验，不依赖 L/R 参数精度：
- 注入 ±V_exc 方波电压到 d 轴
- 观测 d 轴电流的极限环振荡
- 从振荡周期和幅值反算被控对象的临界增益和临界周期
- 用 Ziegler-Nichols 公式直接算出 Kp、Ki

**安全保证**：d 轴继电器反馈期间 q 轴电压始终为 0，转子不转动。

### 1.2 需要的前序模块

```
D-S2 参数辨识 ──→ MotorParams_t  (Rs, Ld, Lq, psi_f, pole_pairs)
                        │
D02 电流环    ──→ CurrentLoop_t  (PI 增益、积分器、滤波)
                        │
D03 速度环    ──→ VelController_t (速度 PI 控制器)
                        │
D-S8 自整定   ──→ 调用 CurrentLoop_SetGains() 写入结果
                   调用 VelController_SetGains()  写入结果
```

---

## 2. 电流环自整定：继电器反馈法

### 2.1 核心数据结构

```c
// autotune.h
#ifndef AUTOTUNE_H
#define AUTOTUNE_H

#include "current_loop.h"   // CurrentLoop_t, MotorParams_t, CurrentLoop_SetGains()
#include "vel_controller.h" // VelController_t (来自 D03)
#include <stdbool.h>
#include <stdint.h>

/* ── 继电器反馈状态 ── */
typedef struct {
    float exc_voltage;          // 激励电压幅值 [V] (典型值 0.5~2V)
    float hysteresis;           // 滞环宽度 [A] (典型值 0.02A, 防噪声误触发)
    int   sign;                 // 当前输出符号 +1 或 -1
    int   zero_cross_count;     // 过零次数
    float peak_positive;        // 正峰值
    float peak_negative;        // 负峰值
    float prev_error;           // 上一次误差
    uint32_t half_period_ticks; // 半周期计数
    float critical_gain;        // 临界增益 Ku
    float oscillation_period;   // 振荡周期 Tu [s]
    uint32_t total_ticks;       // 总运行 tick 数
    bool   done;                // 辨识完成
} RelayFeedback_t;

/* ── 自动整定 PI 增益结果 ── */
typedef struct {
    float Kp_d, Ki_d;           // d轴PI增益
    float Kp_q, Ki_q;           // q轴PI增益
    float current_bw_hz;        // 实测电流环带宽 [Hz]
} CurrentGains_t;

/* ── 速度环自整定状态 ── */
typedef struct {
    float test_current;         // 测试电流 [A] (额定值的 20~50%)
    float start_speed;          // 起始速度 [rad/s 电气]
    float end_speed;            // 结束速度
    float accel_time;           // 加速时间 [s]
    float avg_current;          // 平均电流
    uint32_t phase;
    float inertia;              // 辨识结果: J [kg·m²]
    float B;                    // 阻尼系数 [Nm/(rad/s)]
    bool   done;
} InertiaID_t;

/* ── 速度环 PI 增益结果 ── */
typedef struct {
    float Kp_vel;
    float Ki_vel;
    float vel_bw_hz;            // 速度环带宽 [Hz]
    float phase_margin_deg;     // 相位裕度
} VelocityGains_t;

/* ── 完整自整定状态机 ── */
typedef enum {
    AT_IDLE = 0,
    AT_CURRENT_D_AXIS,          // d轴继电器反馈
    AT_CURRENT_Q_AXIS,          // q轴继电器反馈 (可选)
    AT_CURRENT_DONE,            // 电流环写入完成
    AT_RESUME_CONTROL,          // 恢复电流环闭环
    AT_SPEED_ACCEL,             // 速度环惯量辨识-加速
    AT_SPEED_CONST,             // 恒速
    AT_SPEED_DECEL,             // 减速
    AT_SPEED_CALC,              // 计算速度环增益
    AT_DONE                     // 整定完成
} AutotuneState_t;

typedef struct {
    AutotuneState_t  state;
    RelayFeedback_t  rf_d;
    RelayFeedback_t  rf_q;
    InertiaID_t      inert_id;
    CurrentGains_t   cur_gains;
    VelocityGains_t  vel_gains;
    uint32_t         settle_ticks;
    bool             done;
    bool             skip_q_axis;  // SPMSM可跳过q轴
} Autotune_t;

/* ── API ── */
void autotune_init(Autotune_t *at, float exc_v, float test_i,
                   float ts_s, bool skip_q);
bool autotune_run_isr(Autotune_t *at,
                      CurrentLoop_t *cl_d, CurrentLoop_t *cl_q,
                      VelController_t *vel,
                      MotorParams_t *motor,
                      float id_meas, float iq_meas,
                      float omega_elec,
                      float *Vd_out, float *Vq_out);

#endif /* AUTOTUNE_H */
```

### 2.2 继电器反馈实现

```c
// autotune.c
#include "autotune.h"
#include <math.h>
#include <string.h>

/* ── 继电器反馈 ── */
static void relay_feedback_init(RelayFeedback_t *rf, float exc, float hyst)
{
    memset(rf, 0, sizeof(*rf));
    rf->exc_voltage = exc;
    rf->hysteresis  = hyst > 0.0f ? hyst : 0.05f;
    rf->sign        = 1;
}

/*
 * relay_feedback_step — 每个控制周期调用一次
 * 返回: ±exc_voltage 的输出电压
 */
static float relay_feedback_step(RelayFeedback_t *rf, float error)
{
    if (rf->done) return 0.0f;

    /* 滞环继电器: 防止噪声引起高频振荡 */
    if      (error >  rf->hysteresis) rf->sign = -1;
    else if (error < -rf->hysteresis) rf->sign =  1;
    /* 滞环内保持当前输出 */

    rf->total_ticks++;

    /* 过零检测: 误差穿越 0 */
    if ((rf->prev_error > 0 && error <= 0) ||
        (rf->prev_error < 0 && error >= 0)) {
        rf->zero_cross_count++;
    }
    rf->prev_error = error;

    /* 峰值跟踪 */
    if (error > rf->peak_positive)  rf->peak_positive  = error;
    if (error < rf->peak_negative)  rf->peak_negative  = error;

    return rf->sign * rf->exc_voltage;
}

/*
 * relay_feedback_analyze — 分析振荡数据, 提取 Ku 和 Tu
 *
 * Ku = 4 * V_exc / (π * A),  A = (peak_pos - peak_neg) / 2
 * Tu = 4 * half_period_average
 *
 * 需要在至少 4 个完整振荡周期后调用。
 */
static bool relay_feedback_analyze(RelayFeedback_t *rf, float pwm_freq_hz)
{
    if (rf->zero_cross_count < 8) return false;

    float amplitude = (rf->peak_positive - rf->peak_negative) * 0.5f;
    if (amplitude < 1e-6f) return false;

    rf->critical_gain = (4.0f * rf->exc_voltage) /
                         (3.1415926535f * amplitude);

    /* 半周期平均: 两次过零算一个半周期 */
    int half_cycles = rf->zero_cross_count;
    rf->oscillation_period = (float)rf->total_ticks * 2.0f /
                              ((float)half_cycles * pwm_freq_hz);

    rf->done = true;
    return true;
}

/*
 * current_pi_design — 从临界参数计算 PI 增益
 *
 * Ziegler-Nichols PI 规则:
 *   Kp = 0.45 × Ku    Ki = 0.54 × Ku / Tu   (Kp*Ki形式: Ki = Kp / Ti)
 *
 * 同时用 IMC 带宽法做交叉验证, 取保守值:
 *   Kp_imc = 2π × f_bw × L    Ki_imc = 2π × f_bw × R
 *
 * 最终 Kp = min(Kp_zn, Kp_imc), Ki = min(Ki_zn, Ki_imc)
 */
static void current_pi_design(RelayFeedback_t *rf,
                              float L, float R, float lambda_pm,
                              CurrentGains_t *gains)
{
    /* Ziegler-Nichols PI */
    float Ku = rf->critical_gain;
    float Tu = rf->oscillation_period;
    float Kp_zn = 0.45f * Ku;
    float Ki_zn = (Tu > 0.0f) ? 0.54f * Ku / Tu : 0.0f;

    /* 实测带宽 = 1/Tu (继电器振荡频率近似=临界频率) */
    float f_osc = (Tu > 0.0f) ? 1.0f / Tu : 0.0f;

    /* IMC 设计: 目标带宽取振荡频率的 1/5 (保守) */
    float bw_target = f_osc * 0.2f;
    float omega_c = 6.283185307f * bw_target;
    float Kp_imc = omega_c * L;
    float Ki_imc = omega_c * R;

    /* 保守策略: 取两者较小值 */
    gains->Kp_d = (Kp_zn < Kp_imc) ? Kp_zn : Kp_imc;
    gains->Ki_d = (Ki_zn < Ki_imc) ? Ki_zn : Ki_imc;

    /* d轴和q轴相同 (SPMSM) 或按 Ld/Lq 比例缩放 (IPMSM) */
    gains->Kp_q = gains->Kp_d;
    gains->Ki_q = gains->Ki_d;
    gains->current_bw_hz = bw_target;
}
```

---

## 3. 速度环自整定：转动惯量辨识 + 对称最优法

### 3.1 惯量辨识

运动方程：`J × dω/dt = Te − B × ω − Tl`

其中 `Te = 1.5 × pole_pairs × psi_f × Iq`（SPMSM）。

用三角波加速-恒速-减速法，消去 Tl 和 B，求得 J。

```c
static void inertia_id_init(InertiaID_t *id, float test_curr)
{
    memset(id, 0, sizeof(*id));
    id->test_current = test_curr;
    id->phase = 0;
}

/*
 * inertia_id_run — 加速度法惯量辨识
 *
 * 阶段:
 *   0: 初始加速到 start_speed
 *   1: 恒速运行 (测量摩擦电流)
 *   2: 恒加速 (测量加速度对应的电流)
 *   3: 恒速运行
 *   4: 减速
 *   5: 计算 J
 *
 * 计算公式:
 *   J = (1.5 * Pp * λpm * Iq_accel) / (dω/dt)   [kg·m²]
 *   其中 dω/dt = (end_speed - start_speed) / accel_time
 */
static bool inertia_id_run(InertiaID_t *id,
                           float omega_elec,     // 电角速度 [rad/s]
                           float *iq_ref_out,    // q 轴电流给定 [A]
                           float lambda_pm,       // 永磁磁链 [Wb]
                           float pole_pairs,
                           uint32_t tick,
                           float ts_s)            // 控制周期 [s]
{
    float omega_mech;       // 机械角速度 [rad/s]
    float friction_iq = 0;  // 摩擦电流

    omega_mech = omega_elec / pole_pairs;

    switch (id->phase) {
    case 0: /* ── 加速到起始速度 ── */
        *iq_ref_out = id->test_current;
        if (omega_mech > id->start_speed) {
            id->phase = 1;
            id->start_speed = omega_mech;
            id->avg_current = 0;
        }
        break;

    case 1: /* ── 恒速运行 500ms, 测量摩擦 ── */
        *iq_ref_out = 0;
        /* 用简单 P 控制器维持恒速 */
        {
            float speed_err = id->start_speed - omega_mech;
            *iq_ref_out = speed_err * 0.5f;  /* 简易 P */
            if (*iq_ref_out >  id->test_current / 2)
                *iq_ref_out =  id->test_current / 2;
            if (*iq_ref_out < -id->test_current / 2)
                *iq_ref_out = -id->test_current / 2;
        }
        if (tick > (uint32_t)(0.5f / ts_s)) {
            friction_iq = id->avg_current / (float)tick;
            id->phase = 2;
        }
        id->avg_current += *iq_ref_out;
        break;

    case 2: /* ── 恒加速 ── */
        *iq_ref_out = id->test_current;
        if (omega_mech > id->end_speed) {
            id->accel_time = (float)tick * ts_s;
            id->avg_current = 0;
            id->phase = 3;
        }
        break;

    case 3: /* ── 计算 ── */
        {
            float domega_dt = (id->end_speed - id->start_speed) / id->accel_time;
            float Te = 1.5f * pole_pairs * lambda_pm * (id->test_current - friction_iq);
            id->inertia = Te / domega_dt;
            id->done = true;
            *iq_ref_out = 0;
            id->phase = 4;
        }
        break;

    case 4: /* ── 完成, 输出0 ── */
        *iq_ref_out = 0;
        break;
    }

    return id->done;
}

/*
 * velocity_pi_design — 对称最优法设计速度环 PI
 *
 * 电流环闭环近似为一阶: Gc(s) ≈ 1 / (τ_i × s + 1)
 *   τ_i = 1/(2π × f_current_bw)
 *
 * 速度环被控对象: Gp(s) = Kt / (J × s)
 *   Kt = 1.5 × Pp × λpm / (2π)   [Nm/A] (转换为机械单位)
 *
 * 对称最优法:
 *   Ti = a² × τ_i    (a = 2~4, 典型 3)
 *   Kp = J / (a × Kt × τ_i)
 *   Ki = Kp / Ti
 */
static void velocity_pi_design(float J, float Kt, float current_bw_hz,
                               VelocityGains_t *gains, float ts_s)
{
    float a = 3.0f;  /* 对称最优因子, 越大相位裕度越大但响应越慢 */
    float tau_i = 1.0f / (6.283185307f * current_bw_hz);
    float Ti = a * a * tau_i;

    gains->Kp_vel = J / (a * Kt * tau_i);
    gains->Ki_vel = gains->Kp_vel / Ti;

    /* 离散化修正: Ki * Ts */
    gains->Ki_vel *= ts_s;

    /* 带宽估算 */
    float open_loop_crossover = 1.0f / (a * tau_i);
    gains->vel_bw_hz = open_loop_crossover / 6.283185307f;

    /* 相位裕度 */
    gains->phase_margin_deg = 90.0f - (180.0f / 3.14159f) * atanf(open_loop_crossover * tau_i);
    gains->phase_margin_deg += (180.0f / 3.14159f) * atanf(open_loop_crossover * Ti);
}
```

---

## 4. 完整自整定状态机

```c
void autotune_init(Autotune_t *at, float exc_v, float test_i,
                   float ts_s, bool skip_q)
{
    memset(at, 0, sizeof(*at));
    at->state = AT_CURRENT_D_AXIS;
    at->skip_q_axis = skip_q;
    at->settle_ticks = 0;

    relay_feedback_init(&at->rf_d, exc_v, 0.05f);
    if (!skip_q) relay_feedback_init(&at->rf_q, exc_v, 0.05f);

    inertia_id_init(&at->inert_id, test_i);
    at->inert_id.start_speed = 10.0f;   // rad/s 机械
    at->inert_id.end_speed   = 100.0f;
}

/*
 * autotune_run_isr — 在控制 ISR 中每个 PWM 周期调用一次
 *
 * 参数:
 *   cl_d, cl_q:   CurrentLoop_t 指针 (来自 D02)
 *   vel:          VelController_t 指针 (来自 D03)
 *   motor:        MotorParams_t 指针 (来自 D02)
 *   id_meas, iq_meas: 实测 dq 电流
 *   omega_elec:        实测电角速度
 *   Vd_out, Vq_out:    输出 dq 电压 (本函数填充)
 *
 * 返回: true=整定完成, false=仍在进行
 */
bool autotune_run_isr(Autotune_t *at,
                      CurrentLoop_t *cl_d, CurrentLoop_t *cl_q,
                      VelController_t *vel,
                      MotorParams_t *motor,
                      float id_meas, float iq_meas,
                      float omega_elec,
                      float *Vd_out, float *Vq_out)
{
    switch (at->state) {

    /* ─── 阶段1: d轴继电器反馈 ─── */
    case AT_CURRENT_D_AXIS:
        *Vd_out = relay_feedback_step(&at->rf_d, id_meas);
        *Vq_out = 0;
        at->settle_ticks++;
        if (at->settle_ticks > 2000) { // 100ms @ 20kHz
            relay_feedback_analyze(&at->rf_d, 20000.0f);
            if (at->rf_d.done) {
                current_pi_design(&at->rf_d, motor->Ld, motor->Rs,
                                  motor->psi_f, &at->cur_gains);
                /* ★ 直接写入 D02 电流环! ★ */
                CurrentLoop_SetGains(cl_d,
                    at->cur_gains.Kp_d, at->cur_gains.Ki_d,
                    at->cur_gains.Kp_q, at->cur_gains.Ki_q);
                CurrentLoop_SetGains(cl_q,
                    at->cur_gains.Kp_q, at->cur_gains.Ki_q,
                    at->cur_gains.Kp_q, at->cur_gains.Ki_q);
                at->settle_ticks = 0;
                at->state = AT_CURRENT_DONE;
            }
        }
        return false;

    /* ─── 阶段2: 电流环整定完成, 等待恢复 ─── */
    case AT_CURRENT_DONE:
        *Vd_out = 0; *Vq_out = 0;
        at->settle_ticks++;
        if (at->settle_ticks > 200) { // 10ms
            at->state = AT_RESUME_CONTROL;
            at->settle_ticks = 0;
        }
        return false;

    /* ─── 阶段3: 恢复电流环闭环, 准备速度环测试 ─── */
    case AT_RESUME_CONTROL:
        /* 用 d 轴 PI 控制 (电流环已写入增益) */
        {
            float duty_a, duty_b, duty_c;
            bool ok = CurrentLoop_Step(cl_d,
                        0.0f,                    // Id_ref = 0
                        at->inert_id.test_current, // Iq_ref = 测试电流
                        0, 0,                    // Ia, Ib (由上一步的测值提供)
                        omega_elec * motor->Ts,  // theta 增量
                        omega_elec,
                        &duty_a, &duty_b, &duty_c);
            *Vd_out = 0; *Vq_out = at->inert_id.test_current;
        }
        at->settle_ticks++;
        if (at->settle_ticks > 500) { // 25ms 稳定
            at->settle_ticks = 0;
            at->state = AT_SPEED_ACCEL;
            at->inert_id.phase = 0;
        }
        return false;

    /* ─── 阶段4: 惯量辨识 ─── */
    case AT_SPEED_ACCEL:
        {
            bool done = inertia_id_run(&at->inert_id, omega_elec,
                                       Vq_out, motor->psi_f,
                                       motor->pole_pairs,
                                       at->settle_ticks, motor->Ts);
            *Vd_out = 0;
            if (done) {
                at->state = AT_SPEED_CALC;
            }
        }
        return false;

    /* ─── 阶段5: 计算速度环增益 ─── */
    case AT_SPEED_CALC:
        {
            float Kt = 1.5f * motor->pole_pairs * motor->psi_f;
            velocity_pi_design(at->inert_id.inertia, Kt,
                              at->cur_gains.current_bw_hz,
                              &at->vel_gains, motor->Ts);

            /* ★ 直接写入 D03 速度环! ★ */
            VelController_SetGains(vel,
                at->vel_gains.Kp_vel, at->vel_gains.Ki_vel);

            *Vd_out = 0; *Vq_out = 0;
            at->done = true;
            at->state = AT_DONE;
        }
        return true;

    case AT_DONE:
        *Vd_out = 0; *Vq_out = 0;
        return true;

    default:
        return true;
    }
}
```

---

## 5. 控制ISR中的集成

```c
// main_foc.c — 在现有控制中断中插入自整定

#include "autotune.h"
#include "current_loop.h"
#include "cascade_controller.h"  // D03 级联控制器

static CurrentLoop_t   g_cl_axis0;
static MotorParams_t   g_motor0;
static VelController_t g_vel0;
static Autotune_t      g_autotune;

void FOC_Control_ISR(void)
{
    float Ia = read_phase_current_A();
    float Ib = read_phase_current_B();
    float omega_elec = read_encoder_speed_elec();
    float theta_elec = read_encoder_angle_elec();

    float duty_a, duty_b, duty_c;
    float id_meas, iq_meas;

    /* 如果自整定进行中, 使用自整定模式 */
    if (g_autotune.done == false && g_autotune.state != AT_IDLE) {
        float Vd, Vq;
        bool done = autotune_run_isr(&g_autotune,
                        &g_cl_axis0, &g_cl_axis0,  // d和q同一个CurrentLoop_t
                        &g_vel0, &g_motor0,
                        id_meas, iq_meas, omega_elec,
                        &Vd, &Vq);

        if (!done) {
            /* 自整定直接控制Vd/Vq, 执行 SVPWM */
            float V_alpha = Vd * cosf(theta_elec) - Vq * sinf(theta_elec);
            float V_beta  = Vd * sinf(theta_elec) + Vq * cosf(theta_elec);
            svpwm(V_alpha, V_beta, g_motor0.Vbus, &duty_a, &duty_b, &duty_c);
            pwm_set_duty(duty_a, duty_b, duty_c);
            return;  // ★ 不执行正常控制路径 ★
        }
        /* 整定完成, 继续执行正常路径 */
    }

    /* ── 正常 FOC 控制路径 ── */
    CurrentLoop_Step(&g_cl_axis0, Id_ref, Iq_ref,
                     Ia, Ib, theta_elec, omega_elec,
                     &duty_a, &duty_b, &duty_c);
    pwm_set_duty(duty_a, duty_b, duty_c);
}
```

---

## 6. Python SIL验证

```python
#!/usr/bin/env python3
# tests/test_autotune_sil.py — 自整定 SIL 联合仿真

import numpy as np
import matplotlib.pyplot as plt
from ctypes import CDLL, c_float, c_bool, c_uint32, POINTER, Structure, byref
from motor_model import PMSM

# --- 加载 C 共享库 (编译自 autotune.c + current_loop.c) ---
lib = CDLL('./build/libfoc_sil.so')

# --- RelayFeedback ctypes ---
class RelayFeedback(Structure):
    _fields_ = [
        ("exc_voltage",       c_float),
        ("hysteresis",        c_float),
        ("sign",              c_uint32),
        ("zero_cross_count",  c_uint32),
        ("peak_positive",     c_float),
        ("peak_negative",     c_float),
        ("prev_error",        c_float),
        ("half_period_ticks", c_uint32),
        ("critical_gain",     c_float),
        ("oscillation_period",c_float),
        ("total_ticks",       c_uint32),
        ("done",              c_bool),
    ]

lib.relay_feedback_init.argtypes = [POINTER(RelayFeedback), c_float, c_float]
lib.relay_feedback_step.argtypes  = [POINTER(RelayFeedback), c_float]
lib.relay_feedback_step.restype   = c_float
lib.relay_feedback_analyze.argtypes = [POINTER(RelayFeedback), c_float]
lib.relay_feedback_analyze.restype  = c_bool

# --- SIL 仿真 ---
def test_current_autotune_sil():
    """在 SIL 环境中验证继电器反馈法"""
    # 电机参数 (典型关节电机)
    Ld = Lq = 0.0005     # 500μH
    Rs = 0.15
    psi_f = 0.008
    pole_pairs = 7
    Vbus = 24.0
    Ts = 50e-6            # 50μs (20kHz PWM)

    motor = PMSM(Rs=Rs, Ld=Ld, Lq=Lq, psi_f=psi_f,
                 pole_pairs=pole_pairs, J=0.0001, B=0.00001, Ts=Ts)

    rf = RelayFeedback()
    lib.relay_feedback_init(byref(rf), 1.0, 0.02)

    t = np.arange(0, 0.2, Ts)
    id_hist, vd_hist, iq_hist = [], [], []

    for step in range(len(t)):
        # 用电机模型计算电流响应
        Vd = lib.relay_feedback_step(byref(rf), motor.Id)
        Vq = 0.0
        motor.step(Vd, Vq, 0, 0)  # theta_e=0, omega_e=0 (转子锁定)
        id_hist.append(motor.Id)
        vd_hist.append(Vd)
        iq_hist.append(motor.Iq)

    # 分析结果
    lib.relay_feedback_analyze(byref(rf), 20000.0)
    print(f"Ku = {rf.critical_gain:.2f} V/A")
    print(f"Tu = {rf.oscillation_period*1000:.1f} ms")
    print(f"零交叉次数: {rf.zero_cross_count}")

    # 计算预期 Kp, Ki (IMC π法)
    bw_target = (1.0 / rf.oscillation_period) * 0.2  # 1/5 临界频率
    Kp_expected = 6.283 * bw_target * Ld
    Ki_expected = 6.283 * bw_target * Rs
    print(f"预期 Kp={Kp_expected:.3f}, Ki={Ki_expected:.3f}")
    print(f"目标带宽={bw_target:.0f} Hz")

    # 绘图
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6))
    ax1.plot(t*1000, id_hist, 'b', label='Id (A)')
    ax1.set_ylabel('Id current [A]')
    ax1.legend(); ax1.grid()
    ax2.plot(t*1000, vd_hist, 'r', label='Vd (V)')
    ax2.set_ylabel('Vd voltage [V]')
    ax2.set_xlabel('Time [ms]')
    ax2.legend(); ax2.grid()
    plt.tight_layout()
    plt.savefig('autotune_current_sil.png', dpi=150)
    print("✓ 图片保存到 autotune_current_sil.png")

def test_velocity_autotune_sil():
    """在 SIL 环境中验证转速环自整定"""
    Ld = Lq = 0.0005
    Rs = 0.15
    psi_f = 0.008
    pole_pairs = 7
    Vbus = 24.0
    J = 0.00015
    B = 0.00002
    Ts = 50e-6

    motor = PMSM(Rs=Rs, Ld=Ld, Lq=Lq, psi_f=psi_f,
                 pole_pairs=pole_pairs, J=J, B=B, Ts=Ts)

    # 加速度测试
    test_i = 2.0
    omega_start = 20.0
    omega_end   = 100.0
    accel_time = 0.100
    t_accel = np.arange(0, accel_time, Ts)
    vq_hist, omega_hist = [], []

    # 先用d轴继电器测电流环
    rf = RelayFeedback()
    lib.relay_feedback_init(byref(rf), 1.0, 0.02)
    for _ in range(4000):
        Vd = lib.relay_feedback_step(byref(rf), motor.Id)
        motor.step(Vd, 0, 0, 0)
    lib.relay_feedback_analyze(byref(rf), 20000.0)
    current_bw = (1.0 / rf.oscillation_period) * 0.2
    print(f"电流环带宽估算: {current_bw:.0f} Hz")

    # 惯量辨识
    omega_mech = omega_start
    iq_avg = 0
    for step in range(len(t_accel)):
        motor.step(0, test_i, omega_mech, omega_mech * Ts * step)
        omega_mech = motor.omega_mech
        iq_avg += motor.Iq
        omega_hist.append(omega_mech)
        vq_hist.append(test_i)

    iq_avg /= len(t_accel)
    domega_dt = (omega_mech - omega_start) / accel_time
    Te = 1.5 * pole_pairs * psi_f * iq_avg
    J_ident = Te / domega_dt
    print(f"J 辨识值: {J_ident*1e6:.1f} g·cm² (真实值: {J*1e6:.1f})")

    # 对称最优法设计
    a = 3.0
    tau_i = 1.0 / (6.283 * current_bw)
    Kt = 1.5 * pole_pairs * psi_f
    Kp = J_ident / (a * Kt * tau_i)
    Ki = Kp / (a * a * tau_i) * Ts
    bw_vel = 1.0 / (a * tau_i) / 6.283
    print(f"速度环 Kp={Kp:.3f}, Ki={Ki:.6f}, 带宽={bw_vel:.1f} Hz")

    # 验证: 闭环阶跃响应
    vel_cmd = 50.0  # rad/s 机械
    vel_err_i = 0
    t_step = np.arange(0, 0.5, Ts)
    vel_resp = []
    for step in range(len(t_step)):
        vel_err = vel_cmd - motor.omega_mech
        vel_err_i += vel_err * Ts
        iq_cmd = Kp * vel_err + Ki * vel_err_i / Ts
        iq_cmd = np.clip(iq_cmd, -test_i, test_i)
        motor.step(0, iq_cmd, motor.omega_mech, motor.theta_mech +
                   motor.omega_mech * Ts)
        vel_resp.append(motor.omega_mech)

    overshoot = (max(vel_resp) - vel_cmd) / vel_cmd * 100
    print(f"超调: {overshoot:.1f}% (目标 <20%)")

    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(t_step*1000, vel_resp, 'b', label='ω_mech (rad/s)')
    ax.axhline(vel_cmd, color='r', linestyle='--', label='Target')
    ax.set_xlabel('Time [ms]'); ax.set_ylabel('Speed [rad/s]')
    ax.legend(); ax.grid()
    plt.tight_layout()
    plt.savefig('autotune_velocity_sil.png', dpi=150)
    print("✓ 图片保存到 autotune_velocity_sil.png")

if __name__ == '__main__':
    test_current_autotune_sil()
    test_velocity_autotune_sil()
```

---

## 7. 上板检查清单

| # | 检查项 | 方法 | 期望结果 |
|---|-------|------|---------|
| 1 | 继电器反馈不引起转子转动 | 手指触摸电机轴 | 轴完全静止 |
| 2 | Id 出现稳定三角波振荡 | DAC 输出到示波器 | 振幅 >0.05A，频率 ~200-500Hz |
| 3 | Ku 计算合理 | 打印 log | Ku ≈ Vbus/Rs 的 30%~80% |
| 4 | `CurrentLoop_SetGains()` 接受新参数 | 读回验证 | 写入值与读回一致 |
| 5 | 整定后电流阶跃无过冲 | 给定 Id=0→0.5A 阶跃 | 超调 <10%，无振荡 |
| 6 | 惯量辨识 | 对比手动计算 | 误差 <30% |
| 7 | 速度环阶跃响应 | 给定 ω=0→50rad/s | 超调 <20%，调节时间 <100ms |
| 8 | 整定结果写入 Flash | 掉电重启后读取 | 参数正确恢复 |
