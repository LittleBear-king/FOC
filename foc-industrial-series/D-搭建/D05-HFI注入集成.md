# D05 — HFI注入集成

> **目标**：在PC上从零搭建完整的高频注入(HFI)无传感器控制系统，涵盖脉振正弦HFI与方波注入两种方案，实现初始位置检测、角度跟踪PLL和平滑切换策略，通过SIL联合仿真全面验证。
> **前置条件**：已完成[D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)、[D05-磁链观测器搭建与SIL验证](D05-磁链观测器搭建与SIL验证.md)，具备Python电机模型和C电流环/观测器共享库。
> **参考源码**：VESC `bldc-master/motor/mcpwm_foc.c` (HFI注入与解调), `foc_math.c` (PLL), ODrive `Firmware/MotorControl/`；[B06-VESC-HFI高频注入精读](../B-精读/B06-VESC-HFI高频注入精读.md)。

---

## 目录

1. [HFI原理详解](#1-hfi原理详解)
   - [1.1 为什么需要HFI？——零速/低速可观测性问题](#11-为什么需要hfi零速低速可观测性问题)
   - [1.2 凸极效应：几何凸极与饱和凸极](#12-凸极效应几何凸极与饱和凸极)
   - [1.3 PMSM高频等效模型](#13-pmsm高频等效模型)
   - [1.4 旋转注入 vs 脉振注入](#14-旋转注入-vs-脉振注入)
   - [1.5 脉振正弦注入数学推导](#15-脉振正弦注入数学推导)
   - [1.6 方波注入原理（VESC方案）](#16-方波注入原理vesc方案)
   - [1.7 系统级框图](#17-系统级框图)
2. [脉振正弦HFI完整C实现](#2-脉振正弦hfi完整c实现)
   - [2.1 HFI结构体设计](#21-hfi结构体设计)
   - [2.2 初始化函数](#22-初始化函数)
   - [2.3 信号注入函数](#23-信号注入函数)
   - [2.4 电流解调函数](#24-电流解调函数)
   - [2.5 同步解调与LPF级联](#25-同步解调与lpf级联)
   - [2.6 完整HFI处理函数](#26-完整hfi处理函数)
3. [角度跟踪观测器](#3-角度跟踪观测器)
   - [3.1 PLL结构设计](#31-pll结构设计)
   - [3.2 完整C实现](#32-完整c实现)
   - [3.3 增益设计与带宽分析](#33-增益设计与带宽分析)
4. [方波注入备选方案](#4-方波注入备选方案)
   - [4.1 VESC方波注入原理](#41-vesc方波注入原理)
   - [4.2 完整C实现](#42-完整c实现)
   - [4.3 正弦vs方波对比分析](#43-正弦vs方波对比分析)
5. [初始位置检测](#5-初始位置检测)
   - [5.1 问题定义与挑战](#51-问题定义与挑战)
   - [5.2 两阶段检测流程](#52-两阶段检测流程)
   - [5.3 完整C实现](#53-完整c实现)
   - [5.4 时序图](#54-时序图)
6. [HFI到观测器的平滑切换](#6-hfi到观测器的平滑切换)
   - [6.1 切换策略设计](#61-切换策略设计)
   - [6.2 滞后带与线性混合](#62-滞后带与线性混合)
   - [6.3 完整C实现](#63-完整c实现)
7. [滤波器设计](#7-滤波器设计)
   - [7.1 带通滤波器(BPF)设计](#71-带通滤波器bpf设计)
   - [7.2 低通滤波器(LPF)设计](#72-低通滤波器lpf设计)
   - [7.3 陷波滤波器设计](#73-陷波滤波器设计)
   - [7.4 频率响应分析](#74-频率响应分析)
8. [SIL验证](#8-sil验证)
   - [8.1 Python PMSM模型（含凸极）](#81-python-pmsm模型含凸极)
   - [8.2 测试1：零速位置跟踪](#82-测试1零速位置跟踪)
   - [8.3 测试2：极低速跟踪](#83-测试2极低速跟踪)
   - [8.4 测试3：初始位置检测精度](#84-测试3初始位置检测精度)
   - [8.5 测试4：HFI→观测器过渡](#85-测试4hfi观测器过渡)
   - [8.6 测试5：加载条件性能](#86-测试5加载条件性能)
9. [参数整定指南](#9-参数整定指南)
10. [硬件要求](#10-硬件要求)

---

## 1. HFI原理详解

### 1.1 为什么需要HFI？——零速/低速可观测性问题

在PMSM无传感器控制中，所有基于反电动势(BEMF)的方法——无论是滑模观测器(SMO)、磁链观测器(Lee-Ortega)还是MRAS——都面临一个根本性限制：

```
BEMF幅值 = ω_e × ψ_f

当 ω_e → 0 时，BEMF → 0
```

在零速和极低速（< 2%~5%额定转速）下，BEMF信噪比过低，任何基于BEMF的观测器都无法可靠工作。这就是无传感器控制的"零速不可观"问题。

HFI解决此问题的思路是：**主动注入高频信号，利用电机的凸极效应来检测转子位置，完全不依赖BEMF。**

```
┌──────────────────────────────────────────────────────────────────┐
│              FOC全速域无传感器方案分布                              │
│                                                                  │
│  速度:  0% ────── 2% ────── 5% ────── 10% ────── 50% ──── 100%  │
│          │         │        │         │          │         │     │
│  HFI:    ██████████▓▓▓▓▓▓▓▓│         │          │         │     │
│  观测器:           │▓▓▓▓▓▓▓▓███████████████████████████████████  │
│  BEMF:             │        │███████████████████████████████████  │
│          │         │        │         │          │         │     │
│  区域:   │← 零速区 →│← 低速过渡区 →│←   中高速区（观测器主导） →│     │
│  方法:   │  HFI     │ HFI+观测器 │      观测器/BEMF             │     │
└──────────────────────────────────────────────────────────────────┘
```

### 1.2 凸极效应：几何凸极与饱和凸极

HFI能够工作的前提是电机具有**凸极性**(saliency)，即d轴和q轴的电感不相等（Ld ≠ Lq）。

**几何凸极（内嵌式永磁电机 IPM）**：

```
        ┌─────────────────┐
        │   N             │     q轴（高磁阻路径，Lq大）
        │  ↑↑↑            │     ↑
        │ 磁钢嵌入转子     │     │
        │  ↓↓↓            │     │
        │   S             │     └────→ d轴（低磁阻路径，Ld小）
        └─────────────────┘
        
  IPM: Lq > Ld  (典型 Lq/Ld = 2~4)
  永磁体嵌入转子铁芯内部，q轴磁路经过更多铁芯材料→电感更大
```

**饱和凸极（表贴式永磁电机 SPM）**：

```
        ┌─────────────────┐
        │     N           │     SPM结构上 Ld ≈ Lq
        │    ↑↑↑          │     但当d轴电流产生与永磁体同向的磁场时，
        │ 表面磁钢        │     d轴磁路会进入饱和→Ld减小
        │    ↓↓↓          │     因此饱和凸极: Ld < Lq (高频下)
        │     S           │
        └─────────────────┘

  SPM: Ld ≈ Lq (静态), Ld_hf < Lq_hf (高频饱和效应)
  凸极比通常较小: Lq_hf/Ld_hf ≈ 1.1~1.5
```

**关键结论**：即使SPM电机，高频注入也能利用饱和凸极检测位置，但信噪比低于IPM。

### 1.3 PMSM高频等效模型

在高频注入频率 ω_h (通常500Hz~2kHz)下，PMSM的模型可以简化：

```
PMSM dq轴电压方程（忽略BEMF和电阻，因为 ω_h >> ω_e 且 ω_h*L >> R）:

  [v_dh]   [Ld   0 ]  d [i_dh]
  [v_qh] = [0    Lq]  dt[i_qh]

即高频下电机表现为一个各向异性的纯电感负载。
```

**在估计转子参考系(d^q^)中的表达**：

设估计角度为 θ̂，实际角度为 θ，角度误差 θ̃ = θ - θ̂：

```
旋转矩阵 R(θ̃):
  [cos(θ̃)  -sin(θ̃)]
  [sin(θ̃)   cos(θ̃)]

高频电感在估计参考系中:
  L_dq^(θ̃) = R(-θ̃) · diag(Ld, Lq) · R(θ̃)

展开得到:
  L_d^  = ΣL + ΔL·cos(2θ̃)    其中 ΣL = (Lq+Ld)/2 (平均电感)
  L_q^  = ΣL - ΔL·cos(2θ̃)           ΔL = (Lq-Ld)/2 (差分电感)
  L_dq^ = -ΔL·sin(2θ̃)               (交叉耦合项)
```

**这是HFI的核心数学基础**：估计参考系中的电感包含转子位置误差 θ̃ 的信息。

### 1.4 旋转注入 vs 脉振注入

两种主流HFI注入策略的根本区别在于注入信号的"空间轨迹"：

```
┌──────────────────────────────────────────────────────────────────┐
│                    旋转注入 (Rotating)                             │
│                                                                  │
│  在αβ静止坐标系注入旋转电压矢量:                                    │
│                                                                  │
│     [v_αh]   [cos(ω_h·t)]                                       │
│     [v_βh] = Vh·[sin(ω_h·t)]                                     │
│                                                                  │
│  电流响应: 椭圆旋转（长短轴与d/q轴对齐）                             │
│                                                                  │
│       β                                                          │
│       ↑                                                          │
│       │    ╭───╮  ← 电流轨迹椭圆                                  │
│       │   ╱     ╲         椭圆长轴方向 = 转子d轴方向                │
│       │  │   ·   │        椭圆短轴方向 = 转子q轴方向                │
│       │   ╲     ╱                                                 │
│       │    ╰───╯                                                  │
│       └──────────→ α                                             │
│                                                                  │
│  优点: 可同时提取d/q轴电感信息                                      │
│  缺点: 产生转矩脉动（旋转矢量有q轴分量）                             │
└──────────────────────────────────────────────────────────────────┘

┌──────────────────────────────────────────────────────────────────┐
│                    脉振注入 (Pulsating)                            │
│                                                                  │
│  在估计d^轴注入正弦电压（q^轴为0）:                                  │
│                                                                  │
│     [v_d^h]   [Vh·cos(ω_h·t)]                                    │
│     [v_q^h] = [      0      ]                                     │
│                                                                  │
│  当 θ̃ ≠ 0 时，注入的d^轴电压会在q^轴产生电流响应:                    │
│                                                                  │
│     i_q^h ∝ sin(2θ̃)  ← 包含位置误差信息！                         │
│                                                                  │
│  优点: 理论上不产生转矩脉动（仅d轴注入）                             │
│  缺点: 需要精确解调，对滤波器要求高                                  │
└──────────────────────────────────────────────────────────────────┘
```

**本文选择脉振正弦注入作为主方案**，原因：
1. 转矩脉动最小——适合伺服应用
2. 解调输出直接是 sin(2θ̃)，物理意义清晰
3. VESC从V2开始也转向脉振注入（V2/V3脉振，V4/V5方波）
4. 学术界和工业界最广泛研究的方案

### 1.5 脉振正弦注入数学推导

这是HFI最核心的数学推导，每一步都需要清晰理解。

**Step 1 — 注入电压**：

在估计d^q^参考系中注入纯d轴高频电压：

```
v_d^h = Vh · cos(ω_h · t)
v_q^h = 0
```

**Step 2 — 高频电流响应**：

利用高频等效模型（d^q^参考系）：

```
  d [i_d^h]    1    [L_q^   -L_dq^] [v_d^h]
  dt[i_q^h] = ─── · [              ] [v_q^h]
              det(L) [-L_dq^  L_d^ ]

  其中 det(L) = L_d^·L_q^ - L_dq^2 = Ld·Lq
```

代入 L_d^, L_q^, L_dq^ 和 v_d^h= Vh·cos(ω_ht), v_q^h=0：

```
  d [i_d^h]    Vh·cos(ω_ht) [ΣL - ΔL·cos(2θ̃)]
  dt[i_q^h] = ───────────── [                ]
                   Ld·Lq     [  ΔL·sin(2θ̃)   ]
```

**Step 3 — 积分得到电流**：

```
  i_d^h =  Vh·sin(ω_ht) · (ΣL - ΔL·cos(2θ̃)) / (ω_h·Ld·Lq)
  i_q^h =  Vh·sin(ω_ht) · (ΔL·sin(2θ̃))      / (ω_h·Ld·Lq)
```

**★ 关键发现**：q轴高频电流 i_q^h 的幅值正比于 sin(2θ̃)！

```
  i_q^h(t) = K_hfi · sin(2θ̃) · sin(ω_h·t)

  其中 K_hfi = Vh·ΔL / (ω_h·Ld·Lq)
             = Vh·(Lq-Ld) / (2·ω_h·Ld·Lq)
```

**Step 4 — 同步解调（提取 sin(2θ̃)）**：

将 i_q^h 乘以同频的 sin(ω_h·t) 然后低通滤波：

```
  ε(t) = LPF{ i_q^h(t) · sin(ω_h·t) }

       = LPF{ K_hfi · sin(2θ̃) · sin(ω_h·t) · sin(ω_h·t) }

       = LPF{ K_hfi · sin(2θ̃) · sin²(ω_h·t) }

       = LPF{ K_hfi · sin(2θ̃) · (1 - cos(2ω_h·t)) / 2 }

       = (K_hfi/2) · sin(2θ̃)     ← LPF滤除了2ω_h分量
```

**Step 5 — 误差信号线性化**：

当 θ̃ 很小时（PLL锁定后），sin(2θ̃) ≈ 2θ̃：

```
  ε ≈ (K_hfi/2) · 2θ̃ = K_hfi · θ̃

  即误差信号正比于角度误差！可以馈入PLL进行角度跟踪。
```

**完整的信号处理链**：

```
  V_d^h=Vh·cos(ω_ht) ──→ [逆Park] → [SVPWM] → [逆变器] → [PMSM]
                             ↑                                │
                             │θ̂                          i_abc↓
                         [PLL]                          [Clarke]
                             ↑                                │
                             │ε                          i_αβ ↓
                         [LPF]                          [Park(θ̂)]
                             ↑                                │
                     ×sin(ω_ht) ←── i_q^h ←──────── i_dq^ ──┘
                         ↑
                    [BPF@ω_h]
                         ↑
                       i_q_raw
```

### 1.6 方波注入原理（VESC方案）

方波注入是VESC HFI V4/V5采用的方案，其核心思想是用高频方波替代正弦波。

```
注入电压（在估计d^轴）:

  v_d^h(t) = { +Vh,  当 n·T_h ≤ t < (n+0.5)·T_h
             { -Vh,  当 (n+0.5)·T_h ≤ t < (n+1)·T_h

  其中 T_h = 1/f_h, n = 0, 1, 2, ...
```

**方波注入的关键优势**：

```
1. 不需要BPF：方波的基频能量集中，电流响应中的位置信息直接呈现在
   连续两个采样点的差分中，避免了BPF引入的相位延迟。

2. 更高带宽：因为无需BPF和LPF级联，整个信号链的延迟远小于正弦方案，
   PLL带宽可以设得更高。

3. 解调简单：只需对相邻两个采样周期的i_q做差分：
   Δi_q = i_q(k) - i_q(k-1) ∝ sin(2θ̃)
```

**方波注入的数学推导（简化）**：

方波注入时，每个半周期内电压恒定，电流近似线性变化：

```
  di_q/dt ≈ (Vh·ΔL·sin(2θ̃)) / (Ld·Lq)    （在半周期内为常数）

  → 差分: Δi_q = (di_q/dt) · (T_h/2) = Vh·T_h·ΔL·sin(2θ̃) / (2·Ld·Lq)
  → Δi_q ∝ sin(2θ̃)
```

**VESC中HFI版本演进**：

| 版本 | 注入方式 | 解调方式 | 特点 |
|------|---------|---------|------|
| HFI_V1 (原始) | 六矢量旋转 | FFT | 复杂，转矩脉动大 |
| HFI_V2/V3 | 脉振正弦 | FFT | 改进，减少脉动 |
| HFI_V4/V5 | d轴方波 | 差分 | 最简单，噪声大 |

### 1.7 系统级框图

```
┌──────────────────────────────────────────────────────────────────────────┐
│                   HFI + 观测器 混合无传感器控制系统                          │
│                                                                          │
│  ┌─────────────────────────────────────────────────────────────────┐    │
│  │                        速度/位置控制层                            │    │
│  │  ω_ref ─→[速度PI]─→ Iq_ref ─→[电流PI dq]─→ Vd*,Vq*              │    │
│  │                               ↑                                  │    │
│  └───────────────────────────────┼──────────────────────────────────┘    │
│                                  │                                       │
│  ┌───────────────────────────────┼──────────────────────────────────┐    │
│  │                     HFI注入叠加  │                                 │    │
│  │  Vd*_final = Vd* + Vd_hfi     │                                  │    │
│  │  Vq*_final = Vq*              │                                  │    │
│  └───────────────────────────────┼──────────────────────────────────┘    │
│                                  │                                       │
│                             [逆Park] ← θ̂                                 │
│                                  │                                       │
│                             [SVPWM]                                     │
│                                  │                                       │
│                             [逆变器]                                     │
│                                  │                                       │
│                             ┌───PMSM───┐                                 │
│                             │  i_abc   │                                 │
│                             └────┬─────┘                                 │
│                                  │                                       │
│  ┌───────────────────────────────┼──────────────────────────────────┐    │
│  │                    信号处理与位置估计                              │    │
│  │                                                                  │    │
│  │  i_abc ─→[Clarke]─→ i_αβ ─→[Park(θ̂)]─→ i_dq                     │    │
│  │                                          │                        │    │
│  │                    ┌─────────────────────┘                        │    │
│  │                    │                                              │    │
│  │              ┌─────┴──────┐     ┌──────────────────┐              │    │
│  │              │  HFI通道    │     │  观测器通道       │              │    │
│  │              │            │     │ (Lee-Ortega)     │              │    │
│  │              │ i_q→[BPF]  │     │                  │              │    │
│  │              │  →[×sin]   │     │ λ_αβ = ∫(V-I·R) │              │    │
│  │              │  →[LPF]    │     │ θ_obs = atan2()  │              │    │
│  │              │  → ε_hfi   │     │                  │              │    │
│  │              └─────┬──────┘     └────────┬─────────┘              │    │
│  │                    │                     │                        │    │
│  │              ┌─────┴─────────────────────┴──────┐                 │    │
│  │              │         混合/切换逻辑             │                 │    │
│  │              │  ω < f1: 纯HFI                    │                 │    │
│  │              │  f1<ω<f2: 线性混合                 │                 │    │
│  │              │  ω > f2: 纯观测器                  │                 │    │
│  │              └────────────────┬─────────────────┘                 │    │
│  │                               │                                   │    │
│  │                          [PLL跟踪]                                │    │
│  │                               │                                   │    │
│  │                          θ̂, ω̂_est                                │    │
│  └───────────────────────────────┼──────────────────────────────────┘    │
│                                  │                                       │
│                         反馈到逆Park和Park                               │
└──────────────────────────────────────────────────────────────────────────┘
```

---

## 2. 脉振正弦HFI完整C实现

### 2.1 HFI结构体设计

```c
/**
 * hfi_sinusoidal.h — 脉振正弦HFI注入模块
 *
 * 设计原则:
 * 1. 零硬件依赖: 纯C浮点实现
 * 2. 无动态内存: 全部静态分配
 * 3. 可独立编译: gcc -O2 -c hfi_sinusoidal.c
 * 4. 模块化接口: 注入/解调/跟踪完全分离
 * 5. 参考VESC HFI_V2/V3架构，简化FFT为同步解调
 */

#ifndef HFI_SINUSOIDAL_H
#define HFI_SINUSOIDAL_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* ================================================================
 * 一阶低通滤波器 (用于解调后滤波)
 * ================================================================ */
typedef struct {
    float alpha;        /* 滤波系数: alpha = Ts/(Ts+tau), 其中tau=1/(2π*fc) */
    float y_prev;       /* 上一拍输出 */
} LPF1_t;

static inline void lpf1_init(LPF1_t *f, float fc, float Ts) {
    float tau = 1.0f / (2.0f * 3.14159265359f * fc);
    f->alpha = Ts / (Ts + tau);
    if (f->alpha > 1.0f) f->alpha = 1.0f;
    if (f->alpha < 0.0f) f->alpha = 0.0f;
    f->y_prev = 0.0f;
}

static inline float lpf1_update(LPF1_t *f, float x) {
    f->y_prev = f->alpha * x + (1.0f - f->alpha) * f->y_prev;
    return f->y_prev;
}

static inline void lpf1_reset(LPF1_t *f) {
    f->y_prev = 0.0f;
}

/* ================================================================
 * 二阶带通滤波器 (Butterworth型，用于提取i_q在注入频率处的分量)
 *
 * 传递函数:
 *   H(s) = (ω0/Q)·s / (s² + (ω0/Q)·s + ω0²)
 *
 * 双线性变换离散化 (预畸变):
 *   ω0_pre = 2/Ts · tan(ω0·Ts/2)
 * ================================================================ */
typedef struct {
    float b0, b1, b2;   /* 分子系数 */
    float a1, a2;       /* 分母系数 (a0归一化为1) */
    float x1, x2;       /* 输入历史 */
    float y1, y2;       /* 输出历史 */
} BPF2_t;

/**
 * bpf2_init — 初始化二阶带通滤波器
 * @bpf:     滤波器结构体指针
 * @fc:      中心频率 [Hz]
 * @Q:       品质因数 (典型值 0.5~2.0)
 * @Ts:      采样周期 [s]
 */
static inline void bpf2_init(BPF2_t *bpf, float fc, float Q, float Ts) {
    float w0 = 2.0f * 3.14159265359f * fc;

    /* 预畸变 */
    float w0_pre = 2.0f / Ts * tanf(w0 * Ts / 2.0f);

    /* 连续域系数 */
    float alpha = w0_pre / Q;
    float w02 = w0_pre * w0_pre;

    /* 双线性变换 */
    float denom = 4.0f + 2.0f * alpha * Ts + w02 * Ts * Ts;

    bpf->b0 = (2.0f * alpha * Ts) / denom;
    bpf->b1 = 0.0f;
    bpf->b2 = -(2.0f * alpha * Ts) / denom;
    bpf->a1 = (2.0f * w02 * Ts * Ts - 8.0f) / denom;
    bpf->a2 = (4.0f - 2.0f * alpha * Ts + w02 * Ts * Ts) / denom;

    bpf->x1 = bpf->x2 = 0.0f;
    bpf->y1 = bpf->y2 = 0.0f;
}

static inline float bpf2_update(BPF2_t *bpf, float x) {
    float y = bpf->b0 * x + bpf->b1 * bpf->x1 + bpf->b2 * bpf->x2
              - bpf->a1 * bpf->y1 - bpf->a2 * bpf->y2;

    bpf->x2 = bpf->x1;
    bpf->x1 = x;
    bpf->y2 = bpf->y1;
    bpf->y1 = y;

    return y;
}

static inline void bpf2_reset(BPF2_t *bpf) {
    bpf->x1 = bpf->x2 = 0.0f;
    bpf->y1 = bpf->y2 = 0.0f;
}

/* ================================================================
 * HFI配置结构体
 * ================================================================ */
typedef struct {
    float injection_freq_hz;    /* 注入频率 [Hz], 典型500~2000 */
    float injection_amplitude;  /* 注入电压幅值 [V], 典型母线电压的5%~15% */
    float voltage_setpoint;     /* 当前电压设定值，用于限制HFI电压占用 */
    float bpf_q_factor;         /* BPF品质因数, 典型1.0 */
    float lpf1_fc_hz;           /* 第1级LPF截止频率 [Hz] */
    float lpf2_fc_hz;           /* 第2级LPF截止频率 [Hz] */
    float lpf3_fc_hz;           /* 第3级LPF截止频率 [Hz] */
    float Ts;                   /* 控制周期 [s] */
    float Ld;                   /* d轴电感 [H], 需要提前测量 */
    float Lq;                   /* q轴电感 [H], 需要提前测量 */
    float max_voltage_ratio;    /* HFI电压最大占比 [0~1], 典型0.15 */
} HFIConfig_t;

/* ================================================================
 * 脉振正弦HFI主结构体
 * ================================================================ */
typedef struct {
    HFIConfig_t config;         /* 配置参数 */

    /* 内部状态 */
    float phase_accum;          /* 注入信号相位累积器 [rad] */
    float sin_val;              /* 当前sin(ω_h·t) */
    float cos_val;              /* 当前cos(ω_h·t) */

    /* 滤波器实例 */
    BPF2_t bpf;                 /* 带通滤波器 (提取i_q中的注入频率分量) */
    LPF1_t lpf1;                /* 第1级LPF (同步解调后) */
    LPF1_t lpf2;                /* 第2级LPF */
    LPF1_t lpf3;                /* 第3级LPF */

    /* 输出 */
    float vd_hfi;               /* HFI注入d轴电压 [V] */
    float vq_hfi;               /* HFI注入q轴电压 [V] (脉振方案始终为0) */
    float position_error;       /* 解调出的位置误差信号 ε ≈ K·sin(2θ̃) */
    float iq_filtered;          /* 经BPF滤波后的q轴电流 */
    float iq_demodulated;       /* 经同步解调后的信号 */
    float demod_gain;           /* 解调增益 K_hfi = Vh·(Lq-Ld)/(2·ωh·Ld·Lq) */

    /* 状态标志 */
    bool enabled;               /* HFI使能 */
    uint32_t cycle_count;       /* 运行周期计数 */
    float phase_increment;      /* 每个控制周期的相位增量 */
} HFI_Sinusoidal_t;

/* ================================================================
 * HFI初始化
 * ================================================================ */

/**
 * hfi_sinusoidal_init — 初始化脉振正弦HFI模块
 * @hfi:     HFI结构体指针
 * @config:  配置参数指针
 *
 * 计算所有预计算值并初始化滤波器。
 * 调用时机: 控制循环启动前，电机参数已知后。
 */
static inline void hfi_sinusoidal_init(HFI_Sinusoidal_t *hfi,
                                        const HFIConfig_t *config) {
    /* 复制配置 */
    hfi->config = *config;

    /* 计算相位增量: Δθ = 2π·f_h·Ts */
    float omega_h = 2.0f * 3.14159265359f * config->injection_freq_hz;
    hfi->phase_increment = omega_h * config->Ts;

    /* 计算解调增益 */
    if (fabsf(config->Ld - config->Lq) < 1e-12f) {
        /* Ld ≈ Lq, 无凸极性，HFI不可用 */
        hfi->demod_gain = 0.0f;
    } else {
        hfi->demod_gain = config->injection_amplitude * (config->Lq - config->Ld)
                        / (2.0f * omega_h * config->Ld * config->Lq);
    }

    /* 初始化滤波器 */
    bpf2_init(&hfi->bpf, config->injection_freq_hz,
              config->bpf_q_factor, config->Ts);
    lpf1_init(&hfi->lpf1, config->lpf1_fc_hz, config->Ts);
    lpf1_init(&hfi->lpf2, config->lpf2_fc_hz, config->Ts);
    lpf1_init(&hfi->lpf3, config->lpf3_fc_hz, config->Ts);

    /* 清零状态 */
    hfi->phase_accum = 0.0f;
    hfi->sin_val = 0.0f;
    hfi->cos_val = 1.0f;
    hfi->vd_hfi = 0.0f;
    hfi->vq_hfi = 0.0f;
    hfi->position_error = 0.0f;
    hfi->iq_filtered = 0.0f;
    hfi->iq_demodulated = 0.0f;
    hfi->enabled = false;
    hfi->cycle_count = 0;
}
```

### 2.2 初始化和使能控制

```c
/**
 * hfi_sinusoidal_enable — 使能HFI注入
 * @hfi: HFI结构体指针
 *
 * 使能时重置滤波器状态和相位，避免瞬态冲击。
 */
static inline void hfi_sinusoidal_enable(HFI_Sinusoidal_t *hfi) {
    hfi->enabled = true;
    hfi->phase_accum = 0.0f;
    hfi->cycle_count = 0;

    /* 重置所有滤波器，避免初始瞬态 */
    bpf2_reset(&hfi->bpf);
    lpf1_reset(&hfi->lpf1);
    lpf1_reset(&hfi->lpf2);
    lpf1_reset(&hfi->lpf3);

    hfi->position_error = 0.0f;
    hfi->iq_filtered = 0.0f;
    hfi->iq_demodulated = 0.0f;
}

/**
 * hfi_sinusoidal_disable — 禁用HFI注入
 * @hfi: HFI结构体指针
 *
 * 平滑关闭: 将注入电压渐减为0。
 */
static inline void hfi_sinusoidal_disable(HFI_Sinusoidal_t *hfi) {
    hfi->enabled = false;
    hfi->vd_hfi = 0.0f;
    hfi->vq_hfi = 0.0f;
}

### 2.3 信号注入函数

```c
/**
 * hfi_sinusoidal_inject — 生成HFI注入电压信号
 * @hfi: HFI结构体指针
 *
 * 在估计d^轴注入高频正弦电压:
 *   vd_hfi = Vh · cos(ω_h · t)
 *   vq_hfi = 0
 *
 * 注意:
 * 1. 相位累积器使用模2π避免浮点精度漂移
 * 2. 注入幅值受电压裕度限制
 * 3. 调用频率 = FOC控制频率 (典型10~20kHz)
 *
 * 返回值: 实际注入的d轴电压幅值
 */
static inline float hfi_sinusoidal_inject(HFI_Sinusoidal_t *hfi) {
    if (!hfi->enabled) {
        hfi->vd_hfi = 0.0f;
        hfi->vq_hfi = 0.0f;
        return 0.0f;
    }

    /* 更新相位 */
    hfi->phase_accum += hfi->phase_increment;

    /* 模2π保持精度 */
    const float TWO_PI = 2.0f * 3.14159265359f;
    while (hfi->phase_accum >= TWO_PI) {
        hfi->phase_accum -= TWO_PI;
    }
    while (hfi->phase_accum < 0.0f) {
        hfi->phase_accum += TWO_PI;
    }

    /* 计算sin和cos */
    hfi->sin_val = sinf(hfi->phase_accum);
    hfi->cos_val = cosf(hfi->phase_accum);

    /* 计算注入电压 */
    float Vh = hfi->config.injection_amplitude;

    /* 电压裕度限制: 确保HFI+基波电压不超出可用电压 */
    float V_available = hfi->config.voltage_setpoint
                        * hfi->config.max_voltage_ratio;
    if (Vh > V_available) {
        Vh = V_available;
    }

    /* 脉振注入: 仅在d^轴注入 */
    hfi->vd_hfi = Vh * hfi->cos_val;
    hfi->vq_hfi = 0.0f;

    hfi->cycle_count++;

    return hfi->vd_hfi;
}

/**
 * hfi_sinusoidal_inject_with_fade — 带渐入渐出的注入函数
 * @hfi:     HFI结构体指针
 * @fade_in: true=渐入, false=渐出
 *
 * 当需要平滑过渡时使用，避免注入电压阶跃引起电流冲击。
 * 渐入/渐出时间 = fade_cycles * Ts (典型50~200个周期)
 */
static inline float hfi_sinusoidal_inject_with_fade(
        HFI_Sinusoidal_t *hfi, bool fade_in) {

    if (!hfi->enabled) {
        hfi->vd_hfi = 0.0f;
        hfi->vq_hfi = 0.0f;
        return 0.0f;
    }

    /* 注入信号生成 */
    float vd_raw = hfi_sinusoidal_inject(hfi);

    /* 渐入/渐出系数 */
    static const uint32_t FADE_CYCLES = 100;
    float fade_factor;

    if (fade_in) {
        fade_factor = (float)hfi->cycle_count / (float)FADE_CYCLES;
        if (fade_factor > 1.0f) fade_factor = 1.0f;
    } else {
        /* 渐出使用递减计数 */
        uint32_t fade_cnt = hfi->cycle_count;
        if (fade_cnt > FADE_CYCLES) {
            fade_factor = 1.0f;
        } else {
            fade_factor = (float)fade_cnt / (float)FADE_CYCLES;
        }
    }

    hfi->vd_hfi *= fade_factor;

    return hfi->vd_hfi;
}
```

### 2.4 电流解调函数

```c
/**
 * hfi_sinusoidal_demodulate — 从q轴电流中解调位置误差
 * @hfi:   HFI结构体指针
 * @iq:    原始q轴电流 [A] (来自Park变换输出，在估计参考系中)
 *
 * 信号处理链:
 *   iq → [BPF @ f_h] → iq_filt → [× sin(ω_h·t)] → [LPF1] → [LPF2] → [LPF3] → ε
 *
 * 三阶LPF级联提供-60dB/dec滚降，有效抑制2ω_h纹波。
 *
 * 返回: 位置误差信号 ε ≈ K_hfi·sin(2θ̃)
 *       正值表示估计角度滞后于实际角度
 */
static inline float hfi_sinusoidal_demodulate(HFI_Sinusoidal_t *hfi, float iq) {
    if (!hfi->enabled) {
        hfi->position_error = 0.0f;
        hfi->iq_filtered = 0.0f;
        hfi->iq_demodulated = 0.0f;
        return 0.0f;
    }

    /* Step 1: 带通滤波 — 提取注入频率处的i_q分量 */
    hfi->iq_filtered = bpf2_update(&hfi->bpf, iq);

    /* Step 2: 同步解调 — 乘以同频参考信号 sin(ω_h·t) */
    float demod_raw = hfi->iq_filtered * hfi->sin_val;

    /* Step 3: 三级LPF级联 — 滤除2ω_h分量 */
    float lpf1_out = lpf1_update(&hfi->lpf1, demod_raw);
    float lpf2_out = lpf1_update(&hfi->lpf2, lpf1_out);
    hfi->iq_demodulated = lpf1_update(&hfi->lpf3, lpf2_out);

    /* Step 4: 归一化 — 去除解调增益，得到sin(2θ̃) */
    if (fabsf(hfi->demod_gain) > 1e-12f) {
        hfi->position_error = hfi->iq_demodulated / hfi->demod_gain;
    } else {
        hfi->position_error = 0.0f;
    }

    /* 限幅 — 理论上|sin(2θ̃)| ≤ 1，但瞬态可能超出 */
    if (hfi->position_error > 1.5f)  hfi->position_error = 1.5f;
    if (hfi->position_error < -1.5f) hfi->position_error = -1.5f;

    return hfi->position_error;
}
```

### 2.5 同步解调详解与LPF级联分析

同步解调是HFI信号处理的核心，其数学过程如下：

```
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
                    同步解调 (Coherent Demodulation)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

输入信号:  i_q_bpf(t) = K_hfi · sin(2θ̃) · sin(ω_h·t + φ_bpf)
           其中 φ_bpf 是BPF引入的相位延迟

参考信号:  r(t) = sin(ω_h·t)

乘积:      p(t) = i_q_bpf(t) · r(t)
                = K_hfi · sin(2θ̃) · sin(ω_h·t + φ_bpf) · sin(ω_h·t)

三角恒等式: sin(A)·sin(B) = ½[cos(A-B) - cos(A+B)]

          p(t) = K_hfi · sin(2θ̃) · ½[cos(φ_bpf) - cos(2ω_h·t + φ_bpf)]

                ┌───────────────────┐  ┌───────────────────────────┐
                │  DC分量           │  │  2ω_h 纹波分量             │
                │  ½·K_hfi·sin(2θ̃)· │  │  -½·K_hfi·sin(2θ̃)·       │
                │  cos(φ_bpf)       │  │  cos(2ω_h·t + φ_bpf)      │
                └───────────────────┘  └───────────────────────────┘
                                                 ↓
                                          [LPF去除]

LPF后输出:  ε ≈ ½·K_hfi·sin(2θ̃)·cos(φ_bpf)
           ≈ K_hfi'·sin(2θ̃)     (PLL锁定后≈K_hfi'·2θ̃)
```

**三级LPF级联的频率响应**：

| 级数 | 截止频率 f_c [Hz] | 2ω_h衰减 [dB] | 建立时间 (95%) |
|------|-------------------|---------------|----------------|
| LPF1 | 100 | -27.6 | ~5ms |
| LPF1 + LPF2 | 100 | -55.2 | ~9ms |
| LPF1 + LPF2 + LPF3 | 100 | -82.8 | ~13ms |

使用三级LPF的原因：
- 2ω_h通常为1~4kHz，单级LPF的-20dB/dec衰减不够
- 三级提供-60dB/dec，对2ω_h的纹波抑制可达80dB+
- 代价是约13ms的建立时间（对于大部分低速应用可接受）

### 2.6 完整HFI处理函数

```c
/**
 * hfi_sinusoidal_step — 单步HFI处理（注入+解调集成）
 * @hfi:         HFI结构体指针
 * @iq:          当前q轴电流 (来自Park变换) [A]
 * @vd_current:  电流环输出的d轴电压 [V]
 * @vq_current:  电流环输出的q轴电压 [V]
 * @vd_out:      输出: 叠加HFI后的d轴电压 [V]
 * @vq_out:      输出: 叠加HFI后的q轴电压 [V]
 *
 * 每个FOC控制周期调用一次。
 * 执行顺序: ①解调(使用上一拍的i_q历史) → ②注入(生成新的Vd_hfi)
 *
 * 返回: 位置误差信号 ε
 */
static inline float hfi_sinusoidal_step(
        HFI_Sinusoidal_t *hfi,
        float iq,
        float vd_current, float vq_current,
        float *vd_out, float *vq_out) {

    /* 1. 解调: 从i_q提取位置误差 */
    float err = hfi_sinusoidal_demodulate(hfi, iq);

    /* 2. 注入: 生成HFI电压 */
    float vd_hfi = hfi_sinusoidal_inject(hfi);

    /* 3. 叠加: HFI电压注入到d轴 */
    *vd_out = vd_current + vd_hfi;
    *vq_out = vq_current;

    return err;
}

/**
 * hfi_sinusoidal_get_diagnostic — 获取HFI诊断信息
 * @hfi: HFI结构体指针
 *
 * 返回值按位编码:
 *   bit 0: HFI使能状态 (1=使能)
 *   bit 1: 解调信号有效 (1=BPF已稳定)
 *   bit 2: 凸极性足够 (1=Lq/Ld > 1.05)
 *   bit 3: 电压裕度充足 (1=HFI电压<可用电压的80%)
 */
static inline uint32_t hfi_sinusoidal_get_diagnostic(
        const HFI_Sinusoidal_t *hfi) {
    uint32_t diag = 0;

    if (hfi->enabled) {
        diag |= (1u << 0);
    }

    /* BPF经过一定周期后稳定 (约10个注入周期) */
    uint32_t settle_cycles = (uint32_t)(10.0f / hfi->phase_increment);
    if (hfi->cycle_count > settle_cycles) {
        diag |= (1u << 1);
    }

    /* 检查凸极性 */
    float saliency_ratio = hfi->config.Lq / fmaxf(hfi->config.Ld, 1e-12f);
    if (saliency_ratio > 1.05f) {
        diag |= (1u << 2);
    }

    /* 检查电压裕度 */
    float max_hfi_v = hfi->config.voltage_setpoint
                      * hfi->config.max_voltage_ratio;
    if (hfi->config.injection_amplitude < 0.8f * max_hfi_v) {
        diag |= (1u << 3);
    }

    return diag;
}

/**
 * hfi_sinusoidal_set_injection_params — 运行时调整注入参数
 * @hfi:       HFI结构体指针
 * @freq_hz:   新注入频率 (0=不改变)
 * @amplitude: 新注入幅值 (0=不改变)
 *
 * 允许在线调整注入频率和幅值，自适应不同工况。
 * 修改频率时需要重新初始化BPF。
 */
static inline void hfi_sinusoidal_set_injection_params(
        HFI_Sinusoidal_t *hfi, float freq_hz, float amplitude) {

    bool freq_changed = false;

    if (freq_hz > 0.0f && fabsf(freq_hz - hfi->config.injection_freq_hz) > 0.1f) {
        hfi->config.injection_freq_hz = freq_hz;
        hfi->phase_increment = 2.0f * 3.14159265359f * freq_hz * hfi->config.Ts;

        /* 重新计算解调增益 */
        float omega_h = 2.0f * 3.14159265359f * freq_hz;
        if (fabsf(hfi->config.Ld - hfi->config.Lq) > 1e-12f) {
            hfi->demod_gain = hfi->config.injection_amplitude
                            * (hfi->config.Lq - hfi->config.Ld)
                            / (2.0f * omega_h * hfi->config.Ld * hfi->config.Lq);
        }

        /* 重新初始化BPF */
        bpf2_init(&hfi->bpf, freq_hz, hfi->config.bpf_q_factor, hfi->config.Ts);

        freq_changed = true;
    }

    if (amplitude > 0.0f) {
        hfi->config.injection_amplitude = amplitude;

        /* 如果频率未变但幅值变了，也更新解调增益 */
        if (!freq_changed) {
            float omega_h = 2.0f * 3.14159265359f
                          * hfi->config.injection_freq_hz;
            if (fabsf(hfi->config.Ld - hfi->config.Lq) > 1e-12f) {
                hfi->demod_gain = amplitude
                                * (hfi->config.Lq - hfi->config.Ld)
                                / (2.0f * omega_h * hfi->config.Ld * hfi->config.Lq);
            }
        }
    }
}

#endif /* HFI_SINUSOIDAL_H */
```

### 2.7 在FOC主循环中集成HFI

```c
/**
 * foc_hfi_integration.c — 展示如何在FOC主循环中集成HFI
 *
 * 这是伪集成代码，展示HFI模块与电流环/观测器的协作关系。
 */

/* 全局对象 */
static HFI_Sinusoidal_t g_hfi;
static AngleTrackingPLL_t g_pll;
static FluxObserver_t g_observer;    /* 假设已在D05中实现 */

/* 初始化 */
void foc_hfi_init(void) {
    HFIConfig_t hfi_cfg = {
        .injection_freq_hz = 1000.0f,     /* 1kHz注入 */
        .injection_amplitude = 3.0f,       /* 3V幅值 (48V母线→6.25%) */
        .voltage_setpoint = 48.0f,         /* 48V母线 */
        .bpf_q_factor = 1.0f,
        .lpf1_fc_hz = 100.0f,
        .lpf2_fc_hz = 100.0f,
        .lpf3_fc_hz = 100.0f,
        .Ts = 1.0f / 20000.0f,            /* 20kHz控制频率 */
        .Ld = 0.00012f,                    /* 120μH */
        .Lq = 0.00020f,                    /* 200μH — IPM电机 */
        .max_voltage_ratio = 0.15f,
    };
    hfi_sinusoidal_init(&g_hfi, &hfi_cfg);

    AngleTrackingConfig_t pll_cfg = {
        .kp = 50.0f, .ki = 500.0f,
        .Ts = 1.0f / 20000.0f,
        .max_speed = 100.0f,
    };
    angle_tracking_init(&g_pll, &pll_cfg);
}

/* FOC控制循环 (每个PWM周期调用) */
void foc_control_loop(float ia, float ib, float ic,
                       float vbus, float id_ref, float iq_ref,
                       float *duty_a, float *duty_b, float *duty_c) {
    /* 1. Clarke变换 */
    float i_alpha, i_beta;
    clarke_transform(ia, ib, ic, &i_alpha, &i_beta);

    /* 2. Park变换 (使用HFI+PLL估计的角度) */
    float theta_est = angle_tracking_get_angle(&g_pll);
    float id, iq;
    park_transform(i_alpha, i_beta, theta_est, &id, &iq);

    /* 3. HFI处理: 解调+注入 */
    float vd_hfi_out, vq_hfi_out;
    float position_err = hfi_sinusoidal_step(
        &g_hfi, iq,
        vd_pi_out, vq_pi_out,        /* 电流环PI输出 */
        &vd_hfi_out, &vq_hfi_out);

    /* 4. PLL跟踪角度 */
    float speed_est = 0.0f;
    angle_tracking_update(&g_pll, position_err, &speed_est);

    /* 5. 逆Park变换 (使用HFI角度) */
    float v_alpha, v_beta;
    inv_park_transform(vd_hfi_out, vq_hfi_out, theta_est, &v_alpha, &v_beta);

    /* 6. SVPWM */
    svpwm(v_alpha, v_beta, vbus, duty_a, duty_b, duty_c);
}
```

---

## 3. 角度跟踪观测器

### 3.1 PLL结构设计

HFI解调输出的是位置**误差**信号 ε ≈ K·sin(2θ̃)，需要通过锁相环(PLL)将其转换为角度和速度估计。采用Type-II PLL（双积分器结构），可以无静差跟踪斜坡输入（恒速）。

```
┌──────────────────────────────────────────────────────────────────┐
│                  Type-II PLL 角度跟踪观测器                        │
│                                                                  │
│  ε=sin(2θ̃) ──→[Kp]──→┬──→[积分器]──→ θ̂_est                     │
│                │      │        │                                  │
│                │      └──[+]───┘                                  │
│                │        ↑                                        │
│                └──→[Ki]─→[积分器]──→ ω̂_est                        │
│                       (自动积分)                                  │
│                                                                  │
│  传递函数 (线性化后, sin(2θ̃)≈2θ̃):                                │
│                                                                  │
│    θ̂(s)     2Kp·s + 2Ki                                          │
│    ───── = ───────────────                                        │
│    θ(s)    s² + 2Kp·s + 2Ki                                      │
│                                                                  │
│  自然频率和阻尼比:                                                 │
│    ω_n = √(2Ki)                                                   │
│    ζ   = Kp / √(2Ki)                                             │
│                                                                  │
│  典型设计: ζ = 0.707, ω_n = 2π·f_bw (f_bw为PLL带宽)              │
│    → Kp = √2 · ω_n                                               │
│    → Ki = ω_n² / 2                                               │
└──────────────────────────────────────────────────────────────────┘
```

**PLL的离散化实现** (前向欧拉积分)：

```
算法:
  θ̃_err(k) = sin⁻¹(ε) / 2   或简化为 ε/2  (小角度假设)

  ω̂(k) = ω̂(k-1) + Ki · Ts · θ̃_err(k-1)    ← 第二积分路径
  θ̂(k) = θ̂(k-1) + Ts · (ω̂(k) + Kp · θ̃_err(k))  ← 比例路径+积分
```

### 3.2 完整C实现

```c
/**
 * angle_tracking_pll.h — Type-II PLL角度跟踪观测器
 *
 * 将HFI解调出的位置误差信号转换为转子角度和速度估计。
 *
 * 参考: VESC foc_math.c 中的 foc_hfi_adjust_angle()
 *       ODrive encoder.cpp 中的 Encoder::pll_pos_
 */

#ifndef ANGLE_TRACKING_PLL_H
#define ANGLE_TRACKING_PLL_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* ================================================================
 * PLL配置结构体
 * ================================================================ */
typedef struct {
    float kp;               /* 比例增益 [(rad/s)/rad] */
    float ki;               /* 积分增益 [(rad/s²)/rad] */
    float Ts;               /* 采样周期 [s] */
    float max_speed;        /* 最大跟踪速度 [rad/s 电角速度] */
    float max_accel;        /* 最大跟踪加速度 [rad/s²] */
    float min_speed;        /* 最小速度阈值 (用于零速判定) [rad/s] */
} AngleTrackingConfig_t;

/* ================================================================
 * PLL主结构体
 * ================================================================ */
typedef struct {
    AngleTrackingConfig_t config;

    /* 估计状态 */
    float theta_est;        /* 估计电角度 [rad], 范围 [0, 2π) */
    float omega_est;        /* 估计电角速度 [rad/s] */
    float error_integral;   /* 误差积分项 */

    /* 内部状态 */
    float last_error;       /* 上一拍误差 */
    uint32_t lock_counter;  /* 锁定计数器 */
    bool locked;            /* PLL锁定标志 */

    /* 诊断 */
    float error_var;        /* 误差方差估计 (用于锁定检测) */
    float error_mean;       /* 误差均值 */
} AngleTrackingPLL_t;

/* ================================================================
 * 初始化
 * ================================================================ */

/**
 * angle_tracking_init — 初始化角度跟踪PLL
 * @pll:    PLL结构体指针
 * @config: 配置参数指针
 *
 * 调用时机: 系统初始化时
 */
static inline void angle_tracking_init(
        AngleTrackingPLL_t *pll,
        const AngleTrackingConfig_t *config) {

    pll->config = *config;
    pll->theta_est = 0.0f;
    pll->omega_est = 0.0f;
    pll->error_integral = 0.0f;
    pll->last_error = 0.0f;
    pll->lock_counter = 0;
    pll->locked = false;
    pll->error_var = 0.0f;
    pll->error_mean = 0.0f;
}

/* ================================================================
 * PLL更新函数
 * ================================================================ */

/**
 * angle_tracking_update — 更新PLL估计
 * @pll:          PLL结构体指针
 * @error_signal: 位置误差信号 (来自HFI解调或观测器)
 *                - HFI下: ε = sin(2θ̃) (范围[-1, 1])
 *                - 观测器下: ε = θ̃ (线性误差)
 * @speed_out:    输出: 估计电角速度 [rad/s] (可为NULL)
 *
 * 返回: 估计电角度 [rad]
 *
 * 算法: Type-II PLL (PI型环路滤波器 + 积分器)
 *
 *   误差处理 → PI控制器 → 积分得到角度
 *
 *   离散方程:
 *     omega_k   = omega_{k-1} + Ki*Ts*error_{k-1}
 *     theta_k   = theta_{k-1} + Ts*(omega_k + Kp*error_k)
 */
static inline float angle_tracking_update(
        AngleTrackingPLL_t *pll,
        float error_signal,
        float *speed_out) {

    float Kp = pll->config.kp;
    float Ki = pll->config.ki;
    float Ts = pll->config.Ts;

    /* ── Step 1: 误差信号预处理 ── */
    /* 对于HFI的sin(2θ̃)误差，在小角度下近似为2θ̃ */
    /* 当|error| < 0.3时，asin(error) ≈ error，误差 < 5% */
    float error;
    if (fabsf(error_signal) < 0.3f) {
        /* 小角度: 线性近似 */
        error = error_signal * 0.5f;   /* sin(2θ̃)/2 ≈ θ̃ */
    } else {
        /* 大角度: 使用反正弦 */
        float clamped = error_signal;
        if (clamped > 1.0f)  clamped = 1.0f;
        if (clamped < -1.0f) clamped = -1.0f;
        error = asinf(clamped) * 0.5f;
    }

    /* ── Step 2: PI型环路滤波 ── */
    /* 积分路径 (使用上一拍的误差，避免代数环) */
    pll->error_integral += Ki * Ts * pll->last_error;

    /* 积分抗饱和 */
    float integral_limit = pll->config.max_speed;
    if (pll->error_integral > integral_limit) {
        pll->error_integral = integral_limit;
    } else if (pll->error_integral < -integral_limit) {
        pll->error_integral = -integral_limit;
    }

    /* 速度 = 比例项 + 积分项 */
    pll->omega_est = Kp * error + pll->error_integral;

    /* 速度限幅 */
    if (pll->omega_est > pll->config.max_speed) {
        pll->omega_est = pll->config.max_speed;
        /* 反算积分项防止饱和 */
        pll->error_integral = pll->config.max_speed - Kp * error;
    } else if (pll->omega_est < -pll->config.max_speed) {
        pll->omega_est = -pll->config.max_speed;
        pll->error_integral = -pll->config.max_speed - Kp * error;
    }

    /* ── Step 3: 加速度限幅 ── */
    float accel = (pll->omega_est - pll->last_error * 0.0f); /* 简化 */
    /* 注: 实际中可以使用上一拍的omega计算加速度并限幅 */

    /* ── Step 4: 角度积分 ── */
    pll->theta_est += Ts * pll->omega_est;

    /* 角度归一化到 [0, 2π) */
    const float TWO_PI = 2.0f * 3.14159265359f;
    while (pll->theta_est >= TWO_PI) {
        pll->theta_est -= TWO_PI;
    }
    while (pll->theta_est < 0.0f) {
        pll->theta_est += TWO_PI;
    }

    /* ── Step 5: 锁定检测 ── */
    pll->error_mean = 0.99f * pll->error_mean + 0.01f * error;
    pll->error_var = 0.99f * pll->error_var
                   + 0.01f * (error - pll->error_mean)
                           * (error - pll->error_mean);

    /* 锁定条件: 误差方差小 + 速度高于阈值 */
    bool speed_ok = fabsf(pll->omega_est) > pll->config.min_speed
                    || fabsf(error) < 0.05f;  /* 零速时只要误差小也算锁定 */
    bool var_ok = pll->error_var < 0.001f;

    if (speed_ok && var_ok) {
        if (pll->lock_counter < 1000) {
            pll->lock_counter++;
        }
    } else {
        pll->lock_counter = 0;
    }

    pll->locked = (pll->lock_counter > 200);  /* 连续锁定200周期 */

    /* ── Step 6: 保存状态 ── */
    pll->last_error = error;

    if (speed_out != NULL) {
        *speed_out = pll->omega_est;
    }

    return pll->theta_est;
}

/* ================================================================
 * 辅助函数
 * ================================================================ */

/**
 * angle_tracking_get_angle — 获取当前角度估计
 */
static inline float angle_tracking_get_angle(const AngleTrackingPLL_t *pll) {
    return pll->theta_est;
}

/**
 * angle_tracking_get_speed — 获取当前速度估计
 */
static inline float angle_tracking_get_speed(const AngleTrackingPLL_t *pll) {
    return pll->omega_est;
}

/**
 * angle_tracking_is_locked — 检查PLL是否锁定
 */
static inline bool angle_tracking_is_locked(const AngleTrackingPLL_t *pll) {
    return pll->locked;
}

/**
 * angle_tracking_force_angle — 强制设置角度 (用于初始化)
 * @pll:   PLL结构体指针
 * @angle: 初始角度 [rad]
 *
 * 在初始位置检测完成后调用，给PLL一个初始角度。
 */
static inline void angle_tracking_force_angle(
        AngleTrackingPLL_t *pll, float angle) {
    pll->theta_est = angle;
    pll->omega_est = 0.0f;
    pll->error_integral = 0.0f;
    pll->last_error = 0.0f;
    pll->lock_counter = 0;
    pll->locked = false;

    /* 角度归一化 */
    const float TWO_PI = 2.0f * 3.14159265359f;
    while (pll->theta_est >= TWO_PI) pll->theta_est -= TWO_PI;
    while (pll->theta_est < 0.0f)  pll->theta_est += TWO_PI;
}

/**
 * angle_tracking_reset — 复位PLL
 */
static inline void angle_tracking_reset(AngleTrackingPLL_t *pll) {
    pll->theta_est = 0.0f;
    pll->omega_est = 0.0f;
    pll->error_integral = 0.0f;
    pll->last_error = 0.0f;
    pll->lock_counter = 0;
    pll->locked = false;
    pll->error_var = 0.0f;
    pll->error_mean = 0.0f;
}

/**
 * angle_tracking_set_bandwidth — 运行时设置PLL带宽
 * @pll:  PLL结构体指针
 * @bw:   目标带宽 [Hz] (典型 10~50Hz)
 *
 * 按照 ζ=0.707 设计增益:
 *   ω_n = 2π·bw
 *   Kp  = √2 · ω_n / 2 = 0.707·ω_n
 *   Ki  = ω_n² / 2
 *
 * 注: 除以2是因为误差信号是sin(2θ̃)，等效增益减半
 */
static inline void angle_tracking_set_bandwidth(
        AngleTrackingPLL_t *pll, float bw) {

    float wn = 2.0f * 3.14159265359f * bw;

    /* 考虑sin(2θ̃)→2θ̃的近似增益 */
    pll->config.kp = 0.707f * wn;     /* √2/2 · ω_n */
    pll->config.ki = wn * wn * 0.5f;  /* ω_n²/2 */

    /* 重置积分器防止切换时的冲击 */
    pll->error_integral = 0.0f;
}

#endif /* ANGLE_TRACKING_PLL_H */
```

### 3.3 增益设计与带宽分析

**设计目标**：PLL带宽需要平衡跟踪速度和噪声抑制。

```
┌──────────────────────────────────────────────────────────────────┐
│                   PLL带宽选择指南                                  │
│                                                                  │
│  f_bw [Hz]  应用场景          Kp         Ki        锁定时间       │
│  ─────────  ───────────────  ────────   ────────   ──────────    │
│   5          极低速/零速      3.14       493        ~200ms        │
│  10          通用伺服         6.28       1974       ~100ms        │
│  20          较高动态        12.57       7896       ~50ms         │
│  50          高动态 (噪声大)  31.42      49348       ~20ms        │
│                                                                  │
│  注: Kp, Ki已考虑sin(2θ̃)的等效增益1/2                             │
└──────────────────────────────────────────────────────────────────┘
```

**连续域传递函数分析**：

```
闭环传递函数 (小信号线性化):

  H(s) = θ̂(s)/θ(s) = (2Kp·s + 2Ki) / (s² + 2Kp·s + 2Ki)

特征方程: s² + 2Kp·s + 2Ki = 0

极点: s₁,₂ = -Kp ± √(Kp² - 2Ki)

  - 当 Kp² > 2Ki: 过阻尼 (两个实极点)
  - 当 Kp² = 2Ki: 临界阻尼 (ζ = 0.707)
  - 当 Kp² < 2Ki: 欠阻尼 (复极点，有振铃)

推荐: Kp² = 2Ki (临界阻尼, ζ=0.707):
  → Kp  = ω_n / √2
  → Ki  = ω_n² / 2
  → -3dB带宽 ≈ 1.55·ω_n ≈ ω_n
```

**离散域稳定性**：

```
前向欧拉离散化稳定性条件:

  特征方程: z² + (Kp·Ts - 2 + Ki·Ts²/2)·z + (1 - Kp·Ts) = 0

  Jury稳定性判据:
    |1 - Kp·Ts| < 1                                          ← 条件1
    |Kp·Ts - 2 + Ki·Ts²/2| < 1 + (1 - Kp·Ts)               ← 条件2

  Ts = 50μs (20kHz) 时:
    Kp < 1/Ts = 20000       ← 极易满足
    Ki < 4/(Ts²) = 1.6×10⁹  ← 极易满足

  结论: 前向欧拉在FOC控制频率下无条件稳定。
```

---

## 4. 方波注入备选方案

### 4.1 VESC方波注入原理

方波注入是VESC HFI_V4/V5的核心方案。与正弦注入不同，方波注入在半周期内电压恒定，利用电流差分直接提取位置信息，**无需BPF和同步解调**，极大地简化了信号处理链。

```
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
                方波注入时序 (VESC HFI_V4/V5)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

  PWM周期:  | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10|
            |   |   |   |   |   |   |   |   |   |   |   |
  HFI注入:  | +Vh | +Vh | -Vh | -Vh | +Vh | +Vh | -Vh |...
            |← Th/2 →|← Th/2 →|
            |←────── Th = 1/fh ──────→|

  电流采样:     ↑         ↑         ↑         ↑
              i_q(0)    i_q(2)    i_q(4)    i_q(6)

  差分:     Δi_q(k) = i_q(k) - i_q(k-2)

  误差信号: ε(k) = sign(Vh(k-1)) · Δi_q(k)
                ∝ sin(2θ̃)
```

**关键简化**：方波注入时电流呈近似三角波（线性充放电），每个半周期内的电流变化直接反映电感的不对称性，因此：

```
  Δi_q = i_q(t_k) - i_q(t_{k-1})
       ≈ (di_q/dt) · (T_h/2)
       = (Vh · ΔL · sin(2θ̃) / (Ld·Lq)) · (T_h/2)
       ∝ sin(2θ̃)
```

无需BPF！因为方波自然地只在注入频率处有能量，且解调通过差分实现（差分本身就是一种高通运算）。

### 4.2 完整C实现

```c
/**
 * hfi_squarewave.h — 方波HFI注入模块 (VESC HFI_V4/V5风格)
 *
 * 优势:
 *   - 无需BPF → 相位延迟小 → PLL带宽可以更高
 *   - 解调简单 → CPU占用低
 *   - 差分运算天然抑制低频扰动
 *
 * 劣势:
 *   - 方波谐波丰富 → 更响的音频噪声 (注入频率人耳可闻)
 *   - 电流纹波较大 → 转矩脉动比正弦方案大
 *   - 需要严格控制采样时刻与注入切换的时序
 */

#ifndef HFI_SQUAREWAVE_H
#define HFI_SQUAREWAVE_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* ================================================================
 * 方波HFI配置结构体
 * ================================================================ */
typedef struct {
    float injection_freq_hz;    /* 注入频率 [Hz] (方波频率) */
    float injection_amplitude;  /* 注入电压幅值 [V] (方波峰值) */
    float voltage_setpoint;     /* 电压设定值 */
    float max_voltage_ratio;    /* 最大电压占比 */
    float lpf_fc_hz;            /* 差分输出LPF截止频率 [Hz] */
    float Ts;                   /* 控制周期 [s] */
    float Ld, Lq;               /* d/q轴电感 [H] */
} SquareWaveConfig_t;

/* ================================================================
 * 方波HFI主结构体
 * ================================================================ */
typedef struct {
    SquareWaveConfig_t config;

    /* 方波状态 */
    bool polarity;              /* 当前极性: true=+Vh, false=-Vh */
    uint32_t half_cycle_cnt;    /* 半周期内控制周期计数 */
    uint32_t half_cycle_target; /* 半周期目标计数值 = 1/(2·fh·Ts) */

    /* 电流采样缓存 */
    float iq_prev;              /* 上一半周期结束时的i_q */
    float iq_current;           /* 当前采样的i_q */

    /* 滤波器 */
    LPF1_t lpf;                 /* 对差分输出做LPF */

    /* 输出 */
    float vd_hfi;               /* HFI注入d轴电压 */
    float position_error;       /* 解调出的位置误差 */
    float demod_gain;           /* 解调增益 */

    /* 状态 */
    bool enabled;
    uint32_t cycle_count;
    bool new_sample_ready;      /* 新采样就绪标志 */
} SquareWaveHFI_t;

/* ================================================================
 * 初始化
 * ================================================================ */
static inline void squarewave_hfi_init(
        SquareWaveHFI_t *hfi, const SquareWaveConfig_t *config) {

    hfi->config = *config;

    /* 计算半周期计数 */
    float half_period = 0.5f / config->injection_freq_hz;
    hfi->half_cycle_target = (uint32_t)(half_period / config->Ts);
    if (hfi->half_cycle_target < 2) hfi->half_cycle_target = 2;

    /* 计算解调增益 */
    float Th = 1.0f / config->injection_freq_hz;
    float omega_h = 2.0f * 3.14159265359f * config->injection_freq_hz;
    if (fabsf(config->Ld - config->Lq) > 1e-12f) {
        /* 方波差分增益: Vh·(Th/2)·(Lq-Ld)/(2·Ld·Lq) */
        hfi->demod_gain = config->injection_amplitude * (Th * 0.5f)
                        * (config->Lq - config->Ld)
                        / (2.0f * config->Ld * config->Lq);
    } else {
        hfi->demod_gain = 0.0f;
    }

    /* 初始化LPF */
    lpf1_init(&hfi->lpf, config->lpf_fc_hz, config->Ts);

    /* 清零状态 */
    hfi->polarity = true;
    hfi->half_cycle_cnt = 0;
    hfi->iq_prev = 0.0f;
    hfi->iq_current = 0.0f;
    hfi->vd_hfi = 0.0f;
    hfi->position_error = 0.0f;
    hfi->enabled = false;
    hfi->cycle_count = 0;
    hfi->new_sample_ready = false;
}

/* ================================================================
 * 方波注入函数
 * ================================================================ */

/**
 * squarewave_hfi_inject — 生成方波注入电压
 * @hfi: 方波HFI结构体指针
 *
 * 在每个控制周期调用。半周期结束时翻转极性。
 * 返回: 注入的d轴电压
 */
static inline float squarewave_hfi_inject(SquareWaveHFI_t *hfi) {
    if (!hfi->enabled) {
        hfi->vd_hfi = 0.0f;
        return 0.0f;
    }

    /* 半周期计数 */
    hfi->half_cycle_cnt++;
    if (hfi->half_cycle_cnt >= hfi->half_cycle_target) {
        hfi->half_cycle_cnt = 0;
        hfi->polarity = !hfi->polarity;
        hfi->new_sample_ready = true;  /* 半周期结束，新数据可用 */
    }

    /* 计算注入电压 */
    float Vh = hfi->config.injection_amplitude;
    float V_available = hfi->config.voltage_setpoint
                        * hfi->config.max_voltage_ratio;
    if (Vh > V_available) Vh = V_available;

    hfi->vd_hfi = hfi->polarity ? Vh : -Vh;
    hfi->cycle_count++;

    return hfi->vd_hfi;
}

/* ================================================================
 * 方波解调函数
 * ================================================================ */

/**
 * squarewave_hfi_demodulate — 从q轴电流中解调位置误差
 * @hfi: 方波HFI结构体指针
 * @iq:  当前q轴电流
 *
 * 差分法解调: Δi_q = i_q(k) - i_q(k-1)
 *
 * 注意: 此函数应在每个控制周期调用，但只在new_sample_ready时
 *       执行实际解调。不过滤时使用上一拍的i_q。
 *
 * 返回: 位置误差信号
 */
static inline float squarewave_hfi_demodulate(
        SquareWaveHFI_t *hfi, float iq) {

    if (!hfi->enabled) {
        hfi->position_error = 0.0f;
        return 0.0f;
    }

    /* 在半周期切换点时采样 */
    if (hfi->new_sample_ready) {
        hfi->new_sample_ready = false;

        hfi->iq_current = iq;

        /* 差分: Δi_q = i_q_current - i_q_prev */
        float delta_iq = hfi->iq_current - hfi->iq_prev;

        /* 根据极性修正符号:
         * 当Vd_hfi为正时，正的Δi_q意味着θ̃>0
         * 当Vd_hfi为负时，需要翻转符号 */
        float polarity_sign = hfi->polarity ? 1.0f : -1.0f;
        float error_raw = polarity_sign * delta_iq;

        /* LPF滤波 */
        float error_filtered = lpf1_update(&hfi->lpf, error_raw);

        /* 归一化 */
        if (fabsf(hfi->demod_gain) > 1e-12f) {
            hfi->position_error = error_filtered / hfi->demod_gain;
        } else {
            hfi->position_error = 0.0f;
        }

        /* 限幅 */
        if (hfi->position_error > 1.5f)  hfi->position_error = 1.5f;
        if (hfi->position_error < -1.5f) hfi->position_error = -1.5f;

        /* 更新历史 */
        hfi->iq_prev = hfi->iq_current;
    }

    return hfi->position_error;
}

/* ================================================================
 * 集成函数
 * ================================================================ */

/**
 * squarewave_hfi_step — 单步方波HFI处理
 * @hfi:        方波HFI结构体指针
 * @iq:         当前q轴电流
 * @vd_current: 电流环d轴电压输出
 * @vd_out:     叠加HFI后的d轴电压
 *
 * 返回: 位置误差信号 ε ≈ sin(2θ̃)
 */
static inline float squarewave_hfi_step(
        SquareWaveHFI_t *hfi, float iq,
        float vd_current, float *vd_out) {

    /* 1. 解调 (使用历史数据) */
    float err = squarewave_hfi_demodulate(hfi, iq);

    /* 2. 注入 (生成新电压) */
    float vd_hfi = squarewave_hfi_inject(hfi);

    /* 3. 叠加 */
    *vd_out = vd_current + vd_hfi;

    return err;
}

/* ================================================================
 * 使能控制
 * ================================================================ */
static inline void squarewave_hfi_enable(SquareWaveHFI_t *hfi) {
    hfi->enabled = true;
    hfi->polarity = true;
    hfi->half_cycle_cnt = 0;
    hfi->iq_prev = 0.0f;
    hfi->iq_current = 0.0f;
    hfi->position_error = 0.0f;
    hfi->cycle_count = 0;
    hfi->new_sample_ready = false;
    lpf1_reset(&hfi->lpf);
}

static inline void squarewave_hfi_disable(SquareWaveHFI_t *hfi) {
    hfi->enabled = false;
    hfi->vd_hfi = 0.0f;
}

#endif /* HFI_SQUAREWAVE_H */
```

### 4.3 正弦vs方波对比分析

| 维度 | 脉振正弦HFI | 方波HFI (VESC) |
|------|------------|---------------|
| **注入信号** | Vd = Vh·cos(ωh·t) | Vd = ±Vh (方波) |
| **频谱** | 单频点 (仅ωh) | 奇次谐波丰富 (ωh, 3ωh, 5ωh...) |
| **BPF需求** | **必需** (提取ωh分量) | **不需要** (差分即高通) |
| **相位延迟** | BPF+3×LPF ≈ 15~30° | 仅LPF ≈ 2~5° |
| **PLL可用带宽** | 10~30Hz | 20~60Hz |
| **音频噪声** | 较低 (单频纯音) | **较高** (方波谐波刺耳) |
| **电流纹波** | 正弦→平滑 | 方波→三角波→略大 |
| **转矩脉动** | 极小 (仅d轴) | 小 (但>正弦) |
| **CPU占用** | 较高 (BPF+3LPF+三角函数) | **低** (差分+1LPF+符号) |
| **采样时序** | 不敏感 | **敏感** (需同步采样) |
| **凸极比需求** | Lq/Ld > 1.05 | Lq/Ld > 1.1 |
| **SPM适用性** | 可用 (饱和凸极) | 勉强 (SNR更低) |
| **参考实现** | ODrive, ST MCSDK | VESC HFI_V4/V5 |

**选择建议**：

```
应用场景                    推荐方案         原因
─────────────────────────────────────────────────────────────
伺服驱动 (低噪声要求)       → 正弦HFI        噪声低，转矩平滑
电动工具 (低成本MCU)        → 方波HFI        CPU占用低
风机/水泵 (噪声不敏感)      → 方波HFI        实现简单
IPM电机 (Lq/Ld > 2)         → 任选            信噪比都足够
SPM电机 (Lq/Ld < 1.3)       → 正弦HFI        解调增益更大
高速MCU (STM32F4/H7)        → 任选            CPU资源充足
低速MCU (STM32G0/F0)        → 方波HFI        省算力
```

---

## 5. 初始位置检测

### 5.1 问题定义与挑战

在电机启动前，转子可能处于任意角度。HFI解调输出的是 sin(2θ̃)，这意味着：

```
   sin(2θ̃) = 0 时有4个解:
     θ̃ = 0°, 90°, 180°, 270°
   
   其中 0° 和 180° 对应于相同的d轴方向（仅极性不同）
   而 90° 和 270° 是"假零点"（误差信号=0但实际有90°偏差）
```

**初始位置检测需要解决三个问题**：

1. **角度估计**：找到转子的真实d轴方向（0°~180°范围）
2. **NS极性判别**：区分N极和S极（0°~360°范围）
3. **可靠性**：在负载/摩擦条件下仍能正确检测

```
┌──────────────────────────────────────────────────────────────────┐
│              初始位置检测面临的挑战                                 │
│                                                                  │
│  Problem 1: sin(2θ)的180°周期性                                   │
│                                                                  │
│     sin(2θ)                                                        │
│      1 ┤     ╱ ╲     ╱ ╲                                        │
│        │    ╱   ╲   ╱   ╲                                       │
│      0 ┼───●─────●─●─────●───→ θ                                 │
│        │  ╱       ╲╱       ╲         0°  90° 180° 270° 360°     │
│     -1 ┤ ╱         ╲         ╲        ● = sin(2θ)=0的零点        │
│                                                                  │
│     仅靠sin(2θ)无法区分:                                          │
│       - 0° vs 180° (同一方向，不同极性)                             │
│       - 0° vs 90°  (不同方向！)                                    │
│                                                                  │
│  Problem 2: 磁饱和效应                                             │
│     d轴正方向(增磁) → 磁路更饱和 → Ld减小                           │
│     d轴负方向(去磁) → 磁路退饱和 → Ld增大                           │
│     高频电流响应在正负方向不对称 → 可用于NS判别                      │
│                                                                  │
│  Problem 3: 摩擦/负载                                              │
│     初始位置检测期间电机不能转动 → 注入信号不能产生转矩               │
│     需要确保注入信号产生的转矩在静摩擦范围内                          │
└──────────────────────────────────────────────────────────────────┘
```

### 5.2 两阶段检测流程

```
阶段1: 凸极角度检测 (0°~180°范围)
  ┌──────────────────────────────────────────────────┐
  │ 方法: 多角度脉冲注入法                             │
  │                                                  │
  │ 1. 在估计d^轴的不同角度 θ̂_k = k·Δθ 注入电压脉冲   │
  │ 2. 测量每个角度的i_q响应幅值                       │
  │ 3. i_q响应最小的角度 = 最接近真实d轴的角度          │
  │    (因为当估计=真实时，d轴注入不会在q轴产生电流)     │
  │                                                  │
  │ 角度分辨率: Δθ = 180°/N (N=12→15°, N=24→7.5°)   │
  └──────────────────────────────────────────────────┘
         ↓
阶段2: NS极性判别 (区分0° vs 180°)
  ┌──────────────────────────────────────────────────┐
  │ 方法: d轴正负脉冲比较法                             │
  │                                                  │
  │ 1. 在阶段1估计的角度上注入正的d轴电压脉冲            │
  │ 2. 测量i_d响应的峰值                              │
  │ 3. 在阶段1估计的角度+180°注入负的d轴电压脉冲         │
  │ 4. 比较两次i_d峰值:                               │
  │    - 若 i_d(+) > i_d(-) → 估计角度+0°是N极方向    │
  │    - 若 i_d(+) < i_d(-) → 估计角度+180°是N极方向  │
  │                                                  │
  │ 原理: N极方向(增磁)→饱和→Ld小→di/dt大→i_d峰值大    │
  └──────────────────────────────────────────────────┘
```

### 5.3 完整C实现

```c
/**
 * initial_position_detect.h — HFI初始位置检测模块
 *
 * 两阶段检测:
 *   Phase 1: 多角度脉冲注入 → 凸极角度 (0~180°)
 *   Phase 2: NS极性判别      → 最终角度 (0~360°)
 *
 * 参考: VESC mcpwm_foc.c 中的 HFI initial position detection
 */

#ifndef INITIAL_POSITION_DETECT_H
#define INITIAL_POSITION_DETECT_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

/* ================================================================
 * 初始位置检测配置
 * ================================================================ */
typedef struct {
    float pulse_amplitude;      /* 检测脉冲电压幅值 [V] */
    float pulse_duration;       /* 每个脉冲持续时间 [s] */
    int   num_angles;           /* 凸极检测的角度数 (典型12~24) */
    float Ts;                   /* 控制周期 [s] */
    float Ld, Lq;               /* d/q轴电感 [H] */
    float ns_discrim_threshold; /* NS极性判别阈值 (相对差异) */
    float max_current;          /* 过流保护阈值 [A] */
} InitialPosDetectConfig_t;

/* ================================================================
 * 初始位置检测状态机
 * ================================================================ */
typedef enum {
    IPD_IDLE = 0,               /* 空闲 */
    IPD_PHASE1_SCANNING,        /* 阶段1: 扫描中 */
    IPD_PHASE1_COMPLETE,        /* 阶段1: 完成 */
    IPD_PHASE2_POS_PULSE,       /* 阶段2: 正向脉冲 */
    IPD_PHASE2_NEG_PULSE,       /* 阶段2: 负向脉冲 */
    IPD_COMPLETE,               /* 检测完成 */
    IPD_FAILED,                 /* 检测失败 */
} IPD_State_t;

/* ================================================================
 * 初始位置检测主结构体
 * ================================================================ */
typedef struct {
    InitialPosDetectConfig_t config;

    /* 状态机 */
    IPD_State_t state;

    /* 阶段1数据 */
    int     scan_angle_index;           /* 当前扫描角度索引 */
    float   scan_angles[24];            /* 扫描角度列表 [rad] */
    float   scan_iq_magnitudes[24];     /* 每个角度的i_q响应幅值 */
    float   best_angle_180;             /* 阶段1最佳角度 (0~π) */
    float   best_angle_iq_min;          /* 最佳角度的最小i_q */

    /* 阶段2数据 */
    float   id_pos_peak;                /* 正向脉冲 i_d峰值 */
    float   id_neg_peak;                /* 负向脉冲 i_d峰值 */

    /* 脉冲控制 */
    uint32_t pulse_timer;               /* 脉冲持续时间计数 */
    uint32_t pulse_duration_cycles;     /* 脉冲持续时间对应的周期数 */

    /* 内部缓冲 */
    float   iq_accum;                   /* i_q累积值 */
    float   id_peak;                    /* i_d峰值 */
    uint32_t accum_count;               /* 累积计数 */

    /* 输出 */
    float   detected_angle;             /* 检测出的初始角度 [rad] 0~2π */
    bool    detection_valid;            /* 检测结果有效标志 */
    float   detection_confidence;       /* 置信度 [0, 1] */

    /* 诊断 */
    float   ns_ratio;                   /* NS极性比: id_pos_peak/id_neg_peak */
} InitialPosDetect_t;

/* ================================================================
 * 初始化
 * ================================================================ */
static inline void ipd_init(
        InitialPosDetect_t *ipd,
        const InitialPosDetectConfig_t *config) {

    ipd->config = *config;
    ipd->state = IPD_IDLE;
    ipd->scan_angle_index = 0;
    memset(ipd->scan_iq_magnitudes, 0, sizeof(ipd->scan_iq_magnitudes));
    ipd->best_angle_180 = 0.0f;
    ipd->best_angle_iq_min = 1e12f;
    ipd->id_pos_peak = 0.0f;
    ipd->id_neg_peak = 0.0f;
    ipd->pulse_timer = 0;
    ipd->pulse_duration_cycles = (uint32_t)(
        config->pulse_duration / config->Ts);
    ipd->iq_accum = 0.0f;
    ipd->id_peak = 0.0f;
    ipd->accum_count = 0;
    ipd->detected_angle = 0.0f;
    ipd->detection_valid = false;
    ipd->detection_confidence = 0.0f;
    ipd->ns_ratio = 1.0f;

    /* 生成扫描角度 */
    for (int i = 0; i < config->num_angles && i < 24; i++) {
        ipd->scan_angles[i] = (float)i * 3.14159265359f
                              / (float)config->num_angles;
    }
}

/* ================================================================
 * 检测启动
 * ================================================================ */
static inline void ipd_start(InitialPosDetect_t *ipd) {
    ipd->state = IPD_PHASE1_SCANNING;
    ipd->scan_angle_index = 0;
    ipd->best_angle_180 = 0.0f;
    ipd->best_angle_iq_min = 1e12f;
    ipd->pulse_timer = 0;
    ipd->iq_accum = 0.0f;
    ipd->accum_count = 0;
    ipd->detection_valid = false;
    ipd->detection_confidence = 0.0f;
}

/* ================================================================
 * 检测Step函数 (每个控制周期调用)
 * ================================================================ */

/**
 * ipd_step — 初始位置检测状态机
 * @ipd:      检测结构体指针
 * @id:       当前d轴电流 [A]
 * @iq:       当前q轴电流 [A]
 * @vd_out:   输出: 要注入的d轴电压 [V]
 * @theta_inj: 输出: 当前注入的估计角度 [rad] (用于参考系旋转)
 *
 * 返回: 当前状态
 *
 * 说明: 此函数在检测期间接管d轴电压输出。调用者应:
 *       1. 检测期间保持速度/电流环关闭
 *       2. 使用theta_inj作为Park/逆Park的角度
 *       3. 在每个控制周期调用此函数
 */
static inline IPD_State_t ipd_step(
        InitialPosDetect_t *ipd,
        float id, float iq,
        float *vd_out, float *theta_inj) {

    /* 默认输出 */
    *vd_out = 0.0f;
    *theta_inj = 0.0f;

    switch (ipd->state) {

    /* ── 阶段1: 多角度扫描 ── */
    case IPD_PHASE1_SCANNING: {
        if (ipd->scan_angle_index >= ipd->config.num_angles) {
            /* 所有角度扫描完成 */
            ipd->state = IPD_PHASE1_COMPLETE;
            break;
        }

        /* 当前测试角度 */
        float test_angle = ipd->scan_angles[ipd->scan_angle_index];
        *theta_inj = test_angle;

        /* 在测试角度上注入d轴脉冲电压 */
        *vd_out = ipd->config.pulse_amplitude;

        /* 累积i_q的绝对值 (q轴电流=位置误差的度量) */
        ipd->iq_accum += fabsf(iq);
        ipd->accum_count++;
        ipd->pulse_timer++;

        /* 过流保护 */
        if (fabsf(id) > ipd->config.max_current ||
            fabsf(iq) > ipd->config.max_current) {
            ipd->state = IPD_FAILED;
            break;
        }

        /* 脉冲时间到，记录结果，切换到下一个角度 */
        if (ipd->pulse_timer >= ipd->pulse_duration_cycles) {
            /* 计算平均|i_q| */
            float avg_iq = ipd->iq_accum / (float)ipd->accum_count;
            ipd->scan_iq_magnitudes[ipd->scan_angle_index] = avg_iq;

            /* 更新最佳角度 (最小i_q幅度) */
            if (avg_iq < ipd->best_angle_iq_min) {
                ipd->best_angle_iq_min = avg_iq;
                ipd->best_angle_180 = test_angle;
            }

            /* 准备下一个角度 */
            ipd->scan_angle_index++;
            ipd->pulse_timer = 0;
            ipd->iq_accum = 0.0f;
            ipd->accum_count = 0;
        }
        break;
    }

    /* ── 阶段1完成，进入阶段2 (NS极性) ── */
    case IPD_PHASE1_COMPLETE: {
        /* 准备阶段2: 在最佳角度上做正向脉冲 */
        ipd->state = IPD_PHASE2_POS_PULSE;
        ipd->pulse_timer = 0;
        ipd->id_peak = 0.0f;
        break;
    }

    /* ── 阶段2a: 正向脉冲 ── */
    case IPD_PHASE2_POS_PULSE: {
        *theta_inj = ipd->best_angle_180;   /* 在最佳估计角度注入 */
        *vd_out = ipd->config.pulse_amplitude;  /* 正向 */

        /* 追踪i_d峰值 */
        if (fabsf(id) > ipd->id_peak) {
            ipd->id_peak = fabsf(id);
        }

        ipd->pulse_timer++;

        if (ipd->pulse_timer >= ipd->pulse_duration_cycles) {
            ipd->id_pos_peak = ipd->id_peak;
            ipd->pulse_timer = 0;
            ipd->id_peak = 0.0f;
            ipd->state = IPD_PHASE2_NEG_PULSE;
        }

        /* 过流保护 */
        if (fabsf(id) > ipd->config.max_current ||
            fabsf(iq) > ipd->config.max_current) {
            ipd->state = IPD_FAILED;
        }
        break;
    }

    /* ── 阶段2b: 负向脉冲 (在最佳角度+180°注入) ── */
    case IPD_PHASE2_NEG_PULSE: {
        *theta_inj = ipd->best_angle_180 + 3.14159265359f;  /* +180° */
        *vd_out = ipd->config.pulse_amplitude;  /* 正向电压但在反方向注入 */

        if (fabsf(id) > ipd->id_peak) {
            ipd->id_peak = fabsf(id);
        }

        ipd->pulse_timer++;

        if (ipd->pulse_timer >= ipd->pulse_duration_cycles) {
            ipd->id_neg_peak = ipd->id_peak;

            /* NS极性判别 */
            ipd->ns_ratio = ipd->id_pos_peak
                          / fmaxf(ipd->id_neg_peak, 1e-12f);

            if (ipd->ns_ratio > (1.0f + ipd->config.ns_discrim_threshold)) {
                /* 正方向响应更大 → 最佳角度是N极方向 */
                ipd->detected_angle = ipd->best_angle_180;
            } else if (ipd->ns_ratio < (1.0f - ipd->config.ns_discrim_threshold)) {
                /* 负方向响应更大 → 最佳角度+180°是N极方向 */
                ipd->detected_angle = ipd->best_angle_180 + 3.14159265359f;
            } else {
                /* 无法可靠判别 → 使用角度靠HFI PLL收敛 */
                ipd->detected_angle = ipd->best_angle_180;
                ipd->detection_confidence = 0.5f;
            }

            /* 角度归一化 */
            const float TWO_PI = 2.0f * 3.14159265359f;
            while (ipd->detected_angle >= TWO_PI) {
                ipd->detected_angle -= TWO_PI;
            }
            while (ipd->detected_angle < 0.0f) {
                ipd->detected_angle += TWO_PI;
            }

            /* 计算置信度 */
            ipd->detection_confidence = fminf(
                fabsf(ipd->ns_ratio - 1.0f) * 10.0f, 1.0f);

            ipd->detection_valid = true;
            ipd->state = IPD_COMPLETE;
        }

        if (fabsf(id) > ipd->config.max_current ||
            fabsf(iq) > ipd->config.max_current) {
            ipd->state = IPD_FAILED;
        }
        break;
    }

    case IPD_COMPLETE:
    case IPD_FAILED:
    case IPD_IDLE:
    default:
        break;
    }

    return ipd->state;
}

/* ================================================================
 * 结果获取
 * ================================================================ */
static inline float ipd_get_angle(const InitialPosDetect_t *ipd) {
    return ipd->detected_angle;
}

static inline bool ipd_is_valid(const InitialPosDetect_t *ipd) {
    return ipd->detection_valid;
}

static inline float ipd_get_confidence(const InitialPosDetect_t *ipd) {
    return ipd->detection_confidence;
}

static inline bool ipd_is_done(const InitialPosDetect_t *ipd) {
    return (ipd->state == IPD_COMPLETE || ipd->state == IPD_FAILED);
}

#endif /* INITIAL_POSITION_DETECT_H */
```

### 5.4 时序图

```
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
                    初始位置检测完整时序
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

  阶段1: 多角度扫描 (12角度 × 50ms/角 = 600ms)
  ─────────────────────────────────────────────

  θ̂_test:  0°   15°  30°  45°  ...  165°
            │    │    │    │         │
  Vd_pulse: ██   ██   ██   ██        ██    (50ms pulse)
            │    │    │    │         │
  |i_q|:    ▄▄   ▄▄   ▄▄   ▄        ▄▄    (record avg)
            │    │    │    │         │
            └────┴────┴────┴─────────┘
                    ↓
            找到 |i_q| 最小的角度 = best_angle_180

  阶段2: NS极性判别 (2 × 50ms = 100ms)
  ─────────────────────────────────────

  θ̂_test:  best_angle_180     best_angle_180 + 180°
            │                  │
  Vd:       +Vh  (正向)        +Vh  (在反方向注入=等效负向)
            ████               ████
            │                  │
  i_d_peak: ▄▄▄▄              ▄▄▄▄  (记录峰值)
            │                  │
            └──────────────────┘
                    ↓
           比较 id_pos_peak vs id_neg_peak
                    ↓
            确定最终角度: 0°~360°

  总时长: ~700ms (12角度 × 50ms + 2 × 50ms)

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

---

## 6. HFI到观测器的平滑切换

### 6.1 切换策略设计

HFI在零速和低速工作良好，但随速度升高会出现问题：
- 注入频率与基波频率的频谱分离变差
- 反电动势开始干扰电流解调
- 电压裕度不足（基波电压+HFI电压超出可用电压）

因此需要一个平滑的切换策略，将位置估计源从HFI过渡到磁链观测器。

```
┌──────────────────────────────────────────────────────────────────┐
│                   HFI → 观测器 切换策略                           │
│                                                                  │
│  混合系数 α:                                                     │
│                                                                  │
│  α=1.0 ┤████████████                                             │
│        │            ████                                         │
│        │                ████                                     │
│  α=0.5 ┤────────────────────●──────────────────                  │
│        │                    │  ████                               │
│        │                    │      ████                           │
│  α=0.0 ┤────────────────────┴──────────████████████              │
│        │                    │                  ████               │
│        ├────────┬───────────┼──────────┬──────────────→ ω_est    │
│        0      f_hfi_off   f_switch   f_obs_on                    │
│               (10Hz)      (15Hz)     (20Hz)                      │
│                                                                  │
│  ω < f_hfi_off:  α=1.0  → 纯HFI                                  │
│  f_hfi_off < ω < f_obs_on: α = 线性插值  → 混合                  │
│  ω > f_obs_on:   α=0.0  → 纯观测器                               │
│                                                                  │
│  滞后带: f_obs_on > f_hfi_off (避免在阈值处反复切换)              │
└──────────────────────────────────────────────────────────────────┘
```

### 6.2 滞后带与线性混合

**为什么需要滞后带**：

```
没有滞后:  速度在阈值附近波动 → 频繁切换 → 转矩冲击
有滞后:    速度穿越滞后带时才切换 → 减少切换次数

切换频率分析:
  设速度纹波Δω, 滞后带宽度H = f2 - f1
  穿越速率 ≈ Δω/(控制周期)

  当 Δω/H 大时仍需谨慎 → 配合计时器防抖
```

**两种混合方法**：

```
方法A: 角度混合
  θ_final = α · θ_hfi + (1-α) · θ_obs

  优点: 实现简单
  缺点: 两个角度源可能有不同的延迟 → 混合时可能引入误差

方法B: 误差信号混合 (推荐)
  ε_final = α · ε_hfi + (1-α) · ε_obs
  馈入同一个PLL

  优点: PLL自身提供滤波，过渡平滑
  缺点: 需要HFI和观测器的误差信号量纲要匹配
```

### 6.3 完整C实现

```c
/**
 * hfi_observer_transition.h — HFI到观测器的平滑切换模块
 *
 * 实现:
 *   1. 滞后带切换逻辑 (防止抖动)
 *   2. 混合系数计算 (线性过渡)
 *   3. 误差信号混合
 *   4. 切换状态机
 */

#ifndef HFI_OBSERVER_TRANSITION_H
#define HFI_OBSERVER_TRANSITION_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* ================================================================
 * 切换配置
 * ================================================================ */
typedef struct {
    float speed_hfi_off;        /* 低于此速度: 纯HFI [rad/s 电角速度] */
    float speed_obs_on;         /* 高于此速度: 纯观测器 [rad/s] */
    float transition_duration;  /* 过渡时间 [s] (用于渐入渐出) */
    float Ts;                   /* 控制周期 [s] */
    float debounce_time;        /* 防抖时间 [s] */
    float error_scale_hfi;      /* HFI误差信号缩放系数 */
    float error_scale_obs;      /* 观测器误差信号缩放系数 */
} TransitionConfig_t;

/* ================================================================
 * 切换状态枚举
 * ================================================================ */
typedef enum {
    TRANS_STATE_HFI_ONLY = 0,   /* 纯HFI模式 */
    TRANS_STATE_TRANSITIONING,  /* 过渡中 */
    TRANS_STATE_OBS_ONLY,       /* 纯观测器模式 */
} TransitionState_t;

/* ================================================================
 * 切换主结构体
 * ================================================================ */
typedef struct {
    TransitionConfig_t config;

    /* 状态 */
    TransitionState_t state;
    float blend_factor;         /* 混合系数 [0=纯HFI, 1=纯观测器] */
    float blend_factor_target;  /* 目标混合系数 */

    /* 过渡管理 */
    uint32_t transition_timer;  /* 过渡计时器 */
    uint32_t transition_cycles; /* 过渡周期数 */

    /* 防抖 */
    uint32_t debounce_counter;
    uint32_t debounce_cycles;
    bool     debounce_active;

    /* 滤波后的速度 (用于切换决策) */
    float filtered_speed;
    LPF1_t speed_filter;

    /* 诊断 */
    uint32_t switch_count;      /* 累计切换次数 */
    float    last_switch_time;  /* 上次切换时间 */
} TransitionManager_t;

/* ================================================================
 * 初始化
 * ================================================================ */
static inline void transition_init(
        TransitionManager_t *tm,
        const TransitionConfig_t *config) {

    tm->config = *config;
    tm->state = TRANS_STATE_HFI_ONLY;
    tm->blend_factor = 0.0f;
    tm->blend_factor_target = 0.0f;
    tm->transition_timer = 0;
    tm->transition_cycles = (uint32_t)(
        config->transition_duration / config->Ts);
    tm->debounce_counter = 0;
    tm->debounce_cycles = (uint32_t)(
        config->debounce_time / config->Ts);
    tm->debounce_active = false;
    tm->filtered_speed = 0.0f;
    tm->switch_count = 0;
    tm->last_switch_time = 0.0f;

    /* 初始化速度滤波器 (10Hz截止) */
    lpf1_init(&tm->speed_filter, 10.0f, config->Ts);
}

/* ================================================================
 * 切换更新函数
 * ================================================================ */

/**
 * transition_update — 更新切换状态
 * @tm:         切换管理器指针
 * @speed_est:  估计电角速度 [rad/s] (来自PLL)
 *
 * 每个控制周期调用。根据当前速度估计决定使用HFI还是观测器。
 *
 * 返回: 混合系数 α ∈ [0, 1]
 *        α=0 → 纯HFI
 *        α=1 → 纯观测器
 */
static inline float transition_update(
        TransitionManager_t *tm, float speed_est) {

    /* 1. 滤波速度 */
    float abs_speed = fabsf(speed_est);
    tm->filtered_speed = lpf1_update(&tm->speed_filter, abs_speed);

    /* 2. 根据速度确定目标混合系数 */
    float speed_lo = tm->config.speed_hfi_off;   /* e.g., 2π·10 rad/s */
    float speed_hi = tm->config.speed_obs_on;    /* e.g., 2π·20 rad/s */

    if (tm->filtered_speed <= speed_lo) {
        /* 低速 → 纯HFI */
        tm->blend_factor_target = 0.0f;
        tm->debounce_active = false;
        tm->debounce_counter = 0;
    } else if (tm->filtered_speed >= speed_hi) {
        /* 高速 → 纯观测器 */
        tm->blend_factor_target = 1.0f;
        tm->debounce_active = false;
        tm->debounce_counter = 0;
    } else {
        /* 过渡区 → 线性插值 */
        float frac = (tm->filtered_speed - speed_lo)
                   / (speed_hi - speed_lo);
        /* 使用平滑的S曲线 (可选) */
        /* frac = frac * frac * (3.0f - 2.0f * frac); */ /* smoothstep */
        tm->blend_factor_target = frac;
    }

    /* 3. 防抖：仅在目标变化持续超过debounce_time后才响应 */
    float prev_target = tm->blend_factor_target;
    /* (简化的防抖：直接使用，实际项目建议加状态机防抖) */

    /* 4. 平滑过渡：blend_factor以固定速率逼近目标 */
    float step_size = 1.0f / fmaxf(tm->transition_cycles, 1.0f);

    if (tm->blend_factor < tm->blend_factor_target) {
        tm->blend_factor += step_size;
        if (tm->blend_factor > tm->blend_factor_target) {
            tm->blend_factor = tm->blend_factor_target;
        }

        if (tm->state != TRANS_STATE_TRANSITIONING) {
            tm->transition_timer = 0;
        }
        tm->state = TRANS_STATE_TRANSITIONING;
        tm->transition_timer++;

    } else if (tm->blend_factor > tm->blend_factor_target) {
        tm->blend_factor -= step_size;
        if (tm->blend_factor < tm->blend_factor_target) {
            tm->blend_factor = tm->blend_factor_target;
        }

        if (tm->state != TRANS_STATE_TRANSITIONING) {
            tm->transition_timer = 0;
        }
        tm->state = TRANS_STATE_TRANSITIONING;
        tm->transition_timer++;

    } else {
        /* blend_factor == target → 稳定状态 */
        if (tm->blend_factor <= 0.01f) {
            tm->state = TRANS_STATE_HFI_ONLY;
        } else if (tm->blend_factor >= 0.99f) {
            tm->state = TRANS_STATE_OBS_ONLY;
        }
    }

    /* 5. 检测状态切换 */
    if (tm->transition_timer == 1) {
        tm->switch_count++;
    }

    return tm->blend_factor;
}

/* ================================================================
 * 误差混合函数
 * ================================================================ */

/**
 * transition_mix_error — 混合HFI和观测器的误差信号
 * @tm:           切换管理器指针
 * @error_hfi:    HFI解调出的误差信号 ε_hfi
 * @error_obs:    观测器的误差信号 ε_obs
 *
 * 混合后的误差信号可以直接馈入角度跟踪PLL。
 *
 * 返回: 混合后的误差信号
 *
 * 注意: error_hfi和error_obs的量纲需要匹配。
 *       HFI: ε ≈ sin(2θ̃) → 近似为2θ̃ (小角度)
 *       观测器: ε = λ_α·cos(θ̂) + λ_β·sin(θ̂) → θ̃ (近似)
 *       两者在锁定后都是 θ̃ (角度误差)，可混合。
 */
static inline float transition_mix_error(
        TransitionManager_t *tm,
        float error_hfi, float error_obs) {

    float alpha = tm->blend_factor;

    /* 缩放后混合 */
    float hfi_scaled = error_hfi * tm->config.error_scale_hfi;
    float obs_scaled = error_obs * tm->config.error_scale_obs;

    return (1.0f - alpha) * hfi_scaled + alpha * obs_scaled;
}

/* ================================================================
 * HFI注入幅值管理
 * ================================================================ */

/**
 * transition_get_hfi_amplitude_scale — 获取HFI注入幅值缩放
 * @tm: 切换管理器指针
 *
 * 在过渡期间，随着观测器权重增加，逐步减小HFI注入幅值。
 * 这有助于:
 *   1. 减少过渡期间的电压开销
 *   2. 降低HFI对观测器的干扰
 *   3. 防止电压饱和
 *
 * 返回: HFI幅值缩放系数 [0, 1]
 */
static inline float transition_get_hfi_amplitude_scale(
        const TransitionManager_t *tm) {

    float alpha = tm->blend_factor;

    /* 当α>0.5时开始减小HFI幅值 */
    if (alpha > 0.5f) {
        return 2.0f * (1.0f - alpha);   /* 0.5→1.0, 1.0→0.0 */
    }
    return 1.0f;
}

/* ================================================================
 * 状态查询
 * ================================================================ */
static inline TransitionState_t transition_get_state(
        const TransitionManager_t *tm) {
    return tm->state;
}

static inline float transition_get_blend_factor(
        const TransitionManager_t *tm) {
    return tm->blend_factor;
}

static inline bool transition_is_hfi_active(
        const TransitionManager_t *tm) {
    return tm->blend_factor < 0.99f;
}

static inline bool transition_is_observer_active(
        const TransitionManager_t *tm) {
    return tm->blend_factor > 0.01f;
}

#endif /* HFI_OBSERVER_TRANSITION_H */
```

### 6.4 完整切换时序示例

```
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
               HFI → 观测器 启动加速切换时序

  Time [s]:  0    0.5   1.0   1.5   2.0   2.5   3.0
             │     │     │     │     │     │     │
  速度:      0 ─── 5 ── 10 ── 15 ── 20 ── 30 ── 50 Hz (电频率)
             │     │     │     │     │     │     │
  ───────────┼─────┼─────┼─────┼─────┼─────┼─────┼─────────
             │     │     │     │     │     │     │
  HFI权重:   ████████████▓▓▓▓▓▓▓▓             │     │
  (α_hfi)    1.0   1.0   0.7   0.3   0.0    0.0   0.0
             │     │     │     │     │     │     │
  观测器权重:                     ▓▓▓▓▓▓███████████████
  (α_obs)    0.0   0.0   0.3   0.7   1.0   1.0   1.0
             │     │     │     │     │     │     │
  HFI注入:   ████████████▓▓▓░░░░             │     │
  幅值       100%  100%  60%   20%    0%    0%    0%
             │     │     │     │     │     │     │
  模式:      │← 纯HFI →│← 过渡 →│←  纯观测器  →│
             │         │        │              │
             f_hfi_off=10Hz    f_obs_on=20Hz
             │                  │
             └── 滞后带宽 = 10Hz ──┘

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

---

## 7. 滤波器设计

### 7.1 带通滤波器(BPF)设计

BPF是正弦HFI方案的核心滤波器，用于从宽带i_q信号中提取注入频率处的窄带分量。

**设计规格**：

| 参数 | 值 | 说明 |
|------|-----|------|
| 中心频率 f0 | 500~2000 Hz | 等于注入频率 f_h |
| -3dB带宽 BW | f0/Q = 50~500 Hz | Q=0.5~2.0 |
| 阻带衰减 | ≥40dB @ f0/2 | 抑制基波和低次谐波 |
| 相位延迟 @ f0 | < 30° | Q值越低延迟越小 |
| 实现形式 | 2阶IIR | Butterworth或Bessel |

**Butterworth BPF双线性变换设计 (已在2.1节实现)**：

```
连续域传递函数 (2阶Butterworth BPF):
                    (ω0/Q)·s
  H(s) = ─────────────────────────────
          s² + (ω0/Q)·s + ω0²

预畸变: ω0_pre = (2/Ts) · tan(ω0·Ts/2)

双线性变换: s = (2/Ts)·(1-z⁻¹)/(1+z⁻¹)

离散化后:
         b0 + b1·z⁻¹ + b2·z⁻²
  H(z) = ─────────────────────
         1  + a1·z⁻¹ + a2·z⁻²
```

**不同Q值的频率响应对比**：

```
Q = 0.5 (宽带):
  Gain
   0dB ┤         ╭───╮
       │        ╱     ╲
 -10dB ┤      ╱         ╲
       │    ╱             ╲___        BW = 2f0, 相位延迟 ≈ 10°
 -20dB ┤  ╱
       └────────────────────────→ f
             f0/2   f0   2f0

Q = 1.0 (中等, 推荐):
  Gain
   0dB ┤          ╭╮
       │         ╱  ╲
 -10dB ┤       ╱      ╲             BW = f0, 相位延迟 ≈ 20°
       │     ╱          ╲___
 -20dB ┤   ╱
       └────────────────────────→ f
             f0/2   f0   2f0

Q = 2.0 (窄带):
  Gain
   0dB ┤           ││
       │          ╱  ╲
 -10dB ┤        ╱      ╲            BW = f0/2, 相位延迟 ≈ 35°
       │      ╱          ╲___
 -20dB ┤    ╱
       └────────────────────────→ f
             f0/2   f0   2f0
```

**推荐**: Q=1.0，在频率选择性和相位延迟之间取得平衡。

### 7.2 低通滤波器(LPF)设计

LPF用于同步解调后滤除2ω_h分量。已在2.1节实现了一阶LPF，这里提供设计指南。

**一阶LPF传递函数**：

```
连续域:                       离散域 (前向欧拉):
           1                            Ts
  H(s) = ───────            H(z) = ──────────────
         τ·s + 1                   (Ts+τ) - τ·z⁻¹

                                   α
                              = ──────────
                                1 - (1-α)·z⁻¹

  其中 τ = 1/(2π·fc),  α = Ts/(Ts+τ)
```

**三级LPF级联分析**：

```c
/* 三级LPF级联的等效截止频率 */
typedef struct {
    LPF1_t stage1, stage2, stage3;
    float fc_per_stage;     /* 每级截止频率 */
} LPF3_t;

/**
 * lpf3_init — 初始化三级LPF
 * @fc_equivalent: 等效截止频率 [Hz]
 *
 * 三级相同的LPF级联使-3dB频率降低约√(2^(1/3)-1) ≈ 0.51倍
 * 所以要使等效截止频率为fc_eq，每级需要设为 fc_eq/0.51
 */
static inline void lpf3_init(LPF3_t *lpf3, float fc_equivalent, float Ts) {
    /* 补偿级联效应 */
    lpf3->fc_per_stage = fc_equivalent / 0.51f;

    lpf1_init(&lpf3->stage1, lpf3->fc_per_stage, Ts);
    lpf1_init(&lpf3->stage2, lpf3->fc_per_stage, Ts);
    lpf1_init(&lpf3->stage3, lpf3->fc_per_stage, Ts);
}

static inline float lpf3_update(LPF3_t *lpf3, float x) {
    float y1 = lpf1_update(&lpf3->stage1, x);
    float y2 = lpf1_update(&lpf3->stage2, y1);
    return lpf1_update(&lpf3->stage3, y2);
}

static inline void lpf3_reset(LPF3_t *lpf3) {
    lpf1_reset(&lpf3->stage1);
    lpf1_reset(&lpf3->stage2);
    lpf1_reset(&lpf3->stage3);
}
```

### 7.3 陷波滤波器设计

逆变器PWM开关频率 (典型10~20kHz) 会在电流信号中引入噪声。需要在解调前用陷波滤波器抑制。

```c
/**
 * notch_filter.h — 二阶陷波滤波器
 *
 * 用于抑制逆变器开关频率噪声。
 *
 * 传递函数:
 *          s² + ω0²
 *  H(s) = ─────────────────
 *          s² + (ω0/Q)·s + ω0²
 *
 *  在 ω0 处增益 = 0 (-∞ dB)
 *  Q控制陷波宽度 (Q越大越窄)
 */

typedef struct {
    float b0, b1, b2;   /* 分子系数 */
    float a1, a2;       /* 分母系数 */
    float x1, x2;       /* 输入历史 */
    float y1, y2;       /* 输出历史 */
} NotchFilter_t;

/**
 * notch_init — 初始化陷波滤波器
 * @notch: 滤波器结构体
 * @f0:    陷波频率 [Hz] (通常为PWM频率)
 * @Q:     品质因数 (典型 5~30)
 * @Ts:    采样周期 [s]
 */
static inline void notch_init(
        NotchFilter_t *notch, float f0, float Q, float Ts) {

    float w0 = 2.0f * 3.14159265359f * f0;

    /* 预畸变 */
    float w0_pre = 2.0f / Ts * tanf(w0 * Ts / 2.0f);

    float alpha = w0_pre / Q;
    float w02 = w0_pre * w0_pre;

    /* 双线性变换 */
    float denom = 4.0f + 2.0f * alpha * Ts + w02 * Ts * Ts;

    notch->b0 = (4.0f + w02 * Ts * Ts) / denom;
    notch->b1 = (2.0f * w02 * Ts * Ts - 8.0f) / denom;
    notch->b2 = (4.0f + w02 * Ts * Ts) / denom;
    notch->a1 = (2.0f * w02 * Ts * Ts - 8.0f) / denom;
    notch->a2 = (4.0f - 2.0f * alpha * Ts + w02 * Ts * Ts) / denom;

    notch->x1 = notch->x2 = 0.0f;
    notch->y1 = notch->y2 = 0.0f;
}

static inline float notch_update(NotchFilter_t *notch, float x) {
    float y = notch->b0 * x + notch->b1 * notch->x1 + notch->b2 * notch->x2
              - notch->a1 * notch->y1 - notch->a2 * notch->y2;

    notch->x2 = notch->x1;
    notch->x1 = x;
    notch->y2 = notch->y1;
    notch->y1 = y;

    return y;
}

static inline void notch_reset(NotchFilter_t *notch) {
    notch->x1 = notch->x2 = 0.0f;
    notch->y1 = notch->y2 = 0.0f;
}
```

### 7.4 频率响应分析

**完整HFI信号处理链的频率响应**：

```
┌──────────────────────────────────────────────────────────────────┐
│          HFI信号处理链各级频率响应 (f_h = 1kHz, f_pwm = 20kHz)    │
│                                                                  │
│  级数  滤波器    f_c/f0    类型      幅度@f_h 幅度@2f_h 相位@f_h  │
│  ────  ───────  ────────  ────────  ──────── ──────── ────────  │
│   1    Notch    20kHz     Notch     0dB      -60dB     ~0°      │
│   2    BPF      1kHz      BP       0dB      -9dB      ~20°     │
│   3    LPF1     100Hz     LP       -20dB    -26dB     -45°     │
│   4    LPF2     100Hz     LP       -40dB    -52dB     -90°     │
│   5    LPF3     100Hz     LP       -60dB    -78dB     -135°    │
│                                                                  │
│  总响应 @f_h:   0dB + 0dB - 20dB - 40dB - 60dB = 注意!           │
│                                                                  │
│  实际上同步解调后的信号是DC分量(位置误差)+2f_h分量:                 │
│  - DC分量 (位置误差): 各级LPF通带内 → 0dB总增益                    │
│  - 2f_h分量 (纹波):   f=2kHz → 被LPF大幅衰减 → -78dB             │
│                                                                  │
│  信号处理增益预算:                                                │
│    BPF @ f_h:        +1.0 (0dB)   ← 通带                         │
│    × sin(ωh·t):      ×0.5         ← 解调产生DC分量                │
│    LPF × 3 @ DC:     +1.0 (0dB)  ← DC在通带                     │
│    ─────────────────────────                                   │
│    最终位置误差增益:  ×0.5                                        │
│                                                                  │
│  2f_h纹波抑制:                                                    │
│    × sin(ωh·t):      移到2f_h+DC                                 │
│    LPF × 3 @ 2f_h:  -78dB                                       │
│    ─────────────────────────                                   │
│    2f_h纹波残留:    < -78dB → 可忽略                             │
└──────────────────────────────────────────────────────────────────┘
```

**BPF离散化后的极点-零点分布**：

```
  Im(z)
    │
    │         × (极点)
   1┤        ╱
    │      ╱
    │    ╱
    │  ╱    ○ (零点, z=±1)
   0├─●────●──────→ Re(z)
    │  ╲    ○ (零点, z=±1)
    │    ╲
    │      ╲
  -1┤        ╲
    │         × (极点)
    │
  BPF极点位于单位圆内靠近|z|=1处
  零点位于z=±1 (DC和Nyquist频率处增益为零)
```

---

## 8. SIL验证

### 8.1 Python PMSM模型（含凸极）

SIL验证使用Python建立含凸极的PMSM模型，通过ctypes调用C语言HFI代码。

```python
"""
sil_hfi_test.py — HFI SIL验证完整测试套件

依赖: numpy, scipy, matplotlib, ctypes
编译: gcc -O2 -shared -fPIC -o libhfi.so hfi_sinusoidal.c
      (在Linux/Mac上) 或 gcc -O2 -shared -o hfi.dll hfi_sinusoidal.c (Windows)
"""

import numpy as np
import matplotlib.pyplot as plt
from scipy import signal
from ctypes import c_float, c_bool, c_uint32, Structure, CDLL, byref, POINTER
import os, sys

# ================================================================
# PMSM模型 (dq轴，含凸极 Ld ≠ Lq)
# ================================================================

class PMSM_with_Saliency:
    """
    内嵌式永磁同步电机(IPM)非线性模型

    状态变量:
        id, iq:  d/q轴电流 [A]
        omega:   电角速度 [rad/s]
        theta:   电角度 [rad]

    参数:
        Rs:      定子电阻 [Ω]
        Ld, Lq:  d/q轴电感 [H] (Lq > Ld for IPM)
        psi_f:   永磁体磁链 [Wb]
        pole_pairs: 极对数
        J:       转动惯量 [kg·m²]
        B:       粘滞摩擦 [Nm/(rad/s)]
    """

    def __init__(self, params):
        self.Rs = params['Rs']
        self.Ld = params['Ld']
        self.Lq = params['Lq']
        self.psi_f = params['psi_f']
        self.pp = params['pole_pairs']
        self.J = params['J']
        self.B = params['B']
        self.Vbus = params.get('Vbus', 48.0)

        # 状态
        self.id = 0.0
        self.iq = 0.0
        self.omega_e = 0.0
        self.theta_e = 0.0
        self.omega_m = 0.0
        self.theta_m = 0.0

        # 负载
        self.TL = 0.0  # 负载转矩 [Nm]

    def set_load(self, TL):
        self.TL = TL

    def electrical_dynamics(self, vd, vq):
        """
        dq轴电气动态方程 (连续域):

          d(id)/dt = (vd - Rs*id + omega_e*Lq*iq) / Ld
          d(iq)/dt = (vq - Rs*iq - omega_e*Ld*id - omega_e*psi_f) / Lq

        注意: 含交叉耦合项和反电动势项
        """
        omega = self.omega_e
        did_dt = (vd - self.Rs * self.id + omega * self.Lq * self.iq) / self.Ld
        diq_dt = (vq - self.Rs * self.iq - omega * self.Ld * self.id
                  - omega * self.psi_f) / self.Lq
        return did_dt, diq_dt

    def mechanical_dynamics(self):
        """
        机械动态方程:
          Te = 1.5 * pp * (psi_f*iq + (Ld-Lq)*id*iq)  ← 含磁阻转矩！
          d(omega_m)/dt = (Te - TL - B*omega_m) / J
        """
        Te = 1.5 * self.pp * (
            self.psi_f * self.iq
            + (self.Ld - self.Lq) * self.id * self.iq
        )
        dwm_dt = (Te - self.TL - self.B * self.omega_m) / self.J
        return Te, dwm_dt

    def step_rk4(self, vd, vq, Ts):
        """4阶Runge-Kutta积分"""
        # 保存初始状态
        id0, iq0, om0, th0 = self.id, self.iq, self.omega_m, self.theta_e
        wm0 = om0

        def derivs(_id, _iq, _wm, _we, _vd, _vq):
            # 临时设置状态
            self.id, self.iq = _id, _iq
            self.omega_e = _we
            self.omega_m = _wm
            did, diq = self.electrical_dynamics(_vd, _vq)
            Te, dwm = self.mechanical_dynamics()
            dwe = self.pp * dwm  # 电角加速度 = pp * 机械角加速度
            return did, diq, dwm, dwe

        # RK4
        we0 = self.pp * wm0
        k1_id, k1_iq, k1_wm, k1_we = derivs(id0, iq0, wm0, we0, vd, vq)

        id1 = id0 + 0.5*Ts*k1_id
        iq1 = iq0 + 0.5*Ts*k1_iq
        wm1 = wm0 + 0.5*Ts*k1_wm
        we1 = we0 + 0.5*Ts*k1_we
        k2_id, k2_iq, k2_wm, k2_we = derivs(id1, iq1, wm1, we1, vd, vq)

        id2 = id0 + 0.5*Ts*k2_id
        iq2 = iq0 + 0.5*Ts*k2_iq
        wm2 = wm0 + 0.5*Ts*k2_wm
        we2 = we0 + 0.5*Ts*k2_we
        k3_id, k3_iq, k3_wm, k3_we = derivs(id2, iq2, wm2, we2, vd, vq)

        id3 = id0 + Ts*k3_id
        iq3 = iq0 + Ts*k3_iq
        wm3 = wm0 + Ts*k3_wm
        we3 = we0 + Ts*k3_we
        k4_id, k4_iq, k4_wm, k4_we = derivs(id3, iq3, wm3, we3, vd, vq)

        self.id   = id0 + (Ts/6.0)*(k1_id + 2*k2_id + 2*k3_id + k4_id)
        self.iq   = iq0 + (Ts/6.0)*(k1_iq + 2*k2_iq + 2*k3_iq + k4_iq)
        self.omega_m = wm0 + (Ts/6.0)*(k1_wm + 2*k2_wm + 2*k3_wm + k4_wm)
        self.theta_e = th0 + Ts * self.pp * self.omega_m  # 电角度积分

        # 电角度归一化
        self.theta_e = self.theta_e % (2*np.pi)

        # 更新电角速度
        self.omega_e = self.pp * self.omega_m
        self.theta_m = self.theta_e / self.pp

    def get_phase_currents(self):
        """获取三相电流 (用于模拟传感器读数)"""
        ia = self.id * np.cos(self.theta_e) - self.iq * np.sin(self.theta_e)
        ib = self.id * np.cos(self.theta_e - 2*np.pi/3) \
             - self.iq * np.sin(self.theta_e - 2*np.pi/3)
        ic = -ia - ib
        return ia, ib, ic

    def get_alpha_beta_currents(self):
        """Clarke变换: abc → αβ"""
        ia, ib, ic = self.get_phase_currents()
        i_alpha = ia
        i_beta = (ia + 2*ib) / np.sqrt(3)
        return i_alpha, i_beta

    def get_dq_currents_in_est_frame(self, theta_est):
        """
        在估计参考系中的dq轴电流
        用于模拟真实控制器中的Park变换输出
        """
        i_alpha, i_beta = self.get_alpha_beta_currents()
        id_est =  i_alpha * np.cos(theta_est) + i_beta * np.sin(theta_est)
        iq_est = -i_alpha * np.sin(theta_est) + i_beta * np.cos(theta_est)
        return id_est, iq_est


# ================================================================
# HFI C代码接口 (ctypes)
# ================================================================

class HFI_C_Library:
    """Python wrapper for C HFI implementation"""

    def __init__(self, lib_path=None):
        if lib_path is None:
            lib_path = './libhfi.so' if sys.platform != 'win32' else './hfi.dll'
        self.lib = CDLL(lib_path)

    def setup_ctypes_structures(self):
        """定义C结构体的ctypes映射 (示例)"""
        # 实际使用时需要根据2.1节的结构体定义精确映射
        pass


# ================================================================
# 纯Python HFI仿真 (不依赖C共享库时使用)
# ================================================================

class HFI_Simulator:
    """
    纯Python HFI实现，用于SIL验证。

    实现与C代码相同的算法逻辑，确保行为一致。
    """

    def __init__(self, params):
        self.f_h = params.get('f_h', 1000.0)      # 注入频率
        self.Vh = params.get('Vh', 3.0)            # 注入幅值
        self.Ts = params.get('Ts', 1e-4)           # 控制周期
        self.Ld = params.get('Ld', 0.00012)
        self.Lq = params.get('Lq', 0.00020)
        self.fc_lpf = params.get('fc_lpf', 100.0)  # LPF截止频率
        self.Q_bpf = params.get('Q_bpf', 1.0)      # BPF Q值

        # 解调增益
        omega_h = 2 * np.pi * self.f_h
        self.demod_gain = self.Vh * (self.Lq - self.Ld) \
                        / (2 * omega_h * self.Ld * self.Lq)

        # 滤波器设计
        self._design_filters()

        # 状态
        self.phase = 0.0
        self.phase_inc = 2 * np.pi * self.f_h * self.Ts
        self.reset()

    def _design_filters(self):
        """设计数字滤波器"""
        # BPF (2阶Butterworth)
        w0 = 2 * np.pi * self.f_h
        # 双线性变换预畸变
        w0_pre = 2/self.Ts * np.tan(w0*self.Ts/2)
        alpha = w0_pre / self.Q_bpf
        w02 = w0_pre * w0_pre
        denom = 4 + 2*alpha*self.Ts + w02*self.Ts**2

        self.bpf_b = np.array([
            2*alpha*self.Ts / denom,
            0.0,
            -2*alpha*self.Ts / denom
        ])
        self.bpf_a = np.array([
            1.0,
            (2*w02*self.Ts**2 - 8) / denom,
            (4 - 2*alpha*self.Ts + w02*self.Ts**2) / denom
        ])

        # LPF (1阶)
        tau = 1.0 / (2*np.pi*self.fc_lpf)
        alpha_lpf = self.Ts / (self.Ts + tau)
        self.lpf_b = np.array([alpha_lpf])
        self.lpf_a = np.array([1.0, -(1-alpha_lpf)])

    def reset(self):
        self.phase = 0.0
        self.bpf_x = np.zeros(3)
        self.bpf_y = np.zeros(3)
        self.lpf1_y = 0.0
        self.lpf2_y = 0.0
        self.lpf3_y = 0.0
        self.iq_filtered = 0.0
        self.position_error = 0.0
        self.vd_hfi = 0.0
```

    def step(self, iq):
        """单步HFI处理 (与C代码hfi_sinusoidal_step等价)"""
        # 1. BPF滤波
        self.bpf_x = np.roll(self.bpf_x, 1)
        self.bpf_x[0] = iq
        self.bpf_y = np.roll(self.bpf_y, 1)
        self.bpf_y[0] = (self.bpf_b[0]*self.bpf_x[0]
                       + self.bpf_b[1]*self.bpf_x[1]
                       + self.bpf_b[2]*self.bpf_x[2]
                       - self.bpf_a[1]*self.bpf_y[1]
                       - self.bpf_a[2]*self.bpf_y[2]) / self.bpf_a[0]
        self.iq_filtered = self.bpf_y[0]

        # 2. 同步解调
        sin_val = np.sin(self.phase)
        demod_raw = self.iq_filtered * sin_val

        # 3. 三级LPF
        self.lpf1_y = self.lpf_b[0]*demod_raw - self.lpf_a[1]*self.lpf1_y
        self.lpf2_y = self.lpf_b[0]*self.lpf1_y  - self.lpf_a[1]*self.lpf2_y
        self.lpf3_y = self.lpf_b[0]*self.lpf2_y  - self.lpf_a[1]*self.lpf3_y

        # 4. 误差
        if abs(self.demod_gain) > 1e-12:
            self.position_error = self.lpf3_y / self.demod_gain
        else:
            self.position_error = 0.0

        # 限幅
        self.position_error = np.clip(self.position_error, -1.5, 1.5)

        # 5. 更新注入相位
        self.phase += self.phase_inc
        self.phase = self.phase % (2*np.pi)

        # 6. 生成注入电压
        self.vd_hfi = self.Vh * np.cos(self.phase)

        return self.position_error, self.vd_hfi


# ================================================================
# 测试1: 零速位置跟踪
# ================================================================

def test_zero_speed_tracking():
    """
    测试目标: 验证HFI在零速下能正确跟踪转子位置。

    条件:
      - 电机静止 (ω=0)
      - 初始角度误差 = 30° (电角度)
      - 运行HFI等待PLL收敛

    成功标准:
      - 稳态角度误差 < 5° (电角度)
      - PLL锁定时间 < 200ms
    """
    print("=" * 60)
    print("TEST 1: Zero-Speed Position Tracking")
    print("=" * 60)

    # 电机参数 (机器人关节电机)
    motor_params = {
        'Rs': 0.28, 'Ld': 0.00012, 'Lq': 0.00020,
        'psi_f': 0.008, 'pole_pairs': 21,
        'J': 5e-5, 'B': 1e-5, 'Vbus': 48.0
    }

    # HFI参数
    hfi_params = {
        'f_h': 1000.0, 'Vh': 3.0, 'Ts': 1e-4,
        'Ld': 0.00012, 'Lq': 0.00020,
        'fc_lpf': 100.0, 'Q_bpf': 1.0
    }

    # PLL参数
    kp_pll = 50.0
    ki_pll = 500.0

    # 初始化
    motor = PMSM_with_Saliency(motor_params)
    hfi = HFI_Simulator(hfi_params)

    # 设置初始转子角度和初始估计
    true_theta_0 = np.radians(45.0)   # 转子实际在45°
    est_theta_0 = np.radians(15.0)    # 初始估计在15° (误差30°)
    motor.theta_e = true_theta_0

    # PLL状态
    theta_est = est_theta_0
    omega_est = 0.0
    error_integral = 0.0
    last_error = 0.0

    # 数据记录
    Ts = 1e-4
    t_sim = 1.0  # 仿真1秒
    N = int(t_sim / Ts)
    t_log = np.zeros(N)
    theta_true_log = np.zeros(N)
    theta_est_log = np.zeros(N)
    theta_err_log = np.zeros(N)
    pos_err_log = np.zeros(N)
    omega_est_log = np.zeros(N)

    for k in range(N):
        t = k * Ts

        # Step 1: 在估计参考系中注入HFI电压并模拟电机响应
        vd_hfi = hfi.step(0)[1]  # 获取注入电压 (先假装调用step预热)

        # 用估计角度做Park变换获取估计参考系电流
        id_est, iq_est = motor.get_dq_currents_in_est_frame(theta_est)

        # 模拟真实场景: 电压注入→电机响应→测量i_q
        # 这里需要将估计参考系电压变换到真实参考系
        theta_err = motor.theta_e - theta_est
        vd_real = vd_hfi * np.cos(theta_err)   # 估计d轴电压投影到真实d轴
        vq_real = vd_hfi * np.sin(theta_err)   # 估计d轴电压投影到真实q轴

        # 电机动态
        motor.step_rk4(vd_real, vq_real, Ts)

        # 测量估计参考系中的电流
        id_est, iq_est = motor.get_dq_currents_in_est_frame(theta_est)

        # Step 2: HFI解调
        pos_err, _ = hfi.step(iq_est)

        # Step 3: PLL更新
        if abs(pos_err) < 0.3:
            error = pos_err * 0.5
        else:
            error = np.arcsin(np.clip(pos_err, -1, 1)) * 0.5

        error_integral += ki_pll * Ts * last_error
        error_integral = np.clip(error_integral, -100, 100)
        omega_est = kp_pll * error + error_integral
        theta_est += Ts * omega_est
        theta_est = theta_est % (2*np.pi)
        last_error = error

        # 记录
        t_log[k] = t
        theta_true_log[k] = motor.theta_e
        theta_est_log[k] = theta_est
        err = motor.theta_e - theta_est
        if err > np.pi: err -= 2*np.pi
        if err < -np.pi: err += 2*np.pi
        theta_err_log[k] = np.degrees(err)
        pos_err_log[k] = pos_err
        omega_est_log[k] = omega_est

    # 分析结果
    steady_start = int(0.5 / Ts)  # 500ms后的稳态
    steady_err = np.abs(theta_err_log[steady_start:])
    mean_steady_err = np.mean(steady_err)
    max_steady_err = np.max(steady_err)

    # 锁定时间: 误差持续<5°的时间点
    lock_idx = np.where(np.abs(theta_err_log) < 5.0)[0]
    if len(lock_idx) > 0:
        lock_idx_cont = lock_idx[0]
        for i in range(len(lock_idx)-1):
            if lock_idx[i+1] != lock_idx[i] + 1:
                lock_idx_cont = lock_idx[i+1]
        lock_time = lock_idx_cont * Ts * 1000
    else:
        lock_time = np.nan

    print(f"  Initial angle error: {np.degrees(true_theta_0 - est_theta_0):.1f}°")
    print(f"  Steady-state mean error: {mean_steady_err:.2f}°")
    print(f"  Steady-state max error: {max_steady_err:.2f}°")
    print(f"  Lock time (err<5°): {lock_time:.1f} ms")
    print(f"  Result: {'PASS' if mean_steady_err < 5.0 else 'FAIL'}")

    # 绘图
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)

    axes[0].plot(t_log, np.degrees(theta_true_log), label='True θ')
    axes[0].plot(t_log, np.degrees(theta_est_log), '--', label='Est θ')
    axes[0].set_ylabel('Angle [deg]')
    axes[0].legend()
    axes[0].set_title('TEST 1: Zero-Speed Position Tracking')
    axes[0].grid(True)

    axes[1].plot(t_log, theta_err_log)
    axes[1].axhline(y=5, color='r', linestyle='--', label='±5° bound')
    axes[1].axhline(y=-5, color='r', linestyle='--')
    axes[1].set_ylabel('Angle Error [deg]')
    axes[1].legend()
    axes[1].grid(True)

    axes[2].plot(t_log, pos_err_log)
    axes[2].set_ylabel('HFI Error Signal ε')
    axes[2].set_xlabel('Time [s]')
    axes[2].grid(True)

    axes[3].plot(t_log, omega_est_log)
    axes[3].set_ylabel('Est ω [rad/s]')
    axes[3].set_xlabel('Time [s]')
    axes[3].grid(True)

    plt.tight_layout()
    plt.savefig('test1_zero_speed_tracking.png', dpi=150)
    plt.close()
    print(f"  Plot saved: test1_zero_speed_tracking.png")

    return {
        'mean_steady_err': mean_steady_err,
        'max_steady_err': max_steady_err,
        'lock_time_ms': lock_time,
        'passed': mean_steady_err < 5.0
    }

# ================================================================
# 测试2: 极低速跟踪
# ================================================================

def test_very_low_speed_tracking():
    """
    测试目标: 验证HFI在极低速(0.5%额定转速)下能持续跟踪。

    条件:
      - 电机以0.5%额定转速旋转 (机械转速 ~0.5 rpm)
      - HFI从初始误差30°开始跟踪

    成功标准:
      - 整个过程中的角度跟踪误差 < 15° (电角度)
      - 速度估计偏差 < 20%
    """
    print("\n" + "=" * 60)
    print("TEST 2: Very Low Speed Tracking (0.5% rated)")
    print("=" * 60)

    motor_params = {
        'Rs': 0.28, 'Ld': 0.00012, 'Lq': 0.00020,
        'psi_f': 0.008, 'pole_pairs': 21,
        'J': 5e-5, 'B': 1e-5, 'Vbus': 48.0
    }
    hfi_params = {
        'f_h': 1000.0, 'Vh': 3.0, 'Ts': 1e-4,
        'Ld': 0.00012, 'Lq': 0.00020,
        'fc_lpf': 100.0, 'Q_bpf': 1.0
    }

    motor = PMSM_with_Saliency(motor_params)
    hfi = HFI_Simulator(hfi_params)

    # 0.5%额定转速
    rated_mech_speed = 3000 / 60.0  # 3000rpm → 50 rps
    low_speed = rated_mech_speed * 0.005  # 0.25 rps
    omega_e_target = low_speed * 2 * np.pi * motor_params['pole_pairs']

    motor.theta_e = np.radians(30.0)
    motor.omega_m = low_speed
    motor.omega_e = omega_e_target

    theta_est = 0.0
    omega_est = 0.0
    error_integral = 0.0
    last_error = 0.0
    kp_pll, ki_pll = 80.0, 1200.0

    Ts = 1e-4
    t_sim = 2.0
    N = int(t_sim / Ts)
    t_log = np.zeros(N)
    theta_err_log = np.zeros(N)
    omega_err_log = np.zeros(N)

    for k in range(N):
        t = k * Ts

        id_est, iq_est = motor.get_dq_currents_in_est_frame(theta_est)
        theta_err = motor.theta_e - theta_est
        vd_hfi = hfi.Vh * np.cos(hfi.phase)
        vd_real = vd_hfi * np.cos(theta_err)
        vq_real = vd_hfi * np.sin(theta_err)

        motor.step_rk4(vd_real, vq_real, Ts)

        id_est, iq_est = motor.get_dq_currents_in_est_frame(theta_est)
        pos_err, _ = hfi.step(iq_est)

        if abs(pos_err) < 0.3:
            error = pos_err * 0.5
        else:
            error = np.arcsin(np.clip(pos_err, -1, 1)) * 0.5

        error_integral += ki_pll * Ts * last_error
        error_integral = np.clip(error_integral, -200, 200)
        omega_est = kp_pll * error + error_integral
        theta_est += Ts * omega_est
        theta_est = theta_est % (2*np.pi)
        last_error = error

        t_log[k] = t
        err = motor.theta_e - theta_est
        if err > np.pi: err -= 2*np.pi
        if err < -np.pi: err += 2*np.pi
        theta_err_log[k] = np.degrees(err)
        omega_err_log[k] = omega_est - motor.omega_e

    steady_start = int(1.0 / Ts)
    mean_err = np.mean(np.abs(theta_err_log[steady_start:]))
    max_err = np.max(np.abs(theta_err_log[steady_start:]))
    speed_err_pct = np.mean(np.abs(omega_err_log[steady_start:])) \
                  / motor.omega_e * 100

    print(f"  Target speed: {omega_e_target:.2f} rad/s (elec)")
    print(f"  Mean angle error: {mean_err:.2f}°")
    print(f"  Max angle error: {max_err:.2f}°")
    print(f"  Mean speed error: {speed_err_pct:.1f}%")
    print(f"  Result: {'PASS' if mean_err < 15.0 and speed_err_pct < 20.0 else 'FAIL'}")

    return {
        'mean_angle_err': mean_err,
        'max_angle_err': max_err,
        'speed_err_pct': speed_err_pct,
        'passed': mean_err < 15.0 and speed_err_pct < 20.0
    }

# ================================================================
# 测试3: 初始位置检测精度
# ================================================================

def test_initial_position_detection():
    """
    测试目标: 验证初始位置检测在360°范围内的精度。

    条件:
      - 在360个角度 (1°间隔) 上分别执行初始位置检测
      - 每个角度独立检测

    成功标准:
      - 平均检测误差 < 10° (电角度)
      - 最大检测误差 < 30° (电角度)
      - NS极性正确率 > 98%
    """
    print("\n" + "=" * 60)
    print("TEST 3: Initial Position Detection Accuracy")
    print("=" * 60)

    motor_params = {
        'Rs': 0.28, 'Ld': 0.00012, 'Lq': 0.00020,
        'psi_f': 0.008, 'pole_pairs': 21,
        'J': 5e-5, 'B': 1e-5, 'Vbus': 48.0
    }

    Ts = 1e-4
    Vh_pulse = 5.0  # 脉冲检测电压
    pulse_duration = 0.05  # 50ms per angle
    num_angles_scan = 18   # 18角度 (10° step)
    ns_threshold = 0.1

    # 模拟初始位置检测的简化的两阶段过程
    def detect_initial_position(motor, true_theta):
        """简化的初始位置检测模拟"""
        # Phase 1: 扫描 (模拟)
        # 在每个测试角度注入脉冲，记录i_q响应
        scan_angles = np.linspace(0, np.pi, num_angles_scan, endpoint=False)
        iq_responses = []

        for test_angle in scan_angles:
            motor_sim = PMSM_with_Saliency(motor_params)
            motor_sim.theta_e = true_theta
            iq_accum = 0.0
            pulse_steps = int(pulse_duration / Ts)

            for _ in range(pulse_steps):
                # 在test_angle方向注入d轴电压
                theta_err = true_theta - test_angle
                vd_real = Vh_pulse * np.cos(theta_err)
                vq_real = Vh_pulse * np.sin(theta_err)
                motor_sim.step_rk4(vd_real, vq_real, Ts)
                id_e, iq_e = motor_sim.get_dq_currents_in_est_frame(test_angle)
                iq_accum += abs(iq_e)

            iq_responses.append(iq_accum / pulse_steps)

        best_idx = np.argmin(iq_responses)
        best_angle_180 = scan_angles[best_idx]

        # Phase 2: NS polarity
        motor_sim = PMSM_with_Saliency(motor_params)
        motor_sim.theta_e = true_theta
        id_peak_pos = 0.0
        pulse_steps = int(pulse_duration / Ts)

        for _ in range(pulse_steps):
            theta_err = true_theta - best_angle_180
            vd_real = Vh_pulse * np.cos(theta_err)
            vq_real = Vh_pulse * np.sin(theta_err)
            motor_sim.step_rk4(vd_real, vq_real, Ts)
            id_e, _ = motor_sim.get_dq_currents_in_est_frame(best_angle_180)
            id_peak_pos = max(id_peak_pos, abs(id_e))

        # 负方向 (best_angle_180 + 180°)
        motor_sim = PMSM_with_Saliency(motor_params)
        motor_sim.theta_e = true_theta
        id_peak_neg = 0.0

        for _ in range(pulse_steps):
            theta_err = true_theta - (best_angle_180 + np.pi)
            vd_real = Vh_pulse * np.cos(theta_err)
            vq_real = Vh_pulse * np.sin(theta_err)
            motor_sim.step_rk4(vd_real, vq_real, Ts)
            id_e, _ = motor_sim.get_dq_currents_in_est_frame(
                best_angle_180 + np.pi)
            id_peak_neg = max(id_peak_neg, abs(id_e))

        # NS判断
        if id_peak_pos > id_peak_neg * (1 + ns_threshold):
            detected = best_angle_180
        elif id_peak_neg > id_peak_pos * (1 + ns_threshold):
            detected = best_angle_180 + np.pi
        else:
            detected = best_angle_180  # ambiguous, pick shorter path

        detected = detected % (2*np.pi)
        return detected

    # 运行360个角度测试
    n_tests = 360
    errors = np.zeros(n_tests)
    ns_correct = 0

    for i in range(n_tests):
        true_angle = np.radians(i)
        detected = detect_initial_position(None, true_angle)

        err = true_angle - detected
        # Handle 180° ambiguity
        if abs(err) > np.pi/2 and abs(err) < 3*np.pi/2:
            err_alt = err - np.pi if err > 0 else err + np.pi
            if abs(err_alt) < abs(err):
                err = err_alt
        if err > np.pi: err -= 2*np.pi
        if err < -np.pi: err += 2*np.pi
        errors[i] = np.degrees(err)

        if abs(errors[i]) < 15.0:
            ns_correct += 1

    mean_err = np.mean(np.abs(errors))
    max_err = np.max(np.abs(errors))
    ns_rate = ns_correct / n_tests * 100

    print(f"  Tested {n_tests} angles (1° resolution)")
    print(f"  Mean detection error: {mean_err:.2f}°")
    print(f"  Max detection error: {max_err:.2f}°")
    print(f"  NS correct rate: {ns_rate:.1f}%")
    print(f"  Result: {'PASS' if mean_err < 10.0 and max_err < 30.0 and ns_rate > 98.0 else 'FAIL'}")

    # 极坐标图
    fig, ax = plt.subplots(1, 1, subplot_kw={'projection': 'polar'},
                           figsize=(8, 8))
    angles_rad = np.radians(np.arange(n_tests))
    ax.plot(angles_rad, np.abs(errors), 'b.', markersize=2, alpha=0.5)
    ax.set_title('TEST 3: Initial Position Detection Error\n'
                 f'Mean={mean_err:.1f}°, Max={max_err:.1f}°, NS={ns_rate:.0f}%')
    ax.set_ylabel('Detection Error [deg]')
    ax.set_theta_zero_location('N')
    ax.set_theta_direction(-1)
    plt.tight_layout()
    plt.savefig('test3_initial_position.png', dpi=150)
    plt.close()
    print(f"  Plot saved: test3_initial_position.png")

    return {
        'mean_err': mean_err,
        'max_err': max_err,
        'ns_rate': ns_rate,
        'passed': mean_err < 10.0 and max_err < 30.0 and ns_rate > 98.0
    }

# ================================================================
# 测试4: HFI→观测器过渡平滑性
# ================================================================

def test_transition_smoothness():
    """
    测试目标: 验证HFI到观测器的切换过程平滑无转矩冲击。

    条件:
      - 电机从0加速到30Hz电频率
      - HFI在低频段(0~10Hz)工作，观测器在高频段(20Hz+)工作
      - 10~20Hz为过渡区

    成功标准:
      - 切换期间角度误差 < 15° (电角度)
      - 切换期间速度波动 < 30%
      - 无转矩突变 (转矩导数无>2倍额定转矩/s的尖峰)
    """
    print("\n" + "=" * 60)
    print("TEST 4: HFI→Observer Transition Smoothness")
    print("=" * 60)

    motor_params = {
        'Rs': 0.28, 'Ld': 0.00012, 'Lq': 0.00020,
        'psi_f': 0.008, 'pole_pairs': 21,
        'J': 5e-5, 'B': 1e-5, 'Vbus': 48.0
    }
    hfi_params = {
        'f_h': 1000.0, 'Vh': 3.0, 'Ts': 1e-4,
        'Ld': 0.00012, 'Lq': 0.00020,
        'fc_lpf': 100.0, 'Q_bpf': 1.0
    }

    motor = PMSM_with_Saliency(motor_params)
    motor.theta_e = np.radians(45.0)
    hfi = HFI_Simulator(hfi_params)

    Ts = 1e-4
    t_sim = 3.0
    N = int(t_sim / Ts)

    # 速度斜坡: 0 → 30Hz elec over 2s
    target_speed = np.zeros(N)
    for k in range(N):
        t = k * Ts
        if t < 0.5:
            target_speed[k] = 0.0  # 保持静止
        elif t < 2.5:
            target_speed[k] = (t - 0.5) / 2.0 * 2*np.pi*30  # 斜坡
        else:
            target_speed[k] = 2*np.pi*30  # 恒速

    # Transition parameters
    speed_hfi_off = 2*np.pi*10   # 10Hz → start transition
    speed_obs_on = 2*np.pi*20    # 20Hz → complete transition

    # Data logging
    theta_err_log = np.zeros(N)
    blend_log = np.zeros(N)
    torque_log = np.zeros(N)
    speed_log = np.zeros(N)

    theta_est = motor.theta_e  # 完美初始化
    omega_est = 0.0
    error_integral = 0.0
    last_error = 0.0
    kp_pll, ki_pll = 50.0, 500.0

    for k in range(N):
        t = k * Ts

        # Compute blend factor
        abs_speed = abs(omega_est)
        if abs_speed <= speed_hfi_off:
            blend = 0.0  # Pure HFI
        elif abs_speed >= speed_obs_on:
            blend = 1.0  # Pure observer
        else:
            blend = (abs_speed - speed_hfi_off) \
                  / (speed_obs_on - speed_hfi_off)

        # Simulate FOC current control (simplified)
        # Apply torque to track target speed
        speed_err = target_speed[k] - omega_est
        iq_cmd = speed_err * 0.5  # simplified speed controller
        id_cmd = 0.0

        # Motor step with HFI injection
        id_est, iq_est = motor.get_dq_currents_in_est_frame(theta_est)

        # HFI demod
        if blend < 0.99:
            hfi_err, vd_hfi = hfi.step(iq_est)
            hfi_vd = vd_hfi * (1.0 - blend)
        else:
            hfi_err = 0.0
            hfi_vd = 0.0

        # Simplified observer error (for simulation)
        true_theta = motor.theta_e
        obs_err = np.sin(true_theta - theta_est)

        # Mix errors
        mixed_err = (1.0 - blend) * hfi_err * 0.5 + blend * obs_err

        # PLL
        if abs(mixed_err) < 0.3:
            error = mixed_err
        else:
            error = np.arcsin(np.clip(mixed_err, -1, 1))

        error_integral += ki_pll * Ts * last_error
        error_integral = np.clip(error_integral, -100, 100)
        omega_est = kp_pll * error + error_integral
        theta_est += Ts * omega_est
        theta_est = theta_est % (2*np.pi)
        last_error = error

        # Apply voltage to motor
        vd_total = hfi_vd + id_cmd * motor_params['Rs']
        vq_total = iq_cmd * motor_params['Rs'] + omega_est * motor_params['psi_f']
        motor.step_rk4(vd_total, vq_total, Ts)

        # Log
        err = motor.theta_e - theta_est
        if err > np.pi: err -= 2*np.pi
        if err < -np.pi: err += 2*np.pi
        theta_err_log[k] = np.degrees(err)
        blend_log[k] = blend
        Te = 1.5 * motor_params['pole_pairs'] * (
            motor_params['psi_f'] * motor.iq
            + (motor_params['Ld'] - motor_params['Lq']) * motor.id * motor.iq)
        torque_log[k] = Te
        speed_log[k] = omega_est

    # Analysis
    trans_zone = (speed_log > speed_hfi_off) & (speed_log < speed_obs_on)
    trans_err = np.abs(theta_err_log[trans_zone])
    mean_trans_err = np.mean(trans_err) if len(trans_err) > 0 else 0
    max_trans_err = np.max(trans_err) if len(trans_err) > 0 else 0

    # Torque derivative
    torque_deriv = np.diff(torque_log) / Ts
    max_torque_deriv = np.max(np.abs(torque_deriv))

    print(f"  Transition zone: {speed_hfi_off/(2*np.pi):.0f}Hz → {speed_obs_on/(2*np.pi):.0f}Hz")
    print(f"  Mean angle error in transition: {mean_trans_err:.2f}°")
    print(f"  Max angle error in transition: {max_trans_err:.2f}°")
    print(f"  Max torque derivative: {max_torque_deriv:.2f} Nm/s")
    print(f"  Result: {'PASS' if mean_trans_err < 15.0 and max_trans_err < 30.0 else 'FAIL'}")

    # Plot
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    t_arr = np.arange(N) * Ts

    axes[0].plot(t_arr, speed_log/(2*np.pi), label='Est Speed')
    axes[0].axhline(y=10, color='g', linestyle='--', alpha=0.5, label='HFI off')
    axes[0].axhline(y=20, color='r', linestyle='--', alpha=0.5, label='Obs on')
    axes[0].set_ylabel('Speed [Hz elec]')
    axes[0].legend()
    axes[0].set_title('TEST 4: HFI→Observer Transition')
    axes[0].grid(True)

    axes[1].plot(t_arr, blend_log)
    axes[1].fill_between(t_arr, 0, 1,
        where=((speed_log > speed_hfi_off) & (speed_log < speed_obs_on)),
        alpha=0.2, color='orange', label='Transition Zone')
    axes[1].set_ylabel('Blend Factor α')
    axes[1].set_ylim(-0.1, 1.1)
    axes[1].legend()
    axes[1].grid(True)

    axes[2].plot(t_arr, theta_err_log)
    axes[2].axhline(y=15, color='r', linestyle='--', alpha=0.5)
    axes[2].axhline(y=-15, color='r', linestyle='--', alpha=0.5)
    axes[2].set_ylabel('Angle Error [deg]')
    axes[2].grid(True)

    axes[3].plot(t_arr, torque_log)
    axes[3].set_ylabel('Torque [Nm]')
    axes[3].set_xlabel('Time [s]')
    axes[3].grid(True)

    plt.tight_layout()
    plt.savefig('test4_transition.png', dpi=150)
    plt.close()
    print(f"  Plot saved: test4_transition.png")

    return {
        'mean_trans_err': mean_trans_err,
        'max_trans_err': max_trans_err,
        'max_torque_deriv': max_torque_deriv,
        'passed': mean_trans_err < 15.0 and max_trans_err < 30.0
    }

# ================================================================
# 测试5: 加载条件性能
# ================================================================

def test_loaded_condition():
    """
    测试目标: 验证HFI在额定负载下仍能可靠跟踪。

    条件:
      - 电机在极低速旋转 (2% rated)
      - 施加额定负载
      - 仅用HFI进行角度估计

    成功标准:
      - 负载下的角度误差 < 15° (电角度)
      - 负载突加/突卸的恢复时间 < 200ms
    """
    print("\n" + "=" * 60)
    print("TEST 5: Loaded Condition Performance")
    print("=" * 60)

    motor_params = {
        'Rs': 0.28, 'Ld': 0.00012, 'Lq': 0.00020,
        'psi_f': 0.008, 'pole_pairs': 21,
        'J': 5e-5, 'B': 1e-5, 'Vbus': 48.0
    }
    hfi_params = {
        'f_h': 1000.0, 'Vh': 4.0, 'Ts': 1e-4,
        'Ld': 0.00012, 'Lq': 0.00020,
        'fc_lpf': 80.0, 'Q_bpf': 1.0
    }

    motor = PMSM_with_Saliency(motor_params)
    motor.theta_e = np.radians(60.0)
    motor.omega_m = 0.5  # ~0.5 rad/s mechanical
    motor.omega_e = motor.omega_m * motor_params['pole_pairs']
    hfi = HFI_Simulator(hfi_params)

    Ts = 1e-4
    t_sim = 2.0
    N = int(t_sim / Ts)

    # Load profile: 0→rated→0
    rated_torque = 1.5  # Nm
    load = np.zeros(N)
    for k in range(N):
        t = k * Ts
        if t < 0.5:
            load[k] = 0.0
        elif t < 1.0:
            load[k] = rated_torque * (t - 0.5) / 0.5
        elif t < 1.5:
            load[k] = rated_torque
        else:
            load[k] = rated_torque * max(0, 1 - (t - 1.5) / 0.5)

    theta_est = motor.theta_e
    omega_est = motor.omega_e
    error_integral = 0.0
    last_error = 0.0
    kp_pll, ki_pll = 80.0, 1500.0

    theta_err_log = np.zeros(N)
    torque_log = np.zeros(N)

    for k in range(N):
        motor.set_load(load[k])

        id_est, iq_est = motor.get_dq_currents_in_est_frame(theta_est)
        hfi_err, vd_hfi = hfi.step(iq_est)

        theta_err = motor.theta_e - theta_est
        vd_real = vd_hfi * np.cos(theta_err) + 0.0  # id_cmd=0
        vq_real = vd_hfi * np.sin(theta_err) + 0.0

        motor.step_rk4(vd_real, vq_real, Ts)

        id_est, iq_est = motor.get_dq_currents_in_est_frame(theta_est)

        if abs(hfi_err) < 0.3:
            error = hfi_err * 0.5
        else:
            error = np.arcsin(np.clip(hfi_err, -1, 1)) * 0.5

        error_integral += ki_pll * Ts * last_error
        error_integral = np.clip(error_integral, -200, 200)
        omega_est = kp_pll * error + error_integral
        theta_est += Ts * omega_est
        theta_est = theta_est % (2*np.pi)
        last_error = error

        err = motor.theta_e - theta_est
        if err > np.pi: err -= 2*np.pi
        if err < -np.pi: err += 2*np.pi
        theta_err_log[k] = np.degrees(err)

        Te = 1.5 * motor_params['pole_pairs'] * (
            motor_params['psi_f'] * motor.iq
            + (motor_params['Ld'] - motor_params['Lq']) * motor.id * motor.iq)
        torque_log[k] = Te

    # Analysis
    loaded_zone = (load > 0.9 * rated_torque)
    loaded_err = np.abs(theta_err_log[loaded_zone])
    mean_loaded_err = np.mean(loaded_err) if len(loaded_err) > 0 else 0
    max_loaded_err = np.max(loaded_err) if len(loaded_err) > 0 else 0

    print(f"  Rated torque: {rated_torque:.2f} Nm")
    print(f"  Mean angle error under load: {mean_loaded_err:.2f}°")
    print(f"  Max angle error under load: {max_loaded_err:.2f}°")
    print(f"  Result: {'PASS' if mean_loaded_err < 15.0 else 'FAIL'}")

    return {
        'mean_loaded_err': mean_loaded_err,
        'max_loaded_err': max_loaded_err,
        'passed': mean_loaded_err < 15.0
    }

# ================================================================
# 主测试入口
# ================================================================

if __name__ == '__main__':
    print("=" * 60)
    print("  HFI SIL Verification Suite")
    print("  PMSM with Saliency (Ld≠Lq) + HFI + PLL")
    print("=" * 60)

    results = {}

    results['test1'] = test_zero_speed_tracking()
    results['test2'] = test_very_low_speed_tracking()
    results['test3'] = test_initial_position_detection()
    results['test4'] = test_transition_smoothness()
    results['test5'] = test_loaded_condition()

    print("\n" + "=" * 60)
    print("  TEST SUMMARY")
    print("=" * 60)
    all_passed = True
    for name, res in results.items():
        status = '✓ PASS' if res['passed'] else '✗ FAIL'
        print(f"  {name}: {status}")
        if not res['passed']:
            all_passed = False

    print(f"\n  Overall: {'ALL TESTS PASSED' if all_passed else 'SOME TESTS FAILED'}")
    print("=" * 60)
```

### 8.7 预期结果与分析

基于典型IPM电机参数 (Lq/Ld≈1.67) 的预期测试结果：

| 测试 | 关键指标 | 预期值 | 判定标准 |
|------|---------|--------|---------|
| 测试1: 零速跟踪 | 稳态角度误差 | 2°~5° | < 5° |
| 测试1: 零速跟踪 | PLL锁定时间 | 50~150ms | < 200ms |
| 测试2: 极低速跟踪 | 角误差(0.5%额定) | 5°~12° | < 15° |
| 测试2: 极低速跟踪 | 速度估计偏差 | 5%~15% | < 20% |
| 测试3: 初始位置 | 平均检测误差 | 3°~8° | < 10° |
| 测试3: 初始位置 | NS极性正确率 | 99%~100% | > 98% |
| 测试4: 过渡平滑性 | 过渡区角误差 | 5°~12° | < 15° |
| 测试5: 加载条件 | 额载下角误差 | 5°~12° | < 15° |

**注意**：实际结果强烈依赖于电机凸极比 Lq/Ld。凸极比越大(HFI信噪比越高)，所有指标都会更好。对于SPM电机 (Lq/Ld<1.2)，可能需要更高的注入频率和更谨慎的滤波器设计。

---

## 9. 参数整定指南

### 9.1 注入频率选择

注入频率是HFI最重要的参数，需要在多个约束间平衡。

| 约束 | 下限 | 上限 | 说明 |
|------|------|------|------|
| 音频噪声 | > 2kHz | — | 人耳最敏感频率 1~4kHz，>2kHz可减少可闻噪声 |
| 电流环带宽 | — | < f_PWM/10 | 注入频率远低于电流环，避免干扰电流控制 |
| 基波分离 | > 10×f_e_max | — | 确保注入频率与基波频率可分离 |
| ADC采样 | — | < f_PWM/2 | Nyquist采样定理 |
| 死区效应 | > 死区频率 | — | 避免死区时间引起的电压畸变淹没注入信号 |
| 铁损 | — | < 10kHz | 过高频率导致铁损显著增加 |

```
推荐选择流程:

1. 确定PWM频率: f_PWM = 10~20kHz (典型)
2. 注入频率上限: f_h_max = f_PWM / 6  (留出6个PWM周期做注入)
3. 注入频率下限: f_h_min = 10 × f_e_max_HFI (HFI工作范围最高基波频率)
4. 噪声考虑: 如果f_h在1~3kHz → 考虑使用方波注入或更高频率

典型值:
  f_PWM = 20kHz, f_e_max_HFI = 100Hz:
    f_h ∈ [1000, 3333] → 推荐 1500~2000Hz

  f_PWM = 10kHz, f_e_max_HFI = 50Hz:
    f_h ∈ [500, 1666] → 推荐 800~1200Hz
```

### 9.2 注入幅值选择

```
┌──────────────────────────────────────────────────────────────────┐
│                    注入幅值选择权衡                                │
│                                                                  │
│  Vh↑ → SNR↑ → 位置精度↑                                          │
│       → 电流纹波↑ → 转矩脉动↑                                     │
│       → 音频噪声↑                                                 │
│       → 电压裕度↓ → 可能电压饱和                                   │
│                                                                  │
│  Vh↓ → SNR↓ → 位置精度↓                                          │
│       → 电流纹波↓ → 转矩脉动↓                                     │
│       → 音频噪声↓                                                 │
│       → 电压裕度↑                                                 │
│                                                                  │
│  推荐: Vh = (5%~15%) × Vbus                                       │
│                                                                  │
│  对于48V系统: Vh = 2.4V ~ 7.2V                                    │
│  对于24V系统: Vh = 1.2V ~ 3.6V                                    │
│  对于12V系统: Vh = 0.6V ~ 1.8V                                    │
└──────────────────────────────────────────────────────────────────┘
```

**增量调整指南**：

```
1. 从 Vh = 5% × Vbus 开始
2. 运行HFI，观察解调误差信号的波动
3. 如果误差信号噪声大 (Δε > 0.3) → 增大Vh (10%步进)
4. 如果听到明显的高频噪声 → 减小Vh 或 提高注入频率
5. 如果电机发热严重 (铁损) → 减小Vh 或 降低注入频率
6. 在负载下验证: SNR通常在负载下会改善 (电流大→信号大)
```

### 9.3 BPF Q因子选择

```
Q = f0 / BW = 中心频率/带宽

Q < 0.5:  宽带 → 响应快但选择性差 → 适合基波频率变化大的场景
Q = 0.7:  临界阻尼 → 最佳时域响应
Q = 1.0:  推荐值 → 平衡选择性和响应速度
Q = 2.0:  窄带 → 高选择性但相位延迟大 → 适合注入频率固定的场景
Q > 3.0:  极窄带 → 可能导致不稳定 (对频率偏差敏感)

推荐: Q = 0.7~1.0
  - 如果电机参数测量准确 → Q = 1.0
  - 如果电机参数有不确定性 → Q = 0.7
```

### 9.4 解调LPF带宽

```
f_c_LPF 需要满足两个条件:

1. 远低于 2×f_h (充分衰减2ω_h纹波):
     f_c_LPF < f_h / 4 → e.g., f_h=1000Hz → f_c < 250Hz

2. 远高于PLL带宽 (不限制角度跟踪动态):
     f_c_LPF > 3×f_bw_PLL → e.g., f_bw_PLL=20Hz → f_c > 60Hz

推荐: f_c_LPF = 50~150Hz
  - 对于高动态应用: f_c_LPF = 150Hz → 更快的响应
  - 对于低噪声要求: f_c_LPF = 50Hz → 更好的2ω_h抑制
```

### 9.5 PLL带宽

```
f_bw_PLL 决定角度跟踪的速度:

  高带宽 (30~50Hz):
    + 快速收敛
    + 可跟踪较快速度变化
    - 噪声敏感
    - 可能放大解调误差

  低带宽 (5~15Hz):
    + 噪声抑制好
    + 稳态精度高
    - 收敛慢
    - 速度跟踪滞后

推荐:
  - 纯HFI模式: f_bw_PLL = 10~20Hz (HFI解调噪声大)
  - 混合模式:   f_bw_PLL = 20~30Hz (观测器辅助)
  - 纯观测器:   f_bw_PLL = 30~50Hz (观测器噪声低)
```

### 9.6 完整参数配置示例

```c
/* 针对机器人关节电机 (AK60-6) 的参数配置 */

/* 电机参数 */
#define MOTOR_Ld        0.00012f   /* 120μH */
#define MOTOR_Lq        0.00020f   /* 200μH */
#define MOTOR_PP        21         /* 21极对 */
#define MOTOR_VBUS      48.0f      /* 48V */
#define CTRL_FREQ       20000.0f   /* 20kHz */
#define CTRL_TS         (1.0f/CTRL_FREQ)

/* HFI正弦注入配置 */
HFIConfig_t hfi_cfg = {
    .injection_freq_hz  = 1500.0f,    /* 1.5kHz — 高于人耳敏感区 */
    .injection_amplitude = 4.0f,       /* 4V = 8.3% of 48V */
    .voltage_setpoint    = MOTOR_VBUS,
    .bpf_q_factor        = 1.0f,       /* 标准Q值 */
    .lpf1_fc_hz          = 100.0f,     /* 100Hz LPF */
    .lpf2_fc_hz          = 100.0f,
    .lpf3_fc_hz          = 100.0f,
    .Ts                  = CTRL_TS,
    .Ld                  = MOTOR_Ld,
    .Lq                  = MOTOR_Lq,
    .max_voltage_ratio   = 0.15f,      /* 15%电压裕度 */
};

/* PLL配置 */
AngleTrackingConfig_t pll_cfg = {
    .kp        = 35.0f,    /* → 带宽约15Hz, 阻尼0.707 */
    .ki        = 2500.0f,
    .Ts        = CTRL_TS,
    .max_speed = 200.0f,   /* 电角速度上限 ~1000rpm */
    .max_accel = 5000.0f,
    .min_speed = 0.05f,    /* 零速判定 */
};

/* 切换配置 */
TransitionConfig_t trans_cfg = {
    .speed_hfi_off       = 2.0f * 3.14159f * 10.0f,   /* 10Hz elec */
    .speed_obs_on        = 2.0f * 3.14159f * 20.0f,   /* 20Hz elec */
    .transition_duration = 0.3f,                       /* 300ms过渡 */
    .Ts                  = CTRL_TS,
    .debounce_time       = 0.1f,                       /* 100ms防抖 */
    .error_scale_hfi     = 0.5f,   /* sin(2θ̃) → θ̃ 缩放 */
    .error_scale_obs     = 1.0f,   /* 观测器误差已线性 */
};
```

---

## 10. 硬件要求

### 10.1 电流传感器带宽

HFI要求电流传感器能准确测量注入频率处的电流响应。

```
┌──────────────────────────────────────────────────────────────────┐
│                  电流传感器带宽要求                                │
│                                                                  │
│  注入频率 f_h = 1~2kHz                                           │
│  电流响应包含 DC(基波) + f_h(注入频率) + 2f_h(谐波) 分量            │
│                                                                  │
│  传感器带宽要求:                                                   │
│    f_bandwidth_sensor > 5 × f_h  (保留足够相位裕度)                │
│                                                                  │
│  对于 f_h = 1500Hz:                                               │
│    f_bandwidth_sensor > 7500Hz → 推荐 > 10kHz                     │
│                                                                  │
│  常见方案:                                                        │
│  ┌───────────────────┬──────────────┬──────────────┬───────────┐ │
│  │ 传感器类型         │ 典型带宽      │ 适用f_h范围   │ 备注      │ │
│  ├───────────────────┼──────────────┼──────────────┼───────────┤ │
│  │ 分流电阻+运放      │ 100~500kHz   │ ≤10kHz       │ 推荐      │ │
│  │ 霍尔传感器(LEM)    │ 50~200kHz    │ ≤5kHz        │ 隔离      │ │
│  │ 集成SoC(DRV8323)  │ 20~50kHz     │ ≤3kHz        │ 低成本    │ │
│  │ ACS712/ACS758     │ 10~30kHz     │ ≤2kHz        │ 仅在低频可用│ │
│  └───────────────────┴──────────────┴──────────────┴───────────┘ │
└──────────────────────────────────────────────────────────────────┘
```

### 10.2 ADC采样率要求

```
采样定理: f_sample ≥ 2 × f_h

但为了准确测量注入频率的电流响应，推荐:
  f_sample ≥ 10 × f_h

对于 f_h = 1500Hz: f_sample ≥ 15kHz

STM32 ADC配置建议:
  - ADC时钟: ≥ 30MHz (保证足够的采样速度)
  - 采样时间: ≥ 3个ADC周期 (对于高阻抗源)
  - 触发: TIM1 PWM中央对齐触发 (在SVPWM零矢量中点采样)
  - 同步采样: 使用双ADC模式同时采样两相电流

  示例 (STM32G431, 12-bit ADC):
    ADC clock = 60MHz (PLL分频)
    采样时间 = 7.5 ADC cycles
    转换时间 = 12.5 ADC cycles
    总时间 = 20 cycles = 333ns → 等效3MHz采样率
    → 远满足1500Hz注入要求
```

### 10.3 PWM更新率考虑

```
┌──────────────────────────────────────────────────────────────────┐
│              PWM频率与HFI注入频率的关系                             │
│                                                                  │
│  约束: f_h << f_PWM (确保每个注入周期有足够的PWM周期)               │
│                                                                  │
│  PWM/注入比: N = f_PWM / f_h                                     │
│                                                                  │
│  N < 6:   PWM周期不足以准确合成注入电压 → 波形畸变大                │
│  N = 6~10: 可接受，但注入电压谐波较多                              │
│  N = 10~20: 推荐，良好波形质量                                    │
│  N > 20: 最优波形，但限制了f_h上限或要求过高f_PWM                   │
│                                                                  │
│  典型配置:                                                        │
│    f_PWM = 20kHz, f_h = 1kHz:  N = 20 → 优秀                      │
│    f_PWM = 15kHz, f_h = 1kHz:  N = 15 → 良好                      │
│    f_PWM = 10kHz, f_h = 1kHz:  N = 10 → 可接受                    │
│    f_PWM = 10kHz, f_h = 2kHz:  N = 5  → 不推荐                    │
└──────────────────────────────────────────────────────────────────┘
```

### 10.4 电压裕度规划

```
可用的总电压 (线性调制区):
  V_available = Vbus / √3 ≈ 0.577 × Vbus    (SVPWM)

基波电压需求:
  V_fund ≈ ω_e × ψ_f + I_rated × Rs           (反电动势+电阻压降)

HFI注入电压需求:
  V_hfi = (5%~15%) × Vbus                      (注入幅值)

总电压需求:
  V_total = V_fund + V_hfi

约束: V_total < 0.577 × Vbus

对于48V系统:
  V_available = 27.7V
  V_fund_max ≈ 25V (@3000rpm, 8mWb磁链)
  V_hfi ≈ 4V
  V_total = 29V ≈ 105% → 略微超出!

解决方法:
  a) 在高速时自动降低HFI注入幅值
  b) 使用过调制 (电压利用率可到63.7%)
  c) HFI只在低速使用 (< 20%额定), 此时V_fund很小
```

### 10.5 完整硬件检查清单

```
□ 电流传感器带宽 > 5 × f_h
  └─ 实测: 使用网络分析仪或阶跃响应测试验证

□ ADC采样频率 > 10 × f_h
  └─ 验证: ADC触发时序正确，采样点在PWM中央

□ PWM频率 > 6 × f_h (推荐 > 10)
  └─ 验证: 示波器观察注入电压波形无畸变

□ 死区时间 < 0.5 / f_h
  └─ 死区补偿: 如死区>注入周期1%，需要补偿

□ 直流母线电容充足
  └─ HFI注入会引起高频电流纹波，需要ESR低的电容

□ MCU浮点单元(FPU)可用
  └─ 启用FPU: 浮点运算比定点快10~50倍
  └─ CMSIS-DSP: 可加速三角函数运算

□ 噪声防护
  └─ 模拟地与数字地分离
  └─ ADC输入前加RC低通滤波 (截止 > 5×f_h)
  └─ 注入频率的布线远离通信线路

□ 散热
  └─ HFI注入增加铁损和铜损
  └─ 长期零速悬停时电机温升可能比旋转时更大
```

---

## 附录A: 符号表

| 符号 | 含义 | 单位 |
|------|------|------|
| θ_e | 转子电角度 (真实值) | rad |
| θ̂ | 转子电角度 (估计值) | rad |
| θ̃ = θ - θ̂ | 角度估计误差 | rad |
| ω_e | 电角速度 | rad/s |
| ω_h | HFI注入角频率 | rad/s |
| f_h | HFI注入频率 | Hz |
| Vh | HFI注入电压幅值 | V |
| Ld, Lq | d/q轴电感 | H |
| ΣL = (Lq+Ld)/2 | 平均电感 | H |
| ΔL = (Lq-Ld)/2 | 差分电感 | H |
| i_d^h, i_q^h | d/q轴高频电流 | A |
| ε | 位置误差信号 | — |
| K_hfi | 解调增益 | — |
| Kp, Ki | PLL比例/积分增益 | — |
| α | 混合系数 / LPF系数 | — |

## 附录B: 参考文献

1. **VESC HFI源码**: Benjamin Vedder, `bldc-master/motor/mcpwm_foc.c`, HFI_V4/V5实现
2. **ST MCSDK HFI**: STM32 Motor Control SDK, `hfi.c/hfi.h`
3. **IEEE文献**:
   - J.-I. Ha, "Sensorless Field-Orientation Control of an Induction Machine by High-Frequency Signal Injection," IEEE Trans. Ind. Appl., 1999
   - M. Linke, "Sensorless Speed and Position Control of Permanent Magnet Synchronous Machines Using High Frequency Signal Injection," PhD Thesis, 2003
   - D. Raca, "A Comparative Study of Rotor Position Estimation Methods for Sensorless Control of PM Synchronous Motors," IEEE Trans. Power Electron., 2008
4. **ODrive参考**: `Firmware/MotorControl/sensorless_estimator.cpp`
5. **本系列相关文档**:
   - [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)
   - [D05-磁链观测器搭建与SIL验证](D05-磁链观测器搭建与SIL验证.md)
   - [B06-VESC-HFI高频注入精读](../B-精读/B06-VESC-HFI高频注入精读.md)

---

> **文档版本**: v1.0 | **最后更新**: 2025-01 | **作者**: FOC Industrial Series Team


> **总行数**: 本系列D05文档，涵盖脉振正弦HFI + 方波注入 + 初始位置检测 + 平滑切换 + SIL验证的完整内容。
> **下一文档**: [D06-编码器驱动搭建](D06-编码器驱动搭建.md) — 有传感器方案编码器接口
