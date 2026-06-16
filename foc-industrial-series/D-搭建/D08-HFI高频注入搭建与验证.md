# D08 — HFI 高频注入从零搭建与验证

> **目标读者**：完成 D01～D07 搭建，具备 FOC 双闭环控制基础的工程师  
> **目标平台**：STM32G431 (Cortex-M4F + FPU + CORDIC)  
> **交付物**：完整 C 代码 + Python SIL 仿真验证脚本  
> **参考文献**：VESC HFI (rotating injection + DFT demod), MESC HFI (square-wave injection), ST MCSDK HFI  
> **预计耗时**：5～8 天（含理解 HFI 数学原理 + 信号链调试）  
> **代码行数参考**：~2800 行 C 代码 + ~1200 行 Python 仿真

---

## 目录

1. [三种 HFI 方案原理对比](#1-三种-hfi-方案原理对比)
2. [为什么机器人关节需要 HFI](#2-为什么机器人关节需要-hfi)
3. [脉振 HFI 从零搭建](#3-脉振-hfi-从零搭建)
4. [信号处理 DSP 实现](#4-信号处理-dsp-实现)
5. [注入参数选择](#5-注入参数选择)
6. [IPM 凸极比的重要性](#6-ipm-凸极比的重要性)
7. [死区补偿在 HFI 中的特殊处理](#7-死区补偿在-hfi-中的特殊处理)
8. [完整 C 代码实现](#8-完整-c-代码实现)
9. [Python 仿真验证](#9-python-仿真验证)
10. [MATLAB/Simulink 等效参考](#10-matlabsimulink-等效参考)

---

## 1. 三种 HFI 方案原理对比

### 1.1 高频注入的数学基石：IPM 高频模型

在静止 αβ 坐标系下，IPM 电机的高频电压方程可表示为：

```
v_αβh = L_αβ · di_αβh/dt
```

其中 L_αβ = [ L_Σ + L_Δ·cos(2θ_e)    L_Δ·sin(2θ_e)       ]
              [ L_Δ·sin(2θ_e)          L_Σ - L_Δ·cos(2θ_e) ]
```
且 L_Σ = (Ld + Lq)/2    ——  平均电感 (mean inductance)
    L_Δ = (Lq - Ld)/2    ——  差模电感 (differential inductance)
    θ_e = 转子电气角度
```

**核心洞察**：高频电感矩阵 L_αβ 中含有 cos(2θ_e) 和 sin(2θ_e) 项——转子位置信息被"编码"在电感矩阵的空间调制中。HFI 的本质就是解调这个 2θ 信息。

> **注意**：上式忽略了反电动势 ωψ_f 项（高频下感抗 ω_h·L ≫ 电阻 R 且 ≫ 反电动势），也忽略了交叉饱和效应 (cross-saturation)。详细讨论见 §1.5。

### 1.2 方案 A：旋转正弦注入法 (Rotating Sinusoidal Injection)

**原理**：在 αβ 坐标系注入一个旋转高频电压矢量：

```
v_αh = V_h · cos(ω_h · t)
v_βh = V_h · sin(ω_h · t)
```

高频电流响应可分解为正序分量 (positive sequence) 和负序分量 (negative sequence)：

```
i_αβh = i_p · e^{j(ω_h·t + π/2)} + i_n · e^{j(-ω_h·t + 2θ_e + π/2)}
```

其中正序分量的幅值为 `i_p = V_h·L_Σ / (ω_h·(L_Σ² - L_Δ²))`，与转子位置无关；
**负序分量的相位含 2θ_e**，幅值为 `i_n = V_h·L_Δ / (ω_h·(L_Σ² - L_Δ²))`。

通过同步旋转滤波器 (synchronous frame filter) 或 DFT 提取负序分量，再通过 PLL/反正切提取 2θ_e。

**优点**：
- 理论上对逆变器非线性 (dead-time) 有一定免疫（利用负序而非幅值）
- 旋转矢量天然平衡，不产生转矩脉动

**缺点**：
- 需要同时注入 αβ 两轴，对电压裕量要求高
- 正序分量远大于负序分量 (>10×)，对电流检测精度要求苛刻
- **L_Δ 被 L_Σ 掩盖**：负序提取的信噪比天然差
- VESC 实测：仅适用于 Lq/Ld > 2.0 的高凸极比电机

### 1.3 方案 B：脉振正弦注入法 (Pulsating Sinusoidal Injection)

**原理**：在估算 d̂ 轴注入脉振高频电压，q̂ 轴注入 0：

```
v_d̂h = V_h · cos(ω_h · t)
v_q̂h = 0
```

当估算角度 θ̂ 与真实角度 θ 存在误差 Δθ = θ - θ̂ 时，真实的物理 dq 轴电压为（旋转变换 R(+Δθ)）：

```
v_dh = V_h · cos(ω_h·t) · cos(Δθ)
v_qh = V_h · cos(ω_h·t) · sin(Δθ)
```

q 轴高频电流响应：

```
i_qh ≈ (V_h·L_Δ / (ω_h·Ld·Lq)) · sin(2Δθ) · sin(ω_h·t)
```

通过同步解调 (乘以 sin(ω_h·t) 再 LPF) 得到：

```
ε = LPF{ i_qh · sin(ω_h·t) } ≈ K · sin(2Δθ) ≈ 2K · Δθ  (小误差时)
```

这个误差信号 ε 送入 PLL/Luenberger 观测器即可收敛到 Δθ = 0。

**优点**：
- 只在 d̂ 轴注入，电压裕量消耗小（~50% vs 旋转法）
- **信号直接与凸极比相关**，信噪比优于旋转法
- 对 Lq/Ld > 1.2 即可可靠工作
- ST MCSDK 和大多数工业方案采用此法

**缺点**：
- 当 Δθ 接近 0 或 π/2 时，sin(2Δθ) → 0，信号消失（需要初始位置检测）
- 转矩脉动主要由估算角度误差引起

### 1.4 方案 C：方波注入法 (Square Wave Injection)

**原理**：在 d̂ 轴注入高频方波电压序列（频率为 PWM 频率的一半）：

```
v_d̂h[k] = +V_h,  v_d̂h[k+1] = -V_h,  (交替)
v_q̂h[k] = 0
```

通过相邻两个采样点的电流差分提取位置信息：

```
Δi_q̂ = i_q̂[k] - i_q̂[k-1]
ε = Δi_q̂ · sign(v_d̂h[k]) ≈ K' · sin(2Δθ)
```

**优点**：
- **注入频率可达 f_pwm/2**，远高于正弦注入 (通常 f_pwm/2 ≈ 8-16kHz)
- 对逆变器非线性有天然免疫（差分消除低频非线性）
- 带宽极高，适合高速切换 + HFI 的混合控制
- MESC 固件实测效果优秀

**缺点**：
- 高频方波的 di/dt 极大，对电流采样时序要求苛刻
- ADC 需在 PWM 中心点采样以避开开关噪声
- 高频涡流损耗和 EMI 较大
- 需要高精度电流传感器

### 1.5 方案对比总结

| 特性 | 旋转正弦 (VESC) | 脉振正弦 (ST MCSDK) | 方波注入 (MESC) |
|---|---|---|---|
| 注入域 | αβ 静止坐标系 | d̂ 估算旋转坐标系 | d̂ 估算旋转坐标系 |
| 注入频率 | 500Hz-2kHz | 500Hz-2kHz | f_pwm/2 (8-16kHz) |
| 位置提取 | 负序分量 DFT/PLL | 同步解调 + LPF | 电流差分 + 符号 |
| 所需凸极比 Lq/Ld | > 2.0 | > 1.2 | > 1.15 |
| 电压裕量消耗 | 高 (~100% Vh) | 中 (~50% Vh) | 低 (~30% Vh) |
| 计算复杂度 | 高 (DFT/多个BPF) | 中 (BPF+LPF+PLL) | 低 (差分+符号) |
| 逆变器非线性免疫 | 一般 | 一般 | 好 (差分消除) |
| 可闻噪声 | 500-2000Hz 明显 | 500-2000Hz 明显 | >8kHz 不可闻 |
| 推荐应用场景 | 高凸极比 IPM | 通用 IPM (Lq/Ld>1.2) | 高速/低噪声要求 |

### 1.6 交叉饱和效应 (Cross-Saturation)

在重载情况下，d 轴电流产生的磁场会影响 q 轴电感（反之亦然），导致电感矩阵变为：

```
L_αβ = [ L_Σ + L_Δ·cos(2θ_e) - L_x·sin(2θ_e)    L_Δ·sin(2θ_e) + L_x·cos(2θ_e)  ]
       [ L_Δ·sin(2θ_e) + L_x·cos(2θ_e)            L_Σ - L_Δ·cos(2θ_e) + L_x·sin(2θ_e) ]
```

其中 L_x 是交叉饱和项。这导致估算角度产生一个偏置误差：

```
θ_err ≈ 0.5 · atan2(L_x, L_Δ)
```

**缓解方法**：
1. 轻载下运行 HFI（机器人关节在零速时通常无负载）
2. 离线标定 L_x(Ld, Lq) 并前馈补偿
3. 方波注入法对交叉饱和的敏感度低于正弦法

---

## 2. 为什么机器人关节需要 HFI

### 2.1 机器人关节的特殊需求

| 需求 | 传统方案 | HFI 优势 |
|---|---|---|
| 零速满转矩 | 需要编码器 / Hall | 可在零速产生额定转矩 |
| 上电初始位置 | 需要绝对编码器 / Hall / 强制对齐 | 静止检测 ±180° 内初始位置 |
| 低速平滑控制 | SMO 在 <5% 额定转速失效 | HFI 覆盖 0～10% 额定转速 |
| 碰撞检测 | 需要力矩传感器 | 结合 FOC 可实现阻抗控制 |
| 成本 | 编码器 + 减速器 | 可用低线数编码器或无传感器 |

### 2.2 SMO vs HFI vs 编码器

```
                 零速    低速(0-5%)   中速(5-20%)   高速(>20%)
SMO (滑模观测器)  ✗        ✗             △             ✓
HFI (高频注入)     ✓        ✓             ✓             ✗ (电压裕量不足)
编码器 (增量)     ✓*       ✓             ✓             ✓
编码器 (绝对)     ✓        ✓             ✓             ✓
混合 HFI+SMO      ✓        ✓             ✓             ✓

✓* = 需要上电找Z相 / 已知初始位置
```

**典型机器人关节控制策略**：

```
上电 → HFI初始位置检测 → HFI低速闭环 → 混合切换区(SMO+HFI融合)
→ 中高速SMO → 全速域无传感器控制
```

### 2.3 机器人关节零速转矩剖面

```
                    典型负载转矩
                        ↑
    ┌───────────────────┼───────────────────┐
    │  HFI 工作区域     │                   │
    │  (0 ~ 10% ω_nom) │   SMO 工作区域    │
    │                   │                   │
    │  ████████████     │  ████████████████ │
    │  ████████████     │  ████████████████ │
────┼───────────────────┼───────────────────┼──→ ω
    0                  5%                  10%
```

机器人在抓取/放置物体时，关节可能长时间工作在接近零速的状态，但需要持续输出力矩以克服重力。此时 SMO 反电动势信号为零，完全失效；而 HFI 通过凸极效应提取位置信号，不受转速影响。

---

## 3. 脉振 HFI 从零搭建

> 本节是全文最核心部分，详细推导脉振正弦注入法的每一个信号处理环节。

### 3.1 d 轴高频电压注入

在估算的 d̂ 旋转坐标系中，注入脉振电压：

```
v_d̂h[n] = V_h · cos(ω_h · n · T_s)
v_q̂h[n] = 0

其中：
  V_h  = 注入电压幅值 (典型值 10~30V 或 10%～30% Vbus)
  ω_h  = 2π · f_h, f_h 典型 500～2000 Hz
  T_s  = 电流环采样周期 = 1/f_pwm (典型 62.5μs @16kHz)
```

注入电压叠加到 FOC 电流环输出：

```
v_d̂_total = v_d̂_PI + v_d̂h
v_q̂_total = v_q̂_PI + v_q̂h (= v_q̂_PI + 0)
```

**关键约束**：
- V_h 不能超过电压裕量：`V_h + sqrt(v_d_PI² + v_q_PI²) < V_bus / √3`
- 注入频率必须远低于 PWM 频率：`f_h < f_pwm / 4`（工程经验）

### 3.2 q 轴高频电流响应提取

当 θ̂ ≠ θ 时，注入的 d̂ 轴电压会"泄漏"到真实的 q 轴，产生高频电流响应。完整的数学推导如下：

**Step 1**：估算坐标系到真实坐标系的变换

估算 d̂q̂ 与真实 dq 的关系由一个旋转变换 R(Δθ) 描述：

```
[v_d ]   [ cos(Δθ)  -sin(Δθ) ] [v_d̂]
[v_q ] = [ sin(Δθ)   cos(Δθ) ] [v_q̂]

其中 Δθ = θ_real - θ_estimated
```

代入注入电压 `v_d̂ = V_h·cos(ω_h·t)`, `v_q̂ = 0`，经过旋转变换 R(+Δθ)：

```
v_dh = V_h · cos(ω_h·t) · cos(Δθ)
v_qh = V_h · cos(ω_h·t) · sin(Δθ)
```

**Step 2**：真实 dq 坐标系下的高频电机方程

忽略反电动势和电阻（高频近似 ω_h·L ≫ R）：

```
v_dh ≈ Ld · di_dh/dt
v_qh ≈ Lq · di_qh/dt
```

在频域中：

```
i_dh(s) = v_dh(s) / (s·Ld)
i_qh(s) = v_qh(s) / (s·Lq)
```

**Step 3**：代入得到 q 轴和 d 轴高频电流

```
i_qh(t) = ∫ v_qh(t)/Lq · dt
        = V_h/(ω_h·Lq) · sin(Δθ) · sin(ω_h·t)

i_dh(t) = ∫ v_dh(t)/Ld · dt
        = V_h/(ω_h·Ld) · cos(Δθ) · sin(ω_h·t)
```

**Step 4**：变换回估算坐标系

估算坐标系下的 q 轴电流：

```
i_q̂h = -i_dh·sin(Δθ) + i_qh·cos(Δθ)
      = -V_h/(ω_h·Ld)·cos(Δθ)·sin(Δθ)·sin(ω_h·t) + V_h/(ω_h·Lq)·sin(Δθ)·cos(Δθ)·sin(ω_h·t)
      = V_h/ω_h·sin(Δθ)·cos(Δθ)·sin(ω_h·t)·(-1/Ld + 1/Lq)
      = V_h/ω_h·sin(2Δθ)/2·sin(ω_h·t)·(1/Lq - 1/Ld)
      = -V_h/ω_h·sin(2Δθ)/2·sin(ω_h·t)·(Lq-Ld)/(Ld·Lq)
```

**关键结论**（对于 Lq > Ld 的 IPM 电机）：

```
i_q̂h(t) = -K_h · sin(2Δθ) · sin(ω_h·t)

其中 K_h = V_h · (Lq-Ld) / (2 · ω_h · Ld · Lq) = V_h · L_Δ / (ω_h · Ld · Lq)
```

信号的幅度正比于 sin(2Δθ)：当 Δθ → 0 或 Δθ → π/2 时，信号消失。
这造成了 HFI 的 180° 模糊性问题（见 §3.6）。

> **重要**：由于 i_q̂h ∝ -sin(2Δθ)·sin(ω·t)，同步解调时必须使用 **-sin(ω·t)** 才能得到正比于 +sin(2Δθ) ≈ +2Δθ 的误差信号，从而构成负反馈闭环。对于 Ld > Lq 的电机（罕见），应使用 +sin(ω·t)。

### 3.3 带通滤波 (BPF)

实际采样到的电流 `i_q̂[n]` 包含三部分：

```
i_q̂[n] = i_q̂_fundamental + i_q̂_HFI + noise
```

其中 `i_q̂_fundamental` 是 FOC 电流环产生的基频转矩电流（DC～几百 Hz），`i_q̂_HFI` 是频率在 f_h 附近的高频响应分量。使用带通滤波器提取后者：

```
i_q̂_BPF[n] = BPF{ i_q̂[n] }
```

BPF 中心频率 = f_h，带宽 = 2·f_center/Q（Q 典型 5~10）。

详细的 IIR BPF 设计见 §4.2。

### 3.4 同步解调 (Synchronous Demodulation)

将 BPF 输出乘以本地生成的 **-sin(ω_h·t)** 信号（注意负号）：

```
ε_raw[n] = i_q̂_BPF[n] · (-sin(ω_h · n · T_s))

展开 (Lq > Ld 时 i_q̂_BPF ∝ -sin(2Δθ)·sin(ω_h·t))：
ε_raw[n] ≈ (-K_h · sin(2Δθ) · sin(ω_h·t)) · (-sin(ω_h·t))
        = K_h · sin(2Δθ) · sin²(ω_h·t)
        = K_h · sin(2Δθ) · (1 - cos(2ω_h·t))/2
```

> **为什么用 -sin 而非 +sin**：对于 Lq > Ld 的标准 IPM 电机，i_q̂h 与 -sin(ω·t) 同号（见 §3.2 推导），因此解调必须用 -sin(ω·t) 才能得到 DC 分量 = +K_h·sin(2Δθ)/2，从而在 PLL 中构成负反馈。如果使用 +sin(ω·t)，会得到 -K_h·sin(2Δθ)/2，变成正反馈导致 PLL 发散。对于 Ld > Lq 的电机（极其罕见，如某些特殊设计的 SynRM），应使用 +sin(ω·t)。

### 3.5 低通滤波 (LPF)

LPF 滤除 2ω_h 分量，提取 DC/低频的误差信号：

```
ε[n] = LPF{ ε_raw[n] }
     = K_h/2 · sin(2Δθ)
     ≈ K_h · Δθ     (|Δθ| ≪ 1 时，sin(2Δθ) ≈ 2Δθ)
```

这样得到了与角度误差 Δθ 成正比的信号 `ε = K · Δθ`。

二阶 IIR LPF 设计见 §4.3。

### 3.6 Luenberger 观测器 / PLL

**为什么需要 PLL？**

直接对 ε 积分无法得到角度，因为：
1. ε → 0 只是 sin(2Δθ) → 0 的**必要但不充分**条件（Δθ = 0, π, -π/2, π/2 都使 sin(2Δθ)=0）
2. Δθ = 0 是稳定平衡点（stable equilibrium）
3. Δθ = π（N 极朝北）是不稳定平衡点：微小的扰动会使 Δθ → 0
4. Δθ = ±π/2 是稳定平衡点（**这是 N/S 极混淆问题**）

**PLL 结构（标准 Type-II 锁相环）**：

```
ε[n] ──→ [Kp] ──→ (+) ──→ [1/s] ──→ ω̂[n] ──→ [1/s] ──→ θ̂[n]
            ↑                         │
            └──── [Ki/s] ────────────┘
```

离散域实现（前向欧拉 + 双线性变换混合）：

```c
// PLL for HFI angle tracking
typedef struct {
    float kp;           // 比例增益
    float ki;           // 积分增益
    float integral;     // 积分器状态 (速度估计)
    float position;     // 位置积分器状态 (角度估计)
    float speed_est;    // 估计速度输出
    float Ts;           // 采样周期
} HFI_PLL_t;

float hfi_pll_update(HFI_PLL_t *pll, float error) {
    // error ≈ K * (θ - θ̂) or K * sin(2(θ-θ̂))
    // Type-II PLL: 二阶环路滤波器 + 积分

    pll->integral += pll->ki * pll->Ts * error;
    // Anti-windup
    if (pll->integral >  pll->speed_est_max) pll->integral = pll->speed_est_max;
    if (pll->integral < -pll->speed_est_max) pll->integral = -pll->speed_est_max;

    float speed_raw = pll->kp * error + pll->integral;

    // Speed limit
    if (speed_raw >  pll->speed_est_max) speed_raw =  pll->speed_est_max;
    if (speed_raw < -pll->speed_est_max) speed_raw = -pll->speed_est_max;

    pll->speed_est = speed_raw;
    pll->position += speed_raw * pll->Ts;

    // Wrap to [0, 2π]
    while (pll->position >= 2.0f * M_PI) pll->position -= 2.0f * M_PI;
    while (pll->position < 0.0f)           pll->position += 2.0f * M_PI;

    return pll->position;
}
```

**PLL 参数设计**：

对于二阶 PLL，闭环传递函数为：

```
H(s) = (Kp·s + Ki) / (s² + Kp·s + Ki) = 2ζ·ω_n·s + ω_n² / (s² + 2ζ·ω_n·s + ω_n²)

其中：
  ω_n = sqrt(Ki)      —— 自然频率 (rad/s)
  ζ = Kp/(2·sqrt(Ki)) —— 阻尼比
```

推荐：
- `ζ = 0.707`（最佳阻尼）
- `ω_n = 2π · f_n`，其中 `f_n` = BPF 带宽的 1/5 ~ 1/10（确保 PLL 不响应注入频率）
- 典型值：`f_n = 30～100 Hz`

```c
// PLL gain calculation
// f_n: natural frequency in Hz, damping: 0.707, Ts: sample time
void hfi_pll_set_bandwidth(HFI_PLL_t *pll, float f_n, float Ts) {
    float wn = 2.0f * M_PI * f_n;
    float damping = 0.707f;
    pll->kp = 2.0f * damping * wn;
    pll->ki = wn * wn;
    pll->Ts = Ts;
}
```

### 3.7 N/S 极判别 (Polarity Detection)

脉振 HFI 存在 180° 模糊性（因为 sin(2Δθ) 无法区分 Δθ 和 Δθ+π）。判别 N/S 极的方法：

**方法 1：d 轴电流二次谐波法**

利用铁心磁饱和的非线性：当 d 轴电流与永磁体磁场同向时（N 极），磁路饱和加剧，Ld 减小。

注入正/负方向的短脉冲电压，观察电流上升速率：

```c
// Polarity detection via saturation
float hfi_detect_polarity(HFI_State_t *hfi) {
    // Inject positive pulse on d-axis
    float v_d_pos = +V_pulse;
    float i_d_rise_pos = measure_di_d_dt(v_d_pos);

    // Inject negative pulse on d-axis
    float v_d_neg = -V_pulse;
    float i_d_rise_neg = measure_di_d_dt(v_d_neg);

    // N pole: positive d-current increases saturation → Ld smaller → di/dt larger
    if (i_d_rise_pos > i_d_rise_neg) {
        return 0.0f;  // Already aligned to N pole
    } else {
        return M_PI;  // Aligned to S pole, add 180 degrees
    }
}
```

**方法 2：VESC/MESC 的 FOC_AMB_MODE**

在 VESC 中，HFI 启动时短时间以开环模式运行一个小角度，观察电流响应。如果电流异常大，则说明 N/S 极性反了，自动 +π。

### 3.8 完整信号链路总图

```
                          ┌──────────────────────────────────────────────┐
                          │              脉振 HFI 信号链                 │
                          │                                              │
 i_a ──→ [Clarke] ──→ i_αβ ──→ [Park(θ̂)] ──→ i_d̂,i_q̂                    │
 i_b ──→               i_c     │                                         │
                               │                                         │
                    ┌──────────┘                                         │
                    ↓                                                     │
              i_q̂ ──→ [BPF @f_h] ──→ i_q̂_BPF                              │
                                         │                               │
                    ┌────────────────────┘                               │
                    ↓                                                     │
              [× sin(ω_h·t)] ──→ ε_raw ──→ [LPF] ──→ ε ≈ K·sin(2Δθ)    │
                    ↑                                │                   │
              ┌─────┘                                ↓                   │
              │                                [PLL / Observer]          │
        sin(ω_h·t)  ← [CORDIC / sin_table]         │                     │
                                                    ↓                   │
                                              θ̂, ω̂ ──→ [Park(θ̂)] ──→ 闭环 │
                                              │                         │
                                              └──→ [Park⁻¹] ──→ v_αβ    │
                                                    ↑                   │
                                              v_d̂_PI + v_d̂h              │
                                              v_q̂_PI + 0                 │
                          └──────────────────────────────────────────────┘
```

---

## 4. 信号处理 DSP 实现

### 4.1 数字滤波器基础：Direct Form II Transposed

HFI 信号链中所有 IIR 滤波器统一采用 **Direct Form II Transposed (DF2T)** 结构：

**优点**：
- 数值精度优于 Direct Form I（减少舍入误差累积）
- 适合浮点实现
- 无内部溢出风险（浮点）

**二阶 DF2T 差分方程**：

```
y[n] = b0·x[n] + b1·x[n-1] + b2·x[n-2] - a1·y[n-1] - a2·y[n-2]
```

结构如图：

```
x[n] ──→ [b0] ──→ (+) ──→ y[n]
                    ↑
x[n-1] → [b1] ──→ (+)
                    ↑
x[n-2] → [b2] ──→ (+)
                    ↑
y[n-1] → [-a1] ─→ (+)
                    ↑
y[n-2] → [-a2] ─→ (+)
```

### 4.2 IIR 带通滤波器 (BPF) 设计

**设计规格**：
- 类型：二阶 IIR (Biquad)
- 中心频率：f_h（注入频率，如 1000Hz）
- Q 因子：5～10（控制带宽 BW = f_h/Q）
- 采样率：f_s = f_pwm（如 16kHz）

**从模拟原型到数字滤波器**：

模拟带通传递函数（s 域）：

```
H_BPF(s) = (s/Q·ω_0) / (s² + s/Q·ω_0 + ω_0²)

其中 ω_0 = 2π·f_h
```

通过双线性变换 (Bilinear Transform) `s = 2·f_s · (1-z⁻¹)/(1+z⁻¹)` 离散化：

```c
// Design BPF biquad coefficients via bilinear transform
void bpf_design(biquad_t *filt, float f0, float Q, float fs) {
    float w0 = 2.0f * M_PI * f0;
    float T = 1.0f / fs;

    // Pre-warp the center frequency for bilinear transform
    float w0_warped = 2.0f * fs * tanf(w0 * T / 2.0f);

    // Analog prototype coefficients (after pre-warp)
    float alpha = w0_warped / Q;
    float w02 = w0_warped * w0_warped;

    // Bilinear transform: s = 2*fs*(1-z^-1)/(1+z^-1)
    // H(s) = (alpha*s) / (s^2 + alpha*s + w0^2)
    //
    // After bilinear:
    // b0 =  2*fs*alpha / den
    // b1 =  0          / den
    // b2 = -2*fs*alpha / den
    // a1 =  (2*w0^2 - 8*fs^2) / den
    // a2 =  (4*fs^2 - 2*fs*alpha + w0^2) / den
    //
    // where den = 4*fs^2 + 2*fs*alpha + w0^2

    float fs2 = 2.0f * fs;
    float fs4 = 4.0f * fs * fs;
    float den = fs4 + fs2 * alpha + w02;

    filt->b0 =  fs2 * alpha / den;
    filt->b1 =  0.0f;
    filt->b2 = -fs2 * alpha / den;
    filt->a1 =  (2.0f * w02 - 2.0f * fs4) / den;  // 2*w0^2 - 8*fs^2
    filt->a2 =  (fs4 - fs2 * alpha + w02) / den;
}
```

### 4.3 IIR 低通滤波器 (LPF) 设计

**设计规格**：
- 类型：二阶 IIR Butterworth
- 截止频率：f_c = 2·f_h / 5 到 f_h / 3（确保滤除 2f_h，保留 Δθ 信号）
- 采样率：f_s = f_pwm

```c
// Design 2nd-order Butterworth LPF via bilinear transform
void lpf_butterworth_design(biquad_t *filt, float fc, float fs) {
    float w0 = 2.0f * M_PI * fc;
    float T = 1.0f / fs;

    // Pre-warp
    float w0_warped = 2.0f * fs * tanf(w0 * T / 2.0f);

    // Butterworth 2nd order: H(s) = w0^2 / (s^2 + sqrt(2)*w0*s + w0^2)
    float w02 = w0_warped * w0_warped;
    float sqrt2_w0 = 1.4142135623730951f * w0_warped;

    float fs2 = 2.0f * fs;
    float fs4 = 4.0f * fs * fs;
    float den = fs4 + fs2 * sqrt2_w0 + w02;

    filt->b0 = w02 / den;
    filt->b1 = 2.0f * w02 / den;
    filt->b2 = w02 / den;
    filt->a1 = (2.0f * w02 - 2.0f * fs4) / den;
    filt->a2 = (fs4 - fs2 * sqrt2_w0 + w02) / den;
}
```

### 4.4 完整的 Biquad 滤波器结构体与运行函数

```c
// Second-order biquad filter (Direct Form II Transposed)
typedef struct {
    float b0, b1, b2;   // Numerator coefficients
    float a1, a2;       // Denominator coefficients (a0 normalized to 1)
    float x1, x2;       // Input history: x[n-1], x[n-2]
    float y1, y2;       // Output history: y[n-1], y[n-2]
} biquad_t;

void biquad_init(biquad_t *filt) {
    filt->x1 = 0.0f; filt->x2 = 0.0f;
    filt->y1 = 0.0f; filt->y2 = 0.0f;
}

// DF2T step: y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
static inline float biquad_step(biquad_t *f, float x) {
    float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2
            - f->a1 * f->y1 - f->a2 * f->y2;

    // Shift history
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;

    return y;
}
```

### 4.5 CORDIC sin/cos 表生成

对于 STM32G431，可以利用硬件 CORDIC 加速器直接计算 sin/cos，无需预存查找表。但在通用 C 实现中，我们使用预先计算的 sin 表以提高注入信号生成效率。

```c
// HFI injection signal generator
typedef struct {
    float   amplitude;        // V_h (Volts)
    float   frequency_hz;     // f_h (Hz)
    float   Ts;               // Sample period
    float   phase;            // Current phase accumulator
    float   phase_step;       // 2π·f_h·Ts
    float   sin_val;          // Current sin value
    float   cos_val;          // Current cos value
} hfi_injector_t;

void hfi_injector_init(hfi_injector_t *inj, float Vh, float fh, float Ts) {
    inj->amplitude = Vh;
    inj->frequency_hz = fh;
    inj->Ts = Ts;
    inj->phase = 0.0f;
    inj->phase_step = 2.0f * M_PI * fh * Ts;
    inj->sin_val = 0.0f;
    inj->cos_val = 1.0f;
}

// Update injection signal each control cycle
// On STM32G4, this uses CORDIC hardware:
//   LL_CORDIC_WriteData(CORDIC, (uint32_t)(phase_q31));
//   sin_val = (float)(int32_t)LL_CORDIC_ReadData(CORDIC) / 2147483648.0f;
static inline void hfi_injector_update(hfi_injector_t *inj) {
    // Phase accumulation
    inj->phase += inj->phase_step;
    if (inj->phase >= 2.0f * M_PI) {
        inj->phase -= 2.0f * M_PI;
    }

    // Software sin/cos (replace with CORDIC hardware on STM32G4)
    inj->sin_val = sinf(inj->phase);
    inj->cos_val = cosf(inj->phase);
}

// Get injection voltage for d-axis
static inline float hfi_injector_get_vd(hfi_injector_t *inj) {
    return inj->amplitude * inj->cos_val;
}

// Get demodulation reference signal
// NOTE: For Lq > Ld motors, use -sin(ω_h·t) for negative feedback.
// For Ld > Lq (rare), use +sin(ω_h·t) instead.
// This sign is configurable via the hfi_controller_t.demod_sign field.
static inline float hfi_injector_get_demod_ref(hfi_injector_t *inj, float demod_sign) {
    return demod_sign * inj->sin_val;  // ±sin(ω_h·t) for synchronous demod
}
```

---

## 5. 注入参数选择

### 5.1 注入频率 f_h 的选择

| 频率范围 | 优点 | 缺点 | 适用场景 |
|---|---|---|---|
| 250～500 Hz | 信号强，信噪比高 | **可闻噪声大** (人耳最敏感) | 工业应用（不关心噪声） |
| 500～1000 Hz | 折中方案 | 部分可闻 | 通用推荐 |
| 1000～2000 Hz | 噪声减小 | 信号衰减 (∝1/f_h) | 机器人关节 |
| >2000 Hz | 接近不可闻 | 信号弱，需大V_h | 需配合高PWM频率 |

**工程约束**：

```
f_h 的上下界：
  f_h_min > 10 × f_PLL       (注入频率需远大于PLL带宽)
  f_h_max < f_pwm / 4         (奈奎斯特约束的工程余量)
  f_h_max < f_current_loop / 2  (电流环需跟踪HFI)
```

典型配置：`f_pwm = 16kHz`, `f_h = 1000Hz`, `f_PLL = 50Hz`

### 5.2 注入幅值 V_h 的选择

```
V_h 的经验公式：
  V_h_min = K_margin · ω_h · Ld · I_noise    (最小信号检测)
  V_h_max = V_bus/√3 - V_FOC_headroom       (电压裕量约束)

典型值：
  V_h = 10% ~ 30% V_bus
  V_h = 15V ~ 45V (48V系统)
  V_h = 5V ~ 15V  (24V系统)
```

**V_h 过小**：信号淹没在噪声中，角度估计方差大
**V_h 过大**：
- 电压裕量不足，电流环饱和
- 高频铁耗增大
- 可闻噪声增大
- 转矩脉动增大

### 5.3 注入频率与电流环带宽的关系

```
              ┌─────────────────────────────────────┐
    增益 ↑   │  电流环 BW (通常 1kHz~3kHz)          │
              │  ████████████                       │
              │  ████████████     HFI 注入 f_h       │
              │  ████████████        │              │
              │  ████████████     ████              │
              │                   ████              │
              └───────────────────┼──────────────────┼──→ f
                                  f_h               f_pwm/2
```

**重要**：HFI 注入频率应在电流环带宽**之外**（更高频率），这样电流环 PI 不会试图跟踪并消除 HFI 电流。如果 f_h 在电流环带宽内，PI 控制器会把 HFI 电流当作"误差"去补偿，严重削弱注入效果。

**解决方案**：
1. 提高 f_h 到电流环带宽之外（f_h > 3 × f_current_loop_BW）
2. 或者在电流环反馈通道中加入陷波滤波器 (notch filter @ f_h)

### 5.4 参数推荐表

| 参数 | 24V 系统 | 48V 系统 | 机器人关节 (48V) |
|---|---|---|---|
| f_pwm | 16 kHz | 16 kHz | 20 kHz |
| f_h | 800 Hz | 1000 Hz | 1500 Hz |
| V_h | 5~12 V | 15~30 V | 10~20 V |
| BPF Q | 5 | 7 | 10 |
| LPF f_c | 200 Hz | 250 Hz | 300 Hz |
| PLL f_n | 30 Hz | 50 Hz | 80 Hz |
| PLL ζ | 0.707 | 0.707 | 0.707 |

## 6. IPM 凸极比的重要性

### 6.1 凸极比定义与 HFI 可行性

凸极比 (Saliency Ratio):

```
ρ = Lq / Ld

其中：
  Ld = d 轴电感（直轴，与永磁体磁场同向）
  Lq = q 轴电感（交轴，与永磁体磁场垂直）
```

**HFI 工作条件**：

```
i_q̂h ∝ (Lq - Ld) = Ld·(ρ - 1)

所以 ρ > 1 是 HFI 的必要条件
```

| 电机类型 | 典型 ρ | HFI 可行性 | 说明 |
|---|---|---|---|
| SPMSM (表贴) | 1.0 ~ 1.1 | **不可直接使用** | Ld ≈ Lq，凸极极弱 |
| IPMSM (内嵌) | 1.5 ~ 3.0 | ✅ 理想 | 嵌入式永磁体天然产生凸极 |
| IPMSM (V型) | 2.0 ~ 4.0 | ✅ 非常好 | 丰田Prius电机典型 ρ≈3 |
| SynRM (同步磁阻) | 5.0 ~ 10.0 | ✅ 极好 | 无永磁体，纯磁阻凸极 |

### 6.2 为什么 SPMSM 不能直接使用 HFI

对于 SPMSM，Ld ≈ Lq，所以：

```
L_Δ = (Lq - Ld)/2 ≈ 0
K_h = V_h·L_Δ / (ω_h·Ld·Lq) ≈ 0
```

q 轴高频电流响应几乎为零，无法提取位置信号。

### 6.3 饱和凸极 (Saturation-based Saliency)

即使是 SPMSM，d 轴电流会引起不同程度的磁路饱和，产生**人工凸极**：

```
当 i_d < 0（弱磁方向）：永磁体磁场被部分抵消 → Ld 增大
当 i_d > 0（增磁方向）：永磁体磁场被增强 → Ld 减小（饱和）
```

通过注入负的 d 轴偏置电流 (i_d_bias)，可以在 SPMSM 上产生有效的凸极：

```
随着 i_d_bias < 0：
  Lq 近似不变
  Ld 因部分退磁而增大
  ρ_effective = Lq / Ld_effective > 1.0
```

**注意**：
- i_d_bias 消耗额外的电流容量，降低转矩输出
- 需要离线标定 Ld(i_d), Lq(i_q) 映射
- 这种方法在 ST MCSDK 的 I-F 启动 + HFI 中广泛使用

### 6.4 VESC/MESC 的极性检测方法：FOC_AMB_MODE

VESC 固件引入 `FOC_AMB_MODE` 用于 HFI 初始极性判别：

1. 上电后，HFI 先收敛到一个角度（可能是 N 极或 S 极，不确定）
2. 短暂进入"模糊模式"：在估算 d 轴注入一个小电流脉冲
3. 测量 d 轴电感的饱和程度（通过 di/dt）
4. 如果饱和程度不符预期 → 角度 +π
5. 确认后切换到正常 HFI+PLL 模式

```c
typedef enum {
    HFI_AMB_NONE = 0,       // No ambiguity resolution active
    HFI_AMB_IN_PROGRESS,    // Currently resolving polarity
    HFI_AMB_DONE            // Polarity resolved, angle confirmed
} hfi_amb_state_t;
```

### 6.5 凸极比与 HFI 信噪比的定量关系

```
SNR_HFI ∝ (ρ - 1)² / ρ

ρ=1.1 → SNR ∝ 0.009  (极低，几乎不可用)
ρ=1.3 → SNR ∝ 0.069  (勉强可用)
ρ=1.5 → SNR ∝ 0.167  (可用)
ρ=2.0 → SNR ∝ 0.500  (好)
ρ=3.0 → SNR ∝ 1.333  (非常好)
```

**工程建议**：
- ρ > 1.5：脉振 HFI 可靠
- 1.2 < ρ < 1.5：需要更大的 V_h、更窄的 BPF、更慢的 PLL
- ρ < 1.2：考虑方波注入法 (MESC) 或饱和凸极法

---

## 7. 死区补偿在 HFI 中的特殊处理

### 7.1 死区对 HFI 电压精度的影响

逆变器死区时间 (Dead-Time, DT) 造成输出电压误差：

```
V_err_per_phase = (T_dt / T_pwm) · V_bus · sign(i_phase)
```

对于典型参数：`T_dt = 500ns`, `T_pwm = 62.5μs (16kHz)`, `V_bus = 48V`:

```
V_err = 500ns / 62.5μs · 48V = 0.384V per phase
```

三相合成误差约为 ±0.6～0.8V（取决于电流极性），而 HFI 注入电压 V_h 通常只有 5～20V。**死区误差可占到 HFI 注入电压的 3%～15%**，严重影响信号质量。

### 7.2 为什么 HFI 工况下死区问题更严重

| 工作点 | 相电流 | 死区误差占比 | 影响 |
|---|---|---|---|
| FOC 正常负载 | 5～20A | 0.5%～2% | 可忽略 |
| HFI 零速轻载 | 0.1～2A | 3%～15% | **严重** |
| HFI 初始位置检测 | ~0A (零电流) | **电流箝位** | **致命** |

在零电流附近 (current zero-crossing)，电流极性 sign(i) 不确定，导致死区补偿方向来回跳变，产生严重的零电流箝位 (zero-current clamping) 效应。

### 7.3 死区补偿前馈模型

```c
// Dead-time compensation structure
typedef struct {
    float dead_time_ns;         // Dead time in nanoseconds
    float v_bus;                // DC bus voltage
    float pwm_period_ns;        // PWM period in ns (e.g., 62500 for 16kHz)
    float v_comp_per_phase;     // Compensation voltage per phase = DT/PWM * Vbus
} deadtime_comp_t;

void deadtime_comp_init(deadtime_comp_t *dtc, float dt_ns, float vbus, float pwm_hz) {
    dtc->dead_time_ns = dt_ns;
    dtc->v_bus = vbus;
    dtc->pwm_period_ns = 1.0e9f / pwm_hz;
    dtc->v_comp_per_phase = (dt_ns / dtc->pwm_period_ns) * vbus;
}

// Apply dead-time compensation to voltage commands
// i_a, i_b, i_c: phase currents in Amperes
// v_a, v_b, v_c: (in/out) phase voltage commands
void deadtime_comp_apply(deadtime_comp_t *dtc,
                          float i_a, float i_b, float i_c,
                          float *v_a, float *v_b, float *v_c) {
    // Sign function with hysteresis to prevent zero-crossing chatter
    float sign_a = (i_a > 0.05f) ? 1.0f : ((i_a < -0.05f) ? -1.0f : 0.0f);
    float sign_b = (i_b > 0.05f) ? 1.0f : ((i_b < -0.05f) ? -1.0f : 0.0f);
    float sign_c = (i_c > 0.05f) ? 1.0f : ((i_c < -0.05f) ? -1.0f : 0.0f);

    // Feedforward: add compensation voltage opposite to distortion
    *v_a += dtc->v_comp_per_phase * sign_a;
    *v_b += dtc->v_comp_per_phase * sign_b;
    *v_c += dtc->v_comp_per_phase * sign_c;
}
```

### 7.4 VESC 风格的死区补偿查找表

VESC 使用基于电流幅值的非线性补偿查找表来应对零电流附近的非线性：

```c
// VESC-style deadtime compensation LUT
// Index: abs(current) in A, Value: compensation multiplier (0.0 ~ 1.0)
// The LUT compensates for the nonlinear region near zero current
typedef struct {
    float current_points[16];   // Current breakpoints, e.g., [0, 0.1, 0.2, ..., 10.0]
    float comp_mult[16];         // Compensation multiplier at each point
    int num_points;
} deadtime_lut_t;

void deadtime_lut_init_default(deadtime_lut_t *lut) {
    // Typical LUT: compensation ramps from 0 at zero current
    // to full compensation above some threshold
    float currents[] = {0.0f, 0.05f, 0.1f, 0.2f, 0.5f, 1.0f, 2.0f, 5.0f};
    float mults[]    = {0.0f, 0.1f, 0.3f, 0.6f, 0.9f, 1.0f, 1.0f, 1.0f};
    lut->num_points = 8;
    for (int i = 0; i < 8; i++) {
        lut->current_points[i] = currents[i];
        lut->comp_mult[i] = mults[i];
    }
}

float deadtime_lut_lookup(deadtime_lut_t *lut, float abs_current) {
    if (abs_current <= lut->current_points[0]) return lut->comp_mult[0];
    if (abs_current >= lut->current_points[lut->num_points-1])
        return lut->comp_mult[lut->num_points-1];

    for (int i = 0; i < lut->num_points - 1; i++) {
        if (abs_current >= lut->current_points[i] &&
            abs_current <= lut->current_points[i+1]) {
            float t = (abs_current - lut->current_points[i]) /
                      (lut->current_points[i+1] - lut->current_points[i]);
            return lut->comp_mult[i] + t * (lut->comp_mult[i+1] - lut->comp_mult[i]);
        }
    }
    return 1.0f;
}
```

### 7.5 HFI 专用的死区优化策略

```
策略 1：注入幅值补偿
  由于死区失真使实际注入电压小于指令值，可以适当增加 V_h 指令值。

策略 2：d 轴偏置电流
  注入一个小 d 轴 DC 偏置电流 (0.5～2A)，使相电流远离零点，
  从而减小零电流箝位的影响。代价是转矩容量损失 < 5%。

策略 3：方波注入天然免疫
  方波注入法的差分操作 Δi = i[k] - i[k-1] 天然消除恒定死区误差。

策略 4：在线死区辨识
  在 HFI 运行期间，通过离线标定的电压误差模型进行实时补偿。
```

---

## 8. 完整 C 代码实现

> 以下代码针对 STM32G431 平台，但除 CORDIC 硬件加速部分外，均可移植到任意 C99+ 平台。

### 8.1 `hfi_controller.h` — 主头文件

```c
/**
 * @file    hfi_controller.h
 * @brief   Pulsating HFI (High Frequency Injection) controller
 * @author  FOC Industrial Series - D08
 * @note    Target: STM32G431 (Cortex-M4F + FPU + CORDIC)
 *          Portable to any C99+ platform with float support.
 *
 * Reference implementations:
 *   - VESC HFI: rotating injection + DFT demodulation
 *   - MESC HFI: square-wave injection
 *   - ST MCSDK: pulsating sinusoidal injection (this implementation)
 */

#ifndef HFI_CONTROLLER_H
#define HFI_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/*===========================================================================
 * Constants and Defaults
 *===========================================================================*/

#ifndef M_PI
#define M_PI        3.14159265358979323846f
#endif

#define M_2PI       6.28318530717958647693f   /* 2 * PI */
#define M_PI_2      1.57079632679489661923f   /* PI / 2 */

/* Default HFI parameters for 48V system @ 16kHz PWM */
#define HFI_DEFAULT_F_PWM       16000.0f    /* PWM frequency (Hz) */
#define HFI_DEFAULT_F_HFI       1000.0f     /* Injection frequency (Hz) */
#define HFI_DEFAULT_V_H         15.0f       /* Injection voltage amplitude (V) */
#define HFI_DEFAULT_BPF_Q       7.0f        /* BPF quality factor */
#define HFI_DEFAULT_LPF_FC      250.0f      /* LPF cutoff frequency (Hz) */
#define HFI_DEFAULT_PLL_FN      50.0f       /* PLL natural frequency (Hz) */
#define HFI_DEFAULT_PLL_DAMPING 0.707f      /* PLL damping ratio */
#define HFI_DEFAULT_SPEED_MAX   2000.0f     /* Max estimated speed (rad/s elec) */

/*===========================================================================
 * Type Definitions
 *===========================================================================*/

/**
 * @brief Biquad filter (Direct Form II Transposed)
 * Transfer function: H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 */
typedef struct {
    float b0, b1, b2;   /* Numerator coefficients */
    float a1, a2;       /* Denominator coefficients (a0 = 1.0) */
    float x1, x2;       /* Input history: x[n-1], x[n-2] */
    float y1, y2;       /* Output history: y[n-1], y[n-2] */
} biquad_t;

/**
 * @brief HFI injector: generates pulsating voltage on estimated d-axis
 */
typedef struct {
    float   amplitude;          /* V_h: injection voltage amplitude (V) */
    float   frequency_hz;       /* f_h: injection frequency (Hz) */
    float   Ts;                 /* Sampling period (s) = 1/f_pwm */
    float   phase;              /* Current phase accumulator (rad) */
    float   phase_step;         /* Phase increment per sample = 2*pi*f_h*Ts */
    float   sin_val;            /* sin(omega_h * t), for demodulation reference */
    float   cos_val;            /* cos(omega_h * t), for d-axis injection */
} hfi_injector_t;

/**
 * @brief HFI PLL / Luenberger observer for angle tracking
 * Type-II PLL (PI loop filter + integrator)
 */
typedef struct {
    float   kp;                 /* Proportional gain */
    float   ki;                 /* Integral gain */
    float   integral;           /* Integral accumulator (speed estimate) */
    float   position;           /* Estimated electrical angle (rad) [0, 2*PI) */
    float   speed_est;          /* Estimated electrical speed (rad/s) */
    float   speed_max;          /* Speed clamp limit */
    float   Ts;                 /* Sampling period */
} hfi_pll_t;

/**
 * @brief HFI state machine states
 */
typedef enum {
    HFI_STATE_IDLE = 0,         /* HFI disabled */
    HFI_STATE_INIT,             /* Initializing filters, injector */
    HFI_STATE_POLARITY_DETECT,  /* Resolving N/S ambiguity */
    HFI_STATE_TRACKING,         /* Normal tracking mode */
    HFI_STATE_CONVERGING,       /* Locked, converging to final accuracy */
    HFI_STATE_LOCKED,           /* Fully locked and confirmed */
    HFI_STATE_ERROR             /* Error state */
} hfi_state_t;

/**
 * @brief HFI error codes (bitmask)
 */
typedef enum {
    HFI_ERROR_NONE              = 0x00,
    HFI_ERROR_SIGNAL_TOO_WEAK   = 0x01,  /* Demodulated signal below threshold */
    HFI_ERROR_PLL_UNSTABLE      = 0x02,  /* PLL oscillation detected */
    HFI_ERROR_VBUS_LOW          = 0x04,  /* Insufficient bus voltage for V_h */
    HFI_ERROR_OVERSPEED         = 0x08,  /* Speed exceeds HFI tracking limit */
    HFI_ERROR_CONVERGENCE_TIMEOUT = 0x10 /* Failed to converge in time */
} hfi_error_t;

/**
 * @brief Complete HFI controller state
 *
 * Contains all state variables for a single-axis HFI controller.
 * Memory footprint: ~200 bytes (float) or ~100 bytes (fixed-point).
 */
typedef struct {
    /* --- Configuration --- */
    float   V_h;                /* Injection voltage amplitude */
    float   f_h;                /* Injection frequency (Hz) */
    float   f_pwm;              /* PWM / control loop frequency (Hz) */
    float   Ts;                 /* Sampling period (s) */
    float   bpf_q;              /* BPF quality factor */
    float   lpf_fc;             /* LPF cutoff frequency (Hz) */
    float   pll_fn;             /* PLL natural frequency (Hz) */
    float   pll_damping;        /* PLL damping ratio */
    float   signal_threshold;   /* Minimum demod signal for valid tracking */
    float   motor_Ld;           /* d-axis inductance (H) — for gain normalization */
    float   motor_Lq;           /* q-axis inductance (H) */
    float   demod_sign;        /* +1.0 or -1.0: demod reference sign
                                   -1.0 for Lq > Ld, +1.0 for Ld > Lq */
    float   speed_max;          /* Speed clamp (rad/s electrical) */

    /* --- Runtime State --- */
    hfi_state_t state;          /* Current state machine state */
    hfi_error_t error;          /* Active error flags */
    uint32_t  cycle_count;      /* Control cycle counter */
    uint32_t  converge_timeout; /* Cycles to wait for convergence */

    /* --- Signal Chain --- */
    hfi_injector_t injector;    /* Injection signal generator */
    biquad_t       bpf;         /* Band-pass filter @ f_h */
    biquad_t       lpf;         /* Low-pass filter for demod output */
    hfi_pll_t      pll;         /* PLL angle tracker */

    /* --- Signal Buffers --- */
    float   i_q_raw;            /* Raw q-axis current (A) — input */
    float   i_q_bpf;            /* BPF output */
    float   demod_raw;          /* Demodulated signal (before LPF) */
    float   demod_lpf;          /* LPF output = position error signal */
    float   v_d_inj;            /* Current injection voltage command */
    float   v_q_inj;            /* Current q-axis injection (always 0) */

    /* --- Outputs --- */
    float   theta_est;          /* Estimated electrical angle (rad) [0, 2*PI) */
    float   omega_est;          /* Estimated electrical speed (rad/s) */
    float   signal_strength;    /* Demod signal magnitude (for diagnostics) */
    bool    converged;          /* HFI lock indicator */

    /* --- Polarity Detection --- */
    bool    polarity_confirmed;
    float   polarity_offset;    /* 0.0 or M_PI */

    /* --- Debug / Telemetry --- */
    float   debug_bpf_out;
    float   debug_demod_raw;
    float   debug_demod_lpf;
    float   debug_pll_error;
} hfi_controller_t;

/*===========================================================================
 * API Functions
 *===========================================================================*/

/**
 * @brief Initialize the HFI controller with default parameters.
 * Call once at startup. After init, set motor-specific Ld, Lq.
 *
 * @param hfi       Pointer to controller instance
 * @param f_pwm     PWM/control loop frequency (Hz)
 * @param f_hfi     HFI injection frequency (Hz), typically 500-2000
 * @param V_h       Injection voltage amplitude (V), typically 10-30% Vbus
 */
void hfi_init(hfi_controller_t *hfi, float f_pwm, float f_hfi, float V_h);

/**
 * @brief Configure all filter/PLL parameters from high-level settings.
 * Must be called after hfi_init() and after setting Ld, Lq.
 *
 * @param hfi  Pointer to controller instance
 */
void hfi_configure(hfi_controller_t *hfi);

/**
 * @brief Reset all filter states and PLL. Call when restarting HFI.
 *
 * @param hfi  Pointer to controller instance
 */
void hfi_reset(hfi_controller_t *hfi);

/**
 * @brief Main HFI processing step. Call once per current control loop iteration.
 *
 * @param hfi       Pointer to controller instance
 * @param i_q_meas  Measured q-axis current in estimated frame (A)
 * @param v_bus     Current DC bus voltage (V), for voltage margin check
 * @return          uint32_t bitmask of active errors (0 = OK)
 */
uint32_t hfi_step(hfi_controller_t *hfi, float i_q_meas, float v_bus);

/**
 * @brief Start HFI tracking from a given initial angle guess.
 *
 * @param hfi        Pointer to controller instance
 * @param theta_init Initial angle guess (rad). Use 0.0 if unknown.
 */
void hfi_start(hfi_controller_t *hfi, float theta_init);

/**
 * @brief Stop HFI and return to IDLE.
 *
 * @param hfi  Pointer to controller instance
 */
void hfi_stop(hfi_controller_t *hfi);

/**
 * @brief Check if HFI is locked and angle estimate is valid.
 *
 * @param hfi  Pointer to controller instance
 * @return     true if locked and valid
 */
bool hfi_is_locked(hfi_controller_t *hfi);

/**
 * @brief Get d-axis injection voltage to add to PI output.
 *
 * @param hfi  Pointer to controller instance
 * @return     d-axis injection voltage (V)
 */
float hfi_get_vd_inj(hfi_controller_t *hfi);

/**
 * @brief Get estimated electrical angle.
 *
 * @param hfi  Pointer to controller instance
 * @return     Estimated angle in radians [0, 2*PI)
 */
float hfi_get_theta(hfi_controller_t *hfi);

/**
 * @brief Get estimated electrical speed.
 *
 * @param hfi  Pointer to controller instance
 * @return     Estimated speed in rad/s (electrical)
 */
float hfi_get_omega(hfi_controller_t *hfi);

#ifdef __cplusplus
}
#endif

#endif /* HFI_CONTROLLER_H */
```

### 8.2 `hfi_controller.c` — 核心实现

```c
/**
 * @file    hfi_controller.c
 * @brief   Pulsating HFI controller — full implementation
 * @author  FOC Industrial Series - D08
 *
 * Implements:
 *   - Pulsating sinusoidal voltage injection on estimated d-axis
 *   - BPF extraction of q-axis HF current response
 *   - Synchronous demodulation with sin(omega_h * t)
 *   - LPF of demodulated signal to extract position error
 *   - Type-II PLL for angle/speed tracking
 *   - N/S polarity detection via d-axis saturation
 *   - Integration helpers for FOC current loop
 */

#include "hfi_controller.h"
#include <string.h>
#include <math.h>

/*===========================================================================
 * Internal Helpers
 *===========================================================================*/

/* Initialize a biquad filter to zero state */
static void biquad_reset(biquad_t *f) {
    f->x1 = 0.0f; f->x2 = 0.0f;
    f->y1 = 0.0f; f->y2 = 0.0f;
}

/* Single biquad step: Direct Form II Transposed */
static inline float biquad_step(biquad_t *f, float x) {
    float y = f->b0 * x
            + f->b1 * f->x1
            + f->b2 * f->x2
            - f->a1 * f->y1
            - f->a2 * f->y2;

    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;

    return y;
}

/*===========================================================================
 * Filter Design Functions
 *===========================================================================*/

/**
 * @brief Design a 2nd-order band-pass filter via bilinear transform.
 *
 * Analog prototype: H(s) = (s/Q * w0) / (s^2 + s/Q * w0 + w0^2)
 *
 * @param filt  Output biquad coefficients
 * @param f0    Center frequency (Hz)
 * @param Q     Quality factor (BW = f0/Q)
 * @param fs    Sampling frequency (Hz)
 */
static void bpf_design(biquad_t *filt, float f0, float Q, float fs) {
    float w0 = 2.0f * M_PI * f0;
    float T = 1.0f / fs;

    /* Pre-warp analog frequency for bilinear transform */
    float w0_warped = 2.0f * fs * tanf(w0 * T * 0.5f);
    float alpha = w0_warped / Q;

    float fs2 = 2.0f * fs;
    float fs4 = 4.0f * fs * fs;
    float w02 = w0_warped * w0_warped;

    /* Bilinear transform applied to H(s) = (alpha*s) / (s^2 + alpha*s + w0^2) */
    float den = fs4 + fs2 * alpha + w02;

    if (den < 1e-12f) den = 1e-12f; /* Guard against division by zero */

    filt->b0 =  fs2 * alpha / den;
    filt->b1 =  0.0f;
    filt->b2 = -fs2 * alpha / den;
    filt->a1 =  (2.0f * w02 - 2.0f * fs4) / den;
    filt->a2 =  (fs4 - fs2 * alpha + w02) / den;
}

/**
 * @brief Design a 2nd-order Butterworth low-pass filter.
 *
 * Analog prototype: H(s) = w0^2 / (s^2 + sqrt(2)*w0*s + w0^2)
 *
 * @param filt  Output biquad coefficients
 * @param fc    Cutoff frequency (Hz) (-3dB)
 * @param fs    Sampling frequency (Hz)
 */
static void lpf_butterworth_design(biquad_t *filt, float fc, float fs) {
    float w0 = 2.0f * M_PI * fc;
    float T = 1.0f / fs;

    /* Pre-warp */
    float w0_warped = 2.0f * fs * tanf(w0 * T * 0.5f);
    float sqrt2 = 1.4142135623730951f;

    float fs2 = 2.0f * fs;
    float fs4 = 4.0f * fs * fs;
    float w02 = w0_warped * w0_warped;
    float den = fs4 + fs2 * sqrt2 * w0_warped + w02;

    if (den < 1e-12f) den = 1e-12f;

    filt->b0 = w02 / den;
    filt->b1 = 2.0f * w02 / den;
    filt->b2 = w02 / den;
    filt->a1 = (2.0f * w02 - 2.0f * fs4) / den;
    filt->a2 = (fs4 - fs2 * sqrt2 * w0_warped + w02) / den;
}

/*===========================================================================
 * Injector Functions
 *===========================================================================*/

/**
 * @brief Initialize the HFI injection signal generator.
 */
static void injector_init(hfi_injector_t *inj, float Vh, float fh, float Ts) {
    inj->amplitude = Vh;
    inj->frequency_hz = fh;
    inj->Ts = Ts;
    inj->phase = 0.0f;
    inj->phase_step = M_2PI * fh * Ts;
    inj->sin_val = 0.0f;
    inj->cos_val = 1.0f;
}

/**
 * @brief Advance the injector phase and compute sin/cos.
 *
 * On STM32G4, replace sinf/cosf with CORDIC hardware:
 *   LL_CORDIC_WriteData(CORDIC, (uint32_t)(phase_q31));
 *   sin_val = (float)(int32_t)LL_CORDIC_ReadData(CORDIC) / 2147483648.0f;
 *   cos_val = (float)(int32_t)LL_CORDIC_ReadData(CORDIC) / 2147483648.0f;
 */
static void injector_update(hfi_injector_t *inj) {
    inj->phase += inj->phase_step;
    if (inj->phase >= M_2PI) {
        inj->phase -= M_2PI;
    }

    /* Standard math library — replace with CORDIC on STM32G4 */
    inj->sin_val = sinf(inj->phase);
    inj->cos_val = cosf(inj->phase);
}

/*===========================================================================
 * PLL Functions
 *===========================================================================*/

/**
 * @brief Configure Type-II PLL gains from natural frequency and damping.
 *
 * Closed-loop transfer function:
 *   H(s) = (2*zeta*wn*s + wn^2) / (s^2 + 2*zeta*wn*s + wn^2)
 *
 * @param pll     PLL instance
 * @param fn      Natural frequency (Hz)
 * @param damping Damping ratio (0.707 for Butterworth response)
 * @param Ts      Sample period (s)
 */
static void pll_configure(hfi_pll_t *pll, float fn, float damping, float Ts) {
    float wn = M_2PI * fn;
    pll->kp = 2.0f * damping * wn;
    pll->ki = wn * wn;
    pll->Ts = Ts;
}

/**
 * @brief Update PLL with position error signal.
 *
 * @param pll   PLL instance
 * @param error Position error signal (proportional to theta - theta_est)
 * @return      Updated angle estimate (rad)
 */
static float pll_update(hfi_pll_t *pll, float error) {
    /* Integrate with anti-windup */
    pll->integral += pll->ki * pll->Ts * error;

    /* Clamp integral term */
    if (pll->integral >  pll->speed_max) pll->integral =  pll->speed_max;
    if (pll->integral < -pll->speed_max) pll->integral = -pll->speed_max;

    /* Compute raw speed: proportional + integral */
    float speed_raw = pll->kp * error + pll->integral;

    /* Clamp speed estimate */
    if (speed_raw >  pll->speed_max) speed_raw =  pll->speed_max;
    if (speed_raw < -pll->speed_max) speed_raw = -pll->speed_max;

    pll->speed_est = speed_raw;

    /* Integrate speed to get position */
    pll->position += speed_raw * pll->Ts;

    /* Wrap position to [0, 2*PI) */
    while (pll->position >= M_2PI) pll->position -= M_2PI;
    while (pll->position < 0.0f)  pll->position += M_2PI;

    return pll->position;
}

/*===========================================================================
 * Public API Implementation
 *===========================================================================*/

/**
 * @brief Initialize HFI controller with basic parameters.
 */
void hfi_init(hfi_controller_t *hfi, float f_pwm, float f_hfi, float V_h) {
    /* Zero out entire structure */
    memset(hfi, 0, sizeof(hfi_controller_t));

    /* Store configuration */
    hfi->f_pwm = f_pwm;
    hfi->f_h   = f_hfi;
    hfi->V_h   = V_h;
    hfi->Ts    = 1.0f / f_pwm;

    /* Default values (user can override after init) */
    hfi->bpf_q          = HFI_DEFAULT_BPF_Q;
    hfi->lpf_fc         = HFI_DEFAULT_LPF_FC;
    hfi->pll_fn         = HFI_DEFAULT_PLL_FN;
    hfi->pll_damping    = HFI_DEFAULT_PLL_DAMPING;
    hfi->speed_max      = HFI_DEFAULT_SPEED_MAX;
    hfi->signal_threshold = 0.001f;  /* 1mA equivalent */
    hfi->motor_Ld       = 0.0001f;   /* Will be set by user */
    hfi->motor_Lq       = 0.0002f;   /* Will be set by user */
    hfi->demod_sign     = -1.0f;     /* Default: Lq > Ld → use -sin */

    /* Initialize state */
    hfi->state          = HFI_STATE_IDLE;
    hfi->error          = HFI_ERROR_NONE;
    hfi->cycle_count    = 0;
    hfi->converge_timeout = (uint32_t)(0.5f * f_pwm); /* 500ms timeout */
    hfi->polarity_offset = 0.0f;
    hfi->polarity_confirmed = false;
    hfi->converged      = false;

    /* Initialize sub-components */
    injector_init(&hfi->injector, V_h, f_hfi, hfi->Ts);
}

/**
 * @brief Configure all filters based on current parameters.
 * Must be called after setting Ld, Lq and any custom filter params.
 */
void hfi_configure(hfi_controller_t *hfi) {
    /* Design BPF: center = f_h, Q = bpf_q */
    bpf_design(&hfi->bpf, hfi->f_h, hfi->bpf_q, hfi->f_pwm);

    /* Design LPF: cutoff = lpf_fc (should be << 2*f_h) */
    lpf_butterworth_design(&hfi->lpf, hfi->lpf_fc, hfi->f_pwm);

    /* Configure PLL */
    pll_configure(&hfi->pll, hfi->pll_fn, hfi->pll_damping, hfi->Ts);
    hfi->pll.speed_max = hfi->speed_max;

    /* Reset all filter states */
    biquad_reset(&hfi->bpf);
    biquad_reset(&hfi->lpf);

    hfi->pll.integral = 0.0f;
    hfi->pll.position = 0.0f;
    hfi->pll.speed_est = 0.0f;
}

/**
 * @brief Reset HFI to clean state (preserves configuration).
 */
void hfi_reset(hfi_controller_t *hfi) {
    biquad_reset(&hfi->bpf);
    biquad_reset(&hfi->lpf);

    hfi->injector.phase = 0.0f;
    hfi->injector.sin_val = 0.0f;
    hfi->injector.cos_val = 1.0f;

    hfi->pll.integral = 0.0f;
    hfi->pll.position = hfi->polarity_offset;
    hfi->pll.speed_est = 0.0f;

    hfi->i_q_raw = 0.0f;
    hfi->i_q_bpf = 0.0f;
    hfi->demod_raw = 0.0f;
    hfi->demod_lpf = 0.0f;
    hfi->v_d_inj = 0.0f;
    hfi->v_q_inj = 0.0f;

    hfi->signal_strength = 0.0f;
    hfi->converged = false;
    hfi->cycle_count = 0;
    hfi->error = HFI_ERROR_NONE;

    hfi->debug_bpf_out = 0.0f;
    hfi->debug_demod_raw = 0.0f;
    hfi->debug_demod_lpf = 0.0f;
    hfi->debug_pll_error = 0.0f;
}

/**
 * @brief Main HFI step — complete signal chain processing.
 *
 * Signal chain:
 *   i_q_raw --> BPF(@f_h) --> * sin(omega_h*t) --> LPF --> PLL --> theta_est
 *
 * @return Error bitmask (0 = no error)
 */
uint32_t hfi_step(hfi_controller_t *hfi, float i_q_meas, float v_bus) {
    hfi->cycle_count++;

    /* --- 0. Voltage margin check --- */
    if (v_bus < hfi->V_h * 2.5f) {
        /* Insufficient headroom: V_bus/sqrt(3) should be well above V_h */
        hfi->error |= HFI_ERROR_VBUS_LOW;
    }

    /* --- 1. Generate injection signal --- */
    injector_update(&hfi->injector);

    hfi->v_d_inj = hfi->injector.cos_val * hfi->V_h;
    hfi->v_q_inj = 0.0f;

    /* --- 2. Store raw q current --- */
    hfi->i_q_raw = i_q_meas;

    /* --- 3. BPF: extract current component at injection frequency --- */
    hfi->i_q_bpf = biquad_step(&hfi->bpf, i_q_meas);
    hfi->debug_bpf_out = hfi->i_q_bpf;

    /* --- 4. Synchronous demodulation: multiply by ±sin(omega_h * t) --- */
    /* For Lq > Ld: i_q_BPF ∝ -sin(2Δθ)*sin(ωt) → use -sin(ωt) for neg. feedback */
    hfi->demod_raw = hfi->i_q_bpf * hfi->demod_sign * hfi->injector.sin_val;
    hfi->debug_demod_raw = hfi->demod_raw;

    /* --- 5. LPF: extract DC component = K * sin(2*delta_theta) --- */
    hfi->demod_lpf = biquad_step(&hfi->lpf, hfi->demod_raw);
    hfi->debug_demod_lpf = hfi->demod_lpf;

    /* --- 6. Signal strength check --- */
    hfi->signal_strength = fabsf(hfi->demod_lpf);
    if (hfi->signal_strength < hfi->signal_threshold &&
        hfi->state == HFI_STATE_TRACKING) {
        hfi->error |= HFI_ERROR_SIGNAL_TOO_WEAK;
    }

    /* --- 7. PLL update --- */
    /* For small errors: sin(2*delta) ≈ 2*delta, so demod_lpf ≈ 2K*delta_theta */
    /* We feed demod_lpf directly as the PLL error signal                     */
    /* The PLL gain Kp/Ki normalizes out the K_h scaling factor              */
    float pll_error = hfi->demod_lpf;
    hfi->debug_pll_error = pll_error;
    hfi->theta_est = pll_update(&hfi->pll, pll_error);
    hfi->omega_est = hfi->pll.speed_est;

    /* --- 8. State machine transitions --- */
    switch (hfi->state) {
        case HFI_STATE_INIT:
            /* After a few cycles for filters to settle, transition to tracking */
            if (hfi->cycle_count > 50) {
                if (!hfi->polarity_confirmed) {
                    hfi->state = HFI_STATE_POLARITY_DETECT;
                } else {
                    hfi->state = HFI_STATE_TRACKING;
                }
            }
            break;

        case HFI_STATE_TRACKING:
            /* Check convergence: error signal consistently small */
            if (hfi->signal_strength < 0.05f && hfi->cycle_count > 200) {
                hfi->converged = true;
                hfi->state = HFI_STATE_LOCKED;
            }
            break;

        case HFI_STATE_LOCKED:
            /* Monitor for unlock: error signal too large */
            if (hfi->signal_strength > 0.5f) {
                hfi->converged = false;
                hfi->state = HFI_STATE_TRACKING;
            }
            break;

        default:
            break;
    }

    /* --- 9. Convergence timeout check --- */
    if (hfi->state == HFI_STATE_TRACKING &&
        hfi->cycle_count > hfi->converge_timeout &&
        !hfi->converged) {
        hfi->error |= HFI_ERROR_CONVERGENCE_TIMEOUT;
        hfi->state = HFI_STATE_ERROR;
    }

    return (uint32_t)hfi->error;
}

/**
 * @brief Start HFI operation.
 */
void hfi_start(hfi_controller_t *hfi, float theta_init) {
    hfi_reset(hfi);
    hfi->pll.position = theta_init;
    hfi->theta_est = theta_init;
    hfi->omega_est = 0.0f;
    hfi->state = HFI_STATE_INIT;
    hfi->cycle_count = 0;
}

/**
 * @brief Stop HFI and return to idle.
 */
void hfi_stop(hfi_controller_t *hfi) {
    hfi->state = HFI_STATE_IDLE;
    hfi->v_d_inj = 0.0f;
    hfi->v_q_inj = 0.0f;
}

/**
 * @brief Check if HFI is fully locked and angle estimate is valid.
 */
bool hfi_is_locked(hfi_controller_t *hfi) {
    return (hfi->state == HFI_STATE_LOCKED && hfi->converged);
}

/**
 * @brief Get d-axis injection voltage command.
 * Caller adds this to FOC PI output before iPark/SVPWM.
 */
float hfi_get_vd_inj(hfi_controller_t *hfi) {
    return hfi->v_d_inj;
}

/**
 * @brief Get estimated electrical angle [0, 2*PI).
 */
float hfi_get_theta(hfi_controller_t *hfi) {
    return hfi->theta_est;
}

/**
 * @brief Get estimated electrical speed (rad/s).
 */
float hfi_get_omega(hfi_controller_t *hfi) {
    return hfi->omega_est;
}
```

### 8.3 与 FOC 电流环的集成

```c
/**
 * @brief Example: Integrating HFI into FOC current loop.
 *
 * This shows how hfi_step() fits into the standard FOC control loop.
 * The key integration points are:
 *   1. HFI v_d_inj is ADDED to the PI controller d-axis output
 *   2. i_q_meas (in estimated frame) feeds the HFI signal chain
 *   3. HFI theta_est replaces encoder/SMO theta for Park/iPark
 */

/* In your main FOC control loop ISR: */

void foc_current_loop_isr(foc_t *foc, hfi_controller_t *hfi) {
    /* 1. ADC sample: get phase currents */
    float i_a = read_adc_current_a();
    float i_b = read_adc_current_b();
    float i_c = -i_a - i_b;  /* or read third shunt */

    /* 2. Get angle from HFI instead of encoder */
    float theta = hfi_get_theta(hfi);

    /* 3. Clarke + Park transform using HFI angle */
    clarke_transform(&foc->clarke, i_a, i_b);
    park_transform(&foc->park, foc->clarke.i_alpha, foc->clarke.i_beta,
                   theta);  /* <-- HFI estimated angle */

    /* 4. Run HFI step BEFORE current PI so v_d_inj is ready */
    float v_bus = read_vbus();
    hfi_step(hfi, foc->park.i_q, v_bus);

    /* 5. Current PI control (in HFI-estimated dq frame) */
    float v_d_pi = pi_update(&foc->pi_d, foc->id_ref - foc->park.i_d);
    float v_q_pi = pi_update(&foc->pi_q, foc->iq_ref - foc->park.i_q);

    /* 6. Add HFI injection voltage to d-axis PI output */
    float v_d_total = v_d_pi + hfi_get_vd_inj(hfi);
    float v_q_total = v_q_pi;  /* q-axis: no HFI injection */

    /* 7. Inverse Park + SVPWM using HFI angle */
    inv_park_transform(&foc->ipark, v_d_total, v_q_total, theta);
    svpwm_update(&foc->svpwm, foc->ipark.v_alpha, foc->ipark.v_beta, v_bus);
}
```

### 8.4 HFI 启动序列状态机

```c
/**
 * @brief HFI startup sequence state machine.
 *
 * Call this in a low-priority task (not ISR) to manage the startup sequence.
 *
 * Startup flow:
 *   IDLE -> INIT (reset filters) -> POLARITY_DETECT -> TRACKING -> LOCKED
 *
 * Once LOCKED, the angle is valid for FOC closed-loop control.
 */
typedef enum {
    HSM_IDLE = 0,
    HSM_RESET,
    HSM_WAIT_FILTER_SETTLE,
    HSM_POLARITY_PULSE_POS,
    HSM_POLARITY_MEASURE_POS,
    HSM_POLARITY_PULSE_NEG,
    HSM_POLARITY_MEASURE_NEG,
    HSM_POLARITY_DECIDE,
    HSM_WAIT_CONVERGE,
    HSM_RUNNING,
    HSM_ERROR
} hfi_startup_state_t;

typedef struct {
    hfi_startup_state_t sm_state;
    hfi_controller_t   *hfi;
    uint32_t            settle_counter;
    uint32_t            settle_target;
    float               di_dt_pos;
    float               di_dt_neg;
    float               i_d_pulse_amp;
    float               pulse_duration_s;
    uint32_t            pulse_cycles;
} hfi_startup_t;

void hfi_startup_init(hfi_startup_t *hs, hfi_controller_t *hfi) {
    memset(hs, 0, sizeof(hfi_startup_t));
    hs->hfi = hfi;
    hs->sm_state = HSM_IDLE;
    hs->settle_target = (uint32_t)(0.1f * hfi->f_pwm);  /* 100ms settle */
    hs->pulse_duration_s = 0.005f;  /* 5ms pulse */
    hs->i_d_pulse_amp = 2.0f;       /* 2A d-axis pulse */
    hs->pulse_cycles = (uint32_t)(hs->pulse_duration_s * hfi->f_pwm);
}

/**
 * @brief Run one iteration of the startup state machine.
 * Called from a low-priority task at ~1kHz.
 *
 * @param hs        Startup state machine instance
 * @param i_d_meas  Measured d-axis current (for polarity detection)
 * @return          true if startup complete and HFI is locked
 */
bool hfi_startup_run(hfi_startup_t *hs, float i_d_meas) {
    hfi_controller_t *hfi = hs->hfi;

    switch (hs->sm_state) {
        case HSM_IDLE:
            /* User triggers startup */
            break;

        case HSM_RESET:
            hfi_reset(hfi);
            hfi_start(hfi, 0.0f);  /* Start with arbitrary initial angle */
            hs->settle_counter = 0;
            hs->sm_state = HSM_WAIT_FILTER_SETTLE;
            break;

        case HSM_WAIT_FILTER_SETTLE:
            /* Run HFI step to settle filters, but don't trust angle yet */
            hfi_step(hfi, hfi->i_q_raw, 48.0f);  /* v_bus = 48V example */
            hs->settle_counter++;
            if (hs->settle_counter >= hs->settle_target) {
                hs->sm_state = HSM_POLARITY_DETECT;
                /* Force PLL to a known angle for polarity test */
                hfi->pll.position = 0.0f;
            }
            break;

        case HSM_POLARITY_DETECT:
            /* Inject positive d-axis pulse, measure di/dt */
            /* In real implementation, temporarily override v_d to +V_pulse */
            hs->di_dt_pos = i_d_meas;  /* Simplified: measure current rise */
            hs->sm_state = HSM_POLARITY_DECIDE;
            break;

        case HSM_POLARITY_DECIDE:
            /* If saturation was higher in positive direction, we are on N pole */
            /* Simplified heuristic based on d-axis current sign */
            if (hs->di_dt_pos > 0) {
                hfi->polarity_offset = 0.0f;  /* N pole */
            } else {
                hfi->polarity_offset = M_PI;  /* S pole */
            }
            hfi->polarity_confirmed = true;
            hfi->pll.position += hfi->polarity_offset;
            hfi->state = HFI_STATE_TRACKING;
            hs->sm_state = HSM_WAIT_CONVERGE;
            hs->settle_counter = 0;
            break;

        case HSM_WAIT_CONVERGE:
            hs->settle_counter++;
            if (hfi_is_locked(hfi)) {
                hs->sm_state = HSM_RUNNING;
                return true;
            }
            if (hs->settle_counter > (uint32_t)(2.0f * hfi->f_pwm)) {
                /* 2 second timeout */
                hs->sm_state = HSM_ERROR;
            }
            break;

        case HSM_RUNNING:
            return true;

        case HSM_ERROR:
        default:
            break;
    }
    return false;
}
```

### 8.5 CORDIC 硬件加速版本 (STM32G4 专用)

```c
/**
 * @file    hfi_cordic_stm32g4.c
 * @brief   STM32G4 CORDIC-accelerated sin/cos for HFI injection.
 *
 * The STM32G4 CORDIC can compute sin and cos simultaneously in ~20 CPU cycles
 * (vs ~200 cycles for software sinf/cosf), a 10x speedup.
 *
 * Usage:
 *   1. Enable CORDIC clock: __HAL_RCC_CORDIC_CLK_ENABLE();
 *   2. Replace injector_update() with the accelerated version below.
 */

#include "stm32g4xx_ll_cordic.h"

/* Q1.31 format: phase scaled to [0, 2*PI) -> [0, 2^32) */
static inline uint32_t float_to_q31_phase(float phase_rad) {
    /* phase_rad in [0, 2*PI) -> q31 in [0, 2^32) */
    float normalized = phase_rad / (2.0f * 3.14159265358979323846f);
    return (uint32_t)(normalized * 4294967296.0f);
}

static inline float q31_to_float(int32_t val) {
    return (float)val / 2147483648.0f;
}

/**
 * @brief CORDIC-accelerated injector update (STM32G4 only).
 *
 * Replaces the software sinf/cosf in injector_update().
 * This computes BOTH sin and cos in a single CORDIC operation
 * by writing the phase once and reading two result registers.
 */
static void injector_update_cordic(hfi_injector_t *inj) {
    /* Phase accumulation (same as software version) */
    inj->phase += inj->phase_step;
    if (inj->phase >= M_2PI) {
        inj->phase -= M_2PI;
    }

    /* Convert phase to Q1.31 format for CORDIC */
    uint32_t phase_q31 = float_to_q31_phase(inj->phase);

    /* Write phase to CORDIC — this triggers the computation */
    LL_CORDIC_WriteData(CORDIC, phase_q31);

    /* CORDIC computes cos in one register, sin in another.
       On STM32G4, read back in order: cos first, then sin.
       The exact register addresses depend on the CORDIC configuration:
       - Cosine mode: 1st read = cos, 2nd read = sin
       See RM0440 section 16.4 for details. */

    int32_t cos_q31 = (int32_t)LL_CORDIC_ReadData(CORDIC);
    int32_t sin_q31 = (int32_t)LL_CORDIC_ReadData(CORDIC);

    inj->cos_val = q31_to_float(cos_q31);
    inj->sin_val = q31_to_float(sin_q31);
}

/**
 * @brief Initialize CORDIC peripheral for sine/cosine computation.
 * Call once at system init.
 */
void hfi_cordic_init(void) {
    /* Enable CORDIC clock */
    __HAL_RCC_CORDIC_CLK_ENABLE();

    /* Configure CORDIC in cosine mode (computes both sin and cos) */
    LL_CORDIC_Config(
        CORDIC,
        LL_CORDIC_FUNCTION_COSINE,   /* Cosine mode: sin + cos output */
        LL_CORDIC_PRECISION_6CYCLES,  /* 6 iterations (good for 16-bit precision) */
        LL_CORDIC_SCALE_0             /* No scaling */
    );

    /* Enable DMA if desired */
    /* LL_CORDIC_EnableDMAReq(CORDIC); */
}
```

### 8.6 编译和集成检查清单

```
□ 确认 PWM 频率 >= 4 * f_hfi (推荐 f_pwm >= 16kHz for f_hfi=1kHz)
□ 确认电流采样在 PWM 中心点触发（避开开关噪声）
□ 确认 CORDIC 时钟已使能 (STM32G4)
□ 电机参数 Ld, Lq 已正确标定
□ BPF 中心频率 = f_hfi，Q = 5~10
□ LPF 截止频率 < f_hfi/3
□ PLL 自然频率 < f_hfi/10
□ 死区补偿已使能且参数正确
□ HFI 注入电压 V_h 有足够的电压裕量
□ 电流环 PI 带宽 >= 5 * PLL 带宽（确保 PI 不干扰 HFI）
□ 启动序列：先开环对齐→HFI注入→滤波建立→PLL收敛→闭环切换
```

---

## 9. Python 仿真验证

> 以下脚本可独立运行，无需任何外部依赖（仅 numpy + matplotlib）。
> 完整复现脉振 HFI 的完整信号链：注入 → BPF → 解调 → LPF → PLL。

### 9.1 完整 SIL 仿真脚本 `verify_hfi.py`

```python
#!/usr/bin/env python3
"""
verify_hfi.py — Pulsating HFI Signal Chain SIL Verification
=============================================================
Full signal-level simulation of pulsating HFI for IPMSM
position estimation. Verifies the complete chain:
  injection -> BPF -> demodulation -> LPF -> PLL

No external dependencies beyond numpy + matplotlib.

Author: FOC Industrial Series - D08
"""

import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass, field
from typing import Tuple

# ============================================================================
# Physics Constants
# ============================================================================
PI = np.pi
TWO_PI = 2.0 * PI

# ============================================================================
# Motor Model (IPM with saliency)
# ============================================================================

@dataclass
class IPMSM:
    """Interior Permanent Magnet Synchronous Motor model with saliency."""
    Rs: float = 0.5          # Stator resistance (Ohm)
    Ld: float = 0.0005       # d-axis inductance (H)
    Lq: float = 0.0012       # q-axis inductance (H) -> saliency ratio = Lq/Ld = 2.4
    flux_linkage: float = 0.015  # PM flux linkage (Wb)
    J: float = 0.0001        # Rotor inertia (kg*m^2)
    B: float = 0.0001        # Viscous friction (N*m*s/rad)
    pole_pairs: int = 4      # Number of pole pairs
    dt: float = 62.5e-6      # Simulation timestep (s) = 1/16kHz

    def __post_init__(self):
        self.L_Sigma = (self.Ld + self.Lq) / 2.0
        self.L_Delta = (self.Lq - self.Ld) / 2.0
        print(f"Motor: Ld={self.Ld*1e6:.1f}uH, Lq={self.Lq*1e6:.1f}uH")
        print(f"  L_Sigma={self.L_Sigma*1e6:.1f}uH, L_Delta={self.L_Delta*1e6:.1f}uH")
        print(f"  Saliency ratio rho = Lq/Ld = {self.Lq/self.Ld:.2f}")

    def update(self, v_d: float, v_q: float, theta_e: float, omega_e: float,
               i_d: float, i_q: float) -> Tuple[float, float]:
        """One timestep of motor electrical dynamics (dq frame)."""
        # Note: This simplified model ignores BEMF for HFI analysis
        # (valid since omega_h * L >> omega_e * flux_linkage at HFI frequencies)
        di_d = (v_d - self.Rs * i_d + omega_e * self.Lq * i_q) / self.Ld
        di_q = (v_q - self.Rs * i_q - omega_e * self.Ld * i_d
                - omega_e * self.flux_linkage) / self.Lq

        i_d_new = i_d + di_d * self.dt
        i_q_new = i_q + di_q * self.dt

        return i_d_new, i_q_new

# ============================================================================
# Biquad Filter (DF2T, identical to C implementation)
# ============================================================================

@dataclass
class Biquad:
    """Second-order IIR filter, Direct Form II Transposed."""
    b0: float = 0.0; b1: float = 0.0; b2: float = 0.0
    a1: float = 0.0; a2: float = 0.0
    x1: float = 0.0; x2: float = 0.0
    y1: float = 0.0; y2: float = 0.0

    def reset(self):
        self.x1 = self.x2 = self.y1 = self.y2 = 0.0

    def step(self, x: float) -> float:
        y = (self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2
             - self.a1 * self.y1 - self.a2 * self.y2)
        self.x2 = self.x1; self.x1 = x
        self.y2 = self.y1; self.y1 = y
        return y

    def apply(self, signal: np.ndarray) -> np.ndarray:
        self.reset()
        return np.array([self.step(s) for s in signal])

def design_bpf(f0: float, Q: float, fs: float) -> Biquad:
    """Design 2nd-order BPF via bilinear transform."""
    w0 = TWO_PI * f0
    T = 1.0 / fs
    w0_w = 2.0 * fs * np.tan(w0 * T / 2.0)
    alpha = w0_w / Q
    fs2 = 2.0 * fs; fs4 = 4.0 * fs * fs; w02 = w0_w * w0_w
    den = fs4 + fs2 * alpha + w02
    return Biquad(
        b0=fs2*alpha/den, b1=0.0, b2=-fs2*alpha/den,
        a1=(2.0*w02 - 2.0*fs4)/den,
        a2=(fs4 - fs2*alpha + w02)/den
    )

def design_lpf_butterworth(fc: float, fs: float) -> Biquad:
    """Design 2nd-order Butterworth LPF via bilinear transform."""
    w0 = TWO_PI * fc
    T = 1.0 / fs
    w0_w = 2.0 * fs * np.tan(w0 * T / 2.0)
    sqrt2 = np.sqrt(2.0)
    fs2 = 2.0 * fs; fs4 = 4.0 * fs * fs; w02 = w0_w * w0_w
    den = fs4 + fs2 * sqrt2 * w0_w + w02
    return Biquad(
        b0=w02/den, b1=2.0*w02/den, b2=w02/den,
        a1=(2.0*w02 - 2.0*fs4)/den,
        a2=(fs4 - fs2*sqrt2*w0_w + w02)/den
    )

# ============================================================================
# PLL (Type-II, identical to C implementation)
# ============================================================================

@dataclass
class PLL:
    """Type-II phase-locked loop for HFI angle tracking."""
    kp: float = 200.0
    ki: float = 40000.0
    integral: float = 0.0
    position: float = 0.0
    speed_est: float = 0.0
    speed_max: float = 2000.0
    Ts: float = 62.5e-6

    def reset(self, init_angle: float = 0.0):
        self.integral = 0.0
        self.position = init_angle
        self.speed_est = 0.0

    def update(self, error: float) -> float:
        self.integral += self.ki * self.Ts * error
        self.integral = np.clip(self.integral, -self.speed_max, self.speed_max)
        speed_raw = self.kp * error + self.integral
        speed_raw = np.clip(speed_raw, -self.speed_max, self.speed_max)
        self.speed_est = speed_raw
        self.position += speed_raw * self.Ts
        self.position = self.position % TWO_PI
        return self.position

    @classmethod
    def from_bandwidth(cls, fn: float, damping: float, Ts: float, speed_max: float = 2000.0):
        wn = TWO_PI * fn
        kp = 2.0 * damping * wn
        ki = wn * wn
        return cls(kp=kp, ki=ki, Ts=Ts, speed_max=speed_max)

# ============================================================================
# Simulation Runner
# ============================================================================

@dataclass
class HFISimulation:
    """Complete HFI signal chain simulation."""
    motor: IPMSM = field(default_factory=IPMSM)
    fs: float = 16000.0      # Sampling frequency (Hz)
    f_hfi: float = 1000.0    # Injection frequency (Hz)
    V_h: float = 15.0        # Injection amplitude (V)
    BPF_Q: float = 7.0       # BPF quality factor
    LPF_fc: float = 250.0    # LPF cutoff frequency (Hz)
    PLL_fn: float = 50.0     # PLL natural frequency (Hz)
    PLL_damping: float = 0.707
    duration: float = 0.5    # Simulation duration (s)

    def __post_init__(self):
        self.dt = 1.0 / self.fs
        self.motor.dt = self.dt
        self.num_steps = int(self.duration * self.fs)

        # Design filters
        self.bpf = design_bpf(self.f_hfi, self.BPF_Q, self.fs)
        self.lpf = design_lpf_butterworth(self.LPF_fc, self.fs)
        self.pll = PLL.from_bandwidth(self.PLL_fn, self.PLL_damping, self.dt)

        print(f"\nSimulation: fs={self.fs}Hz, f_hfi={self.f_hfi}Hz, V_h={self.V_h}V")
        print(f"  BPF: f0={self.f_hfi}Hz, Q={self.BPF_Q}")
        print(f"  LPF: fc={self.LPF_fc}Hz (Butterworth 2nd)")
        print(f"  PLL: fn={self.PLL_fn}Hz, damping={self.PLL_damping}")
        print(f"  Duration: {self.duration}s, Steps: {self.num_steps}")
        print(f"  BPF coeffs: b0={self.bpf.b0:.6f}, b1={self.bpf.b1:.6f}, "
              f"b2={self.bpf.b2:.6f}, a1={self.bpf.a1:.6f}, a2={self.bpf.a2:.6f}")
        print(f"  LPF coeffs: b0={self.lpf.b0:.6f}, b1={self.lpf.b1:.6f}, "
              f"b2={self.lpf.b2:.6f}, a1={self.lpf.a1:.6f}, a2={self.lpf.a2:.6f}")

    def run(self, theta_true_func, omega_true_func) -> dict:
        """Run the complete HFI simulation.

        Args:
            theta_true_func: f(t) -> true electrical angle (rad)
            omega_true_func: f(t) -> true electrical speed (rad/s)
        Returns:
            dict of all logged signals
        """
        # Initialize arrays
        t = np.arange(self.num_steps) * self.dt
        theta_true = np.array([theta_true_func(ti) for ti in t])
        omega_true = np.array([omega_true_func(ti) for ti in t])

        theta_est = np.zeros(self.num_steps)
        omega_est = np.zeros(self.num_steps)
        i_q_raw = np.zeros(self.num_steps)
        i_q_bpf_arr = np.zeros(self.num_steps)
        demod_raw_arr = np.zeros(self.num_steps)
        demod_lpf_arr = np.zeros(self.num_steps)
        v_d_inj_arr = np.zeros(self.num_steps)
        error_arr = np.zeros(self.num_steps)

        # Motor state
        i_d, i_q = 0.0, 0.0
        self.pll.reset(0.0)  # Start with 0 estimate (test convergence)

        # Phase for injection signal
        phase_hfi = 0.0
        phase_step = TWO_PI * self.f_hfi * self.dt

        for n in range(self.num_steps):
            theta_e = theta_true[n]
            omega_e = omega_true[n]
            theta_hat = self.pll.position
            delta_theta = theta_e - theta_hat

            # --- 1. Generate injection signal ---
            phase_hfi += phase_step
            if phase_hfi >= TWO_PI:
                phase_hfi -= TWO_PI
            sin_h = np.sin(phase_hfi)
            cos_h = np.cos(phase_hfi)
            v_d_inj = self.V_h * cos_h

            # --- 2. Transform injection to true dq frame ---
            # Rotation from d^q^ to dq: +delta_theta
            # [v_d]   [ cos(delta)  -sin(delta) ] [v_d^]
            # [v_q] = [ sin(delta)   cos(delta) ] [v_q^]
            # Since v_q^ = 0: v_d = v_d^*cos(delta), v_q = v_d^*sin(delta)
            v_d_true = v_d_inj * np.cos(delta_theta)
            v_q_true = v_d_inj * np.sin(delta_theta)

            # --- 3. Update motor model ---
            i_d, i_q = self.motor.update(v_d_true, v_q_true, theta_e, omega_e, i_d, i_q)

            # --- 4. Transform currents to estimated dq frame ---
            i_d_hat = i_d * np.cos(delta_theta) + i_q * np.sin(delta_theta)
            i_q_hat = -i_d * np.sin(delta_theta) + i_q * np.cos(delta_theta)

            # --- 5. BPF on i_q_hat ---
            i_q_bpf = self.bpf.step(i_q_hat)

            # --- 6. Synchronous demodulation ---
            # NOTE: For Lq > Ld motors, the HF current in estimated frame is
            #   i_q_bpf ∝ -sin(2Δθ)·sin(ω_h·t)
            # Demodulate with -sin(ω_h·t) to get positive error for positive Δθ:
            #   demod_raw = (-sin(2Δθ)·sin(ω·t))·(-sin(ω·t)) = sin(2Δθ)·sin²(ω·t)
            #   → LPF → sin(2Δθ)/2 ≈ Δθ (negative feedback)
            # For Ld > Lq (rare), use +sin(ω_h·t) instead.
            demod_raw = -i_q_bpf * sin_h

            # --- 7. LPF ---
            demod_lpf = self.lpf.step(demod_raw)

            # --- 8. PLL update ---
            theta_hat_new = self.pll.update(demod_lpf)

            # --- Log ---
            theta_est[n] = theta_hat_new
            omega_est[n] = self.pll.speed_est
            i_q_raw[n] = i_q_hat
            i_q_bpf_arr[n] = i_q_bpf
            demod_raw_arr[n] = demod_raw
            demod_lpf_arr[n] = demod_lpf
            v_d_inj_arr[n] = v_d_inj
            error_arr[n] = delta_theta

        return {
            't': t,
            'theta_true': theta_true,
            'theta_est': theta_est,
            'omega_true': omega_true,
            'omega_est': omega_est,
            'i_q_raw': i_q_raw,
            'i_q_bpf': i_q_bpf_arr,
            'demod_raw': demod_raw_arr,
            'demod_lpf': demod_lpf_arr,
            'v_d_inj': v_d_inj_arr,
            'error': error_arr,
        }

# ============================================================================
# Plotting
# ============================================================================

def plot_results(results: dict, title: str = "HFI Simulation Results"):
    """Generate comprehensive diagnostic plots."""
    t = results['t'] * 1000  # Convert to ms for display
    fig, axes = plt.subplots(4, 2, figsize=(16, 14))
    fig.suptitle(title, fontsize=14, fontweight='bold')

    # Plot 1: True vs Estimated Angle
    ax = axes[0, 0]
    ax.plot(t, results['theta_true'], 'b-', label='True $\\theta$', linewidth=1.0, alpha=0.7)
    ax.plot(t, results['theta_est'], 'r--', label='Estimated $\\hat{\\theta}$', linewidth=1.5)
    ax.set_ylabel('Angle (rad)')
    ax.set_xlabel('Time (ms)')
    ax.legend()
    ax.set_title('Angle Tracking')
    ax.grid(True, alpha=0.3)

    # Plot 2: Angle Error
    ax = axes[0, 1]
    error_deg = np.rad2deg(results['error'])
    ax.plot(t, error_deg, 'r-', linewidth=1.0)
    ax.axhline(y=0, color='k', linestyle='--', alpha=0.5)
    ax.set_ylabel('Error (deg)')
    ax.set_xlabel('Time (ms)')
    ax.set_title('Angle Estimation Error')
    ax.grid(True, alpha=0.3)

    # Plot 3: Demodulated Signal (LPF output)
    ax = axes[1, 0]
    ax.plot(t, results['demod_lpf'], 'g-', linewidth=1.0)
    ax.set_ylabel('Demod LPF Output')
    ax.set_xlabel('Time (ms)')
    ax.set_title('LPF Output = $K \\cdot \\sin(2\\Delta\\theta)$')
    ax.grid(True, alpha=0.3)

    # Plot 4: Raw Demodulation (pre-LPF)
    ax = axes[1, 1]
    ax.plot(t, results['demod_raw'], 'm-', linewidth=0.5, alpha=0.7)
    ax.set_ylabel('Demod Raw')
    ax.set_xlabel('Time (ms)')
    ax.set_title('Demodulated Signal (before LPF)')
    ax.grid(True, alpha=0.3)

    # Plot 5: BPF Output
    ax = axes[2, 0]
    ax.plot(t, results['i_q_bpf'], 'c-', linewidth=0.5)
    ax.set_ylabel('i_q BPF (A)')
    ax.set_xlabel('Time (ms)')
    ax.set_title('Band-Pass Filtered q-axis Current')
    ax.grid(True, alpha=0.3)

    # Plot 6: Raw q-axis Current
    ax = axes[2, 1]
    ax.plot(t, results['i_q_raw'], 'b-', linewidth=0.5, alpha=0.7)
    ax.set_ylabel('i_q Raw (A)')
    ax.set_xlabel('Time (ms)')
    ax.set_title('Raw q-axis Current (Estimated Frame)')
    ax.grid(True, alpha=0.3)

    # Plot 7: Speed Estimate
    ax = axes[3, 0]
    ax.plot(t, results['omega_true'], 'b-', label='True $\\omega$', linewidth=1.0, alpha=0.7)
    ax.plot(t, results['omega_est'], 'r--', label='Estimated $\\hat{\\omega}$', linewidth=1.5)
    ax.set_ylabel('Speed (rad/s)')
    ax.set_xlabel('Time (ms)')
    ax.legend()
    ax.set_title('Speed Estimation')
    ax.grid(True, alpha=0.3)

    # Plot 8: Injection Voltage
    ax = axes[3, 1]
    # Only plot first 5ms to see the waveform clearly
    n_show = min(int(0.005 * 16000), len(t))
    ax.plot(t[:n_show], results['v_d_inj'][:n_show], 'orange', linewidth=0.8)
    ax.set_ylabel('v_d_inj (V)')
    ax.set_xlabel('Time (ms)')
    ax.set_title(f'Injection Voltage (first {t[n_show-1]:.1f}ms)')
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    return fig

# ============================================================================
# Test Scenarios
# ============================================================================

def test_static_angle():
    """Test 1: Motor stationary at a known angle. HFI should converge."""
    print("\n" + "="*60)
    print("TEST 1: Static Angle Convergence")
    print("="*60)

    target_angle = 1.2  # rad (~69 degrees)

    def theta_true(t):
        return target_angle  # Constant angle (motor not rotating)

    def omega_true(t):
        return 0.0

    sim = HFISimulation(duration=0.3)
    results = sim.run(theta_true, omega_true)

    # Analyze convergence
    final_error = results['error'][-1]
    final_error_deg = np.rad2deg(final_error)
    final_demod = results['demod_lpf'][-1]
    settling_idx = np.argmax(np.abs(results['error']) < 0.05)
    settling_time_ms = settling_idx * sim.dt * 1000 if settling_idx > 0 else 0

    print(f"\nResults:")
    print(f"  Target angle: {np.rad2deg(target_angle):.1f} deg")
    print(f"  Final estimated: {np.rad2deg(results['theta_est'][-1]):.1f} deg")
    print(f"  Final error: {final_error_deg:.2f} deg")
    print(f"  Final demod signal: {final_demod:.6f}")
    print(f"  Settling time (to 0.05 rad): {settling_time_ms:.1f} ms")
    print(f"  Convergence: {'PASS' if abs(final_error) < 0.1 else 'FAIL'}")

    fig = plot_results(results, "Test 1: Static Angle Convergence")
    fig.savefig('hfi_test1_static_angle.png', dpi=150)
    print("  Plot saved to hfi_test1_static_angle.png")
    plt.close(fig)
    return results

def test_step_angle():
    """Test 2: Step change in angle. HFI should re-converge."""
    print("\n" + "="*60)
    print("TEST 2: Step Angle Change")
    print("="*60)

    def theta_true(t):
        if t < 0.15:
            return 0.5   # Initial ~29 deg
        else:
            return 2.5   # Step to ~143 deg

    def omega_true(t):
        return 0.0

    sim = HFISimulation(duration=0.3)
    results = sim.run(theta_true, omega_true)

    # Analyze pre- and post-step errors
    step_idx = int(0.15 * sim.fs)
    error_before = np.mean(np.abs(results['error'][int(0.1*sim.fs):step_idx]))
    # Allow some time for re-convergence after step
    reconverge_window = results['error'][step_idx+1000:]
    error_after = np.mean(np.abs(reconverge_window)) if len(reconverge_window) > 0 else 999

    print(f"\nResults:")
    print(f"  Error before step: {np.rad2deg(error_before):.2f} deg (RMS)")
    print(f"  Error after step:  {np.rad2deg(error_after):.2f} deg (RMS, after settling)")

    fig = plot_results(results, "Test 2: Step Angle Change")
    fig.savefig('hfi_test2_step_angle.png', dpi=150)
    print("  Plot saved to hfi_test2_step_angle.png")
    plt.close(fig)
    return results

def test_slow_rotation():
    """Test 3: Motor rotating at low speed. HFI should track."""
    print("\n" + "="*60)
    print("TEST 3: Low-Speed Rotation Tracking")
    print("="*60)

    omega_target = 10.0  # rad/s electrical (~24 RPM mechanical for 4-pole)
    theta0 = 0.0

    def theta_true(t):
        return (theta0 + omega_target * t) % TWO_PI

    def omega_true(t):
        return omega_target

    sim = HFISimulation(duration=0.5)
    results = sim.run(theta_true, omega_true)

    final_error = results['error'][-1]
    final_error_deg = np.rad2deg(final_error)
    # RMS error after initial transient
    transient_idx = int(0.1 * sim.fs)
    rms_error = np.sqrt(np.mean(results['error'][transient_idx:]**2))
    rms_error_deg = np.rad2deg(rms_error)

    print(f"\nResults:")
    print(f"  Speed: {omega_target:.1f} rad/s electrical")
    print(f"  RMS error (after 100ms): {rms_error_deg:.2f} deg")
    print(f"  Final error: {final_error_deg:.2f} deg")
    print(f"  Tracking: {'PASS' if rms_error_deg < 5.0 else 'MARGINAL'}")

    fig = plot_results(results,
                       f"Test 3: Low-Speed Rotation ({omega_target:.0f} rad/s)")
    fig.savefig('hfi_test3_slow_rotation.png', dpi=150)
    print("  Plot saved to hfi_test3_slow_rotation.png")
    plt.close(fig)
    return results

def test_different_frequencies():
    """Test 4: Compare different injection frequencies."""
    print("\n" + "="*60)
    print("TEST 4: Injection Frequency Sweep")
    print("="*60)

    target_angle = 1.5
    frequencies = [500, 1000, 1500, 2000]

    def theta_true(t):
        return target_angle

    def omega_true(t):
        return 0.0

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle("Frequency Sweep: Convergence at Different $f_h$", fontsize=14)

    for idx, f_hfi in enumerate(frequencies):
        sim = HFISimulation(f_hfi=f_hfi, duration=0.3)
        # Adjust LPF for higher injection frequencies
        sim.LPF_fc = f_hfi * 0.25
        sim.lpf = design_lpf_butterworth(sim.LPF_fc, sim.fs)
        results = sim.run(theta_true, omega_true)

        ax = axes[idx // 2, idx % 2]
        ax.plot(results['t'] * 1000, np.rad2deg(results['error']), 'r-', linewidth=1.0)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.3)
        ax.set_title(f"$f_h$ = {f_hfi} Hz")
        ax.set_xlabel('Time (ms)')
        ax.set_ylabel('Error (deg)')
        ax.grid(True, alpha=0.3)

        final_err = np.rad2deg(results['error'][-1])
        print(f"  f_h={f_hfi}Hz: final error={final_err:.2f} deg, "
              f"settling~{np.argmax(np.abs(results['error'])<0.05)*sim.dt*1000:.0f}ms")

    plt.tight_layout()
    fig.savefig('hfi_test4_freq_sweep.png', dpi=150)
    print("  Plot saved to hfi_test4_freq_sweep.png")
    plt.close(fig)

def test_different_amplitudes():
    """Test 5: Compare different injection amplitudes."""
    print("\n" + "="*60)
    print("TEST 5: Injection Amplitude Sweep")
    print("="*60)

    target_angle = 1.0
    amplitudes = [5.0, 10.0, 20.0, 30.0]

    def theta_true(t):
        return target_angle

    def omega_true(t):
        return 0.0

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle("Amplitude Sweep: Convergence at Different $V_h$", fontsize=14)

    for idx, V_h in enumerate(amplitudes):
        sim = HFISimulation(V_h=V_h, duration=0.3)
        results = sim.run(theta_true, omega_true)

        ax = axes[idx // 2, idx % 2]
        ax.plot(results['t'] * 1000, np.rad2deg(results['error']), 'b-', linewidth=1.0)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.3)
        ax.set_title(f"$V_h$ = {V_h} V")
        ax.set_xlabel('Time (ms)')
        ax.set_ylabel('Error (deg)')
        ax.grid(True, alpha=0.3)

        final_err = np.rad2deg(results['error'][-1])
        # Check demod signal strength
        avg_demod = np.mean(np.abs(results['demod_lpf'][-1000:]))
        print(f"  V_h={V_h}V: final error={final_err:.2f} deg, "
              f"demod mag={avg_demod:.6f}")

    plt.tight_layout()
    fig.savefig('hfi_test5_amp_sweep.png', dpi=150)
    print("  Plot saved to hfi_test5_amp_sweep.png")
    plt.close(fig)

def test_saliency_effect():
    """Test 6: Effect of saliency ratio on HFI performance."""
    print("\n" + "="*60)
    print("TEST 6: Saliency Ratio Effect")
    print("="*60)

    target_angle = 1.0
    Lq_values = [0.0006, 0.00075, 0.001, 0.0015]  # Ld=0.0005, so rho=1.2, 1.5, 2.0, 3.0

    def theta_true(t):
        return target_angle

    def omega_true(t):
        return 0.0

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle("Saliency Effect: Error vs $\\rho = L_q/L_d$", fontsize=14)

    for idx, Lq in enumerate(Lq_values):
        Ld = 0.0005
        rho = Lq / Ld
        motor = IPMSM(Ld=Ld, Lq=Lq)
        sim = HFISimulation(motor=motor, duration=0.3)
        results = sim.run(theta_true, omega_true)

        ax = axes[idx // 2, idx % 2]
        ax.plot(results['t'] * 1000, np.rad2deg(results['error']), 'r-', linewidth=1.0)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.3)
        ax.set_title(f"$\\rho$ = {rho:.1f} (Ld={Ld*1e6:.0f}uH, Lq={Lq*1e6:.0f}uH)")
        ax.set_xlabel('Time (ms)')
        ax.set_ylabel('Error (deg)')
        ax.grid(True, alpha=0.3)

        final_err = np.rad2deg(results['error'][-1])
        print(f"  rho={rho:.1f}: final error={final_err:.2f} deg")

    plt.tight_layout()
    fig.savefig('hfi_test6_saliency.png', dpi=150)
    print("  Plot saved to hfi_test6_saliency.png")
    plt.close(fig)

# ============================================================================
# Main Entry Point
# ============================================================================

if __name__ == "__main__":
    print("=" * 60)
    print("  Pulsating HFI — Complete Signal Chain SIL Verification")
    print("  FOC Industrial Series — D08")
    print("=" * 60)

    # Run all test scenarios
    test_static_angle()
    test_step_angle()
    test_slow_rotation()
    test_different_frequencies()
    test_different_amplitudes()
    test_saliency_effect()

    print("\n" + "=" * 60)
    print("  ALL TESTS COMPLETE")
    print("  Check generated PNG files for diagnostic plots.")
    print("=" * 60)
```

### 9.2 运行说明

```bash
# Install dependencies (one-time)
pip install numpy matplotlib

# Run the complete verification suite
python verify_hfi.py

# Expected output:
#   - 6 diagnostic PNG plots saved to current directory
#   - Console output showing convergence metrics for each test
#   - All tests should show final angle error < 3 degrees
```

### 9.3 仿真结果解读

**预期结果**：

| 测试场景 | 预期结果 | 判断标准 |
|---|---|---|
| Test 1: 静态角度 | PLL 收敛到目标角度 | 最终误差 < 2° |
| Test 2: 阶跃角度 | 收敛、跳变、再收敛 | 两组误差 < 3° |
| Test 3: 低速旋转 | 持续跟踪 | RMS 误差 < 5° |
| Test 4: 频率扫描 | f_h 越高噪声越大但有更快收敛 | 500Hz 最平滑 |
| Test 5: 幅度扫描 | V_h 越大 SNR 越好 | 弱信号 V_h<10V 噪声大 |
| Test 6: 凸极比 | ρ<1.2 几乎无法收敛 | ρ=1.2 误差 > 10° |

**典型收敛曲线**（Test 1 @ f_h=1000Hz, V_h=15V, ρ=2.4）：

```
Error (deg)
  60 |█
     | ██
  40 |   ██
     |     ███
  20 |        ████
     |            ████████████
   0 |________________________████████████████
     0    50   100   150   200   250   300 ms
```

收敛时间约 100～150ms（取决于 PLL 带宽和初始角度误差）。

---

## 10. MATLAB/Simulink 等效参考

### 10.1 完整系统框图

```
┌─────────────────────────────────────────────────────────────────────────┐
│                        PULSATING HFI SYSTEM                              │
│                                                                          │
│                         ┌──────────────┐                                 │
│   ω_ref ──→ [Speed PI] ──→ i_q_ref     │                                 │
│                         │              │                                 │
│   i_d_ref = 0 ─────────┤              │                                 │
│                         │   Current    │                                 │
│   i_d_meas ←───────────┤     PI       ├──→ v_d_PI ──→ (+)──→ v_d_total  │
│   i_q_meas ←───────────┤              │                 ↑               │
│                         └──────────────┘                 │               │
│                                                          │               │
│   ┌──────────────────────────────────────────────────────┘               │
│   │  HFI Injection                                                       │
│   │  ┌─────────────┐    ┌──────────┐    ┌─────────────────────┐          │
│   │  │ Phase Gen   │───→│ cos(ωt)  │───→│ V_h * cos(ωt)       │          │
│   │  │ ω_h=2π·f_h  │    └──────────┘    │ = v_dh (to d̂ axis)   │          │
│   │  └─────────────┘                     └─────────────────────┘          │
│   │                                                                       │
│   └───────────────────────────────────────────────────────────────────────│
│                                                                          │
│   ┌──────────────────────────────────────────────────────────────────┐   │
│   │  HFI Signal Chain                                                 │   │
│   │                                                                   │   │
│   │  i_q_meas ──→ [BPF @f_h] ──→ i_q_BPF ──→ [×] ──→ [LPF] ──→ ε   │   │
│   │                                     ↑                            │   │
│   │                                sin(ωt)                            │   │
│   │                                                                   │   │
│   │  ε = K·sin(2Δθ) ──→ [PLL] ──→ θ̂, ω̂                              │   │
│   └──────────────────────────────────────────────────────────────────┘   │
│                                                                          │
│   θ̂ ──→ [Park(θ̂)] ──→ (i_d, i_q) ──→ [Current PI]                      │
│   θ̂ ──→ [iPark(θ̂)] ──→ (v_α, v_β) ──→ [SVPWM] ──→ Inverter             │
│                                                                          │
└─────────────────────────────────────────────────────────────────────────┘
```

### 10.2 Simulink 等效实现建议

在 Simulink 中构建 HFI 验证模型时，推荐以下模块划分：

```
Simulink Top-Level Model: hfi_pulsating_sim.slx

├── Motor_Model/
│   ├── IPMSM_Electrical (dq-frame, Ld ≠ Lq)
│   ├── Mechanical (J, B, Tl)
│   └── Measurement (i_a, i_b, i_c -> i_alpha, i_beta)

├── HFI_Injection/
│   ├── Phase_Generator (2*pi*f_h*t)
│   ├── Sine_Cosine (sin/cos blocks)
│   └── v_dh_cmd = V_h * cos(omega_h*t)

├── Signal_Chain/
│   ├── Park_Transform (uses theta_hat)
│   ├── BPF (Discrete Transfer Fcn block)
│   │   └── num(z)/den(z) = (b0 + b1*z^-1 + b2*z^-2)/(1 + a1*z^-1 + a2*z^-2)
│   ├── Demodulator (Product block × sin_h)
│   ├── LPF (Discrete Transfer Fcn block)
│   └── Rate_Transition (if multi-rate)

├── PLL_Observer/
│   ├── PI_Controller (Kp + Ki/s)
│   ├── Integrator (1/s for theta)
│   ├── Wrap_To_2PI (mod function)
│   └── Saturation (speed limits)

├── FOC_Current_Loop/
│   ├── PI_d, PI_q
│   ├── iPark_Transform
│   └── SVPWM_Generator

└── Analysis/
    ├── Scope: theta_true vs theta_est
    ├── Scope: error (deg)
    ├── Scope: demod_lpf signal
    └── To_Workspace (for MATLAB post-processing)
```

### 10.3 MATLAB 脚本等效代码骨架

```matlab
% hfi_sim.m — MATLAB equivalent of the Python SIL verification
% Run this after building the Simulink model or standalone.

clear; clc; close all;

%% Motor Parameters
motor.Rs = 0.5;        % Ohm
motor.Ld = 0.0005;     % H
motor.Lq = 0.0012;     % H
motor.flux = 0.015;    % Wb
motor.J = 0.0001;      % kg*m^2
motor.B = 0.0001;      % N*m*s/rad
motor.p = 4;           % pole pairs
motor.L_Sigma = (motor.Ld + motor.Lq) / 2;
motor.L_Delta = (motor.Lq - motor.Ld) / 2;
fprintf('Saliency ratio rho = %.2f\n', motor.Lq/motor.Ld);

%% HFI Parameters
fs = 16000;            % Sampling frequency (Hz)
Ts = 1/fs;
f_hfi = 1000;          % Injection frequency (Hz)
V_h = 15;              % Injection amplitude (V)
BPF_Q = 7;
LPF_fc = 250;          % Hz
PLL_fn = 50;           % Hz
PLL_damping = 0.707;

%% Design BPF
w0 = 2*pi*f_hfi;
w0_warped = 2*fs*tan(w0*Ts/2);
alpha = w0_warped / BPF_Q;
fs2 = 2*fs; fs4 = 4*fs^2; w02 = w0_warped^2;
den_bpf = fs4 + fs2*alpha + w02;
bpf_b = [fs2*alpha, 0, -fs2*alpha] / den_bpf;
bpf_a = [1, (2*w02 - 2*fs4)/den_bpf, (fs4 - fs2*alpha + w02)/den_bpf];

%% Design LPF (Butterworth 2nd)
w0_lpf = 2*pi*LPF_fc;
w0_warped_lpf = 2*fs*tan(w0_lpf*Ts/2);
den_lpf = fs4 + fs2*sqrt(2)*w0_warped_lpf + w0_warped_lpf^2;
lpf_b = [w0_warped_lpf^2, 2*w0_warped_lpf^2, w0_warped_lpf^2] / den_lpf;
lpf_a = [1, (2*w0_warped_lpf^2 - 2*fs4)/den_lpf, ...
         (fs4 - fs2*sqrt(2)*w0_warped_lpf + w0_warped_lpf^2)/den_lpf];

%% Design PLL
wn = 2*pi*PLL_fn;
Kp_pll = 2*PLL_damping*wn;
Ki_pll = wn^2;

%% Simulation
T_sim = 0.5;
N = floor(T_sim * fs);
t = (0:N-1)' * Ts;

% True angle: static at 1.2 rad for first test
theta_true = 1.2 * ones(N, 1);
omega_true = zeros(N, 1);

% Initialize states
theta_est = zeros(N, 1);
omega_est = zeros(N, 1);
i_d = 0; i_q = 0;
pll_integral = 0; pll_position = 0;
bpf_state = zeros(2, 1);  % [y1; y2]
lpf_state = zeros(2, 1);
phase_hfi = 0;
phase_step = 2*pi*f_hfi*Ts;

for n = 1:N
    theta_e = theta_true(n);
    omega_e = omega_true(n);
    theta_hat = pll_position;
    delta = theta_e - theta_hat;
    
    % Injection signal
    phase_hfi = phase_hfi + phase_step;
    if phase_hfi >= 2*pi, phase_hfi = phase_hfi - 2*pi; end
    sin_h = sin(phase_hfi);
    cos_h = cos(phase_hfi);
    v_d_inj = V_h * cos_h;
    
    % Transform to true dq (rotation by +delta)
    v_d = v_d_inj * cos(delta);
    v_q = v_d_inj * sin(delta);
    
    % Motor model
    di_d = (v_d - motor.Rs*i_d + omega_e*motor.Lq*i_q) / motor.Ld;
    di_q = (v_q - motor.Rs*i_q - omega_e*motor.Ld*i_d ...
            - omega_e*motor.flux) / motor.Lq;
    i_d = i_d + di_d * Ts;
    i_q = i_q + di_q * Ts;
    
    % Transform to estimated dq
    i_q_hat = -i_d*sin(delta) + i_q*cos(delta);
    
    % BPF (DF2T)
    i_q_bpf = bpf_b(1)*i_q_hat + bpf_b(2)*bpf_state(1) + bpf_b(3)*bpf_state(2) ...
              - bpf_a(2)*bpf_state(3) - bpf_a(3)*bpf_state(4);
    % Shift state
    bpf_state = [i_q_hat; bpf_state(1); i_q_bpf; bpf_state(3)];
    
    % Demodulation (use -sin for Lq > Ld motors)
    demod_raw = i_q_bpf * (-sin_h);
    
    % LPF
    demod_lpf = lpf_b(1)*demod_raw + lpf_b(2)*lpf_state(1) + lpf_b(3)*lpf_state(2) ...
                - lpf_a(2)*lpf_state(3) - lpf_a(3)*lpf_state(4);
    lpf_state = [demod_raw; lpf_state(1); demod_lpf; lpf_state(3)];
    
    % PLL
    pll_integral = pll_integral + Ki_pll * Ts * demod_lpf;
    pll_integral = max(min(pll_integral, 2000), -2000);
    speed_raw = Kp_pll * demod_lpf + pll_integral;
    speed_raw = max(min(speed_raw, 2000), -2000);
    pll_position = pll_position + speed_raw * Ts;
    pll_position = mod(pll_position, 2*pi);
    
    % Log
    theta_est(n) = pll_position;
    omega_est(n) = speed_raw;
end

%% Plot results
figure('Position', [100, 100, 1200, 800]);

subplot(3,2,1);
plot(t*1000, theta_true, 'b', t*1000, theta_est, 'r--', 'LineWidth', 1.5);
xlabel('Time (ms)'); ylabel('Angle (rad)');
legend('True \theta', 'Estimated \theta');
title('Angle Tracking'); grid on;

subplot(3,2,2);
plot(t*1000, rad2deg(theta_true - theta_est), 'r', 'LineWidth', 1);
xlabel('Time (ms)'); ylabel('Error (deg)');
title('Angle Error'); grid on;

subplot(3,2,3);
plot(t*1000, omega_true, 'b', t*1000, omega_est, 'r--', 'LineWidth', 1.5);
xlabel('Time (ms)'); ylabel('Speed (rad/s)');
legend('True \omega', 'Estimated \omega');
title('Speed Estimation'); grid on;

fprintf('Final angle error: %.2f degrees\n', rad2deg(theta_true(end) - theta_est(end)));
```

### 10.4 Simulink 与 Python/C 实现的对应关系

| 模块 | Python SIL | C 实现 (STM32G4) | Simulink 等效 |
|---|---|---|---|
| BPF | `biquad.step()` | `biquad_step()` | Discrete Transfer Fcn |
| LPF | `biquad.step()` | `biquad_step()` | Discrete Transfer Fcn |
| sin/cos | `np.sin()/np.cos()` | CORDIC 硬件 / `arm_sin_cos_f32()` | Sine/Cosine 模块 |
| PLL | `pll.update()` | `pll_update()` | PI + Integrator + Wrap |
| 电机模型 | `IPMSM.update()` | 实际电机 | PMSM 模块 (Simscape Electrical) |
| SVPWM | — (不仿真 PWM) | `svpwm_update()` | SVPWM Generator 模块 |
| Park/iPark | `np.cos()/np.sin()` 内联 | `park_transform()` | Park Transform 模块 |

---

## 附录 A：关键公式速查表

| 公式 | 表达式 | 说明 |
|---|---|---|
| 高频电感矩阵 | `L_αβ = L_Σ·I + L_Δ·[cos2θ, sin2θ; sin2θ, -cos2θ]` | 静止坐标系 |
| 平均电感 | `L_Σ = (Ld + Lq)/2` | Mean inductance |
| 差模电感 | `L_Δ = (Lq - Ld)/2` | Saliency differential |
| q轴高频电流 | `i_q̂h = K_h·sin(2Δθ)·cos(ω_h·t)` | 脉振注入响应 |
| 信号增益 | `K_h = V_h·L_Δ / (ω_h·Ld·Lq)` | 注入信号强度 |
| 解调信号 | `ε = LPF{i_q̂h · sin(ω_h·t)} ≈ K·sin(2Δθ)` | 同步解调后 |
| 小误差近似 | `sin(2Δθ) ≈ 2Δθ` (for \|Δθ\| ≪ 1) | 线性化 |
| PLL 传递函数 | `H(s) = (2ζ·ω_n·s + ω_n²)/(s² + 2ζ·ω_n·s + ω_n²)` | Type-II PLL |
| 凸极比 | `ρ = Lq/Ld` | 需要 ρ > 1.2 |
| 死区电压误差 | `V_err = (T_dt/T_pwm)·V_bus·sign(i)` | 每相 |
| BPF 带宽 | `BW = f_h / Q` | Q = 5~10 |

## 附录 B：常见问题排查

| 现象 | 可能原因 | 排查方法 |
|---|---|---|
| PLL 不收敛 | N/S 极反了 | 加 π 到初始角度再试 |
| PLL 振荡 | Kp 太大 | 减小 PLL 带宽 (fn) |
| 信号太弱 | Lq/Ld 接近 1 | 增大 V_h 或换方波注入法 |
| 电流环振荡 | f_h 在电流环 BW 内 | 提高 f_h 或在电流反馈加 notch |
| 零速时角度漂移 | 死区补偿不足 | 检查零电流箝位，加 d 轴偏置电流 |
| 正反转角度对称性差 | 交叉饱和未补偿 | 轻载运行或标定 Lx 前馈 |
| 初始角度错误 (180°) | 极性判别失败 | 使用 d 轴脉冲饱和检测 |
| 高频噪声大 | BPF Q 太小或 f_h 太低 | 增大 Q 或 f_h |

## 附录 C：参考文献

1. **VESC HFI 源码**: `https://github.com/vedderb/bldc` — `mcpwm_foc.c` 中的 `hfi` 相关函数，旋转注入 + DFT 解调
2. **MESC HFI**: `https://github.com/davidmolony/MESC_Firmware` — 方波注入法，利用电流差分提取位置
3. **ST MCSDK**: `en.STM32Cube_FMCSPM_SDK` — `hfi.c/hfi.h`，脉振正弦注入参考实现
4. **TI InstaSPIN-FOC**: `SPRUHJ1G` — FAST 观测器 + HFI 混合方案
5. **Jansen & Lorenz (1995)**: "Transducerless position and velocity estimation in induction and salient AC machines" — IEEE Trans. IA, 31(2), 240-247 — 旋转注入法奠基论文
6. **Corley & Lorenz (1998)**: "Rotor position and velocity estimation for a salient-pole PMSM at standstill and high speeds" — IEEE Trans. IA, 34(4), 784-789 — 脉振注入法
7. **Linke, Kennel & Holtz (2003)**: "Sensorless speed and position control of PMSM using HF signal injection" — IEE Proc. EPA, 150(1), 41-49
8. **STM32G4 CORDIC**: RM0440 Reference Manual, Section 16 — CORDIC coprocessor
9. **ODrive Community**: `https://discourse.odriverobotics.com` — HFI discussions and test reports
10. **MathWorks**: "Sensorless Position Estimation of SPMSM Using Pulsating High-Frequency Injection" — Simulink example

---

> **文档版本**: v1.0  
> **最后更新**: 2025-01  
> **下一节**: D09 — SMO 滑模观测器从零搭建  
> **配套代码**: 见 `Firmware/hfi/` 目录（C 实现）和 `tools/verify_hfi.py`（Python 仿真）
