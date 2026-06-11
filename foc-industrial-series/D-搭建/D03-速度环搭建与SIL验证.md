# D03 — 速度环搭建与SIL验证

> **目标**：在PC上基于Python电机模型和纯C速度环控制器，完成速度环从零搭建、PI整定、抗积分饱和设计、低通滤波器设计、速度观测器实现，并通过SIL联合仿真进行全面验证。
> **前置条件**：已完成[D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)，具备可用的Python电机模型和C电流环共享库。
> **参考源码**：ODrive `Firmware/MotorControl/controller.cpp`, `encoder.cpp`, `motor.cpp`

---

## 目录

1. [速度环架构总览](#1-速度环架构总览)
2. [第一部分：速度估算方法](#2-第一部分速度估算方法)
   - [2.1 直接微分法（Direct Differentiation）](#21-直接微分法direct-differentiation)
   - [2.2 M/T法（频率/周期混合法）](#22-mt法频率周期混合法)
   - [2.3 混合切换法（Hybrid Method）](#23-混合切换法hybrid-method)
   - [2.4 三种方法的量化对比](#24-三种方法的量化对比)
3. [第二部分：PI控制器理论基础与整定方法](#3-第二部分pi控制器理论基础与整定方法)
   - [3.1 速度环被控对象建模](#31-速度环被控对象建模)
   - [3.2 对称最优法（Symmetrical Optimum）](#32-对称最优法symmetrical-optimum)
   - [3.3 极点配置法](#33-极点配置法)
   - [3.4 实验整定法（工程实用）](#34-实验整定法工程实用)
   - [3.5 增益调度设计](#35-增益调度设计)
4. [第三部分：抗积分饱和（Anti-Windup）](#4-第三部分抗积分饱和anti-windup)
   - [4.1 积分饱和问题的本质](#41-积分饱和问题的本质)
   - [4.2 条件积分法（Conditional Integration / Clamping）](#42-条件积分法conditional-integration--clamping)
   - [4.3 反计算法（Back-Calculation）](#43-反计算法back-calculation)
   - [4.4 Clamping vs Back-Calculation 对比实验](#44-clamping-vs-back-calculation-对比实验)
   - [4.5 ODrive的实现分析](#45-odrive的实现分析)
5. [第四部分：低通滤波器设计与DSP实现](#5-第四部分低通滤波器设计与dsp实现)
   - [5.1 速度环中的噪声源分析](#51-速度环中的噪声源分析)
   - [5.2 一阶IIR低通滤波器](#52-一阶iir低通滤波器)
   - [5.3 二阶Butterworth滤波器](#53-二阶butterworth滤波器)
   - [5.4 双线性变换法（Tustin法）设计流程](#54-双线性变换法tustin法设计流程)
   - [5.5 移动平均滤波器](#55-移动平均滤波器)
   - [5.6 三种滤波器对比](#56-三种滤波器对比)
6. [第五部分：速度观测器（Luenberger Observer）](#6-第五部分速度观测器luenberger-observer)
   - [6.1 为什么需要速度观测器](#61-为什么需要速度观测器)
   - [6.2 机械模型状态空间描述](#62-机械模型状态空间描述)
   - [6.3 简化Luenberger观测器设计](#63-简化luenberger观测器设计)
   - [6.4 离散化实现](#64-离散化实现)
   - [6.5 观测器与滤波器的频域对比](#65-观测器与滤波器的频域对比)
7. [第六部分：纯C速度环实现](#7-第六部分纯c速度环实现)
   - [7.1 速度环结构体设计](#71-速度环结构体设计)
   - [7.2 速度估算模块](#72-速度估算模块)
   - [7.3 滤波器模块](#73-滤波器模块)
   - [7.4 PI控制器与Anti-Windup](#74-pi控制器与anti-windup)
   - [7.5 速度观测器实现](#75-速度观测器实现)
   - [7.6 完整速度环Step函数](#76-完整速度环step函数)
   - [7.7 速度环+电流环级联](#77-速度环电流环级联)
8. [第七部分：SIL联合仿真](#8-第七部分sil联合仿真)
   - [8.1 C代码编译与Python接口封装](#81-c代码编译与python接口封装)
   - [8.2 级联闭环仿真主循环](#82-级联闭环仿真主循环)
   - [8.3 阶跃响应测试](#83-阶跃响应测试)
   - [8.4 正弦跟踪测试](#84-正弦跟踪测试)
   - [8.5 抗负载扰动测试](#85-抗负载扰动测试)
   - [8.6 Anti-Windup对比测试](#86-anti-windup对比测试)
9. [第八部分：性能分析与可视化](#9-第八部分性能分析与可视化)
   - [9.1 阶跃响应分析](#91-阶跃响应分析)
   - [9.2 频率响应与Bode图](#92-频率响应与bode图)
   - [9.3 速度估算方法对比](#93-速度估算方法对比)
   - [9.4 滤波器效果对比](#94-滤波器效果对比)
   - [9.5 扰动抑制性能评估](#95-扰动抑制性能评估)
10. [附录：完整项目文件清单](#附录完整项目文件清单)


---

## 1. 速度环架构总览

### 1.1 级联控制结构

在FOC控制系统中，电流环是最内环（最快），速度环是中间环，位置环是最外环（最慢）。级联结构确保每个环的带宽合理分离：

```
                              ┌─────────────────────────────┐
                              │       Speed Controller       │
  ω_ref ──→[Σ]──→[PI+AW]──→  │  (C SpeedLoop_Step)         │
             ▲          │     └──────────────┬──────────────┘
             │          │ Iq_ref             │
             │    ┌─────▼──────────────────────────┐
             │    │      Current Loop (D02)         │
             │    │  Ia,Ib → [Clarke→Park→PI→      │
             │    │   SVPWM] → duty_a,b,c          │
             │    └──────────────┬─────────────────┘
             │                   │ Va,Vb,Vc
             │    ┌──────────────▼─────────────────┐
             │    │   Inverter + PMSM Motor        │
             │    │   (Python model, RK4)          │
             │    └──────────────┬─────────────────┘
             │                   │ ω_m, θ_e
             └─────[速度估算]────┘
                   [低通滤波]
                   [速度观测器(可选)]
```

### 1.2 级联控制的带宽分离原则

```
ω_current_loop  ≫  ω_speed_loop  ≫  ω_position_loop
   (1000~5000)       (50~500)         (5~50)          [rad/s]
```

- 电流环带宽至少是速度环的5~10倍
- 速度环带宽至少是位置环的5~10倍
- 这保证了内环动态对上级环来说近似为"瞬时响应"

### 1.3 数据流时序（新增速度环）

```
Step k:
  1. Python电机模型输出: Ia(k), Ib(k), theta_e(k), omega_m(k)
  2. 速度估算: ω_est(k) = f(theta_e, Δt, ...)
  3. 速度环C函数: SpeedLoop_Step(ω_ref, ω_est, ...) → Iq_ref
  4. 电流环C函数: CurrentLoop_Step(Id_ref, Iq_ref, Ia, Ib, theta_e, ...) → duty
  5. Python逆变器模型: duty → Va, Vb, Vc
  6. Python电机模型RK4积分: 状态更新到k+1
```

### 1.4 速度环频率选择指南

| 应用场景 | 速度环带宽 [rad/s] | 速度环带宽 [Hz] | 电流环/速度环比 |
|---------|-------------------|----------------|---------------|
| 低速精密伺服 | 20~50 | 3~8 | >20:1 |
| 通用伺服控制 | 50~200 | 8~32 | >10:1 |
| 机器人关节 | 100~400 | 16~64 | >5:1 |
| 高速主轴 | 200~800 | 32~127 | >5:1 |
| 无人机/航模 | 100~300 | 16~48 | >10:1 |

### 1.5 ODrive参考实现对照

ODrive的`Controller::update()`实现了完整的速度环（含位置环），本实现参考其核心逻辑并做独立模块化：

| ODrive实现 | 本实现 | 说明 |
|-----------|--------|------|
| `Controller::update()` 单一大函数 | 拆分为`SpeedLoop_Step` + `CurrentLoop_Step`级联 | 模块化，易测试 |
| 速度估计由`Encoder`提供 | 独立`SpeedEstimator`模块 | 支持多种估算方法 |
| `vel_gain` / `vel_integrator_gain`直接配置 | 通过带宽参数自动计算 | 更工程化 |
| Anti-windup仅衰减法 | 提供clamping+back-calculation两种 | 可选对比 |
| 无独立速度观测器 | 增加Luenberger观测器 | 提升低速性能 |

---

## 2. 第一部分：速度估算方法

速度估算的精度直接影响速度环的性能。在编码器反馈的FOC系统中，速度是通过位置信息间接获得的。

### 2.1 直接微分法（Direct Differentiation）

**原理**：用位置差分近似速度导数。

```
ω(k) ≈ [θ(k) - θ(k-1)] / Ts

其中:
  θ(k) — 当前时刻位置 [rad] (机械角度)
  Ts   — 控制周期 [s]
```

**误差分析**：

位置量化噪声对速度估算的影响：

```
θ_meas(k) = θ_true(k) + n(k),   n(k) ~ U(-Δ/2, +Δ/2)

其中 Δ = 2π / CPR (编码器每个脉冲对应的弧度)

速度估算方差:
  Var(ω_est) = Var(n(k) + n(k-1)) / Ts² = 2·(Δ²/12) / Ts² = Δ²/(6·Ts²)

标准差:
  σ_ω = Δ / (Ts·√6) ≈ 0.408·Δ/Ts
```

**示例计算**：CPR=4096线，Ts=100μs (10kHz控制频率)

```
Δ = 2π/4096 = 0.00153 rad
σ_ω = 0.408 × 0.00153 / 0.0001 = 6.26 rad/s ≈ 60 RPM
```

对于要求±1 RPM精度的高性能伺服，这是完全不够的！

**Python实现**：

```python
class DirectDiffEstimator:
    """直接微分速度估算器"""
    
    def __init__(self, Ts, cpr=4096):
        self.Ts = Ts
        self.cpr = cpr
        self.delta = 2.0 * np.pi / cpr
        self.theta_prev = 0.0
        self.initialized = False
    
    def update(self, theta_meas):
        """更新速度估计
        
        Args:
            theta_meas: 测量位置 [rad] (机械角度)
        Returns:
            omega_est: 估计速度 [rad/s]
        """
        if not self.initialized:
            self.theta_prev = theta_meas
            self.initialized = True
            return 0.0
        
        # 直接差分（注意处理角度跳变）
        delta_theta = theta_meas - self.theta_prev
        # 角度归一化处理
        if delta_theta > np.pi:
            delta_theta -= 2.0 * np.pi
        elif delta_theta < -np.pi:
            delta_theta += 2.0 * np.pi
        
        omega_est = delta_theta / self.Ts
        self.theta_prev = theta_meas
        return omega_est
    
    def estimate_noise_std(self):
        """估算理论噪声标准差"""
        return self.delta / (self.Ts * np.sqrt(6))
```

**C语言实现**：

```c
/**
 * 直接微分速度估算
 * 
 * 参考: ODrive encoder.cpp 中 vel_estimate_ 的计算方式
 * （ODrive使用PLL而非直接微分，但差分逻辑类似）
 */
typedef struct {
    float Ts;           /* 控制周期 [s] */
    float delta;        /* 量化步长 = 2*PI / CPR */
    float theta_prev;   /* 上一时刻位置 [rad] */
    bool initialized;
} DirectDiff_t;

void DirectDiff_Init(DirectDiff_t *dd, float Ts, uint32_t cpr) {
    dd->Ts = Ts;
    dd->delta = 2.0f * 3.14159265358979323846f / (float)cpr;
    dd->theta_prev = 0.0f;
    dd->initialized = false;
}

float DirectDiff_Update(DirectDiff_t *dd, float theta_meas) {
    if (!dd->initialized) {
        dd->theta_prev = theta_meas;
        dd->initialized = true;
        return 0.0f;
    }
    
    float delta_theta = theta_meas - dd->theta_prev;
    
    /* 处理角度跳变 (假设位置变化不超过 ±π/周期) */
    if (delta_theta > 3.14159265358979323846f) {
        delta_theta -= 6.28318530717958647692f;
    } else if (delta_theta < -3.14159265358979323846f) {
        delta_theta += 6.28318530717958647692f;
    }
    
    dd->theta_prev = theta_meas;
    return delta_theta / dd->Ts;
}
```

### 2.2 M/T法（频率/周期混合法）

**M法（测频法）**：在固定时间窗口内计数脉冲数。

```
ω = (2π·ΔN) / (CPR·T_window)

其中:
  ΔN — T_window时间内的脉冲增量
  CPR — 每转脉冲数
  T_window — 测量窗口 [s]
```

优点：高速时精度好（脉冲数多，相对误差小）
缺点：低速时精度差（脉冲数少，量化误差大）

**T法（测周期法）**：测量相邻脉冲的时间间隔。

```
ω = (2π/CPR) / Δt_pulse

其中:
  Δt_pulse — 相邻脉冲时间间隔 [s]
```

优点：低速时精度好（时间测量分辨率高）
缺点：高速时精度差（时间间隔短，测量困难）

**M/T法**：在固定采样周期内同时计数脉冲数和测量时间。

```
ω = (2π·ΔN) / (CPR·Δt_actual)

其中:
  ΔN — 编码器脉冲增量 (整数)
  Δt_actual — 实际经过的时间 [s] (由高频时钟测量)
```

**Python实现**：

```python
class MTEstimator:
    """
    M/T法速度估算器
    
    原理: 在一个测量窗口内，同时记录:
    1. 编码器脉冲增量 ΔN (整数)
    2. 实际经过时间 Δt_actual (高频时钟)
    
    速度 = 2π·ΔN / (CPR·Δt_actual)
    """
    
    def __init__(self, cpr=4096, Ts=1.0/10000, min_speed_threshold=1.0):
        """
        Args:
            cpr: 每转脉冲数
            Ts: 速度环控制周期 [s]
            min_speed_threshold: 低于此速度 [rad/s] 切换到T法主导
        """
        self.cpr = cpr
        self.Ts = Ts
        self.min_speed_threshold = min_speed_threshold
        self.theta_prev = 0.0
        self.counts_prev = 0
        self.initialized = False
    
    def update(self, theta_meas):
        """更新速度估计"""
        current_counts = int(theta_meas / (2.0 * np.pi) * self.cpr)
        
        if not self.initialized:
            self.counts_prev = current_counts
            self.theta_prev = theta_meas
            self.initialized = True
            return 0.0
        
        # 脉冲增量（处理溢出）
        delta_counts = current_counts - self.counts_prev
        half_cpr = self.cpr // 2
        if delta_counts > half_cpr:
            delta_counts -= self.cpr
        elif delta_counts < -half_cpr:
            delta_counts += self.cpr
        
        # M法: 频率法
        omega_m = (2.0 * np.pi * delta_counts) / (self.cpr * self.Ts)
        
        # T法: 周期法 (通过位置变化计算精确时间)
        delta_theta = theta_meas - self.theta_prev
        if delta_theta > np.pi:
            delta_theta -= 2.0 * np.pi
        elif delta_theta < -np.pi:
            delta_theta += 2.0 * np.pi
        
        # 混合输出 (基于速度平滑过渡)
        omega_t = delta_theta / self.Ts
        
        # 过渡权重 (在min_speed_threshold附近平滑切换)
        abs_omega = abs(omega_m)
        if abs_omega < self.min_speed_threshold:
            alpha = abs_omega / self.min_speed_threshold  # 低速→T法主导
            alpha = alpha * alpha * (3.0 - 2.0 * alpha)  # smoothstep
        else:
            alpha = 1.0  # 高速→M法主导
        
        omega_est = alpha * omega_m + (1.0 - alpha) * omega_t
        
        self.counts_prev = current_counts
        self.theta_prev = theta_meas
        return omega_est
```

**C语言实现**：

```c
/**
 * M/T法速度估算器 (C实现)
 */
typedef struct {
    float cpr;              /* 每转脉冲数 */
    float Ts;               /* 速度环控制周期 [s] */
    float min_speed_thresh; /* M/T切换阈值 [rad/s] */
    float theta_prev;       /* 上一时刻位置 [rad] */
    int32_t counts_prev;    /* 上一时刻脉冲计数 */
    bool initialized;
} MTEstimator_t;

void MTE_Init(MTEstimator_t *mt, float Ts, uint32_t cpr, float min_speed) {
    mt->Ts = Ts;
    mt->cpr = (float)cpr;
    mt->min_speed_thresh = min_speed;
    mt->theta_prev = 0.0f;
    mt->counts_prev = 0;
    mt->initialized = false;
}

float smoothstep(float x) {
    /* Hermite平滑: 0→0, 1→1, 导数在端点为零 */
    return x * x * (3.0f - 2.0f * x);
}

float MTE_Update(MTEstimator_t *mt, float theta_meas) {
    /* 计算当前脉冲计数 */
    int32_t current_counts = (int32_t)(theta_meas / 6.28318530717958647692f * mt->cpr);
    
    if (!mt->initialized) {
        mt->counts_prev = current_counts;
        mt->theta_prev = theta_meas;
        mt->initialized = true;
        return 0.0f;
    }
    
    /* M法: 脉冲计数 */
    int32_t delta_counts = current_counts - mt->counts_prev;
    int32_t half_cpr = (int32_t)(mt->cpr * 0.5f);
    if (delta_counts > half_cpr) delta_counts -= (int32_t)mt->cpr;
    else if (delta_counts < -half_cpr) delta_counts += (int32_t)mt->cpr;
    
    float omega_m = 6.28318530717958647692f * (float)delta_counts / (mt->cpr * mt->Ts);
    
    /* T法: 位置差分 */
    float delta_theta = theta_meas - mt->theta_prev;
    if (delta_theta > 3.14159265358979323846f) delta_theta -= 6.28318530717958647692f;
    else if (delta_theta < -3.14159265358979323846f) delta_theta += 6.28318530717958647692f;
    
    float omega_t = delta_theta / mt->Ts;
    
    /* 混合权重 */
    float abs_omega = fabsf(omega_m);
    float alpha;
    if (abs_omega < mt->min_speed_thresh) {
        float x = abs_omega / mt->min_speed_thresh;
        alpha = smoothstep(x);
    } else {
        alpha = 1.0f;
    }
    
    float omega_est = alpha * omega_m + (1.0f - alpha) * omega_t;
    
    mt->counts_prev = current_counts;
    mt->theta_prev = theta_meas;
    return omega_est;
}
```

### 2.3 混合切换法（Hybrid Method）

ODrive采用的PLL（锁相环）速度估算本质上是一个自适应混合法。这里设计一个更通用的实现：

```python
class HybridSpeedEstimator:
    """
    混合速度估算器
    
    策略:
    - 高速 (>1rps): 纯M法（频率法）
    - 中速 (0.1~1rps): M/T混合法（平滑过渡）
    - 低速 (<0.1rps): 位置微分+强低通滤波
    - 零速: 速度钳位到零
    """
    
    def __init__(self, cpr=4096, Ts=1.0/10000, filter_cutoff=100.0):
        self.cpr = cpr
        self.Ts = Ts
        self.delta = 2.0 * np.pi / cpr
        
        # 切换阈值
        self.v_high = 2.0 * np.pi * 1.0   # >1 rps → M法
        self.v_low  = 2.0 * np.pi * 0.1   # <0.1 rps → 强滤波
        
        # 一阶低通滤波器
        alpha = Ts / (Ts + 1.0 / filter_cutoff)
        self.alpha = alpha  # 中低速滤波系数
        self.omega_filtered = 0.0
        
        self.theta_prev = 0.0
        self.counts_prev = 0
        self.initialized = False
    
    def update(self, theta_meas):
        if not self.initialized:
            self.theta_prev = theta_meas
            self.counts_prev = int(theta_meas / (2.0 * np.pi) * self.cpr)
            self.initialized = True
            return 0.0
        
        current_counts = int(theta_meas / (2.0 * np.pi) * self.cpr)
        
        # M法
        delta_counts = current_counts - self.counts_prev
        half_cpr = self.cpr // 2
        if delta_counts > half_cpr:
            delta_counts -= self.cpr
        elif delta_counts < -half_cpr:
            delta_counts += self.cpr
        omega_m = (2.0 * np.pi * delta_counts) / (self.cpr * self.Ts)
        
        # 位置微分法
        delta_theta = theta_meas - self.theta_prev
        if delta_theta > np.pi:
            delta_theta -= 2.0 * np.pi
        elif delta_theta < -np.pi:
            delta_theta += 2.0 * np.pi
        omega_raw = delta_theta / self.Ts
        
        # 自适应混合
        abs_omega = abs(omega_m)
        if abs_omega >= self.v_high:
            # 高速: M法主导，轻滤波
            omega_est = omega_m
        elif abs_omega <= self.v_low:
            # 低速: 强滤波
            alpha = self.alpha * 0.5  # 更低的截止频率
            self.omega_filtered += alpha * (omega_raw - self.omega_filtered)
            omega_est = self.omega_filtered
            # 零速钳位
            if abs(omega_est) < self.delta / self.Ts * 0.5:
                omega_est = 0.0
        else:
            # 中速: 平滑过渡
            ratio = (abs_omega - self.v_low) / (self.v_high - self.v_low)
            ratio = 3.0 * ratio**2 - 2.0 * ratio**3  # smoothstep
            omega_mix = ratio * omega_m + (1.0 - ratio) * omega_raw
            self.omega_filtered += self.alpha * (omega_mix - self.omega_filtered)
            omega_est = self.omega_filtered
        
        self.theta_prev = theta_meas
        self.counts_prev = current_counts
        return omega_est
```

### 2.4 三种方法的量化对比

使用Python进行仿真对比：

```python
def compare_speed_estimators():
    """
    三种速度估算方法的仿真对比
    
    仿真场景: 电机从0加速到3000RPM再减速到0
    """
    import numpy as np
    import matplotlib.pyplot as plt
    
    # 参数配置
    cpr = 4096
    Ts = 1.0 / 10000  # 10kHz
    sim_time = 1.0
    N = int(sim_time / Ts)
    t = np.arange(N) * Ts
    
    # 模拟真实速度曲线: 梯形速度轮廓
    omega_true = np.zeros(N)
    accel = 500.0  # rad/s²
    max_speed = 3000.0 * 2 * np.pi / 60  # 3000 RPM → rad/s
    
    for k in range(N):
        if t[k] < 0.1:
            omega_true[k] = 0.0
        elif t[k] < 0.1 + max_speed / accel:
            omega_true[k] = omega_true[k-1] + accel * Ts
        elif t[k] < 0.7:
            omega_true[k] = max_speed
        elif t[k] < 0.7 + max_speed / accel:
            omega_true[k] = omega_true[k-1] - accel * Ts
        else:
            omega_true[k] = 0.0
    
    # 模拟量化位置
    theta_true = np.cumsum(omega_true) * Ts
    theta_quant = np.round(theta_true / (2*np.pi/cpr)) * (2*np.pi/cpr)
    theta_quant += np.random.uniform(-0.01*np.pi/cpr, 0.01*np.pi/cpr, N)
    
    # 方法1: 直接微分
    dd = DirectDiffEstimator(Ts, cpr)
    omega_dd = np.array([dd.update(theta_quant[k]) for k in range(N)])
    
    # 方法2: M/T法
    mt = MTEstimator(cpr, Ts)
    omega_mt = np.array([mt.update(theta_quant[k]) for k in range(N)])
    
    # 方法3: 混合法
    hybrid = HybridSpeedEstimator(cpr, Ts)
    omega_hyb = np.array([hybrid.update(theta_quant[k]) for k in range(N)])
    
    # 计算RMSE
    def rmse(est, true, skip=100):
        return np.sqrt(np.mean((est[skip:] - true[skip:])**2))
    
    print("=" * 60)
    print("速度估算方法对比")
    print("=" * 60)
    print(f"  CPR={cpr},  Ts={Ts*1e6:.0f}μs")
    print(f"  直接微分  RMSE: {rmse(omega_dd, omega_true):.3f} rad/s")
    print(f"  M/T法     RMSE: {rmse(omega_mt, omega_true):.3f} rad/s")
    print(f"  混合法    RMSE: {rmse(omega_hyb, omega_true):.3f} rad/s")
    
    return {
        't': t, 'omega_true': omega_true,
        'omega_dd': omega_dd, 'omega_mt': omega_mt, 'omega_hyb': omega_hyb
    }
```

| 方法 | 低速精度 | 高速精度 | 计算量 | 实现复杂度 | 推荐场景 |
|------|---------|---------|--------|-----------|---------|
| 直接微分 | ★★ | ★★★ | 极低 | 最简单 | 高速应用(>5rps) |
| M/T法 | ★★★ | ★★★ | 中 | 中等 | 宽速域应用 |
| 混合法 | ★★★★ | ★★★ | 中高 | 较高 | 高性能伺服 |
| PLL (ODrive) | ★★★★★ | ★★★★ | 中 | 较高 | 全速域高性能 |

---

## 3. 第二部分：PI控制器理论基础与整定方法

### 3.1 速度环被控对象建模

速度环的"被控对象"包括：电流环（闭环）+ 电机机械部分。

从电流给定Iq_ref到机械角速度ωm的传递函数：

```
   Iq_ref ──→ [电流环闭环] ──→ Iq ──→ [转矩常数] ──→ Te ──→ [机械惯性] ──→ ωm
```

**简化模型**（假设电流环带宽远大于速度环带宽）：

```
G_plant(s) = ωm(s) / Iq_ref(s) ≈ Kt / (J·s + B)

其中:
  Kt = 1.5 × pole_pairs × ψf   (转矩常数, Nm/A)
  J  = 转动惯量 [kg·m²]
  B  = 粘滞摩擦系数 [Nm/(rad/s)]
```

**数值示例**（机器人关节电机 AK60-6）：

```python
pole_pairs = 21
psi_f = 0.008       # Wb
J = 5e-5            # kg·m²
B = 1e-5            # Nm/(rad/s)

Kt = 1.5 * pole_pairs * psi_f  # = 0.252 Nm/A
tau_m = J / B                   # = 5.0 s (机械时间常数)

# 传递函数:
# G_plant(s) = 0.252 / (5e-5·s + 1e-5) = 25200 / (s + 0.2)
# 这是一个一阶系统，极点位于 s = -0.2 rad/s (极慢!)
```

**电机机械时间常数对比**：

| 电机类型 | J [kg·m²] | B [Nm/(rad/s)] | τ_m = J/B [s] | 极点位置 |
|---------|-----------|----------------|---------------|---------|
| 小功率航模 | 1e-6 | 1e-6 | 1.0 | -1.0 |
| 机器人关节 | 5e-5 | 1e-5 | 5.0 | -0.2 |
| 直驱力矩 | 0.001 | 1e-4 | 10.0 | -0.1 |

### 3.2 对称最优法（Symmetrical Optimum）

对称最优法专门针对含纯积分的被控对象（如电机机械模型`Kt/(J·s)`）。

**速度环开环传递函数**（忽略B，因ωm的B很小）：

```
G_ol(s) = PI(s) × G_plant(s) = (Kp + Ki/s) × Kt/(J·s)
        = Kt·Kp·(s + Ki/Kp) / (J·s²)
```

**设计目标**：最大化相位裕度

```
令 Ti = Kp/Ki (积分时间常数)
令开环穿越频率 = ωc

在 ω=ωc 处:
  |G_ol(jωc)| = 1 → Kp = J·ωc / Kt
  ∠G_ol(jωc) = -180° + atan(ωc·Ti) → 相位裕度最大化

对称最优法结果:
  Ti = a² / ωc    (其中 a 是调整因子)
  Kp = J·ωc / Kt
  Ki = Kp / Ti = Kp·ωc / a²

典型取值 a = 2 (工程经验值):
  PM ≈ 37°  (稍低但体现了对称最优的折衷)
```

**Python实现**：

```python
def tune_pi_symmetrical_optimum(J, Kt, omega_c, a=2.0):
    """
    对称最优法整定速度环PI增益
    
    Args:
        J: 转动惯量 [kg·m²]
        Kt: 转矩常数 [Nm/A]
        omega_c: 期望穿越频率 [rad/s]
        a: 对称因子 (典型值=2.0, 值越大超调越小但响应越慢)
    
    Returns:
        (Kp, Ki, PM, GM)
    
    设计约束:
        omega_c < omega_current_loop / 10  (电流环比速度环快10倍)
    """
    Ti = a * a / omega_c  # 积分时间常数
    Kp = J * omega_c / Kt
    Ki = Kp / Ti
    
    # 计算稳定裕度
    import math
    PM = math.atan(a) * 180.0 / math.pi - math.atan(1.0/a) * 180.0 / math.pi
    GM = 20.0 * math.log10(a)
    
    print(f"对称最优法整定结果:")
    print(f"  Kp = {Kp:.4f}  [A/(rad/s)]")
    print(f"  Ki = {Ki:.4f}  [A/(rad/s)/s]")
    print(f"  Ti = {Ti*1000:.2f} ms")
    print(f"  PM = {PM:.1f}°")
    print(f"  GM = {GM:.1f} dB")
    
    return Kp, Ki, PM, GM
```

**a因子选择指南**：

| a值 | 相位裕度 | 超调量 | 响应速度 | 抗扰能力 | 推荐场景 |
|-----|---------|--------|---------|---------|---------|
| 1.5 | 25° | ~45% | 最快 | 差 | 不推荐（超调过大） |
| 2.0 | 37° | ~25% | 快 | 中 | **通用推荐** |
| 3.0 | 53° | ~10% | 中 | 好 | 需要低超调 |
| 4.0 | 62° | ~5% | 慢 | 很好 | 精密位置伺服 |

### 3.3 极点配置法

将闭环极点配置到指定位置：

```
期望闭环特征方程: s² + 2ζω₀·s + ω₀² = 0

其中:
  ω₀ — 自然频率 [rad/s]
  ζ  — 阻尼比 (推荐 0.707 = 最佳阻尼)
```

**设计推导**：

```
闭环传递函数:
  G_cl(s) = (Kt·Kp·s + Kt·Ki) / (J·s² + Kt·Kp·s + Kt·Ki)

比较系数:
  ω₀² = Kt·Ki / J  →  Ki = J·ω₀² / Kt
  2ζω₀ = Kt·Kp / J  →  Kp = 2ζ·J·ω₀ / Kt
```

```python
def tune_pi_pole_placement(J, Kt, omega_0, zeta=0.707):
    """
    极点配置法整定速度环PI增益
    
    Args:
        J: 转动惯量 [kg·m²]
        Kt: 转矩常数 [Nm/A]
        omega_0: 期望自然频率 [rad/s]
        zeta: 阻尼比 (0.707=最佳阻尼, 1.0=临界阻尼)
    
    Returns:
        (Kp, Ki)
    
    关系: 闭环带宽 ≈ ω₀ (对于 ζ=0.707)
          上升时间 ≈ 1.8 / ω₀
    """
    Kp = 2.0 * zeta * J * omega_0 / Kt
    Ki = J * omega_0 * omega_0 / Kt
    
    # 带宽和上升时间估算
    bw = omega_0  # 近似值
    tr = 1.8 / omega_0  # 10%-90%上升时间
    
    print(f"极点配置法整定结果 (ζ={zeta}):")
    print(f"  Kp = {Kp:.4f}  [A/(rad/s)]")
    print(f"  Ki = {Ki:.4f}  [A/(rad/s)/s]")
    print(f"  闭环带宽 ≈ {bw:.1f} rad/s ({bw/(2*np.pi):.1f} Hz)")
    print(f"  预计上升时间 ≈ {tr*1000:.1f} ms")
    
    return Kp, Ki
```

### 3.4 实验整定法（工程实用）

当电机参数未知时，使用Ziegler-Nichols或实验法：

**方法A：临界增益法（Ziegler-Nichols）**

```
步骤:
  1. 将 Ki 设为 0, Kp 设为较小值
  2. 逐步增大 Kp, 每次施加小阶跃
  3. 当系统出现持续等幅振荡时, 记录临界增益 Kc 和振荡周期 Tc
  4. 计算 PI 参数:
       Kp = 0.45 × Kc
       Ki = 0.54 × Kc / Tc
```

```python
def tune_pi_ziegler_nichols(Kc, Tc):
    """
    Ziegler-Nichols 临界增益法
    
    Args:
        Kc: 临界比例增益 (产生持续振荡的增益)
        Tc: 振荡周期 [s]
    
    Returns:
        (Kp, Ki)
    """
    Kp = 0.45 * Kc
    Ki = 0.54 * Kc / Tc
    return Kp, Ki
```

**方法B：手工迭代法（推荐给初学者）**

```
步骤:
  1. Ki=0, Kp从0逐步增大到速度开始振荡, 回退到振荡值的50%
  2. 保持Kp不变, 增大Ki直到稳态误差在可接受范围内(1~2%)
  3. 施加负载扰动, 观察恢复时间
  4. 微调Kp实现期望的响应速度vs超调量
```

**带宽选择经验公式**：

```
速度环最大可用带宽:
  ω_sp_max = min(
      ω_current_loop / 10,          # 内环约束
      1 / (5 × Ts_speed),           # 采样频率约束
      1 / (3 × tau_velocity_est),   # 速度估算延迟约束
      2π × f_pwm / 100              # PWM频率约束
  )
```

### 3.5 增益调度设计

ODrive控制器中包含V型增益调度（`controller.cpp:319-322`）：

```c
// V-shaped gain schedule based on position error
float abs_pos_err = std::abs(pos_err);
if (config_.enable_gain_scheduling && abs_pos_err <= config_.gain_scheduling_width) {
    gain_scheduling_multiplier = abs_pos_err / config_.gain_scheduling_width;
}
```

对于速度环，我们设计类似的增益调度：

```python
def compute_gain_schedule(vel_error, vel_error_window):
    """
    速度环增益调度
    
    原理: 大误差时用全增益（快速跟踪），小误差时降增益（防止超调）
    
    Args:
        vel_error: 速度误差 [rad/s]
        vel_error_window: 调度窗口 [rad/s]
    
    Returns:
        gain_multiplier: [0, 1] 范围内的增益乘数
    """
    abs_err = abs(vel_error)
    if abs_err >= vel_error_window:
        return 1.0  # 全增益
    else:
        # V型调度: 误差越小，增益越小
        return abs_err / vel_error_window


# 使用示例
def speed_pi_with_scheduling(vel_ref, vel_meas, Kp_nom, Ki_nom, 
                              schedule_window, dt):
    vel_error = vel_ref - vel_meas
    multiplier = compute_gain_schedule(vel_error, schedule_window)
    
    # 应用增益调度
    Kp = Kp_nom * multiplier
    Ki = Ki_nom * multiplier
    
    # ... PI计算 ...
```

---

## 4. 第三部分：抗积分饱和（Anti-Windup）

### 4.1 积分饱和问题的本质

**问题描述**：当PI控制器的输出达到执行器限幅（如电流限制）时，积分器会持续累积误差，导致：
1. 输出长时间卡在限幅值
2. 当误差反向时需要很长时间才能退出饱和
3. 产生大幅超调和振荡

**速度环中的典型场景**：
- 加速阶段：ω_ref大幅阶跃 → Iq_ref超调致电流饱和 → 积分器继续积分
- 减速阶段：ω_ref突降 → 需要反方向力矩 → 但积分器还在"正方向"累积
- 结果：减速时产生严重滞后，速度超调

```
正常响应:       有饱和无Anti-Windup:
  ω_ref           ω_ref
    ┌─             ┌─
   ╱               ╱  ╲
  ╱               ╱    ╲  ╱╲  ← 振荡！
 ╱               ╱      ╲╱
```

### 4.2 条件积分法（Conditional Integration / Clamping）

**策略**：当输出饱和时，冻结积分器更新。

```
IF (output > max_limit AND error > 0):  # 输出在正极限且误差仍为正
    integral = integral (不更新)
ELSE IF (output < min_limit AND error < 0):  # 输出在负极限且误差仍为负
    integral = integral (不更新)
ELSE:
    integral += Ki * Ts * error  (正常积分)
END IF
```

**C实现**：

```c
/**
 * PI控制器 — 条件积分法 Anti-Windup
 * 
 * 核心思想: 只有当控制器输出在"正确方向"时才积分
 */
float PI_Clamping_Step(float error, float Kp, float Ki, float Ts,
                       float *integral, float out_min, float out_max) 
{
    /* 比例项 */
    float P_term = Kp * error;
    
    /* 先计算未限幅的输出 */
    float output_unclamped = P_term + *integral;
    
    /* 条件积分: 只有不饱和或饱和方向与误差同向才积分 */
    bool do_integrate = true;
    
    if (output_unclamped > out_max && error > 0.0f) {
        do_integrate = false;  /* 正饱和, 误差仍为正: 停止积分 */
    }
    if (output_unclamped < out_min && error < 0.0f) {
        do_integrate = false;  /* 负饱和, 误差仍为负: 停止积分 */
    }
    
    if (do_integrate) {
        *integral += Ki * Ts * error;
    }
    
    /* 硬限幅输出 */
    float output = output_unclamped;
    if (output > out_max) output = out_max;
    if (output < out_min) output = out_min;
    
    return output;
}
```

### 4.3 反计算法（Back-Calculation）

**策略**：当输出饱和时，用饱和量"反算"纠正积分器。

```
output_unclamped = P_term + integral
output_clamped = clamp(output_unclamped, min, max)

saturation_error = output_clamped - output_unclamped

integral += Ki * Ts * error + Kb * saturation_error

其中:
  Kb = 1 / Tt  (反计算增益)
  Tt = sqrt(Ti * Td)  (跟踪时间常数, 通常取 Tt ≈ Ti/2)
```

**跟踪时间常数的选择**：
- `Tt = Ti` — 慢退出饱和（保守）
- `Tt = Ti/2` — 中速退出（**推荐**）
- `Tt = Ti/5` — 快退出饱和（激进，可能振荡）

**C实现**：

```c
/**
 * PI控制器 — 反计算法 Anti-Windup
 * 
 * 核心思想: 饱和量反馈到积分器，主动"拉回"积分值
 */
typedef struct {
    float Kp;
    float Ki;
    float Kb;       /* 反计算增益 = 1/Tt */
    float integral;
    float out_min;
    float out_max;
} PI_BackCalc_t;

void PI_BC_Init(PI_BackCalc_t *pi, float Kp, float Ki, float Tt,
                float out_min, float out_max, float Ts)
{
    pi->Kp = Kp;
    pi->Ki = Ki;
    pi->Kb = 1.0f / Tt;    /* 推荐 Tt = (Kp/Ki) / 2 = Kp/(2*Ki) */
    pi->integral = 0.0f;
    pi->out_min = out_min;
    pi->out_max = out_max;
}

float PI_BC_Step(PI_BackCalc_t *pi, float error, float Ts)
{
    /* 比例项 */
    float P_term = pi->Kp * error;
    
    /* 未限幅输出 */
    float output_unclamped = P_term + pi->integral;
    
    /* 硬限幅 */
    float output = output_unclamped;
    if (output > pi->out_max) output = pi->out_max;
    if (output < pi->out_min) output = pi->out_min;
    
    /* 反计算: 饱和量回馈到积分器 */
    float sat_error = output - output_unclamped;
    
    /* 积分更新 (含反计算项) */
    pi->integral += Ts * (pi->Ki * error + pi->Kb * sat_error);
    
    /* 附加积分限幅 (安全保护) */
    float integral_limit = pi->out_max * 1.2f;
    if (pi->integral >  integral_limit) pi->integral =  integral_limit;
    if (pi->integral < -integral_limit) pi->integral = -integral_limit;
    
    return output;
}
```

### 4.4 Clamping vs Back-Calculation 对比实验

```python
def compare_antiwindup_methods():
    """
    对比 Clamping 和 Back-Calculation 两种Anti-Windup方法
    
    测试场景: 速度环大幅阶跃 → 电流饱和 → 观察退出饱和行为
    """
    import numpy as np
    import matplotlib.pyplot as plt
    
    # 电机参数
    J = 5e-5
    Kt = 0.252
    Ts = 1.0/10000
    I_max = 10.0  # 电流限幅 [A]
    
    # PI参数 (有意设高增益导致饱和)
    Kp = 0.5    # A/(rad/s)
    Ki = 100.0  # A/(rad/s)/s
    Ti = Kp / Ki
    
    # 仿真
    sim_time = 0.3
    N = int(sim_time / Ts)
    t = np.arange(N) * Ts
    
    # 速度阶跃: 0 → 100 rad/s
    omega_ref = np.where(t > 0.05, 100.0, 0.0)
    
    # 模拟电流环 (简化为一阶滞后)
    tau_cc = 1.0 / 1000.0  # 电流环时间常数 ~1ms
    Iq_actual = 0.0
    
    def simulate_aw(aw_type):
        """运行一种 Anti-Windup 方法的仿真"""
        integral = 0.0
        omega = 0.0
        omega_history = np.zeros(N)
        iq_history = np.zeros(N)
        integral_history = np.zeros(N)
        
        for k in range(N):
            error = omega_ref[k] - omega
            
            # PI计算
            P_term = Kp * error
            output_unclamped = P_term + integral
            
            # Anti-Windup
            if aw_type == "clamping":
                do_integrate = not (
                    (output_unclamped > I_max and error > 0) or
                    (output_unclamped < -I_max and error < 0)
                )
                if do_integrate:
                    integral += Ki * Ts * error
            elif aw_type == "backcalc":
                Tt = Ti / 2.0  # 推荐值
                Kb = 1.0 / Tt
                Iq_cmd_unclamped = output_unclamped
                Iq_cmd = np.clip(Iq_cmd_unclamped, -I_max, I_max)
                sat_error = Iq_cmd - Iq_cmd_unclamped
                integral += Ts * (Ki * error + Kb * sat_error)
            elif aw_type == "decay":
                # ODrive方式: 饱和时衰减积分器
                Iq_cmd = np.clip(output_unclamped, -I_max, I_max)
                if abs(output_unclamped) > I_max:
                    integral *= 0.99
                else:
                    integral += Ki * Ts * error
            
            Iq_cmd = np.clip(output_unclamped, -I_max, I_max)
            
            # 电流环滞后 + 机械模型
            Iq_actual += Ts / tau_cc * (Iq_cmd - Iq_actual)
            torque = Kt * Iq_actual
            omega += Ts * torque / J
            
            omega_history[k] = omega
            iq_history[k] = Iq_actual
            integral_history[k] = integral
        
        return omega_history, iq_history, integral_history
    
    # 运行三种方法
    omega_clamp, iq_clamp, int_clamp = simulate_aw("clamping")
    omega_bc, iq_bc, int_bc = simulate_aw("backcalc")
    omega_decay, iq_decay, int_decay = simulate_aw("decay")
    
    # 计算性能指标
    def compute_metrics(omega, omega_ref, t):
        steady = np.mean(omega[-500:])
        overshoot = max(0, (np.max(omega) - omega_ref[-1]) / omega_ref[-1] * 100)
        # 找5%恢复时间
        settled = np.where(np.abs(omega - omega_ref[-1]) < 0.05 * omega_ref[-1])[0]
        settling_time = t[settled[0]] * 1000 if len(settled) > 0 else np.inf
        return {
            'overshoot': overshoot,
            'steady_error': abs(steady - omega_ref[-1]),
            'settling_time_ms': settling_time
        }
    
    results = {
        "Clamping": compute_metrics(omega_clamp, omega_ref, t),
        "Back-Calculation": compute_metrics(omega_bc, omega_ref, t),
        "Decay (ODrive)": compute_metrics(omega_decay, omega_ref, t),
    }
    
    for name, metrics in results.items():
        print(f"{name:20s}: 超调={metrics['overshoot']:.1f}%, "
              f"稳态误差={metrics['steady_error']:.3f}, "
              f"恢复时间={metrics['settling_time_ms']:.1f}ms")
    
    return {
        't': t, 'omega_ref': omega_ref,
        'omega_clamp': omega_clamp, 'iq_clamp': iq_clamp,
        'omega_bc': omega_bc, 'iq_bc': iq_bc,
        'omega_decay': omega_decay, 'iq_decay': iq_decay
    }
```

### 4.5 ODrive的实现分析

ODrive的`Controller::update()`中使用的是**衰减法**（decay-based anti-windup）：

```cpp
// ODrive controller.cpp:407-419
if (config_.control_mode < CONTROL_MODE_VELOCITY_CONTROL) {
    // reset integral if not in use
    vel_integrator_torque_ = 0.0f;
} else {
    if (limited) {
        // TODO make decayfactor configurable
        vel_integrator_torque_ *= 0.99f;  // ← 饱和时衰减积分器
    } else {
        vel_integrator_torque_ += ((vel_integrator_gain * gain_scheduling_multiplier) 
                                    * current_meas_period) * v_err;
    }
}
```

衰减法的特点：
- **优点**：实现简单，只需一个乘法
- **缺点**：退出饱和较慢（0.99的衰减率意味着需要~460步 = 46ms才能衰减到1%）
- **适用场景**：积分增益较小的速度环（ODrive的设计目标）

| 方法 | 实现复杂度 | 退出饱和速度 | 对积分增益敏感度 | 推荐场景 |
|------|-----------|-------------|---------------|---------|
| Clamping | 低 | 快 | 无 | **通用推荐** |
| Back-Calculation | 中 | 可调（Tt参数） | 低 | 高动态性能 |
| 衰减法 (ODrive) | 最低 | 慢 | 中 | 简单/低资源 |

---

## 5. 第四部分：低通滤波器设计与DSP实现

### 5.1 速度环中的噪声源分析

速度环面临的噪声类型：

```
噪声来源                       频段          对速度环的影响
─────────────────────────────────────────────────────────────
编码器量化噪声                 高频 (>fs/10)  直接耦合到速度估算
电流采样噪声                   中高频         通过转矩波动间接影响
PWM开关噪声                   f_pwm ± 边带   aliasing进入速度信号
机械振动/齿槽转矩              低频 (<50Hz)   力矩纹波
负载突变                       宽带           阶跃扰动
```

**速度信号的信噪比估算**：

```python
# 编码器量化噪声在速度信号中的表现
CPR = 4096
Ts = 100e-6  # 100μs

# 量化步长
delta = 2 * np.pi / CPR

# 速度输出噪声的有效值 (直接微分，无滤波)
# 每个采样周期的量化噪声独立
# VAR(ω_noise) = VAR(Δθ/Ts) = (2×VAR(n))/Ts² = (2×Δ²/12)/Ts²
var_omega_noise = 2 * (delta**2 / 12) / (Ts**2)
sigma_omega = np.sqrt(var_omega_noise)

print(f"未滤波速度噪声: σ = {sigma_omega:.1f} rad/s = {sigma_omega*60/(2*np.pi):.1f} RPM")

# 对于100 rad/s的额定速度，SNR仅为:
SNR_dB = 20 * np.log10(100 / sigma_omega)
print(f"SNR = {SNR_dB:.1f} dB")
# 输出: SNR ≈ 24 dB — 需要显著改善!
```

### 5.2 一阶IIR低通滤波器

**连续域传递函数**：

```
H(s) = ωc / (s + ωc) = 1 / (1 + s/ωc)

其中 ωc = 2π·fc 为截止频率 [rad/s]
```

**后向欧拉离散化**：

```
s ≈ (1 - z⁻¹) / Ts

H(z) = ωc·Ts / (1 + ωc·Ts - z⁻¹)

输出方程 (差分方程):
  y[k] = α·x[k] + (1-α)·y[k-1]

其中:
  α = Ts / (Ts + 1/ωc) = ωc·Ts / (1 + ωc·Ts)
```

**C语言实现**：

```c
/**
 * 一阶IIR低通滤波器
 * 
 * 参考: ODrive foc.cpp 中的 I_measured_report_filter_k_
 * 
 * 差分方程: y[k] = y[k-1] + α·(x[k] - y[k-1])
 * 该形式只需一次乘法和一次加法, 极其高效
 */
typedef struct {
    float alpha;    /* 滤波系数 [0~1], 1=无滤波, 0=全滤波 */
    float y_prev;   /* 上一时刻输出 */
} LPF1_t;

/**
 * @brief 初始化一阶低通滤波器
 * @param lpf    滤波器对象
 * @param fc     截止频率 [Hz]
 * @param fs     采样频率 [Hz]
 */
void LPF1_Init(LPF1_t *lpf, float fc, float fs) {
    float omega_c = 6.28318530717958647692f * fc;  /* 2π·fc */
    float Ts = 1.0f / fs;
    
    /* 后向欧拉离散化 */
    lpf->alpha = omega_c * Ts / (1.0f + omega_c * Ts);
    lpf->y_prev = 0.0f;
}

/**
 * @brief 更新滤波器
 * @return 滤波后的输出
 */
float LPF1_Update(LPF1_t *lpf, float x) {
    lpf->y_prev += lpf->alpha * (x - lpf->y_prev);
    return lpf->y_prev;
}

/**
 * @brief 动态调整截止频率
 */
void LPF1_SetCutoff(LPF1_t *lpf, float fc, float fs) {
    float omega_c = 6.28318530717958647692f * fc;
    float Ts = 1.0f / fs;
    lpf->alpha = omega_c * Ts / (1.0f + omega_c * Ts);
}

/**
 * @brief 重置滤波器状态
 */
void LPF1_Reset(LPF1_t *lpf) {
    lpf->y_prev = 0.0f;
}
```

**α值与截止频率/采样率的关系**：

| fc/fs 比值 | α值 | 衰减@10×fc | 相位延迟@fc | 适用场景 |
|-----------|-----|-----------|-----------|---------|
| 0.5 | 0.76 | -20dB | -45° | 不推荐（混叠） |
| 0.1 | 0.39 | -22dB | -45° | 粗滤波 |
| 0.05 | 0.24 | -21dB | -45° | 通用滤波 |
| 0.01 | 0.059 | -20dB | -45° | 强滤波 |
| 0.001 | 0.0063 | -20dB | -45° | 极强滤波（大延迟） |

### 5.3 二阶Butterworth滤波器

Butterworth滤波器在通带内最平坦，适合速度信号的平滑。

**连续域传递函数**（二阶）：

```
H(s) = ωc² / (s² + √2·ωc·s + ωc²)
```

**双线性变换（Tustin法）离散化**：

```python
def design_butterworth_lpf2(fc, fs):
    """
    二阶Butterworth低通滤波器设计
    
    Args:
        fc: 截止频率 [Hz]
        fs: 采样频率 [Hz]
    
    Returns:
        (b0, b1, b2, a1, a2) — 滤波器系数
    
    差分方程: y[k] = b0·x[k] + b1·x[k-1] + b2·x[k-2]
                      - a1·y[k-1] - a2·y[k-2]
    """
    import numpy as np
    
    # 预畸变
    omega_c = 2.0 * np.pi * fc
    Ts = 1.0 / fs
    omega_c_prewarped = 2.0 / Ts * np.tan(omega_c * Ts / 2.0)
    
    # 模拟域系数 (归一化)
    K = omega_c_prewarped ** 2
    den_s = [1.0, np.sqrt(2) * omega_c_prewarped, omega_c_prewarped ** 2]
    
    # 双线性变换
    # s = 2/Ts * (1-z^-1)/(1+z^-1)
    a = 2.0 / Ts
    
    # 离散化后的系数
    b0 = K / (den_s[0]*a**2 + den_s[1]*a + den_s[2])
    b1 = 2.0 * b0
    b2 = b0
    
    a1 = (2.0*den_s[0]*a**2 - 2.0*den_s[2]) / (den_s[0]*a**2 + den_s[1]*a + den_s[2])
    a2 = (den_s[0]*a**2 - den_s[1]*a + den_s[2]) / (den_s[0]*a**2 + den_s[1]*a + den_s[2])
    
    return b0, b1, b2, a1, a2
```

**C语言实现**：

```c
/**
 * 二阶IIR Butterworth低通滤波器 (Direct Form I)
 */
typedef struct {
    float b0, b1, b2;   /* 前馈系数 */
    float a1, a2;       /* 反馈系数 (a0隐含为1) */
    float x1, x2;       /* 输入延迟 */
    float y1, y2;       /* 输出延迟 */
} LPF2_Butterworth_t;

/**
 * @brief 初始化二阶Butterworth滤波器
 * @param bw2  滤波器对象
 * @param fc   截止频率 [Hz]
 * @param fs   采样频率 [Hz]
 * 
 * 设计约束: fc < fs/4 (Nyquist/2 留余量)
 */
void LPF2_BW_Init(LPF2_Butterworth_t *bw2, float fc, float fs) {
    float Ts = 1.0f / fs;
    float omega_c = 6.28318530717958647692f * fc;
    
    /* 预畸变: 补偿双线性变换的频率失真 */
    float omega_c_warped = 2.0f / Ts * tanf(omega_c * Ts * 0.5f);
    
    /* 模拟域系数 */
    float K = omega_c_warped * omega_c_warped;
    float sqrt2 = 1.41421356237309504880f;
    
    float a = 2.0f / Ts;
    float den = a*a + sqrt2*omega_c_warped*a + omega_c_warped*omega_c_warped;
    
    bw2->b0 = K / den;
    bw2->b1 = 2.0f * bw2->b0;
    bw2->b2 = bw2->b0;
    
    bw2->a1 = (2.0f*a*a - 2.0f*K) / den;
    bw2->a2 = (a*a - sqrt2*omega_c_warped*a + K) / den;
    
    bw2->x1 = bw2->x2 = 0.0f;
    bw2->y1 = bw2->y2 = 0.0f;
}

float LPF2_BW_Update(LPF2_Butterworth_t *bw2, float x) {
    /* Direct Form I 实现 */
    float y = bw2->b0 * x + bw2->b1 * bw2->x1 + bw2->b2 * bw2->x2
            - bw2->a1 * bw2->y1 - bw2->a2 * bw2->y2;
    
    /* 更新延迟线 */
    bw2->x2 = bw2->x1;
    bw2->x1 = x;
    bw2->y2 = bw2->y1;
    bw2->y1 = y;
    
    return y;
}

void LPF2_BW_Reset(LPF2_Butterworth_t *bw2) {
    bw2->x1 = bw2->x2 = 0.0f;
    bw2->y1 = bw2->y2 = 0.0f;
}
```

### 5.4 双线性变换法（Tustin法）设计流程

双线性变换是最常用的从连续域到离散域的映射方法：

```
s → (2/Ts) × (1 - z⁻¹) / (1 + z⁻¹)

该映射的特点:
  1. 将s平面左半面映射到z平面单位圆内 (保持稳定性)
  2. 频率轴发生非线性失真 (高频压缩)
  3. 需要预畸变补偿: ω_analog = (2/Ts)·tan(ω_digital·Ts/2)
```

**通用设计流程**：

```python
def bilinear_transform(num_s, den_s, Ts):
    """
    通用双线性变换
    
    将连续域传递函数 H(s) = num_s(s)/den_s(s) 离散化为 H(z)
    
    Args:
        num_s: 分子多项式系数(降幂) [b_m, b_{m-1}, ..., b_0]
        den_s: 分母多项式系数(降幂) [a_n, a_{n-1}, ..., a_0]
        Ts: 采样周期 [s]
    """
    import numpy as np
    from scipy import signal
    
    # 使用 scipy 的 bilinear 函数
    # (实际项目中可以自己实现避免依赖scipy)
    b, a = signal.bilinear(num_s, den_s, fs=1/Ts)
    return b, a

# 示例: 设计 50Hz 截止频率的二阶Butterworth
# fs=10kHz, fc=50Hz

# 模拟域
import scipy.signal as signal
b_s, a_s = signal.butter(2, 2*np.pi*50, analog=True)

# 离散化
b_z, a_z = signal.bilinear(b_s, a_s, fs=10000)

print(f"离散化系数:")
print(f"  b = {b_z}")
print(f"  a = {a_z}")
# b = [0.00023921, 0.00047843, 0.00023921]
# a = [1.        , -1.93106917, 0.93202602]
```

### 5.5 移动平均滤波器

移动平均是最简单的FIR滤波器，对高频噪声有良好的平滑效果。

**N点移动平均**：

```
y[k] = (1/N) × Σ_{i=0}^{N-1} x[k-i]

频率响应: H(f) = sin(π·f·N·Ts) / (N·sin(π·f·Ts))
```

**C语言实现（循环缓冲区优化）**：

```c
/**
 * 移动平均滤波器 — 使用循环缓冲区实现O(1)更新
 */
typedef struct {
    float *buffer;      /* 环形缓冲区 */
    int size;           /* 窗口大小 */
    int index;          /* 当前写入位置 */
    float sum;          /* 当前累加和 (避免每次重算) */
    bool filled;        /* 缓冲区是否已满 */
} MovingAverage_t;

/**
 * @brief 初始化移动平均滤波器
 * @param ma   滤波器对象
 * @param size 窗口大小
 * @param buf  预分配的缓冲区 (大小=size)
 * 
 * 内存: 需要 size * sizeof(float) 字节
 * 计算: 每次更新 O(1)
 */
void MA_Init(MovingAverage_t *ma, int size, float *buf) {
    ma->buffer = buf;
    ma->size = size;
    ma->index = 0;
    ma->sum = 0.0f;
    ma->filled = false;
    memset(buf, 0, size * sizeof(float));
}

float MA_Update(MovingAverage_t *ma, float x) {
    /* 减去最旧值 */
    ma->sum -= ma->buffer[ma->index];
    
    /* 写入新值 */
    ma->buffer[ma->index] = x;
    ma->sum += x;
    
    /* 更新指针 */
    ma->index++;
    if (ma->index >= ma->size) {
        ma->index = 0;
        ma->filled = true;
    }
    
    /* 返回平均值 */
    int count = ma->filled ? ma->size : ma->index;
    return (count > 0) ? (ma->sum / (float)count) : 0.0f;
}
```

### 5.6 三种滤波器对比

```python
def compare_filters():
    """
    对比一阶IIR、二阶Butterworth、移动平均滤波器
    
    评估指标:
    1. 噪声衰减
    2. 相位延迟
    3. 计算量
    """
    import numpy as np
    from scipy import signal as sp_sig
    
    fs = 10000  # 采样频率
    fc = 100    # 截止频率 [Hz]
    N_ma = int(fs / fc / 3)  # 移动平均窗口 (匹配截止频率)
    
    # 设计三种滤波器
    # 一阶IIR
    alpha = 2*np.pi*fc / fs / (1 + 2*np.pi*fc/fs)
    b_iir1 = [alpha]
    a_iir1 = [1, -(1-alpha)]
    
    # 二阶Butterworth
    b_bw2, a_bw2 = sp_sig.butter(2, fc, fs=fs)
    
    # N点移动平均
    b_ma = np.ones(N_ma) / N_ma
    a_ma = [1]
    
    # 频率响应
    freqs = np.logspace(0, np.log10(fs/2), 1000)
    
    def calc_response(b, a, freqs, fs):
        w, h = sp_sig.freqz(b, a, worN=freqs, fs=fs)
        return np.abs(h), np.angle(h, deg=True)
    
    mag1, phase1 = calc_response(b_iir1, a_iir1, freqs, fs)
    mag2, phase2 = calc_response(b_bw2, a_bw2, freqs, fs)
    mag3, phase3 = calc_response(b_ma, a_ma, freqs, fs)
    
    # 汇总结果
    results = {
        "一阶IIR": {
            "截止衰减": f"{-20*np.log10(mag1[np.argmin(np.abs(freqs-fc))]):.1f}dB",
            "dc相位": f"{phase1[0]:.1f}°",
            "乘法/次": 1,
            "加法/次": 1,
            "内存": 4,  # bytes
        },
        "二阶BW": {
            "截止衰减": f"{-20*np.log10(mag2[np.argmin(np.abs(freqs-fc))]):.1f}dB",
            "dc相位": f"{phase2[0]:.1f}°",
            "乘法/次": 5,
            "加法/次": 4,
            "内存": 16,
        },
        f"MA-{N_ma}点": {
            "截止衰减": f"{-20*np.log10(mag3[np.argmin(np.abs(freqs-fc))]):.1f}dB",
            "dc相位": f"{phase3[0]:.1f}°",
            "乘法/次": 0,  # 增量更新
            "加法/次": 2,
            "内存": N_ma * 4,
        },
    }
    
    return results
```

| 滤波器类型 | 滚降率 | 群延迟 | 计算量 | 内存 | 推荐场景 |
|-----------|-------|--------|--------|------|---------|
| 一阶IIR | -20dB/dec | 小 | 1M+1A | 4B | 速度环反馈(默认) |
| 二阶Butterworth | -40dB/dec | 中 | 5M+4A | 16B | 高噪声环境 |
| 移动平均(N=33) | sinc特性 | 16.5Ts | 0M+2A | 132B | 周期信号平滑 |

---

## 6. 第五部分：速度观测器（Luenberger Observer）

### 6.1 为什么需要速度观测器

低通滤波器是在"测量"层面降低噪声，而观测器则是在"模型"层面——利用系统的已知动力学来估计速度。

**滤波器 vs 观测器的根本区别**：

```
滤波器:  y_filtered = Filter(y_measured)
         仅利用测量信号的时间统计特性

观测器:  x̂'(t) = A·x̂(t) + B·u(t) + L·(y - C·x̂)
         利用系统模型 + 测量校正
```

观测器的优势：
1. **利用转矩输入**：知道控制器施加了多少转矩，可以预测速度变化
2. **低频段无延迟**：模型预测不受测量延迟影响
3. **噪声抑制更强**：传感器噪声被L矩阵衰减

### 6.2 机械模型状态空间描述

电机的机械动力学（忽略B）：

```
状态方程:
  dθm/dt = ωm
  dωm/dt = (Te - TL) / J = (Kt·Iq - TL) / J

其中 Te = Kt·Iq 为电磁转矩（已知输入）

测量方程:
  y = θm  (只测量位置)

状态空间表示:
  x = [θm, ωm]^T
  u = Iq            (已知输入)
  
  d/dt [θm] = [0  1] [θm] + [0    ] [Iq] + [ 0  ] TL
       [ωm]   [0  0] [ωm]   [Kt/J ]       [-1/J]

  y = [1  0] [θm] + 0·Iq
             [ωm]
```

**可观性检查**：

```
可观性矩阵 O = [C; C·A] = [1 0; 0 1], rank(O)=2 → 系统完全可观 ✓
```

### 6.3 简化Luenberger观测器设计

Luenberger观测器的标准形式：

```
x̂'(t) = A·x̂(t) + B·u(t) + L·(y - C·x̂)

其中 L = [l1, l2]^T 是观测器增益矩阵
```

**极点配置设计**：

```
观测器特征方程:
  det(sI - (A - LC)) = s² + l1·s + l2 = 0

设定期望观测器极点: s = -ω_obs (重极点, 或 ω_obs·(-1 ± j))

对于重极点配置:
  l1 = 2·ω_obs
  l2 = ω_obs²
```

**观测器带宽选择**：

```
ω_obs = (2~5) × ω_speed_loop

选择依据:
- ω_obs 太小 → 观测器收敛慢
- ω_obs 太大 → 传感器噪声放大
- 一般取 ω_obs = 3 × ω_speed_bandwidth
```

**Python实现**：

```python
class LuenbergerObserver:
    """
    简化Luenberger速度观测器
    
    状态: [θ̂, ω̂]
    输入: Iq (q轴电流给定)
    测量: θ (编码器位置)
    """
    
    def __init__(self, J, Kt, omega_obs, Ts):
        """
        Args:
            J: 转动惯量 [kg·m²]
            Kt: 转矩常数 [Nm/A]
            omega_obs: 观测器带宽 [rad/s]
            Ts: 离散化步长 [s]
        """
        self.J = J
        self.Kt = Kt
        self.Ts = Ts
        
        # 连续域观测器增益 (重极点配置)
        l1 = 2.0 * omega_obs
        l2 = omega_obs * omega_obs
        
        # 离散化 (前向欧拉, 足够小Ts下精度可接受)
        self.theta_hat = 0.0
        self.omega_hat = 0.0
        
        # 离散观测器系数
        self.A11 = 1.0
        self.A12 = Ts
        self.A21 = 0.0
        self.A22 = 1.0
        
        self.B1 = 0.0
        self.B2 = Ts * Kt / J
        
        self.L1 = Ts * l1
        self.L2 = Ts * l2
        
        # 负载转矩估计 (简化)
        self.TL_hat = 0.0
        self.TL_alpha = 0.001  # TL更新速率
    
    def update(self, theta_meas, Iq_ref):
        """
        单步更新观测器
        
        Args:
            theta_meas: 位置测量值 [rad]
            Iq_ref: q轴电流给定 [A]
        
        Returns:
            omega_hat: 估计速度 [rad/s]
        """
        # 预测步 (模型前向)
        theta_pred = (self.A11 * self.theta_hat + 
                      self.A12 * self.omega_hat +
                      self.B1 * Iq_ref)
        
        omega_pred = (self.A21 * self.theta_hat +
                      self.A22 * self.omega_hat +
                      self.B2 * Iq_ref)
        
        # 测量残差
        residual = theta_meas - theta_pred
        
        # 校正步 (Luenberger注入)
        self.theta_hat = theta_pred + self.L1 * residual
        self.omega_hat = omega_pred + self.L2 * residual
        
        # 负载转矩估计 (辅助)
        self.TL_hat += self.TL_alpha * (-residual - self.TL_hat * 0.01)
        
        return self.omega_hat
    
    def get_state(self):
        """返回观测器状态"""
        return self.theta_hat, self.omega_hat, self.TL_hat
```

### 6.4 离散化实现

**精确离散化**（零阶保持，ZOH）：

```python
def discretize_luenberger_observer(A, B, C, L, Ts):
    """
    ZOH精确离散化 Luenberger观测器
    
    连续系统: x̂' = A·x̂ + B·u + L(y - C·x̂)
    
    ZOH离散化:
      Φ = e^(A·Ts)                           (状态转移矩阵)
      Γ = ∫₀^Ts e^(A·τ)·dτ · B              (输入矩阵)
      x̂[k+1] = Φ·x̂[k] + Γ·u[k] + Ld·(y[k] - C·x̂[k])
    """
    from scipy.linalg import expm
    
    n = A.shape[0]
    
    # 状态转移矩阵
    Phi = expm(A * Ts)
    
    # 输入矩阵 (通过增广矩阵计算)
    M = np.zeros((n+1, n+1))
    M[:n, :n] = A
    M[:n, n] = B.flatten()
    M_exp = expm(M * Ts)
    Gamma = M_exp[:n, n].reshape(-1, 1)
    
    # 离散观测器增益 (保持连续域设计, 前向欧拉近似)
    Ld = Ts * L
    
    return Phi, Gamma, Ld
```

**C语言实现**（前向欧拉离散化，适合小Ts）：

```c
/**
 * 简化Luenberger速度观测器 (C实现)
 * 
 * 参考: ODrive encoder.cpp 中的PLL实现思想
 */
typedef struct {
    /* 模型参数 */
    float J;            /* 转动惯量 [kg·m²] */
    float Kt;           /* 转矩常数 [Nm/A] */
    float Ts;           /* 离散化步长 [s] */
    
    /* 状态估计 */
    float theta_hat;    /* 估计位置 [rad] */
    float omega_hat;    /* 估计速度 [rad/s] */
    
    /* 离散观测器增益 */
    float L1;           /* 位置校正增益 */
    float L2;           /* 速度校正增益 */
    
    /* 模型预测系数 */
    float B_coeff;      /* Ts * Kt / J */
} LuenbergerObs_t;

/**
 * @brief 初始化Luenberger速度观测器
 * @param obs       观测器对象
 * @param J         转动惯量 [kg·m²]
 * @param Kt        转矩常数 [Nm/A]
 * @param Ts        控制周期 [s]
 * @param omega_obs 观测器带宽 [rad/s] (推荐 3~5×速度环带宽)
 */
void LuenbergerObs_Init(LuenbergerObs_t *obs,
                        float J, float Kt, float Ts, float omega_obs)
{
    obs->J = J;
    obs->Kt = Kt;
    obs->Ts = Ts;
    
    /* 重极点配置: l1=2*ω_obs, l2=ω_obs² */
    float l1 = 2.0f * omega_obs;
    float l2 = omega_obs * omega_obs;
    
    /* 前向欧拉离散化 */
    obs->L1 = Ts * l1;
    obs->L2 = Ts * l2;
    
    obs->B_coeff = Ts * Kt / J;
    
    obs->theta_hat = 0.0f;
    obs->omega_hat = 0.0f;
}

/**
 * @brief 单步更新观测器
 * @param obs         观测器对象
 * @param theta_meas  位置测量值 [rad] (机械角度)
 * @param Iq_ref      q轴电流给定 [A]
 * @return            估计速度 [rad/s]
 */
float LuenbergerObs_Update(LuenbergerObs_t *obs,
                           float theta_meas, float Iq_ref)
{
    /* ---- 预测步 (纯模型前向) ---- */
    float theta_pred = obs->theta_hat + obs->Ts * obs->omega_hat;
    float omega_pred = obs->omega_hat + obs->B_coeff * Iq_ref;
    
    /* ---- 校正步 (Luenberger注入) ---- */
    float residual = theta_meas - theta_pred;
    
    obs->theta_hat = theta_pred + obs->L1 * residual;
    obs->omega_hat = omega_pred + obs->L2 * residual;
    
    return obs->omega_hat;
}

/**
 * @brief 重置观测器状态
 */
void LuenbergerObs_Reset(LuenbergerObs_t *obs, float theta_init) {
    obs->theta_hat = theta_init;
    obs->omega_hat = 0.0f;
}
```

### 6.5 观测器与滤波器的频域对比

```python
def compare_observer_vs_filter():
    """
    频域对比: Luenberger观测器 vs 一阶低通滤波器
    
    关键差异:
    - 滤波器: 在测量路径上施加频率衰减
    - 观测器: 在模型预测+测量校正之间动态平衡
    """
    import numpy as np
    from scipy import signal as sp_sig
    
    fs = 10000
    Ts = 1.0 / fs
    fc = 100.0  # 滤波器截止频率 [Hz]
    omega_obs = 2.0 * np.pi * 300.0  # 观测器带宽 [rad/s]
    
    # 滤波器传递函数 (一阶IIR)
    alpha = 2*np.pi*fc*Ts / (1 + 2*np.pi*fc*Ts)
    b_filt = [alpha]
    a_filt = [1, -(1-alpha)]
    
    # 观测器传递函数 (简化为 ω_hat / θ_meas)
    # 观测器的有效传递函数可以表示为:
    # Ω̂(s)/Θ(s) = l2·s / (s² + l1·s + l2)
    #            = ω_obs²·s / (s² + 2ω_obs·s + ω_obs²)
    
    l1 = 2 * omega_obs
    l2 = omega_obs * omega_obs
    # 连续域观测器的速度估计传递函数
    num_obs = [l2, 0]  # l2 * s
    den_obs = [1, l1, l2]
    
    # 离散化
    b_obs, a_obs = sp_sig.bilinear(num_obs, den_obs, fs=fs)
    
    freqs = np.logspace(0, np.log10(fs/2), 1000)
    
    w_f, h_f = sp_sig.freqz(b_filt, a_filt, worN=freqs, fs=fs)
    w_o, h_o = sp_sig.freqz(b_obs, a_obs, worN=freqs, fs=fs)
    
    print("=" * 60)
    print("观测器 vs 滤波器 频域对比")
    print("=" * 60)
    print(f"  滤波器 -3dB频率: {fc} Hz")
    print(f"  观测器带宽: {omega_obs/(2*np.pi):.1f} Hz")
    print(f"  滤波器相位@100Hz: {np.angle(h_f[np.argmin(np.abs(freqs-100))], deg=True):.1f}°")
    print(f"  观测器相位@100Hz: {np.angle(h_o[np.argmin(np.abs(freqs-100))], deg=True):.1f}°")
    
    return freqs, h_f, h_o
```

**结论**：观测器在低频段提供零相位延迟（模型预测主导），在高频段自动退化为低通滤波器（测量校正主导）。这种频率自适应性是观测器相对于纯滤波器的根本优势。

---

## 7. 第六部分：纯C速度环实现

### 7.1 速度环结构体设计

```c
/**
 * speed_loop.h — 纯C实现的速度环控制器
 * 
 * 设计原则:
 * 1. 零硬件依赖: 不包含任何MCU寄存器操作
 * 2. 纯浮点运算: 所有变量使用float (32-bit)
 * 3. 无动态内存: 全部静态分配
 * 4. 可独立编译: gcc -O2 speed_loop.c -c
 * 5. 模块化: 可独立运行或与电流环级联
 */

#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

#include <stdbool.h>
#include <math.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * 速度环工作模式
 * ================================================================ */
typedef enum {
    SPEED_MODE_IDLE = 0,          /* 空闲 */
    SPEED_MODE_VELOCITY = 1,      /* 速度控制模式 */
    SPEED_MODE_TORQUE = 2,        /* 转矩模式 (速度环旁路) */
} SpeedLoopMode_t;

/* ================================================================
 * 速度估算方法选择
 * ================================================================ */
typedef enum {
    EST_METHOD_DIRECT_DIFF = 0,   /* 直接微分法 */
    EST_METHOD_MT = 1,            /* M/T混合法 */
    EST_METHOD_LUENBERGER = 2,    /* Luenberger观测器 */
} EstMethod_t;

/* ================================================================
 * Anti-Windup 方法选择
 * ================================================================ */
typedef enum {
    AW_METHOD_CLAMPING = 0,       /* 条件积分法 */
    AW_METHOD_BACKCALC = 1,       /* 反计算法 */
    AW_METHOD_DECAY = 2,          /* 衰减法 (ODrive方式) */
} AWMethod_t;

/* ================================================================
 * 电机机械参数结构体
 * ================================================================ */
typedef struct {
    float J;            /* 转动惯量 [kg·m²] */
    float B;            /* 粘滞摩擦系数 [Nm/(rad/s)] */
    float Kt;           /* 转矩常数 [Nm/A] = 1.5*pole_pairs*psi_f */
    float Ts;           /* 速度环控制周期 [s] */
    float I_max;        /* 最大电流限幅 [A] (q轴) */
} MotorMechanical_t;

/* ================================================================
 * 速度环状态结构体
 * ================================================================ */
typedef struct {
    /* 工作模式 */
    SpeedLoopMode_t mode;
    
    /* PI控制器参数 */
    float Kp;           /* 比例增益 [A/(rad/s)] */
    float Ki;           /* 积分增益 [A/(rad/s)/s] */
    float integral;     /* 积分器状态 [A] */
    
    /* Anti-Windup配置 */
    AWMethod_t aw_method;
    float Kb;           /* 反计算增益 [1/s] (仅BACKCALC使用) */
    float decay_factor; /* 衰减因子 (仅DECAY使用, 默认0.99) */
    
    /* 速度估算模块 */
    EstMethod_t est_method;
    float omega_prev;        /* 上一步速度估计 [rad/s] */
    float theta_prev;        /* 上一步位置 [rad] */
    uint32_t counts_prev;    /* 上一步脉冲数 */
    bool est_initialized;
    
    /* 滤波器 */
    float filter_alpha;      /* 一阶IIR滤波系数 */
    float omega_filtered;    /* 滤波后速度 [rad/s] */
    
    /* 观测器状态 (仅当est_method==LUENBERGER时使用) */
    float obs_theta_hat;     /* 观测器位置估计 */
    float obs_omega_hat;     /* 观测器速度估计 */
    float obs_L1;            /* 观测器位置增益 */
    float obs_L2;            /* 观测器速度增益 */
    
    /* 前馈 */
    float omega_ff;          /* 速度前馈 [rad/s] */
    float torque_ff;         /* 转矩前馈 [Nm] */
    bool enable_ff;
    
    /* 增益调度 */
    bool enable_gain_scheduling;
    float schedule_window;   /* 调度窗口 [rad/s] */
    
    /* 指向机械参数 */
    const MotorMechanical_t *mech;
    
    /* CPR和量化信息 */
    float cpr;
    float delta;             /* 量化步长 = 2*PI/CPR */
    
    /* 输出限幅 */
    float Iq_min;            /* 最小Iq输出 [A] */
    float Iq_max;            /* 最大Iq输出 [A] */
    
    /* 上一时刻输出 */
    float Iq_output_prev;
} SpeedLoop_t;

/* ================================================================
 * API 函数声明
 * ================================================================ */

void SpeedLoop_Init(SpeedLoop_t *sl, const MotorMechanical_t *mech,
                    uint32_t cpr);
void SpeedLoop_SetMode(SpeedLoop_t *sl, SpeedLoopMode_t mode);
void SpeedLoop_SetGains(SpeedLoop_t *sl, float Kp, float Ki);
void SpeedLoop_TuneByBandwidth(SpeedLoop_t *sl, float bandwidth, float zeta);
void SpeedLoop_SetEstMethod(SpeedLoop_t *sl, EstMethod_t method, 
                             float obs_bandwidth);
void SpeedLoop_SetAWMethod(SpeedLoop_t *sl, AWMethod_t method);
void SpeedLoop_SetFilter(SpeedLoop_t *sl, float cutoff_hz);
void SpeedLoop_SetFF(SpeedLoop_t *sl, bool enable);
void SpeedLoop_Reset(SpeedLoop_t *sl);

/**
 * @brief 速度环单步计算 (核心函数)
 * 
 * @param sl         速度环对象
 * @param omega_ref  速度给定 [rad/s] (机械角速度)
 * @param theta_meas 位置测量 [rad] (机械角度)
 * @param torque_ff  转矩前馈 [Nm] (可传入已知负载转矩)
 * @param[out] Iq_ref q轴电流给定 [A]
 * @return           执行状态
 */
bool SpeedLoop_Step(SpeedLoop_t *sl,
                    float omega_ref,
                    float theta_meas,
                    float torque_ff,
                    float *Iq_ref);

/* 辅助函数 */
float SpeedLoop_GetFilteredOmega(SpeedLoop_t *sl);
float SpeedLoop_GetObserverOmega(SpeedLoop_t *sl);
float SpeedLoop_GetIntegral(SpeedLoop_t *sl);

#ifdef __cplusplus
}
#endif

#endif /* SPEED_LOOP_H */
```

### 7.2 速度估算模块

```c
/**
 * speed_estimator.c — 速度估算模块实现
 */
#include "speed_loop.h"

/* smoothstep 辅助函数 */
static inline float smoothstep_f(float x) {
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 1.0f;
    return x * x * (3.0f - 2.0f * x);
}

/**
 * @brief 直接微分法速度估算
 * 
 * 参考: ODrive encoder.cpp 中的位置差分逻辑
 */
static float estimate_direct_diff(SpeedLoop_t *sl, float theta_meas) {
    if (!sl->est_initialized) {
        sl->theta_prev = theta_meas;
        sl->est_initialized = true;
        return 0.0f;
    }
    
    float delta_theta = theta_meas - sl->theta_prev;
    
    /* 处理角度跳变 */
    if (delta_theta > 3.14159265358979323846f) {
        delta_theta -= 6.28318530717958647692f;
    } else if (delta_theta < -3.14159265358979323846f) {
        delta_theta += 6.28318530717958647692f;
    }
    
    sl->theta_prev = theta_meas;
    return delta_theta / sl->mech->Ts;
}

/**
 * @brief M/T法速度估算
 */
static float estimate_mt(SpeedLoop_t *sl, float theta_meas) {
    const MotorMechanical_t *m = sl->mech;
    
    uint32_t current_counts = (uint32_t)(
        theta_meas / 6.28318530717958647692f * sl->cpr);
    
    if (!sl->est_initialized) {
        sl->counts_prev = current_counts;
        sl->theta_prev = theta_meas;
        sl->est_initialized = true;
        return 0.0f;
    }
    
    /* M法 */
    int32_t delta_counts = (int32_t)(current_counts - sl->counts_prev);
    int32_t half_cpr = (int32_t)(sl->cpr * 0.5f);
    if (delta_counts > half_cpr) delta_counts -= (int32_t)sl->cpr;
    else if (delta_counts < -half_cpr) delta_counts += (int32_t)sl->cpr;
    
    float omega_m = 6.28318530717958647692f * (float)delta_counts 
                    / (sl->cpr * m->Ts);
    
    /* T法 */
    float delta_theta = theta_meas - sl->theta_prev;
    if (delta_theta > 3.14159265358979323846f) 
        delta_theta -= 6.28318530717958647692f;
    else if (delta_theta < -3.14159265358979323846f) 
        delta_theta += 6.28318530717958647692f;
    float omega_t = delta_theta / m->Ts;
    
    /* 混合权重: 在 1 rps 处平滑切换 */
    float min_speed = 6.28318530717958647692f;  /* 1 rps */
    float abs_omega = fabsf(omega_m);
    float alpha;
    if (abs_omega < min_speed) {
        alpha = smoothstep_f(abs_omega / min_speed);
    } else {
        alpha = 1.0f;
    }
    
    sl->counts_prev = current_counts;
    sl->theta_prev = theta_meas;
    
    return alpha * omega_m + (1.0f - alpha) * omega_t;
}

/**
 * @brief Luenberger观测器速度估算
 */
static float estimate_luenberger(SpeedLoop_t *sl, float theta_meas, 
                                  float Iq_ref) {
    const MotorMechanical_t *m = sl->mech;
    
    if (!sl->est_initialized) {
        sl->obs_theta_hat = theta_meas;
        sl->obs_omega_hat = 0.0f;
        sl->theta_prev = theta_meas;
        sl->est_initialized = true;
        return 0.0f;
    }
    
    /* 预测步 */
    float theta_pred = sl->obs_theta_hat + m->Ts * sl->obs_omega_hat;
    float B_term = m->Ts * m->Kt / m->J;
    float omega_pred = sl->obs_omega_hat + B_term * Iq_ref;
    
    /* 校正步 */
    float residual = theta_meas - theta_pred;
    sl->obs_theta_hat = theta_pred + sl->obs_L1 * residual;
    sl->obs_omega_hat = omega_pred + sl->obs_L2 * residual;
    
    sl->theta_prev = theta_meas;
    return sl->obs_omega_hat;
}

/* ================================================================
 * 统一切换接口
 * ================================================================ */
float SpeedLoop_EstimateVelocity(SpeedLoop_t *sl, float theta_meas, 
                                  float Iq_ref) {
    float omega_raw;
    
    switch (sl->est_method) {
        case EST_METHOD_DIRECT_DIFF:
            omega_raw = estimate_direct_diff(sl, theta_meas);
            break;
        case EST_METHOD_MT:
            omega_raw = estimate_mt(sl, theta_meas);
            break;
        case EST_METHOD_LUENBERGER:
            omega_raw = estimate_luenberger(sl, theta_meas, Iq_ref);
            break;
        default:
            omega_raw = estimate_direct_diff(sl, theta_meas);
    }
    
    return omega_raw;
}
```

### 7.3 滤波器模块

```c
/**
 * 滤波器模块 — 一阶IIR + 二阶Butterworth
 */

void SpeedLoop_SetFilter(SpeedLoop_t *sl, float cutoff_hz) {
    float Ts = sl->mech->Ts;
    float omega_c = 6.28318530717958647692f * cutoff_hz;
    
    /* 后向欧拉离散化: alpha = ωc·Ts / (1 + ωc·Ts) */
    sl->filter_alpha = omega_c * Ts / (1.0f + omega_c * Ts);
    sl->omega_filtered = 0.0f;
}

static inline float apply_filter(SpeedLoop_t *sl, float omega_raw) {
    /* 一阶IIR: y[k] = y[k-1] + α·(x[k] - y[k-1]) */
    sl->omega_filtered += sl->filter_alpha * (omega_raw - sl->omega_filtered);
    return sl->omega_filtered;
}
```

### 7.4 PI控制器与Anti-Windup

```c
/**
 * PI控制器 — 支持三种Anti-Windup方法
 * 
 * 参考: ODrive controller.cpp:381-419 (速度控制部分)
 */

float SpeedLoop_PI_Step(SpeedLoop_t *sl, float omega_error) {
    const MotorMechanical_t *m = sl->mech;
    float Ts = m->Ts;
    
    /* 增益调度 */
    float gain_mult = 1.0f;
    if (sl->enable_gain_scheduling) {
        float abs_err = fabsf(omega_error);
        if (abs_err < sl->schedule_window) {
            gain_mult = abs_err / sl->schedule_window;
        }
    }
    
    float Kp_eff = sl->Kp * gain_mult;
    float Ki_eff = sl->Ki * gain_mult;
    
    /* P项 */
    float P_term = Kp_eff * omega_error;
    
    /* 未限幅输出 */
    float output_unclamped = P_term + sl->integral;
    
    /* 硬限幅 */
    float output = output_unclamped;
    bool saturated = false;
    if (output > sl->Iq_max) {
        output = sl->Iq_max;
        saturated = true;
    }
    if (output < sl->Iq_min) {
        output = sl->Iq_min;
        saturated = true;
    }
    
    /* Anti-Windup */
    switch (sl->aw_method) {
        case AW_METHOD_CLAMPING: {
            /*
             * 条件积分: 只有当不饱和或饱和方向与误差同向时才积分
             * 参考: 条件积分法 (Conditional Integration)
             */
            bool do_integrate = true;
            if (output_unclamped > sl->Iq_max && omega_error > 0.0f) 
                do_integrate = false;
            if (output_unclamped < sl->Iq_min && omega_error < 0.0f) 
                do_integrate = false;
            
            if (do_integrate) {
                sl->integral += Ki_eff * Ts * omega_error;
            }
        } break;
        
        case AW_METHOD_BACKCALC: {
            /*
             * 反计算法: 饱和量反算修正积分器
             * 参考: Back-Calculation Anti-Windup
             */
            float sat_error = output - output_unclamped;
            sl->integral += Ts * (Ki_eff * omega_error + sl->Kb * sat_error);
        } break;
        
        case AW_METHOD_DECAY: {
            /*
             * 衰减法: 饱和时衰减积分器
             * 参考: ODrive controller.cpp:413-414
             */
            if (saturated) {
                sl->integral *= sl->decay_factor;
            } else {
                sl->integral += Ki_eff * Ts * omega_error;
            }
        } break;
    }
    
    /* 积分器硬限幅 (安全保护) */
    float integral_max = sl->Iq_max * 1.2f;
    if (sl->integral >  integral_max) sl->integral =  integral_max;
    if (sl->integral < -integral_max) sl->integral = -integral_max;
    
    return output;
}
```

### 7.5 速度观测器实现

```c
/**
 * @brief 初始化Luenberger观测器
 * 
 * 参考: 第六部分的观测器设计
 */
void SpeedLoop_InitObserver(SpeedLoop_t *sl, float omega_obs) {
    float l1 = 2.0f * omega_obs;
    float l2 = omega_obs * omega_obs;
    
    /* 前向欧拉离散化 */
    sl->obs_L1 = sl->mech->Ts * l1;
    sl->obs_L2 = sl->mech->Ts * l2;
    
    sl->obs_theta_hat = 0.0f;
    sl->obs_omega_hat = 0.0f;
}

float SpeedLoop_GetObserverOmega(SpeedLoop_t *sl) {
    return sl->obs_omega_hat;
}
```

### 7.6 完整速度环Step函数

```c
/**
 * SpeedLoop_Step — 速度环单步计算 (核心函数)
 * 
 * 数据流:
 *   1. theta_meas → [速度估算] → omega_raw
 *   2. omega_raw → [低通滤波] → omega_filtered
 *   3. omega_ref - omega_filtered → [PI控制器 + AW] → Iq_cmd
 *   4. Iq_cmd → [限幅] → Iq_ref (输出)
 * 
 * 参考: ODrive controller.cpp:374-419
 */
bool SpeedLoop_Step(SpeedLoop_t *sl,
                    float omega_ref,
                    float theta_meas,
                    float torque_ff,
                    float *Iq_ref)
{
    const MotorMechanical_t *m = sl->mech;
    
    /* ---- 步骤1: 速度估算 ---- */
    float omega_raw = SpeedLoop_EstimateVelocity(
        sl, theta_meas, sl->Iq_output_prev);
    
    /* ---- 步骤2: 低通滤波 ---- */
    float omega_filtered = apply_filter(sl, omega_raw);
    
    /* ---- 步骤3: 速度误差 ---- */
    float omega_error = omega_ref - omega_filtered;
    
    /* ---- 步骤4: PI控制 ---- */
    float Iq_cmd;
    
    if (sl->mode == SPEED_MODE_VELOCITY) {
        Iq_cmd = SpeedLoop_PI_Step(sl, omega_error);
        
        /* 前馈 */
        if (sl->enable_ff) {
            /* 速度前馈: ω_ref × B (摩擦补偿) */
            Iq_cmd += (omega_ref * m->B) / m->Kt;
            /* 转矩前馈: T_load / Kt */
            Iq_cmd += torque_ff / m->Kt;
        }
    } else if (sl->mode == SPEED_MODE_TORQUE) {
        /* 转矩模式: 直接输出 */
        Iq_cmd = torque_ff / m->Kt;
    } else {
        /* IDLE: 零输出 */
        Iq_cmd = 0.0f;
    }
    
    /* ---- 步骤5: 输出限幅 ---- */
    if (Iq_cmd > sl->Iq_max) Iq_cmd = sl->Iq_max;
    if (Iq_cmd < sl->Iq_min) Iq_cmd = sl->Iq_min;
    
    *Iq_ref = Iq_cmd;
    sl->Iq_output_prev = Iq_cmd;
    sl->omega_prev = omega_filtered;
    
    return true;
}

/* ================================================================
 * 初始化函数
 * ================================================================ */

void SpeedLoop_Init(SpeedLoop_t *sl, const MotorMechanical_t *mech,
                    uint32_t cpr)
{
    memset(sl, 0, sizeof(SpeedLoop_t));
    sl->mech = mech;
    sl->cpr = (float)cpr;
    sl->delta = 6.28318530717958647692f / (float)cpr;
    
    sl->mode = SPEED_MODE_IDLE;
    sl->est_method = EST_METHOD_MT;
    sl->aw_method = AW_METHOD_CLAMPING;
    sl->decay_factor = 0.99f;
    
    /* 默认: 不滤波 (alpha=1.0) */
    sl->filter_alpha = 1.0f;
    
    /* 电流限幅 = I_max */
    sl->Iq_min = -mech->I_max;
    sl->Iq_max = mech->I_max;
    
    sl->enable_gain_scheduling = false;
    sl->schedule_window = 10.0f;  /* 10 rad/s 窗口 */
    
    sl->est_initialized = false;
}

void SpeedLoop_SetMode(SpeedLoop_t *sl, SpeedLoopMode_t mode) {
    sl->mode = mode;
    if (mode != SPEED_MODE_VELOCITY) {
        sl->integral = 0.0f;  /* 切换模式时重置积分器 */
    }
}

void SpeedLoop_SetGains(SpeedLoop_t *sl, float Kp, float Ki) {
    sl->Kp = Kp;
    sl->Ki = Ki;
    
    /* 反计算增益自动配置: Tt = Kp/(2*Ki), Kb = 1/Tt */
    if (Ki > 1e-9f) {
        sl->Kb = 2.0f * Ki / Kp;
    } else {
        sl->Kb = 100.0f;  /* 快速退出饱和 */
    }
}

/**
 * @brief 按带宽自动整定PI增益 (极点配置法)
 * 
 * 参考: 3.3节 极点配置法
 *   Kp = 2ζ·J·ω₀ / Kt
 *   Ki = J·ω₀² / Kt
 */
void SpeedLoop_TuneByBandwidth(SpeedLoop_t *sl, float bandwidth, float zeta) {
    const MotorMechanical_t *m = sl->mech;
    
    sl->Kp = 2.0f * zeta * m->J * bandwidth / m->Kt;
    sl->Ki = m->J * bandwidth * bandwidth / m->Kt;
    
    /* 更新反计算增益 */
    if (sl->Ki > 1e-9f) {
        sl->Kb = 2.0f * sl->Ki / sl->Kp;
    }
}

void SpeedLoop_SetEstMethod(SpeedLoop_t *sl, EstMethod_t method, 
                             float obs_bandwidth) {
    sl->est_method = method;
    sl->est_initialized = false;  /* 触发重新初始化 */
    
    if (method == EST_METHOD_LUENBERGER && obs_bandwidth > 0.0f) {
        SpeedLoop_InitObserver(sl, obs_bandwidth);
    }
}

void SpeedLoop_SetAWMethod(SpeedLoop_t *sl, AWMethod_t method) {
    sl->aw_method = method;
}

void SpeedLoop_SetFF(SpeedLoop_t *sl, bool enable) {
    sl->enable_ff = enable;
}

void SpeedLoop_Reset(SpeedLoop_t *sl) {
    sl->integral = 0.0f;
    sl->omega_filtered = 0.0f;
    sl->omega_prev = 0.0f;
    sl->est_initialized = false;
    sl->Iq_output_prev = 0.0f;
    sl->obs_theta_hat = 0.0f;
    sl->obs_omega_hat = 0.0f;
}

float SpeedLoop_GetFilteredOmega(SpeedLoop_t *sl) {
    return sl->omega_filtered;
}

float SpeedLoop_GetIntegral(SpeedLoop_t *sl) {
    return sl->integral;
}
```

### 7.7 速度环+电流环级联

```c
/**
 * 级联控制 — 速度环外层，电流环内层
 * 
 * 在SIL仿真中:
 *   速度环 + 电流环 一起编译为共享库
 *   由Python统一调用
 */
typedef struct {
    SpeedLoop_t speed_loop;
    CurrentLoop_t current_loop;  /* 来自D02 */
} CascadedController_t;

/**
 * @brief 级联控制器单步计算
 * 
 * 数据流:
 *   omega_ref,theta_meas → [速度环] → Iq_ref
 *   (Id_ref=0),Iq_ref,Ia,Ib,theta_e → [电流环] → duty_a,b,c
 */
bool CascadedController_Step(CascadedController_t *cc,
                             float omega_ref,
                             float Id_ref,
                             float theta_mech,
                             float theta_elec,
                             float omega_elec,
                             float Ia, float Ib,
                             float torque_ff,
                             float *Iq_ref_out,
                             float *duty_a, float *duty_b, float *duty_c)
{
    /* ---- 速度环 ---- */
    float Iq_ref;
    SpeedLoop_Step(&cc->speed_loop, omega_ref, theta_mech, torque_ff, &Iq_ref);
    
    /* ---- 电流环 ---- */
    bool ok = CurrentLoop_Step(&cc->current_loop,
                                Id_ref, Iq_ref,
                                Ia, Ib,
                                theta_elec, omega_elec,
                                duty_a, duty_b, duty_c);
    
    if (Iq_ref_out) *Iq_ref_out = Iq_ref;
    return ok;
}
```

---

## 8. 第七部分：SIL联合仿真

### 8.1 C代码编译与Python接口封装

**编译命令**（GCC/MinGW/GCC-ARM均可）：

```bash
# Windows (MinGW-w64)
gcc -shared -O2 -fPIC -o speed_loop.dll speed_loop.c -lm

# Linux
gcc -shared -O2 -fPIC -o speed_loop.so speed_loop.c -lm

# macOS
gcc -shared -O2 -fPIC -o speed_loop.dylib speed_loop.c -lm
```

**Python ctypes封装**：

```python
"""
sil_speed_wrapper.py — 速度环SIL仿真Python接口

绑定C共享库中的 SpeedLoop_t 结构和 SpeedLoop_Step 函数,
与Python电机模型进行闭环联合仿真。

继承自D02的电流环封装, 实现完整的电流环+速度环级联。
"""

import ctypes as ct
from ctypes import c_float, c_int32, c_uint32, c_bool, POINTER, Structure
import numpy as np
import os
import platform

# ================================================================
# 结构体映射 (必须与C端完全一致)
# ================================================================

class MotorMechanical(Structure):
    """机械参数结构体 (映射C端的MotorMechanical_t)"""
    _fields_ = [
        ("J",     c_float),    # 转动惯量 [kg·m²]
        ("B",     c_float),    # 粘滞摩擦系数 [Nm/(rad/s)]
        ("Kt",    c_float),    # 转矩常数 [Nm/A]
        ("Ts",    c_float),    # 速度环控制周期 [s]
        ("I_max", c_float),    # 最大电流限幅 [A]
    ]

class SpeedLoop(Structure):
    """速度环结构体 (映射C端的SpeedLoop_t)
    
    *** 重要: 字段顺序必须与C端SpeedLoop_t定义完全一致 ***
    """
    _fields_ = [
        # 工作模式
        ("mode",                  c_int32),    # SpeedLoopMode_t
        # PI控制器参数
        ("Kp",                    c_float),
        ("Ki",                    c_float),
        ("integral",              c_float),
        # Anti-Windup
        ("aw_method",             c_int32),    # AWMethod_t
        ("Kb",                    c_float),
        ("decay_factor",          c_float),
        # 速度估算
        ("est_method",            c_int32),    # EstMethod_t
        ("omega_prev",            c_float),
        ("theta_prev",            c_float),
        ("counts_prev",           c_uint32),
        ("est_initialized",       c_bool),
        # 滤波器
        ("filter_alpha",          c_float),
        ("omega_filtered",        c_float),
        # 观测器
        ("obs_theta_hat",         c_float),
        ("obs_omega_hat",         c_float),
        ("obs_L1",                c_float),
        ("obs_L2",                c_float),
        # 前馈
        ("omega_ff",              c_float),
        ("torque_ff",             c_float),
        ("enable_ff",             c_bool),
        # 增益调度
        ("enable_gain_scheduling", c_bool),
        ("schedule_window",       c_float),
        # 机械参数指针
        ("mech",                  POINTER(MotorMechanical)),
        # CPR
        ("cpr",                   c_float),
        ("delta",                 c_float),
        # 输出限幅
        ("Iq_min",                c_float),
        ("Iq_max",                c_float),
        # 上一时刻输出
        ("Iq_output_prev",        c_float),
    ]

class CascadedController(Structure):
    """级联控制器 (映射C端的CascadedController_t)"""
    _fields_ = [
        ("speed_loop",   SpeedLoop),
        ("current_loop", c_byte * 1024),  # 占位符, 实际大小由D02决定
    ]

# ================================================================
# DLL加载
# ================================================================

def load_speed_lib():
    """加载速度环共享库"""
    system = platform.system()
    if system == "Windows":
        lib_path = os.path.join(os.path.dirname(__file__), "speed_loop.dll")
        lib = ct.CDLL(lib_path)
    elif system == "Linux":
        lib_path = os.path.join(os.path.dirname(__file__), "speed_loop.so")
        lib = ct.CDLL(lib_path)
    else:
        lib_path = os.path.join(os.path.dirname(__file__), "speed_loop.dylib")
        lib = ct.CDLL(lib_path)
    
    # 绑定函数签名
    lib.SpeedLoop_Init.argtypes = [POINTER(SpeedLoop), POINTER(MotorMechanical), c_uint32]
    lib.SpeedLoop_Init.restype  = None
    
    lib.SpeedLoop_Step.argtypes = [
        POINTER(SpeedLoop), c_float, c_float, c_float, POINTER(c_float)
    ]
    lib.SpeedLoop_Step.restype  = c_bool
    
    lib.SpeedLoop_SetGains.argtypes = [POINTER(SpeedLoop), c_float, c_float]
    lib.SpeedLoop_SetGains.restype  = None
    
    lib.SpeedLoop_TuneByBandwidth.argtypes = [POINTER(SpeedLoop), c_float, c_float]
    lib.SpeedLoop_TuneByBandwidth.restype  = None
    
    lib.SpeedLoop_SetEstMethod.argtypes = [POINTER(SpeedLoop), c_int32, c_float]
    lib.SpeedLoop_SetEstMethod.restype  = None
    
    lib.SpeedLoop_SetAWMethod.argtypes = [POINTER(SpeedLoop), c_int32]
    lib.SpeedLoop_SetAWMethod.restype  = None
    
    lib.SpeedLoop_SetFilter.argtypes = [POINTER(SpeedLoop), c_float]
    lib.SpeedLoop_SetFilter.restype  = None
    
    lib.SpeedLoop_SetMode.argtypes = [POINTER(SpeedLoop), c_int32]
    lib.SpeedLoop_SetMode.restype  = None
    
    lib.SpeedLoop_Reset.argtypes = [POINTER(SpeedLoop)]
    lib.SpeedLoop_Reset.restype  = None
    
    print(f"[SIL] Loaded speed loop library: {lib_path}")
    return lib

# ================================================================
# Python封装类
# ================================================================

class SpeedLoopWrapper:
    """Python-frindly速度环封装"""
    
    # 枚举常量
    MODE_IDLE     = 0
    MODE_VELOCITY = 1
    MODE_TORQUE   = 2
    
    EST_DIRECT_DIFF = 0
    EST_MT          = 1
    EST_LUENBERGER  = 2
    
    AW_CLAMPING  = 0
    AW_BACKCALC  = 1
    AW_DECAY     = 2
    
    def __init__(self, lib, J=0.0001, B=1e-5, Kt=0.1, Ts=1.0/10000, 
                 I_max=10.0, cpr=4096):
        """初始化速度环
        
        Args:
            lib: ctypes加载的共享库
            J: 转动惯量 [kg·m²]
            B: 粘滞摩擦系数 [Nm/(rad/s)]
            Kt: 转矩常数 [Nm/A]
            Ts: 控制周期 [s]
            I_max: 最大电流 [A]
            cpr: 编码器线数
        """
        self.lib = lib
        
        # 创建机械参数结构体
        self.mech = MotorMechanical()
        self.mech.J = J
        self.mech.B = B
        self.mech.Kt = Kt
        self.mech.Ts = Ts
        self.mech.I_max = I_max
        
        # 创建速度环结构体
        self.sl = SpeedLoop()
        
        # 初始化
        self.lib.SpeedLoop_Init(ct.byref(self.sl), ct.byref(self.mech), 
                                c_uint32(cpr))
    
    def set_mode(self, mode):
        """设置工作模式"""
        self.lib.SpeedLoop_SetMode(ct.byref(self.sl), c_int32(mode))
    
    def tune_bandwidth(self, bandwidth, zeta=0.707):
        """按带宽整定"""
        self.lib.SpeedLoop_TuneByBandwidth(
            ct.byref(self.sl), c_float(bandwidth), c_float(zeta))
    
    def set_estimator(self, method, obs_bw=100.0):
        """设置速度估算方法"""
        self.lib.SpeedLoop_SetEstMethod(
            ct.byref(self.sl), c_int32(method), c_float(obs_bw))
    
    def set_antiwindup(self, method):
        """设置Anti-Windup方法"""
        self.lib.SpeedLoop_SetAWMethod(ct.byref(self.sl), c_int32(method))
    
    def set_filter(self, cutoff_hz):
        """设置滤波器截止频率"""
        self.lib.SpeedLoop_SetFilter(ct.byref(self.sl), c_float(cutoff_hz))
    
    def step(self, omega_ref, theta_meas, torque_ff=0.0):
        """单步计算
        
        Returns:
            Iq_ref: q轴电流给定 [A]
        """
        Iq_ref = c_float(0.0)
        self.lib.SpeedLoop_Step(
            ct.byref(self.sl),
            c_float(omega_ref),
            c_float(theta_meas),
            c_float(torque_ff),
            ct.byref(Iq_ref)
        )
        return Iq_ref.value
    
    def reset(self):
        """重置速度环状态"""
        self.lib.SpeedLoop_Reset(ct.byref(self.sl))
    
    def get_filtered_omega(self):
        """获取滤波后的速度估计"""
        return self.sl.omega_filtered
    
    def get_integral(self):
        """获取积分器状态"""
        return self.sl.integral
```

### 8.2 级联闭环仿真主循环

```python
"""
sil_cascade_sim.py — 速度环+电流环级联仿真

完整数据流:
  omega_ref → [C速度环] → Iq_ref → [C电流环] → duty → [Python电机] → Ia,Ib,omega,theta → loop back

参考: ODrive的control_loop_cb + sampling_cb 执行模式
"""

import numpy as np
import ctypes as ct
from sil_speed_wrapper import load_speed_lib, SpeedLoopWrapper
from d02_current_wrapper import load_current_lib, CurrentLoopWrapper  # 来自D02
from pmsm_model import PMSM_Model  # 电机模型

class CascadeSimulator:
    """速度+电流环级联合仿真器"""
    
    def __init__(self, lib_speed, lib_current, motor_params, 
                 speed_loop_freq=10000.0, current_loop_freq=20000.0):
        """初始化级联仿真器
        
        Args:
            lib_speed, lib_current: 共享库句柄
            motor_params: dict, 电机参数
            speed_loop_freq: 速度环频率 [Hz]
            current_loop_freq: 电流环频率 [Hz]
        """
        self.Ts = 1.0 / speed_loop_freq
        self.Tc = 1.0 / current_loop_freq
        self.N = int(current_loop_freq / speed_loop_freq)  # 电流环:速度环的比值
        
        # 电机模型
        self.motor = PMSM_Model(
            Rs=motor_params['Rs'],
            Ld=motor_params['Ld'],
            Lq=motor_params['Lq'],
            psi_f=motor_params['psi_f'],
            pole_pairs=motor_params['pole_pairs'],
            J=motor_params['J'],
            B=motor_params['B'],
            Ts=self.Tc  # 电流环步长
        )
        
        # 速度环 (速度环频率)
        self.speed_wrapper = SpeedLoopWrapper(
            lib_speed,
            J=motor_params['J'],
            B=motor_params['B'],
            Kt=1.5 * motor_params['pole_pairs'] * motor_params['psi_f'],
            Ts=self.Ts,
            I_max=motor_params['I_max'],
            cpr=motor_params.get('cpr', 4096)
        )
        
        # 电流环 (电流环频率)
        self.current_wrapper = CurrentLoopWrapper(lib_current)
        
        # 仿真时长
        self.t = 0.0
        self.k = 0
        
        # 数据记录
        self.log = {}
    
    def run(self, t_total, omega_ref_func, torque_load_func=None):
        """运行仿真
        
        Args:
            t_total: 总仿真时长 [s]
            omega_ref_func: 速度给定函数 omega_ref(t) [rad/s]
            torque_load_func: 负载转矩函数 T_load(t) [Nm] (可选)
        
        Returns:
            log: 记录数据字典
        """
        self._init_log()
        
        # 使能速度环
        self.speed_wrapper.set_mode(SpeedLoopWrapper.MODE_VELOCITY)
        
        speed_steps = int(t_total / self.Ts)
        
        for step in range(speed_steps):
            self.t = step * self.Ts
            
            # 速度给定
            omega_ref = omega_ref_func(self.t)
            theta_mech = self.motor.theta_mech
            
            # ======== 速度环 (外部, Ts周期) ========
            torque_ff = torque_load_func(self.t) if torque_load_func else 0.0
            Iq_ref = self.speed_wrapper.step(omega_ref, theta_mech, torque_ff)
            Id_ref = 0.0  # MTPA尚未加入
            
            # ======== 电流环 (内部, Tc周期, 运行N次) ========
            duty_a, duty_b, duty_c = 0.0, 0.0, 0.0
            for _ in range(self.N):
                Ia = self.motor.Ia
                Ib = self.motor.Ib
                theta_e = self.motor.theta_e
                omega_e = self.motor.omega_e
                
                # 注入扭矩负载
                if torque_load_func:
                    self.motor.T_load = torque_load_func(self.t)
                
                # 电流环计算
                duty_a, duty_b, duty_c = self.current_wrapper.step(
                    Id_ref, Iq_ref, Ia, Ib, theta_e, omega_e
                )
                
                # 电机积分
                self.motor.step(duty_a, duty_b, duty_c, Vdc=24.0)
            
            # 记录数据
            self._log_data(omega_ref, Iq_ref, omega_ref_func)
        
        return self.log
    
    def _init_log(self):
        steps = int(self.Ts)
        self.log = {
            't':       [],
            'omega_ref': [],
            'omega_est': [],
            'omega_true': [],
            'Iq_ref':  [],
            'Iq':       [],
            'Id':       [],
            'Ia':       [],
            'Ib':       [],
            'integral': [],
            'error':    [],
        }
    
    def _log_data(self, omega_ref, Iq_ref, omega_ref_func):
        self.log['t'].append(self.t)
        self.log['omega_ref'].append(omega_ref)
        self.log['omega_est'].append(self.speed_wrapper.get_filtered_omega())
        self.log['omega_true'].append(self.motor.omega_mech)
        self.log['Iq_ref'].append(Iq_ref)
        self.log['Iq'].append(self.motor.Iq)
        self.log['Id'].append(self.motor.Id)
        self.log['Ia'].append(self.motor.Ia)
        self.log['Ib'].append(self.motor.Ib)
        self.log['integral'].append(self.speed_wrapper.get_integral())
        self.log['error'].append(omega_ref - self.speed_wrapper.get_filtered_omega())

# ================================================================
# 使用示例
# ================================================================

if __name__ == "__main__":
    # 加载库
    lib_speed = load_speed_lib()
    lib_current = load_current_lib()
    
    # 电机参数 (示例: 中小型伺服电机)
    motor_params = {
        'Rs': 0.5,          # 定子电阻 [Ω]
        'Ld': 0.0015,       # d轴电感 [H]
        'Lq': 0.0015,       # q轴电感 [H]
        'psi_f': 0.01,      # 永磁体磁链 [Wb]
        'pole_pairs': 4,    # 极对数
        'J': 0.0002,        # 转动惯量 [kg·m²]
        'B': 1e-5,          # 摩擦系数
        'I_max': 20.0,      # 最大电流 [A]
    }
    
    # 创建仿真器
    sim = CascadeSimulator(lib_speed, lib_current, motor_params)
    
    # 配置速度环
    sim.speed_wrapper.tune_bandwidth(bandwidth=200.0)  # 200 rad/s ≈ 32 Hz
    sim.speed_wrapper.set_estimator(SpeedLoopWrapper.EST_MT)
    sim.speed_wrapper.set_antiwindup(SpeedLoopWrapper.AW_BACKCALC)
    sim.speed_wrapper.set_filter(cutoff_hz=500.0)
    
    # 运行阶跃响应 (0→100 rad/s)
    log = sim.run(0.2, lambda t: 100.0 if t > 0.01 else 0.0)
    
    print(f"Simulation complete. {len(log['t'])} steps recorded.")
```

### 8.3 阶跃响应测试

```python
def test_step_response():
    """阶跃响应测试: 0 → ω_target
    
    测试目标:
    1. 上升时间 < 目标值
    2. 超调量 < 目标值
    3. 稳态误差 < 目标值
    4. 积分饱和恢复 (大阶跃)
    """
    lib_speed = load_speed_lib()
    lib_current = load_current_lib()
    
    motor_params = {
        'Rs': 0.5, 'Ld': 0.0015, 'Lq': 0.0015,
        'psi_f': 0.01, 'pole_pairs': 4,
        'J': 0.0002, 'B': 1e-5, 'I_max': 20.0,
    }
    
    results = {}
    bandwidths = [50.0, 100.0, 200.0, 400.0]
    omega_target = 100.0  # rad/s
    
    for bw in bandwidths:
        sim = CascadeSimulator(lib_speed, lib_current, motor_params)
        sim.speed_wrapper.tune_bandwidth(bandwidth=bw)
        sim.speed_wrapper.set_estimator(SpeedLoopWrapper.EST_MT)
        sim.speed_wrapper.set_antiwindup(SpeedLoopWrapper.AW_BACKCALC)
        sim.speed_wrapper.set_filter(cutoff_hz=500.0)
        
        log = sim.run(0.3, lambda t: omega_target if t > 0.02 else 0.0)
        
        # 分析指标
        omega = np.array(log['omega_true'])
        t = np.array(log['t'])
        ref = np.array(log['omega_ref'])
        
        idx_start = np.argmax(t > 0.02)
        omega_ss = omega[-100:].mean() if len(omega) > 100 else omega[-1]
        steady_state_error = abs(omega_target - omega_ss)
        
        overshoot = max(0, omega[idx_start:].max() - omega_target) / omega_target * 100
        
        # 上升时间 (10%→90%)
        if omega[idx_start:].max() > omega_target * 0.9:
            t10 = t[idx_start:][omega[idx_start:] > omega_target * 0.1][0]
            t90 = t[idx_start:][omega[idx_start:] > omega_target * 0.9][0]
            rise_time = t90 - t10
        else:
            rise_time = float('nan')
        
        results[bw] = {
            'rise_time': rise_time * 1000,  # ms
            'overshoot': overshoot,
            'steady_error': steady_state_error,
            'omega_ss': omega_ss,
        }
        
        print(f"BW={bw:4.0f} rad/s | tr={rise_time*1000:6.1f}ms "
              f"| OS={overshoot:5.1f}% | e_ss={steady_state_error:6.3f} rad/s")
    
    # 预期结果:
    # BW=50:  tr≈40ms, OS≈0%,   e_ss<0.5
    # BW=100: tr≈20ms, OS≈2%,   e_ss<0.2
    # BW=200: tr≈10ms, OS≈5%,   e_ss<0.1
    # BW=400: tr≈5ms,  OS≈15%,  e_ss<0.05
    
    return results
```

### 8.4 正弦跟踪测试

```python
def test_sine_tracking():
    """正弦跟踪测试
    
    测试不同频率的正弦速度给定跟踪性能。
    频率应覆盖速度环带宽以下和以上的范围。
    """
    lib_speed = load_speed_lib()
    lib_current = load_current_lib()
    
    motor_params = {
        'Rs': 0.5, 'Ld': 0.0015, 'Lq': 0.0015,
        'psi_f': 0.01, 'pole_pairs': 4,
        'J': 0.0002, 'B': 1e-5, 'I_max': 20.0,
    }
    
    sim = CascadeSimulator(lib_speed, lib_current, motor_params)
    sim.speed_wrapper.tune_bandwidth(bandwidth=200.0)
    sim.speed_wrapper.set_estimator(SpeedLoopWrapper.EST_MT)
    sim.speed_wrapper.set_antiwindup(SpeedLoopWrapper.AW_BACKCALC)
    sim.speed_wrapper.set_filter(cutoff_hz=500.0)
    
    freqs = [5, 10, 20, 50, 100]  # Hz
    results = {}
    
    for f_hz in freqs:
        omega_f = 2.0 * np.pi * f_hz
        amplitude = 50.0  # ±50 rad/s
        
        sim.speed_wrapper.reset()
        log = sim.run(
            1.0 / f_hz * 5,  # 5个周期
            lambda t: amplitude * np.sin(omega_f * t)
        )
        
        # 最后2个周期分析 (避开瞬态)
        t = np.array(log['t'])
        omega_ref = np.array(log['omega_ref'])
        omega_true = np.array(log['omega_true'])
        
        n_pts = len(t)
        n_cycle = int(1.0 / f_hz / sim.Ts)
        idx_steady = slice(n_pts - 2 * n_cycle, n_pts)
        
        ref_steady = omega_ref[idx_steady]
        true_steady = omega_true[idx_steady]
        
        # 幅值比 (增益)
        amp_ref = np.max(ref_steady) - np.min(ref_steady)
        amp_true = np.max(true_steady) - np.min(true_steady)
        gain_db = 20.0 * np.log10(amp_true / amp_ref)
        
        # 相位延迟 (互相关法)
        cross_corr = np.correlate(ref_steady - np.mean(ref_steady),
                                   true_steady - np.mean(true_steady),
                                   mode='full')
        lag_samples = np.argmax(cross_corr) - (len(ref_steady) - 1)
        phase_deg = lag_samples * sim.Ts * f_hz * 360.0
        
        results[f_hz] = {'gain_db': gain_db, 'phase_deg': phase_deg}
        
        print(f"f={f_hz:3d} Hz | Gain={gain_db:+6.2f} dB | "
              f"Phase={phase_deg:+7.1f}°")
    
    # 预期: 
    #   32Hz带宽 → -3dB @ 32Hz, -45° @ 32Hz
    #   64Hz → 显著衰减 (>6dB)
    return results
```

### 8.5 抗负载扰动测试

```python
def test_load_disturbance():
    """负载扰动抑制测试
    
    测试速度环对突加/突卸负载的恢复能力。
    
    参考: ODrive controller.cpp 中的控制逻辑,
    在负载变化时速度环应能快速恢复。
    """
    lib_speed = load_speed_lib()
    lib_current = load_current_lib()
    
    motor_params = {
        'Rs': 0.5, 'Ld': 0.0015, 'Lq': 0.0015,
        'psi_f': 0.01, 'pole_pairs': 4,
        'J': 0.0002, 'B': 1e-5, 'I_max': 20.0,
    }
    
    sim = CascadeSimulator(lib_speed, lib_current, motor_params)
    sim.speed_wrapper.tune_bandwidth(bandwidth=200.0)
    sim.speed_wrapper.set_estimator(SpeedLoopWrapper.EST_MT)
    sim.speed_wrapper.set_antiwindup(SpeedLoopWrapper.AW_BACKCALC)
    sim.speed_wrapper.set_filter(cutoff_hz=500.0)
    
    omega_target = 50.0  # rad/s
    
    # 负载曲线: 0.1s时突加0.1Nm, 0.2s时卸载
    def torque_load(t):
        if t < 0.1:
            return 0.0
        elif t < 0.2:
            return 0.1  # 0.1 Nm
        else:
            return 0.0
    
    log = sim.run(0.3, lambda t: omega_target, torque_load)
    
    # 分析
    t = np.array(log['t'])
    omega = np.array(log['omega_true'])
    Iq = np.array(log['Iq_ref'])
    
    # 加载恢复时间
    idx_load = np.argmax(t >= 0.1)
    omega_drop = omega_target - np.min(omega[idx_load:idx_load + 2000])
    
    # 恢复到±2%以内的时间
    within_band = np.abs(omega - omega_target) < omega_target * 0.02
    recovery_idx = np.argmax(within_band[idx_load:]) + idx_load
    recovery_time = t[recovery_idx] - 0.1
    
    print(f"负载扰动测试:")
    print(f"  速度下跌: {omega_drop:.2f} rad/s")
    print(f"  恢复时间: {recovery_time*1000:.1f} ms")
    print(f"  最大Iq响应: {Iq[idx_load:idx_load+2000].max():.2f} A")
    
    return log, omega_drop, recovery_time
```

### 8.6 Anti-Windup对比测试

```python
def test_antiwindup_comparison():
    """Anti-Windup方法对比测试
    
    大阶跃测试 (远超电流限幅):
    ω_target = 200 rad/s, 但I_max可能使输出长时间饱和
    
    对比三种AW方法:
    1. No AW (无处理) — 预期严重超调
    2. Clamping  — 预期无超调但可能缓慢
    3. Back-Calculation — 预期无超调且快速退出饱和
    4. Decay (ODrive) — 预期平滑退出, 性能介于clamping和backcalc之间
    """
    lib_speed = load_speed_lib()
    lib_current = load_current_lib()
    
    motor_params = {
        'Rs': 0.5, 'Ld': 0.0015, 'Lq': 0.0015,
        'psi_f': 0.01, 'pole_pairs': 4,
        'J': 0.0002, 'B': 1e-5, 'I_max': 10.0,  # 故意较低的I_max
    }
    
    aw_configs = [
        (SpeedLoopWrapper.AW_CLAMPING, "Clamping"),
        (SpeedLoopWrapper.AW_BACKCALC, "Back-Calculation"),
        (SpeedLoopWrapper.AW_DECAY, "Decay (ODrive)"),
    ]
    
    results = {}
    
    for aw_method, name in aw_configs:
        sim = CascadeSimulator(lib_speed, lib_current, motor_params)
        sim.speed_wrapper.tune_bandwidth(bandwidth=200.0)
        sim.speed_wrapper.set_estimator(SpeedLoopWrapper.EST_MT)
        sim.speed_wrapper.set_antiwindup(aw_method)
        sim.speed_wrapper.set_filter(cutoff_hz=500.0)
        
        # 大阶跃: 0 → 300 rad/s (电机需要200+ rad/s但I_max限制加速度)
        omega_target = 300.0
        log = sim.run(0.3, lambda t: omega_target if t > 0.02 else 0.0)
        
        omega = np.array(log['omega_true'])
        t = np.array(log['t'])
        integral = np.array(log['integral'])
        
        idx_start = np.argmax(t > 0.02)
        
        # 指标
        overshoot = max(0, omega[idx_start:].max() - omega_target) / omega_target * 100
        steady_error = abs(omega_target - omega[-100:].mean()) if len(omega) > 100 else 0
        
        # 积分饱和量 (最大积分 / 输出限幅)
        integral_saturation = np.max(np.abs(integral)) / motor_params['I_max']
        
        results[name] = {
            'overshoot': overshoot,
            'steady_error': steady_error,
            'integral_saturation': integral_saturation,
        }
        
        print(f"{name:20s} | OS={overshoot:5.1f}% | "
              f"e_ss={steady_error:5.3f} | I_sat={integral_saturation:4.1f}x")
    
    # Clamping: 零超调, 积分限制在1x以内
    # Back-Calculation: 零超调, 积分小于1x, 上升更快
    # Decay: 零超调, 积分可能>1x但持续衰减
    return results
```

---

## 9. 第八部分：性能分析与可视化

### 9.1 阶跃响应分析

```python
"""
performance_step.py — 阶跃响应性能分析

分析指标:
1. 上升时间 (10%→90%)
2. 超调量 (%)
3. 稳态误差 (rad/s)
4. 调整时间 (进入±2%的时间)
5. ITAE/ISE 积分指标
"""

import numpy as np

def analyze_step_response(t, omega_ref, omega_true, omega_est):
    """分析阶跃响应性能指标
    
    Args:
        t: 时间序列 [s]
        omega_ref: 速度给定 [rad/s]
        omega_true: 实际速度 [rad/s]
        omega_est: 估计速度 [rad/s]
    
    Returns:
        metrics: dict with all performance metrics
    """
    t = np.array(t)
    omega_ref = np.array(omega_ref)
    omega_true = np.array(omega_true)
    omega_est = np.array(omega_est)
    
    # 找到阶跃起始点
    d_ref = np.diff(omega_ref)
    step_idx = np.argmax(np.abs(d_ref)) + 1
    omega_target = omega_ref[-1]
    
    # 上升时间 (10%→90%)
    try:
        t10 = t[step_idx:][omega_true[step_idx:] >= 0.1 * omega_target][0]
        t90 = t[step_idx:][omega_true[step_idx:] >= 0.9 * omega_target][0]
        rise_time = (t90 - t10) * 1000  # ms
    except IndexError:
        rise_time = float('nan')
    
    # 超调量
    overshoot = (np.max(omega_true[step_idx:]) - omega_target) / omega_target * 100
    if overshoot < 0.5: overshoot = 0.0  # 忽略微小波动
    
    # 稳态误差
    steady_start = max(step_idx + 500, len(t) - 200)  # 最后200个点
    steady_error = np.abs(np.mean(omega_true[steady_start:]) - omega_target)
    
    # 调整时间 (进入±2%带的时间)
    tolerance = 0.02 * abs(omega_target)
    within_band = np.abs(omega_true - omega_target) <= tolerance
    try:
        settle_idx = np.argmax(within_band[step_idx:]) + step_idx
        settle_time = (t[settle_idx] - t[step_idx]) * 1000  # ms
    except:
        settle_time = float('nan')
    
    # ITAE (Integrated Time-weighted Absolute Error)
    error = omega_ref - omega_true
    itae = np.trapz(t * np.abs(error), t)
    
    # ISE (Integrated Squared Error)
    ise = np.trapz(error**2, t)
    
    return {
        'rise_time_ms':    rise_time,
        'overshoot_pct':   overshoot,
        'steady_error':    steady_error,
        'settle_time_ms':  settle_time,
        'ITAE':            itae,
        'ISE':             ise,
        'omega_target':    omega_target,
    }

def plot_step_analysis(ax, t, omega_ref, omega_true, omega_est, metrics):
    """绘制阶跃响应分析图"""
    ax.plot(t * 1000, omega_ref, 'k--', linewidth=1.5, label='$\\omega_{ref}$', alpha=0.7)
    ax.plot(t * 1000, omega_true, 'b-', linewidth=2.0, label='$\\omega_{true}$')
    ax.plot(t * 1000, omega_est, 'r-', linewidth=1.0, label='$\\omega_{est}$', alpha=0.6)
    
    # 标注性能指标
    textstr = (f"$t_r$={metrics['rise_time_ms']:.1f} ms\n"
               f"OS={metrics['overshoot_pct']:.1f}%\n"
               f"$e_{{ss}}$={metrics['steady_error']:.3f} rad/s")
    
    ax.text(0.05, 0.95, textstr, transform=ax.transAxes,
            fontsize=9, verticalalignment='top',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
    
    ax.set_xlabel('Time [ms]')
    ax.set_ylabel('Speed [rad/s]')
    ax.set_title(f'Step Response (Target: {metrics["omega_target"]:.0f} rad/s)')
    ax.legend(loc='lower right')
    ax.grid(True, alpha=0.3)

# 使用示例:
# metrics = analyze_step_response(log['t'], log['omega_ref'], 
#                                  log['omega_true'], log['omega_est'])
# print(f"Rise Time: {metrics['rise_time_ms']:.1f} ms")
# print(f"Overshoot: {metrics['overshoot_pct']:.1f} %")
```

### 9.2 频率响应与Bode图

```python
"""
performance_bode.py — 频率响应分析与Bode图

通过正弦扫描测量速度环的闭环频率响应。
参考: ODrive的 encoder pll_bandwidth 设计思路
"""

import numpy as np
from scipy import signal as sp_sig

def measure_frequency_response(sim, frequencies, amplitude=30.0, cycles_steady=3):
    """通过正弦扫描测量速度环频率响应
    
    Args:
        sim: CascadeSimulator实例 (已配置)
        frequencies: 测试频率列表 [Hz]
        amplitude: 正弦幅值 [rad/s]
        cycles_steady: 用于分析的稳态周期数
    
    Returns:
        gain_db: 幅值增益 [dB]
        phase_deg: 相位延迟 [°]
    """
    gains_db = []
    phases_deg = []
    fs = 1.0 / sim.Ts
    
    for f_hz in frequencies:
        omega = 2.0 * np.pi * f_hz
        period = 1.0 / f_hz
        n_cycles_total = cycles_steady + 2  # 2周期瞬态
        t_sim = n_cycles_total * period
        
        sim.speed_wrapper.reset()
        log = sim.run(t_sim, lambda t: amplitude * np.sin(omega * t))
        
        # 仅分析稳态部分
        t = np.array(log['t'])
        omega_ref = np.array(log['omega_ref'])
        omega_true = np.array(log['omega_true'])
        
        idx_steady = t >= 2 * period  # 跳过前2个周期
        
        ref_ss = omega_ref[idx_steady]
        true_ss = omega_true[idx_steady]
        
        # 幅值比
        amp_ref = (np.max(ref_ss) - np.min(ref_ss)) / 2
        amp_true = (np.max(true_ss) - np.min(true_ss)) / 2
        
        if amp_ref > 0:
            gain_db = 20.0 * np.log10(amp_true / amp_ref)
        else:
            gain_db = -100.0
        
        # 相位延迟 (互相关法)
        ref_norm = ref_ss - np.mean(ref_ss)
        true_norm = true_ss - np.mean(true_ss)
        
        cross_corr = np.correlate(ref_norm, true_norm, mode='full')
        lag = np.argmax(cross_corr) - (len(ref_norm) - 1)
        phase_deg = lag * sim.Ts * f_hz * 360.0
        
        gains_db.append(gain_db)
        phases_deg.append(phase_deg)
        
        print(f"  f={f_hz:5.1f} Hz |  Gain={gain_db:+6.2f} dB |  Phase={phase_deg:+7.1f}°")
    
    return np.array(gains_db), np.array(phases_deg)

def plot_bode(ax_gain, ax_phase, frequencies, gain_db, phase_deg, bandwidth_hz=None):
    """绘制Bode图"""
    ax_gain.semilogx(frequencies, gain_db, 'b-o', markersize=4, linewidth=1.5)
    ax_gain.axhline(y=-3, color='r', linestyle='--', alpha=0.5, label='-3 dB')
    
    if bandwidth_hz and -3 in np.digitize(gain_db, bins=gain_db):
        ax_gain.axvline(x=bandwidth_hz, color='g', linestyle=':', 
                        alpha=0.5, label=f'BW={bandwidth_hz:.0f} Hz')
    
    ax_gain.set_ylabel('Magnitude [dB]')
    ax_gain.set_title('Speed Loop Closed-Loop Bode Plot')
    ax_gain.grid(True, alpha=0.3, which='both')
    ax_gain.legend()
    
    ax_phase.semilogx(frequencies, phase_deg, 'b-o', markersize=4, linewidth=1.5)
    ax_phase.axhline(y=-90, color='r', linestyle='--', alpha=0.3)
    ax_phase.set_xlabel('Frequency [Hz]')
    ax_phase.set_ylabel('Phase [°]')
    ax_phase.grid(True, alpha=0.3, which='both')
    
    # 查找带宽频率
    if bandwidth_hz is None:
        idx_bw = np.argmin(np.abs(gain_db + 3.0))
        bandwidth_hz = frequencies[idx_bw]
    
    return bandwidth_hz

def compute_bandwidth(gain_db, frequencies):
    """从频率响应数据计算-3dB带宽"""
    idx = np.argmin(np.abs(gain_db + 3.0))
    return frequencies[idx]
```

### 9.3 速度估算方法对比

```python
"""
performance_estimator_compare.py — 速度估算方法对比分析

对比不同速度估算方法在同一工况下的表现:
1. Direct Differentiation (无滤波)
2. M/T Hybrid
3. Luenberger Observer
"""

def compare_estimators(sim, omega_target, t_total, add_noise=True):
    """对比三种速度估算方法
    
    Args:
        sim: CascadeSimulator实例
        omega_target: 目标速度 [rad/s]
        t_total: 仿真时长 [s]
        add_noise: 是否添加量化噪声
    
    Returns:
        comparison: dict with comparison results
    """
    results = {}
    methods = [
        (SpeedLoopWrapper.EST_DIRECT_DIFF, "Direct Diff"),
        (SpeedLoopWrapper.EST_MT,          "M/T Hybrid"),
        (SpeedLoopWrapper.EST_LUENBERGER,  "Luenberger"),
    ]
    
    for est_method, name in methods:
        sim.speed_wrapper.reset()
        sim.speed_wrapper.set_estimator(est_method, obs_bw=100.0)
        
        log = sim.run(t_total, 
                       lambda t: omega_target if t > 0.02 else 0.0,
                       lambda t: np.random.uniform(-0.01, 0.01) if add_noise else 0.0)
        
        # 分析稳态噪声
        omega_true = np.array(log['omega_true'])
        omega_est = np.array(log['omega_est'])
        
        steady_start = int(len(omega_true) * 0.5)  # 后半段为稳态
        error = omega_est[steady_start:] - omega_true[steady_start:]
        
        results[name] = {
            'rmse': np.sqrt(np.mean(error**2)),
            'max_error': np.max(np.abs(error)),
            'std_error': np.std(error),
            'trace': log,
        }
        
        print(f"{name:15s}: RMSE={results[name]['rmse']:6.3f} rad/s, "
              f"MaxErr={results[name]['max_error']:6.3f} rad/s")
    
    # 预期:
    # Direct Diff: RMSE最大 (6-10 rad/s), 噪声大
    # M/T Hybrid:  RMSE中等 (2-5 rad/s), 噪声适中
    # Luenberger:   RMSE最小 (1-3 rad/s), 但可能有相位滞后
    
    return results
```

### 9.4 滤波器效果对比

```python
"""
performance_filter_compare.py — 滤波器效果对比

对比无滤波器 vs 不同截止频率滤波器的噪声抑制与相位延迟
"""

def compare_filters(sim, cutoff_freqs=[50, 100, 200, 500, float('inf')]):
    """比较不同滤波器截止频率
    
    Args:
        sim: CascadeSimulator实例
        cutoff_freqs: 测试的截止频率列表 [Hz]
    
    参考: ODrive的 encoder pos_vel_mapping 中 PLL 带宽对噪声抑制的影响
    """
    results = {}
    
    for fc in cutoff_freqs:
        sim.speed_wrapper.reset()
        sim.speed_wrapper.set_estimator(SpeedLoopWrapper.EST_MT)
        
        if fc < 1e6:
            sim.speed_wrapper.set_filter(cutoff_hz=fc)
        else:
            sim.speed_wrapper.set_filter(cutoff_hz=1e6)  # 几乎不滤波
        
        log = sim.run(0.2, lambda t: 100.0 if t > 0.02 else 0.0)
        
        omega_true = np.array(log['omega_true'])
        omega_est = np.array(log['omega_est'])
        
        steady = omega_est[int(len(omega_est)*0.5):]
        noise_std = np.std(steady)
        noise_rms = np.sqrt(np.mean((steady - np.mean(steady))**2))
        
        label = f"fc={fc:.0f} Hz" if fc < 1e6 else "No Filter"
        results[label] = {
            'noise_std': noise_std,
            'noise_rms': noise_rms,
        }
        
        print(f"{label:15s}: Noise STD={noise_std:5.3f} rad/s | "
              f"RMS={noise_rms:5.3f} rad/s")
    
    # 结论:
    # - 低fc: 噪声抑制好，但相位延迟大（速度环带宽降低）
    # - 高fc: 噪声抑制差，但相位延迟小
    # - 最优: fc ≈ 5×速度环带宽 (经验值)
    return results
```

### 9.5 扰动抑制性能评估

```python
"""
performance_disturbance.py — 扰动抑制性能评估

评估指标:
1. 最大速度跌落
2. 恢复时间
3. 动态刚度 (Dynamic Stiffness)
4. 扰动力矩/速度跌落的比值
"""

def evaluate_disturbance_rejection(sim, T_load, omega_nominal=50.0):
    """评估扰动抑制性能
    
    Args:
        sim: CascadeSimulator
        T_load: 负载转矩大小 [Nm]
        omega_nominal: 额定速度 [rad/s]
    
    Returns:
        metrics: 性能指标
    """
    sim.speed_wrapper.reset()
    
    # 突加负载测试
    log = sim.run(0.3,
                   lambda t: omega_nominal,
                   lambda t: T_load if 0.1 <= t <= 0.2 else 0.0)
    
    t = np.array(log['t'])
    omega = np.array(log['omega_true'])
    Iq = np.array(log['Iq_ref'])
    
    # 加载时刻
    idx_load = np.argmax(t >= 0.1)
    idx_unload = np.argmax(t >= 0.2)
    
    # 最大速度跌落
    omega_before = np.mean(omega[int(idx_load*0.8):idx_load])
    omega_min = np.min(omega[idx_load:idx_unload])
    speed_drop = omega_before - omega_min
    speed_drop_pct = speed_drop / omega_nominal * 100
    
    # 恢复时间 (恢复到±2%误差带)
    tolerance = 0.02 * omega_nominal
    omega_after = omega[idx_unload:]
    recovered = np.argmax(np.abs(omega_after - omega_nominal) < tolerance)
    recovery_time = t[idx_unload + recovered] - t[idx_unload]
    
    # 动态刚度: ΔT/Δω
    dynamic_stiffness = T_load / speed_drop  # Nm/(rad/s)
    
    # 峰值电流
    peak_Iq = np.max(np.abs(Iq[idx_load:idx_unload]))
    
    metrics = {
        'speed_drop': speed_drop,
        'speed_drop_pct': speed_drop_pct,
        'recovery_time_ms': recovery_time * 1000,
        'dynamic_stiffness': dynamic_stiffness,
        'peak_Iq': peak_Iq,
        'Iq_theoretical': T_load / (1.5 * sim.motor.pole_pairs * sim.motor.psi_f),
    }
    
    print(f"Disturbance Rejection Analysis ({T_load:.2f} Nm load):")
    print(f"  Speed Drop:       {speed_drop:.2f} rad/s ({speed_drop_pct:.1f}%)")
    print(f"  Recovery Time:    {recovery_time*1000:.1f} ms")
    print(f"  Dynamic Stiffness: {dynamic_stiffness:.4f} Nm/(rad/s)")
    print(f"  Peak Iq:          {peak_Iq:.2f} A")
    
    return metrics
```

---

## 10. 附录：完整项目文件清单

### 10.1 项目结构

```
foc-sil-project/
├── C_source/                          # C语言控制算法实现
│   ├── speed_loop.h                   # 速度环完整头文件
│   ├── speed_loop.c                   # 速度环实现 (SpeedLoop_Step, PI, AW, 估算)
│   └── current_loop.h / .c            # 电流环 (来自D02)
│
├── Python/                            # Python仿真和测试
│   ├── pmsm_model.py                  # PMSM电机模型 (RK4)
│   ├── inverter_model.py              # 逆变器模型 (含SVPWM)
│   ├── sil_speed_wrapper.py           # 速度环ctypes封装
│   ├── sil_current_wrapper.py         # 电流环ctypes封装 (来自D02)
│   ├── sil_cascade_sim.py             # 级联合仿真主循环
│   │
│   ├── test_step_response.py          # 8.3 阶跃响应测试
│   ├── test_sine_tracking.py          # 8.4 正弦跟踪测试
│   ├── test_load_disturbance.py       # 8.5 负载扰动测试
│   ├── test_antiwindup.py             # 8.6 Anti-Windup对比
│   │
│   ├── performance_step.py            # 9.1 阶跃响应分析
│   ├── performance_bode.py            # 9.2 Bode图分析
│   ├── performance_estimator.py       # 9.3 速度估算对比
│   ├── performance_filter.py          # 9.4 滤波器对比
│   └── performance_disturbance.py     # 9.5 扰动抑制评估
│
├── build/                             # 编译产物
│   ├── speed_loop.dll / .so / .dylib
│   └── current_loop.dll / .so / .dylib
│
├── data/                              # 仿真数据 (日志+图表)
│   ├── step_response/
│   ├── sine_tracking/
│   ├── disturbance/
│   └── antiwindup/
│
├── Makefile                           # 编译脚本
└── README.md                          # 项目说明
```

### 10.2 编译脚本 (Makefile)

```makefile
# Makefile — FOC SIL项目编译脚本
# 参考: ODrive Firmware/Makefile

CC      = gcc
CFLAGS  = -O2 -fPIC -Wall -Wextra -std=c11
LDFLAGS = -shared -lm

# 检测操作系统
UNAME_S := $(shell uname -s)
ifeq ($(findstring MINGW,$(UNAME_S)),MINGW)
    EXT = dll
else ifeq ($(UNAME_S),Linux)
    EXT = so
else ifeq ($(UNAME_S),Darwin)
    EXT = dylib
endif

TARGET_SPEED   = build/speed_loop.$(EXT)
TARGET_CURRENT = build/current_loop.$(EXT)

SRC_SPEED   = C_source/speed_loop.c
SRC_CURRENT = C_source/current_loop.c

all: $(TARGET_SPEED) $(TARGET_CURRENT)

$(TARGET_SPEED): $(SRC_SPEED) C_source/speed_loop.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(SRC_SPEED)
	@echo "[OK] Built speed loop library: $@"

$(TARGET_CURRENT): $(SRC_CURRENT)
	@mkdir -p build
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(SRC_CURRENT)
	@echo "[OK] Built current loop library: $@"

test_step:
	python Python/test_step_response.py

test_sine:
	python Python/test_sine_tracking.py

test_disturbance:
	python Python/test_load_disturbance.py

test_aw:
	python Python/test_antiwindup.py

test_all: test_step test_sine test_disturbance test_aw
	@echo "[OK] All tests passed"

clean:
	rm -rf build/*
	@echo "[OK] Cleaned build artifacts"

.PHONY: all test_step test_sine test_disturbance test_aw test_all clean
```

### 10.3 文件清单对照表

| 文件名 | 对应章节 | 说明 |
|-------|---------|------|
| `speed_loop.h` | 7.1 | 速度环结构体设计 (SpeedLoop_t, MotorMechanical_t, 枚举定义) |
| `speed_loop.c` | 7.2-7.7 | 速度环完整实现 (估算+滤波+PI+AW+观测器+级联) |
| `sil_speed_wrapper.py` | 8.1 | Python ctypes接口封装 |
| `sil_cascade_sim.py` | 8.2 | 级联闭环仿真主循环 (CascadeSimulator) |
| `test_step_response.py` | 8.3 | 阶跃响应测试 (0→100 rad/s) |
| `test_sine_tracking.py` | 8.4 | 正弦跟踪测试 (5-100 Hz) |
| `test_load_disturbance.py` | 8.5 | 负载扰动测试 (突加/突卸0.1Nm) |
| `test_antiwindup.py` | 8.6 | Anti-Windup对比测试 (Clamping vs BackCalc vs Decay) |
| `performance_step.py` | 9.1 | 阶跃响应性能分析 (tr, OS, e_ss, ITAE, ISE) |
| `performance_bode.py` | 9.2 | Bode图分析 (频率扫描, -3dB带宽) |
| `performance_estimator.py` | 9.3 | 估算方法对比 (Direct Diff vs M/T vs Luenberger) |
| `performance_filter.py` | 9.4 | 滤波器效果对比 (fc=50/100/200/500 Hz vs No Filter) |
| `performance_disturbance.py` | 9.5 | 扰动抑制评估 (动态刚度, 恢复时间) |
| `Makefile` | 10.2 | 编译脚本 |

### 10.4 ODrive源码对照索引

| ODrive源文件 | 关键函数/变量 | 本实现对应 |
|-------------|-------------|-----------|
| `controller.cpp:345-419` | `Controller::update()` 速度控制部分 | `SpeedLoop_Step()` (7.6) |
| `controller.cpp:413-414` | `vel_integrator_torque_ *= 0.99f` (decay AW) | `AW_METHOD_DECAY` (7.4) |
| `controller.cpp:390-398` | `vel_gain` / `vel_integrator_gain` | `SpeedLoop_TuneByBandwidth()` (7.6) |
| `encoder.cpp:120-125` | `pll_kp_` / `pll_ki_` 计算 | 速度观测器增益设计 (6.3) |
| `encoder.cpp:772-801` | `Encoder::update()` PLL更新 | `estimate_luenberger()` (7.2) |
| `motor.cpp:297-301` | `update_current_controller_gains()` | D02电流环 |

### 10.5 关键参数速查表

| 参数 | 符号 | 典型值 | 单位 | 说明 |
|-----|------|--------|------|------|
| 速度环带宽 | ω_sp | 50~500 | rad/s | 由应用场景决定 (参见1.4节) |
| PI比例增益 | Kp | J·ω_sp·2ζ/Kt | A/(rad/s) | ζ=0.707 为典型阻尼 |
| PI积分增益 | Ki | J·ω_sp²/Kt | A/(rad/s)/s | 极点配置法计算 |
| 速度环周期 | Ts_sp | 100~1000 | μs | 通常为电流环的2~10倍 |
| 编码器CPR | CPR | 4096 | PPR | 增量式编码器典型值 |
| 滤波器截止频率 | fc_filter | 100~2000 | Hz | 通常≥5倍速度环带宽 |
| 观测器带宽 | ω_obs | 50~200 | rad/s | 通常≥2倍速度环带宽 |
| 反计算增益 | Kb | 2·Ki/Kp | 1/s | 自动计算 |
| 衰减因子 | α | 0.99 | — | ODrive默认值 |

---

> **完成标记**：D03速度环搭建与SIL验证文档编写完成。
> 
> **回顾**：本文从速度估算方法（三种）→ PI控制器理论与整定（四种方法）→ Anti-Windup（三种方法）→ 低通滤波器设计（三种类型）→ Luenberger速度观测器 → 纯C代码实现 → SIL联合仿真验证 → 性能分析，构建了一套完整的工业级速度环控制系统。
> 
> **与ODrive的关系**：本实现参考了ODrive controller.cpp的decay anti-windup、encoder.cpp的PLL速度估算、motor.cpp的增益计算等核心逻辑，并以模块化方式重新组织，增加了多种可选方案（Clamping/BackCalc/Decay AW, Direct Diff/M-T/Luenberger估算），更适合教学和工程参考。
> 
> **下一节预告**：[D04-位置环搭建与SIL验证](D04-位置环搭建与SIL验证.md) 将基于D02（电流环）和D03（速度环）的级联系统，添加位置环控制器和轨迹规划器。
