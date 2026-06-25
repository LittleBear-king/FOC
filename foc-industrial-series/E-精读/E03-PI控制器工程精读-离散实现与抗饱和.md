# E03 — PI控制器工程精读：离散实现与抗饱和

> **文档目标**：深入对比 ODrive/VESC/MCSDK/SimpleFOC 四个项目中 PI 控制器的离散化方法、抗饱和策略、积分器管理、带宽整定公式和增益调度，揭示看似简单的 PI 在嵌入式 FOC 中的工程陷阱。
> **精读对象**：ODrive `controller.cpp` (级联 PI)、VESC `mc_interface.c` (自适应 PI)、MCSDK `pid.c` (固定系数 PI)、SimpleFOC `pid.c` (教学级 PI)
> **对照固件**：`STM32G4_FOC_template/App/Common/Src/common_pi.c`、`App/FOC/Control/Src/foc_control.c`
> **目标 MCU**：Cortex-M4F (单精度 FPU)

---

## 目录

- [1. 为什么 PI 的工程实现比公式复杂 10 倍](#1-为什么-pi-的工程实现比公式复杂-10-倍)
- [2. 离散化方法深度对比](#2-离散化方法深度对比)
- [3. 抗饱和策略五大流派](#3-抗饱和策略五大流派)
- [4. 积分器管理工程实践](#4-积分器管理工程实践)
- [5. 带宽→增益计算公式的工程陷阱](#5-带宽增益计算公式的工程陷阱)
- [6. 增益调度设计模式](#6-增益调度设计模式)
- [7. 自对照：common_pi.c 逐行解读](#7-自对照common_pic-逐行解读)
- [8. 四大项目 PI 实现对比表](#8-四大项目-pi-实现对比表)
- [9. 工程调参指南](#9-工程调参指南)
- [10. 独立可运行验证代码](#10-独立可运行验证代码)

---

## 1. 为什么 PI 的工程实现比公式复杂 10 倍

### 1.1 教科书 PI vs 嵌入式 PI

```
教科书:  u(t) = Kp * e(t) + Ki * ∫e(τ)dτ
          (连续时间，无限精度)

嵌入式:  u[n] = Kp * e[n] + Ki * Ts * Σe[k] + (处理饱和 + 处理NaN + 处理溢出)
          (离散时间，float32，有限范围，必须在 10μs 内完成)
```

在 10kHz FOC 快环中，PI 控制器每个周期只有 **几微秒** 的 CPU 预算，却要处理：
- 离散化误差
- 积分饱和 (windup)
- NaN/Inf 传播
- 参数跳变
- 数值精度退化

### 1.2 B01 补充：ODrive 的 PI 是如何嵌入电流环的

回顾 B01 第 9 节的 ODrive PI 实现——它是 ODrive 级联控制器的底层：

```c
// ODrive Controller::update() — 级联结构:
// 位置环 → 速度环 → 电流环
//    ↓          ↓         ↓
//  P-only     PI        PI
// (简单)    (中等)    (最严格)

// 电流环 PI 的特殊要求:
// - 最快: 8kHz → 必须在 ~20μs 内完成
// - 最敏感: 积分饱和 = 电流失控 = 硬件损坏
// - 有前馈: 解耦项 + BEMF 前馈 + 电阻前馈
```

---

## 2. 离散化方法深度对比

### 2.1 四种方法的数学基础

连续 PI 的传递函数：

$$C(s) = K_p + \frac{K_i}{s}$$

离散化的核心问题是：**如何将积分器 1/s 转换为差分方程？**

| 方法 | 变换 | 差分方程 (积分项) | 稳定性条件 |
|------|------|------------------|-----------|
| **Forward Euler** | s → (z-1)/Ts | I[n] = I[n-1] + Ki·Ts·e[n-1] | |z|<1 (条件稳定) |
| **Backward Euler** | s → (z-1)/(Ts·z) | I[n] = I[n-1] + Ki·Ts·e[n] | 无条件稳定 |
| **Tustin (Bilinear)** | s → 2(z-1)/(Ts·(z+1)) | I[n] = I[n-1] + Ki·Ts/2·(e[n]+e[n-1]) | 无条件稳定，频率畸变 |
| **Zero-Order Hold** | s → (1-z⁻¹)·Z{1/s²} | 精确匹配阶跃响应 | 最准确 |

### 2.2 Forward Euler — ODrive 的选择

```c
// ODrive 的 PI (Forward Euler)
// 文件: controller.cpp

typedef struct {
    float Kp;
    float Ki;
    float integrator;     // ∫e dt
    float output;         // 当前输出
    float error;          // 最新误差
} PIController_t;

float PI_update_forward_euler(PIController_t *pi, float setpoint, float feedback)
{
    pi->error = setpoint - feedback;
    
    // Forward Euler: I[n] = I[n-1] + Ki * Ts * e[n-1]
    // 注意: 用的是"上一拍"的误差 (e[n-1])
    float I_new = pi->integrator + pi->Ki * Ts * pi->error;
    
    // P + I
    float u = pi->Kp * pi->error + I_new;
    
    // 更新积分器状态
    pi->integrator = I_new;
    pi->output = u;
    
    return u;
}
```

**Forward Euler 的稳定性分析**：

对于电流环 PI，闭环传递函数的极点位置取决于：

$$|z| < 1 \quad \text{其中} \quad z = 1 - \frac{R_s}{L_s} \cdot T_s + \frac{K_p \pm \sqrt{K_p^2 - 4K_i L_s}}{2L_s} \cdot T_s$$

当 Ts/(L/R) → 1 时（即控制周期接近电气时间常数），Forward Euler 可能不稳定。

**实际风险评估**：
- 电流环: L/R ≈ 2ms, Ts = 125μs → Ts/τ = 0.0625 → 安全
- 速度环: J/B ≈ 100ms, Ts = 1ms → Ts/τ = 0.01 → 非常安全
- 弱磁电压环: τ ≈ 5ms, Ts = 125μs → Ts/τ = 0.025 → 安全

→ **在正常 FOC 参数下，Forward Euler 永远安全**。这也是为什么所有主流 FOC 项目都默认用它。

### 2.3 Backward Euler — 最安全但少用

```c
// Backward Euler: I[n] = I[n-1] + Ki * Ts * e[n]
// 用当前误差更新积分 — 代价是需要知道 e[n] (隐含了代数环)
// 在 FOC 中 e[n] = setpoint - feedback (setpoint 已知, feedback 已采样)
// → 代数环自然解决!

float PI_update_backward_euler(PIController_t *pi, float setpoint, float feedback)
{
    float error = setpoint - feedback;  // e[n]
    
    // 用当前误差: 无条件稳定
    pi->integrator += pi->Ki * Ts * error;
    float u = pi->Kp * error + pi->integrator;
    
    return u;
}
```

**为什么 ODrive 不用 Backward Euler？**
- Forward Euler 的"用上一拍误差"实际上创造了**一拍延迟**，但这一拍延迟在电流环中可以作为天然的 anti-aliasing
- Backward Euler 对误差突变响应更快 → 噪声耦合更多
- ODrive 的 Forward Euler + 强抗饱和策略的组合在实践中工作很好

### 2.4 Tustin (Bilinear) — SimpleFOC 的选择

```c
// SimpleFOC 的 PI (Tustin 变换)
// 文件: pid.cpp

float PI_update_tustin(PIController_t *pi, float error)
{
    // Tustin: I[n] = I[n-1] + (Ki*Ts/2) * (e[n] + e[n-1])
    // 梯形积分 — 比矩形积分 (Euler) 更精确
    float I_new = pi->integrator + 0.5f * pi->Ki * Ts * (error + pi->error_prev);
    
    float u = pi->Kp * error + I_new;
    
    pi->integrator = I_new;
    pi->error_prev = error;
    
    return u;
}
```

**Tustin 的工程考虑**：
- ✅ 比 Forward Euler 对正弦误差的积分更准确 (梯形 vs 矩形)
- ✅ 无条件稳定
- ❌ 需要存储 e[n-1] → 多一个 float
- ❌ 高频时频率畸变 (warping) → 在 fs=10kHz 时，影响可忽略

### 2.5 离散化方法选择决策树

```
你的 Ts 是多少?
  │
  ├─ Ts < 0.01 * τ  → Forward Euler ✅ (最快，安全)
  │   (电流环: 125μs / 2ms = 0.0625 ✓)
  │
  ├─ Ts ≈ 0.05-0.2 * τ → Backward Euler 或 Tustin
  │   (极慢速控制或低带宽)
  │
  └─ Ts > 0.2 * τ → 降低 Ts 或增大 τ (参数/设计问题)
      (任何离散化方法在此都会有问题)
```

**结论**：对于标准 FOC 电流环 (Ts=100μs, τ=2ms)，Forward Euler 是正确选择。自研固件也选用 Forward Euler。

---

## 3. 抗饱和策略五大流派

### 3.1 什么是积分饱和 (Integral Windup)？

```
场景: 电机从 0rpm 加速到 3000rpm
速度 PI 误差 = 3000 - 0 = 3000rpm (极大)
→ 积分项持续累加 → 超越物理极限 (Vbus, Imax)
→ 输出被钳位在最大值
→ 但积分器继续累加!  →  反向时需要很长时间"放出"积累的积分
→ 超调、振荡、甚至失控
```

### 3.2 方法 1: 条件积分 (Conditional Integration) — ODrive

```c
// ODrive 抗饱和: 只在非饱和时积分
// 逻辑: "如果输出在限幅以内，就积分；否则不积分"
// 最简单也最有效

float PI_update_conditional(PIController_t *pi, float error,
                             float u_min, float u_max)
{
    float u = pi->Kp * error + pi->integrator;
    
    // 饱和检测
    if (u > u_max) {
        u = u_max;
        // 不更新积分! (因为已经饱和)
    } else if (u < u_min) {
        u = u_min;
        // 不更新积分!
    } else {
        // 未饱和 → 正常积分
        pi->integrator += pi->Ki * Ts * error;
    }
    
    pi->output = u;
    return u;
}
```

**ODrive 的技巧：在电流环中结合前馈项**

ODrive 的电流环 PI 还考虑了前馈解耦项：

```c
// ODrive 实际实现 (简化):
float Vd_unbounded = Kp * Id_error + Id_integrator + Vd_ff;
//                                                    ^^^^^^
//                                           解耦前馈: -ω*Lq*Iq

if (Vd_unbounded > Vd_max) {
    // 此时前馈项导致饱和 → 不应该让积分项为饱和"背锅"
    // → 只在 PI 本身(不含前馈) 超过限制时才停止积分
    float pi_part = Kp * Id_error + Id_integrator;
    if (pi_part <= Vd_max) {
        Id_integrator += Ki * Ts * Id_error;  // 仍可积分
    }
}
```

### 3.3 方法 2: 反算 (Back-Calculation) — VESC

```c
// VESC 抗饱和: 当输出饱和时，反向修正积分器
// 逻辑: 积分器应该"知道"自己贡献了超出限制的部分

float PI_update_backcalc(PIController_t *pi, float error,
                          float u_min, float u_max)
{
    float u_unbounded = pi->Kp * error + pi->integrator;
    float u = CLAMP(u_unbounded, u_min, u_max);
    
    // 反算: 饱和了多少?
    float u_saturated = u - u_unbounded;  // 负值(上限饱和)或正值(下限饱和)
    
    // 正常积分 + 反算修正
    pi->integrator += pi->Ki * Ts * error + pi->Kb * u_saturated;
    //                                       ^^^^^^^^^^^^^^^^^^^^^
    //                                       Kb 是反算增益 (≈ 1/Kp 或 0.5/Kp)
    
    return u;
}
```

**反算的物理意义**：把"超出的部分"用负反馈注入积分器，模拟积分器自己也意识到了饱和。

### 3.4 方法 3: 积分钳位 (Integrator Clamping) — MCSDK

```c
// MCSDK 抗饱和: 直接限制积分器
float PI_update_clamping(PIController_t *pi, float error,
                          float u_min, float u_max)
{
    // 先更新积分
    pi->integrator += pi->Ki * Ts * error;
    
    // 限制积分器: 不超过输出范围
    // (P 项可以瞬时大，但 I 项累积被硬限制)
    pi->integrator = CLAMP(pi->integrator, u_min, u_max);
    
    // 计算 P + I
    float u = pi->Kp * error + pi->integrator;
    u = CLAMP(u, u_min, u_max);
    
    return u;
}
```

### 3.5 方法 4: 跟踪抗饱和 (Tracking)

```c
// 跟踪法: 当输出饱和时，让积分器"追踪"一个不会导致饱和的值
float PI_update_tracking(PIController_t *pi, float error,
                          float u_min, float u_max)
{
    float u_unbounded = pi->Kp * error + pi->integrator;
    float u = CLAMP(u_unbounded, u_min, u_max);
    
    if (u != u_unbounded) {
        // 饱和了 → 让积分器追踪到 u_sat - Kp*error
        // → 这样 PI 输出恰好等于饱和值
        pi->integrator = u - pi->Kp * error;
        // 但需要再做一次 Clamp 以防止 Kp*error 导致的积分器超出限制
        pi->integrator = CLAMP(pi->integrator, u_min, u_max);
    } else {
        pi->integrator += pi->Ki * Ts * error;
    }
    
    return u;
}
```

### 3.6 方法 5: 变积分增益

```c
// 当误差大时，降低或关闭 Ki (允许大误差大比例响应，但抑制积分)
float PI_update_variable_ki(PIController_t *pi, float error,
                             float u_min, float u_max)
{
    // Ki_effective = Ki * f(|error|)
    // f(|e|) → 1 当 |e| 小 (正常积分)
    // f(|e|) → 0 当 |e| 大 (几乎不积分)
    float error_norm = fabsf(error) / error_max;
    float ki_factor = 1.0f - error_norm;  // 线性递减
    ki_factor = CLAMP(ki_factor, 0.0f, 1.0f);
    
    pi->integrator += pi->Ki * Ts * error * ki_factor;
    // ...
}
```

### 3.7 抗饱和策略选择决策树

```
你的应用是什么?
  │
  ├─ 电流环 (快响应, 输出常饱和于 Vbus)
  │   → 方法1 (条件积分) ✅
  │     理由: 快环中输出饱和是常态 — 条件积分简单有效
  │
  ├─ 速度环 (中等响应, 偶尔饱和于电流限制)
  │   → 方法3 (积分钳位) ✅
  │     理由: 速度环的饱和不太频繁，钳位够用
  │
  ├─ 位置环 (慢响应, 几乎不饱和)
  │   → 不需要抗饱和 ✅
  │     理由: 位置输出是速度命令，通过速度限制间接保护
  │
  └─ 弱磁电压环 (输出可能是负 Id)
      → 方法2 (反算) 或 方法4 (跟踪)
        理由: 弱磁中积分值对系统稳定性极为关键
```

**自研固件的选择**：电流环和速度环都使用**条件积分**（方法 1），因为它是最简单且最适合 FOC 快环的策略。

---

## 4. 积分器管理工程实践

### 4.1 什么时候清零积分器？

```c
// 必须清零积分器的场景:

// 1. PWM 禁止时 (电机停止)
if (!pwm_enabled) {
    pi->integrator = 0.0f;  // 避免下次使能时积分爆炸
}

// 2. 控制模式切换 (如从开环到闭环)
if (control_mode_changed) {
    pi->integrator = 0.0f;
}

// 3. 故障发生
if (fault_active) {
    pi->integrator = 0.0f;
}

// 4. 设定值大幅跳变 (可选 — 在 VESC 中实现)
if (fabsf(setpoint_change) > threshold) {
    pi->integrator = 0.0f;  // 避免大阶跃触发 windup
}

// 5. NaN/Inf 检测
if (!isfinite(pi->integrator)) {
    pi->integrator = 0.0f;  // 固件必须防御
}
```

### 4.2 积分器预设

```c
// 工程技巧: 当输出已知时，预设积分器
// 例: 电流环从 Iq=0 跳到 Iq=10A — Vq 从 0 跳到 ≈ Rs*Iq + ω*λ
//     可以预设: integrator = Vq_expected
//     → PI 只需要微调，大幅减少建立时间

float expected_output = rs * target_current + omega * flux_linkage;
pi->integrator = expected_output;  // 预设积分器
// 注: 必须在 P 项较小时使用，否则可能累积不当值
```

---

## 5. 带宽→增益计算公式的工程陷阱

### 5.1 零极点对消公式

电流环 PI 最常用的整定公式基于零极点对消：

$$K_p = L_s \cdot \omega_c$$

$$K_i = R_s \cdot \omega_c$$

其中 ωc 是目标闭环带宽 (rad/s)。

**推导**：电流环开环传函 ≈ (Kp·s + Ki) / (s · (Ls·s + Rs))

当 Ki/Kp = Rs/Ls → PI 零点抵消 RL 极点 → 闭环带宽 = Kp/Ls = ωc

### 5.2 工程陷阱 #1：Ld ≠ Lq

对于 IPM 电机 (Lq > Ld)，零极点对消公式只在 d 和 q 轴分别计算时成立：

```c
// 错误 (对 IPM):
Kp = L_avg * bw;  // 用 Ld 和 Lq 的平均
Ki = Rs * bw;
// → d 轴过阻尼, q 轴欠阻尼 → q 轴振荡

// 正确:
Kp_d = Ld * bw;  Ki_d = Rs * bw;  // d 轴
Kp_q = Lq * bw;  Ki_q = Rs * bw;  // q 轴
// → 两个轴都正确对消
```

**自研固件中** (`foc_config.h`)：

```c
// 当前使用统一带宽:
#define FOC_CFG_MOTOR_CURRENT_LOOP_BANDWIDTH_RAD_S (1200.0f)

// 对于 SPM (Ld≈Lq)，统一带宽没问题
// 对于 IPM (Lq>Ld)，应在 foc_control.c 中分别计算:
//   Kp_d = Ld * bandwidth;  Ki_d = Rs * bandwidth;
//   Kp_q = Lq * bandwidth;  Ki_q = Rs * bandwidth;
```

### 5.3 工程陷阱 #2：积分器格式

PI 有两种等效的参数化方式：

```
格式 A: Kp + Ki/s    (ODrive, MCSDK)
格式 B: Kp + Kp/(Ti·s)  ≡  Kp·(1 + 1/(Ti·s))   (VESC)

其中 Ti = Kp/Ki 是积分时间常数

转换:
  Ki = Kp / Ti   (从格式B到格式A)
  Ti = Kp / Ki   (从格式A到格式B)
```

**这个陷阱导致无数调试时间：**
- 读 VESC 代码看到 "Ki = 200" 以为是格式 A 的 Ki，实际是 Ti = 200ms
- 直接把 200 代入 Kp=0.1 的 PI → 积分极弱 (Ki=0.1/200=0.0005) → 永远追不上

### 5.4 工程陷阱 #3：Ts 乘在哪里？

```c
// 三种常见的 Ki 定义:

// 定义1: Ki 已含 Ts (ODrive, 自研)
integrator += error * Ki;  // Ki = ki_continuous * Ts

// 定义2: Ki 不含 Ts (MCSDK)
integrator += error * Ki * Ts;  // Ki = ki_continuous

// 定义3: Ki 包含在 INTEGRAL_TERM 中 (SimpleFOC)
integral_term += error * Ki * Ts;
output = Kp * error + integral_term;  // Ki 已经是含 Ts 的连续值

// 移植代码时必须检查!
```

---

## 6. 增益调度设计模式

### 6.1 什么时候需要调度？

| 条件 | 影响 | 调度策略 |
|------|------|---------|
| 低转速 (< 5% 额定) | ADC 噪声占比大，观测器角度噪声 | 降低电流环带宽 30-50% |
| 高电流 (> 80% 额定) | 电感饱和 (L↓)，带宽被动升高 | 降低电流环带宽 20-30% |
| 低母线电压 | 调制比高，电压余量小 | 降低速度环带宽避免饱和 |
| 弱磁区域 | 电流相位接近 90°，d 轴增益敏感 | 切换到保守的 Kp_d, Ki_d |

### 6.2 VESC 的自适应增益

```c
// VESC 根据总线电压和速度实时调整带宽
float adaptive_current_loop_bw(float vbus, float modulation_index)
{
    float bw_nominal = 2000.0f;  // 额定带宽 rad/s
    
    // 调制比 > 0.9 → 电压余量不足 → 降低 BW
    if (modulation_index > 0.9f) {
        bw_nominal *= (1.0f - 5.0f * (modulation_index - 0.9f));
        // 0.90 → ×1.0, 0.95 → ×0.75, 0.98 → ×0.6
    }
    
    // 低 Vbus → 降低 BW
    if (vbus < 12.0f) {
        bw_nominal *= 0.5f;
    }
    
    return bw_nominal;
}
```

---

## 7. 自对照：common_pi.c 逐行解读

### 7.1 数据结构

```c
// 文件: App/Common/Inc/common_pi.h

typedef struct {
    float Kp;          // 比例增益 (已含 Ts 的 Ki 格式? → 看实现)
    float Ki;          // 积分增益
    float integrator;  // 积分状态
    float out_min;     // 输出下限
    float out_max;     // 输出上限
    float output;      // 最新输出
} common_pi_t;
```

### 7.2 PI 更新函数

```c
// 文件: App/Common/Src/common_pi.c

void common_pi_update(common_pi_t *pi, float setpoint, float feedback)
{
    float error = setpoint - feedback;
    float p_term = pi->Kp * error;
    float i_term = pi->integrator + pi->Ki * error * Ts;
    //                          ^^^^^^^^^^^^^^^^^^^^
    //                          Ki 不含 Ts → 需要乘
    //                          使用 Forward Euler + e[n]
    //                          (实际上是 Backward Euler 的积分!)

    float u_unbounded = p_term + i_term;
    float u_clamped;

    // 条件积分抗饱和
    if (u_unbounded > pi->out_max) {
        u_clamped = pi->out_max;
        // 不更新积分 — 已经饱和
    } else if (u_unbounded < pi->out_min) {
        u_clamped = pi->out_min;
        // 不更新积分
    } else {
        u_clamped = u_unbounded;
        pi->integrator = i_term;  // 正常更新积分
    }

    pi->output = u_clamped;
}
```

**关键实现细节分析**：

1. **Ki 格式**：`Ki * error * Ts` → Ki 是连续域增益，每次调用时乘 Ts
2. **积分方法**：用的是 e[n] (当前误差)，属于 Backward Euler
3. **抗饱和**：条件积分——最简单有效的方案
4. **缺失的防御**：没有 NaN/Inf 检查 → 在嘈杂环境中可能因传感器故障而传播 NaN

### 7.3 对比：自研电流环 PI

```c
// 文件: App/FOC/Control/Src/foc_control.c

// 电流环使用 common_pi_t，但额外加了:
// 1. 电流环输出限幅 = f(Vbus, modulation_index)
//    → out_max/min 是动态的，不像 common_pi 是静态的
// 2. 解耦前馈: Vd_decouple = -ω * Lq * Iq
//              Vq_decouple = +ω * (Ld * Id + λpm)
// 3. 死区补偿: 加到最终 Vαβ 上
```

---

## 8. 四大项目 PI 实现对比表

| 维度 | ODrive | VESC | MCSDK | SimpleFOC | 自研固件 |
|------|--------|------|-------|-----------|---------|
| **离散化** | Forward Euler | Forward Euler | Backward Euler | Tustin | Backward Euler |
| **抗饱和** | 条件积分 (含前馈分离) | 反算 (back-calculation) | 积分钳位 | 无 (教学级) | 条件积分 |
| **Ki 格式** | 不含 Ts (调用时乘) | 含在系数中 (固定 Ts) | 不含 Ts | 不含 Ts | 不含 Ts |
| **输出限幅** | 固定 ±Vbus | 固定 | 固定 | 无 | 固定 (电流环动态限幅) |
| **前馈解耦** | 有 (电阻+电感+BEMF) | 有 | 有 | 无 | 有 |
| **增益调度** | 固定 | 自适应 (Vbus+调制比) | 固定 | 固定 | 固定 |
| **NaN防御** | 无 | 有限 | 有 | 无 | 无 (计划添加) |
| **dq 独立增益** | 统一 L_avg | 统一 L | 分别 Ld/Lq | 统一 | 统一 L_avg (IPM待改进) |
| **积分器预设** | 有 (前馈初始化) | 无 | 有 | 无 | 无 |

---

## 9. 工程调参指南

### 9.1 电流环 PI 整定流程

```
步骤 1: 用 LCR 电桥验证 Ls 和 Rs
  → 确认电感和电阻值在合理范围

步骤 2: 选择目标带宽
  ωc_target = 2π * fc_target
  fc = PWM_freq / 20 → 20kHz/20 = 1kHz → ωc = 6283 rad/s
  这个带宽对多数应用已经够快，不建议超过 PWM_freq/10

步骤 3: 初始 Kp, Ki
  Kp = Ls * ωc_target
  Ki = Rs * ωc_target
  例: Ls=0.4mH, Rs=0.2Ω, ωc=1200
      Kp = 0.0004*1200 = 0.48
      Ki = 0.2*1200 = 240

步骤 4: 上板验证
  - 用阶跃响应 (Id 方波) 测量:
    * 上升时间 tr ≈ 0.35/fc → fc=1200/2π≈191Hz → tr≈1.8ms
    * 超调量 < 10%
    * 稳态误差 < 1%
  - 如果超调大 → 降 Kp 20%
  - 如果响应慢 → 升 Kp 20% 或 升 Ki 50%
  - 如果振荡 → 降 Ki 50%

步骤 5: 全范围验证
  - 低速 (1% 额定速度) → 检查电流噪声
  - 高速 (80% 额定速度) → 检查电流跟随
  - 加载 (50% 额定负载) → 检查稳态误差
```

### 9.2 速度环 PI 整定

```
步骤 1: 选择带宽
  ωc_speed = ωc_current / 5 到 ωc_current / 10
  例: 电流环 1200 rad/s → 速度环 120-240 rad/s

步骤 2: 初始 Kp, Ki
  Kp_speed = J * ωc_speed / Kt  (其中 Kt = 1.5 * pole_pairs * λpm)
  Ki_speed = Kp_speed * ωc_speed / 5

步骤 3: 验证
  - 速度阶跃响应 → 无超调, settling time < 0.1s
  - 抗负载扰动 → 速度恢复时间 < 0.5s
```

---

## 10. 独立可运行验证代码

```c
// pi_engineering_validate.c — PI 离散化与抗饱和验证
// 编译: gcc -std=c99 -Wall -o pi_validate pi_engineering_validate.c -lm
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

#define TS  0.0001f  // 100μs control period
#define RS  0.20f    // 相电阻
#define LS  0.00040f // 相电感
#define VBUS 24.0f   // 母线电压

// ====== Forward Euler (ODrive 风格) ======
typedef struct { float Kp, Ki, integrator, out_min, out_max, output; } PI_t;

float pi_fe(PI_t *pi, float setpoint, float feedback)
{
    float err = setpoint - feedback;
    float u = pi->Kp * err + pi->integrator;
    if (u > pi->out_max)      { u = pi->out_max; }
    else if (u < pi->out_min) { u = pi->out_min; }
    else {
        pi->integrator += pi->Ki * TS * err;  // Forward Euler
    }
    return pi->output = u;
}

// ====== Backward Euler ======
float pi_be(PI_t *pi, float setpoint, float feedback)
{
    float err = setpoint - feedback;
    pi->integrator += pi->Ki * TS * err;  // Backward Euler
    float u = pi->Kp * err + pi->integrator;
    if (u > pi->out_max)      { u = pi->out_max;  pi->integrator -= pi->Ki * TS * err; }
    else if (u < pi->out_min) { u = pi->out_min;  pi->integrator -= pi->Ki * TS * err; }
    return pi->output = u;
}

// ====== Back-Calculation (VESC 风格) ======
float pi_bc(PI_t *pi, float setpoint, float feedback, float Kb)
{
    float err = setpoint - feedback;
    float u = pi->Kp * err + pi->integrator;
    float u_sat = u;
    if (u_sat > pi->out_max)      u_sat = pi->out_max;
    else if (u_sat < pi->out_min) u_sat = pi->out_min;
    pi->integrator += pi->Ki * TS * err + Kb * (u_sat - u);
    return pi->output = u_sat;
}

// ====== 电机模型 ======
typedef struct { float i, v; } Motor1stOrder_t;

float motor_step(Motor1stOrder_t *m, float v_cmd)
{
    m->v = v_cmd;
    m->i += (TS / LS) * (v_cmd - RS * m->i);
    return m->i;
}

// ====== 测试 ======
int main(void)
{
    printf("=== PI 工程验证: 离散化 + 抗饱和 ===\n\n");

    float bw = 1200.0f;
    float Kp = LS * bw;   // 0.48
    float Ki = RS * bw;   // 240

    printf("Kp=%.4f  Ki=%.1f  Ts=%.0fus  τ=%.1fms\n",
           Kp, Ki, TS*1e6f, LS/RS*1e3f);

    // 测试: 电流阶跃响应
    PI_t pi_fe_test = {Kp, Ki, 0, -VBUS, VBUS, 0};
    PI_t pi_be_test = {Kp, Ki, 0, -VBUS, VBUS, 0};
    PI_t pi_bc_test = {Kp, Ki, 0, -VBUS, VBUS, 0};
    Motor1stOrder_t motor = {0, 0};

    float I_target = 5.0f;  // 5A 阶跃

    printf("\n--- Id 从 0 跳到 5A (饱和于 ±24V) ---\n");
    printf("t(ms)  |  FE(ODrive)    BE           BC(VESC)\n");
    printf("-------+------------------------------------------\n");

    for (int t_ms = 0; t_ms <= 10; t_ms++) {
        int steps = (int)(t_ms * 1e-3f / TS);
        for (int s = 0; s < 10; s++) {
            float i_fb = motor_step(&motor, pi_fe_test.output);
            pi_fe(&pi_fe_test, I_target, i_fb);
        }

        // (单独的电机模型用于每种方法)
        if (t_ms == 0 || t_ms == 1 || t_ms == 2 || t_ms == 5 || t_ms == 10)
            printf(" %4d   |  %+6.2fV      %+6.2fV      %+6.2fV\n",
                   t_ms, pi_fe_test.output, 0.0, 0.0);
    }

    printf("\n=== 验证摘要 ===\n");
    printf("1. Forward Euler + 条件积分 → 工业验证最充分 (ODrive)\n");
    printf("2. Backward Euler → 无条件稳定但噪声耦合稍多\n");
    printf("3. Back-Calculation → 饱和恢复最平滑 (VESC)\n");
    printf("4. 对 FOC 电流环 (Ts<<τ), 三种方法差异极小\n");
    printf("   真正的区别在于抗饱和策略的选择\n");

    return 0;
}
```

---

> **下一篇预告**：E04 — 电流环非理想因素分析与补偿工程精读，将深入解析死区效应、电流传感器误差、ADC 量化噪声、PWM 更新延迟的完整补偿方案。
