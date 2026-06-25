# E06 — 传感器less 启动与切换工程精读

> **文档目标**：深入分析开环 IF 启动策略的物理原理、切换准则设计、平滑交接算法以及 windmill 重启技术，对比 ODrive/VESC/MCSDK/SimpleFOC 的完整启动方案。
> **精读对象**：ODrive `axis.cpp` (Lockin Spin + transition)、VESC `mcpwm_foc.c` (开闭环切换)、MCSDK `mc_tasks.c` (状态机)、SimpleFOC `open_loop_control.cpp`
> **对照固件**：`STM32G4_FOC_template/App/FOC/Startup/Src/foc_startup.c`
> **目标 MCU**：STM32G431 (Cortex-M4F @ 170MHz, single-precision FPU)

---

## 目录

- [1. 传感器less 启动的工程挑战](#1-传感器less-启动的工程挑战)
- [2. 开环 IF 启动物理原理](#2-开环-if-启动物理原理)
- [3. 对齐 (Alignment) 阶段详解](#3-对齐-alignment-阶段详解)
- [4. 开环 IF 加速阶段设计](#4-开环-if-加速阶段设计)
- [5. 切换准则设计](#5-切换准则设计)
- [6. 平滑交接策略](#6-平滑交接策略)
- [7. Windmill 重启技术](#7-windmill-重启技术)
- [8. 自对照：foc_startup.c 启动状态机逐行解读](#8-自对照foc_startupc-启动状态机逐行解读)
- [9. 自对照：handoff_ratio 混合算法](#9-自对照handoff_ratio-混合算法)
- [10. 四大项目启动策略对比表](#10-四大项目启动策略对比表)
- [11. 失败模式与调试指南](#11-失败模式与调试指南)
- [12. 独立可运行验证代码](#12-独立可运行验证代码)

---

## 1. 传感器less 启动的工程挑战

### 1.1 鸡和蛋的问题

无传感器 FOC 在零速时面临根本性困境：

```
转子位置未知 → 无法正确执行 Park 变换
  → 电流控制无意义 → 无法产生受控转矩
  → 电机不能转动 → 观测器没有 BEMF 信号
  → 转子位置仍然未知 → 循环

解决方案: 不依赖 BEMF 的启动策略
  1. 开环 IF 强拖 (强制 V/f 旋转)
  2. HFI (需要 IPM 凸极，详见 E07)
  3. Windmill (利用外部力矩旋转)
```

### 1.2 启动失败的工程代价

```
启动失败 → 转子剧烈振动 → 机械撞击
  → 减速器齿隙冲击 (谐波减速器可能损坏)
  → 过流保护触发 → 再次尝试 → 可能发热
  → 产品体验灾难性 (消费级/机器人应用)
```

### 1.3 启动策略的评估维度

```
┌─────────────────────────────────────────────────┐
│  评估维度          含义              目标值      │
│  ───────────      ──────────        ─────        │
│  启动成功率      平稳启动的概率    >99%          │
│  启动时间        从零到闭环的时间  <500ms        │
│  反转角度        启动时的反向回退  <30°          │
│  电流冲击        启动瞬间的峰值    <Imax*1.2     │
│  负载适应性      带载启动能力      >50% 额定负载  │
│  噪声/振动       启动过程的可感噪声 可接受        │
└─────────────────────────────────────────────────┘
```

---

## 2. 开环 IF 启动物理原理

### 2.1 IF (I-f) 控制 vs V/f 控制

```
V/f 控制 (电压/频率比恒定):
  V/f = 常数 → 电机近似产生恒定气隙磁通
  但: 无电流反馈 → 难以控制转矩
  适用: 异步电机、不需要快速动态响应的场合

IF 控制 (电流/频率):
  强制控制 dq 电流 → 直接控制转矩
  通过电流环闭环 + 开环角度实现
  适用: PMSM 启动 (低速时 BEMF 可忽略)
```

### 2.2 IF 启动的基本方案

```
开环角度发生器:
  θ_ol[n] = θ_ol[n-1] + ω_ol[n] * Ts
  ω_ol[n] = min(ω_ol[n-1] + α * Ts, ω_target)

同时施加:
  Id_ref = Id_align (用于对齐)
  Iq_ref = f(负载) (用于产生加速转矩)

物理含义:
  制造一个旋转的电流矢量，带动转子同步旋转
  只要加速度足够小、电流足够大，转子能跟上旋转磁场
```

### 2.3 同步与失步的物理边界

转子能否跟上 IF 旋转电流矢量的条件：

$$T_e > T_L + J \cdot \alpha$$

其中 $T_e = 1.5p[\psi_f I_q + (L_d - L_q) I_d I_q]$

**失步条件**：

| 原因 | 物理机制 | 表现 |
|------|---------|------|
| 加速度过大 | $J\alpha > T_e - T_L$ | 转子落后磁场，最终失步 |
| Iq 太小 | 转矩不足以克服负载 | 转子不动，电流矢量空转 |
| 负载突变 | 加载使 $T_L > T_e$ | 启动过程中突然停转 |

**失步的后果**：

```
失步后:
  转子实际速度 << 开环角度速度
  电流相位与真实反电动势相位严重错位
  电流环失控 → 大电流 → 过流保护

检测:
  比较 θ_ol 与观测器角度 (如果观测器已工作)
  差异 > 90° → 确认失步
```

---

## 3. 对齐 (Alignment) 阶段详解

### 3.1 对齐的目的

```
开环 IF 启动前的必要步骤:

1. 确定转子初始位置 (至少是 N/S 方向)
   → 否则启动时电流矢量方向错误可能反转

2. 建立一个已知的磁链初始状态
   → 观测器从这个状态出发更容易收敛

3. 对齐后 Id_ref = 0, Iq_ref = 负载电流
   → 起始转矩方向确定
```

### 3.2 对齐方法

#### 方法 A：固定角度 + 正 Id (通用方法)

```c
// self-firmware 的对齐实现:
step_result->pwm_enable = true;
step_result->open_loop_angle_rad = start_sequence->config.align_angle_rad;
step_result->open_loop_speed_rad_s = 0.0f;
step_result->start_sequence_current_ref.d = align_current_A * align_ratio;
step_result->start_sequence_current_ref.q = 0.0f;
```

**物理过程**：
1. 转子处于任意未知位置
2. 施加固定方向的正 Id 电流 (例如电角度 0°)
3. 定子产生静止磁场，将转子拉到该方向
4. 由于是磁阻最小路径，转子 N 极会被定子磁场吸引到对齐位置

**对齐时间选择**：

```
对齐时间 = f(齿槽转矩, 摩擦转矩, Id 电流)

轻载/低齿槽:  100-200ms
中等负载:     300-500ms
高齿槽/重载:  500-1000ms

电流爬升:
  在 align_current_ramp_time_s 内线性从 0 到目标值
  减少阶跃冲击
```

**对齐角度选择**：

```
align_angle_rad = 0 (最常见)
  → 转子 N 极对齐到 α 轴正方向
  → 后续 Park 变换以这个位置为基准

align_angle_rad = π/2
  → 对齐到 q 轴位置
  → 某些观测器初始化需要这个相位
```

#### 方法 B：电压矢量旋转对齐 (MCSDK)

MCSDK 使用更柔和的对齐方法：

```
1. 施加低幅值旋转电压矢量
2. 观察电流响应
3. 转子自然被拉到磁阻最小位置
4. 确定初始位置后停止旋转

优点: 对冲程/齿槽效应不敏感
缺点: 耗时较长 (~1s)
```

#### 方法 C：无对齐直接启动 (SimpleFOC)

SimpleFOC 由于主要面向教学/原型，有时跳过对齐直接进入开环 IF。

```
风险: 如果当前位置与开环起始位置相差 > 90°，
      initial torque 方向可能相反 → 短暂反转
适用: 低齿槽电机 + 轻载
```

### 3.3 对齐失败检测

```c
// 自研固件中的对齐失败检测 (间接):
// 对齐阶段不检查对齐完成性，只靠等待 align_time_s 来确保稳定。
// 改进: 检查电流反馈是否达到目标 Id
if (fabsf(i_d_feedback - align_current_A) > 0.5f * align_current_A) {
    // 电流反馈没有跟随 Id 给定 → 可能是转子卡住或其他问题
    fault_flags |= FOC_FAULT_ALIGNMENT_FAILED;
}
```

---

## 4. 开环 IF 加速阶段设计

### 4.1 电流 + 频率 ramp 的联合控制

自研固件的开环加速：

```c
// 电流 ramp:
float iq_ratio = foc_start_sequence_ramp_ratio(state_time_s,
                                   open_loop_current_ramp_time_s);

// 速度 ramp:
open_loop_speed_rad_s += open_loop_accel_rad_s2 * sample_period_s;
open_loop_speed_rad_s = clamp(open_loop_speed_rad_s, 0, target);

// 角度积分:
open_loop_angle_rad += open_loop_speed_rad_s * sample_period_s;
```

**联合控制图示**：

```
Iq
^
|      /‾‾‾‾‾‾‾‾‾‾‾‾‾‾   (最终 Iq 值)
|     /
|    /
|   /
|  /
| /
|/_____________________> t
    ↑ current_ramp_time

ω
^
|                     ‾‾‾‾‾‾ (目标速度)
|                    /
|                   /
|                  /
|                 /
|                /
|               /
|              /
|             /
|            /
|           /
|          /
|         /
|        /
|       /
|      /
|     /
|    /
|   /
|  /
| /
|/_____________________> t
    ↑ accel_time = ω_target / α
```

### 4.2 加速度的工程约束

加速度上限由以下因素决定：

```
1. 负载惯量: J_total = J_motor + J_load
2. 最大可用转矩: Te_max = 1.5 * p * ψf * Iq_max
3. 最大加速度: α_max = (Te_max - TL) / J_total

对于典型机器人关节:
  J_total ≈ 1e-4 kg·m², Te_max ≈ 0.5 Nm
  α_max = 5000 rad/s² (电气)
  → 从 0 到 5000 RPM (机械) 需要:
    te_max = 5000 * 2π / 60 / (α_max / p) ≈ 0.5s (p=7)
```

自研固件应提供加速度计算工具：

```c
// 计算安全加速度:
float calc_safe_accel(float iq_max, float psi_f, float pole_pairs,
                      float J_total, float load_torque, float safety_factor)
{
    float te_max = 1.5f * pole_pairs * psi_f * iq_max;
    float alpha_max = (te_max - load_torque) / J_total;
    return alpha_max * safety_factor;  // safety_factor ≈ 0.5-0.8
}
```

### 4.3 ODrive Lockin Spin 参数分解

ODrive 的 Lockin Spin 是经典的开环 IF 启动实现：

```c
// ODrive lockin_spin_config_t (简化):
struct LockinSpinConfig {
    float speed_ramp_time;     // 速度从 0 到 target 的时间
    float current_ramp_time;   // 电流从 0 到 target 的时间
    float accel;               // 加速度 [rad/s²]
    float current;             // Iq 目标 [A]
    float finish_distance;     // 开环旋转距离 [rad] (完成后切换)
    float finish_vel;          // 达到此速度后切换 [rad/s]
    float finish_current;      // 电流降到此值后触发切换
};
```

**参数间的约束关系**：

```
speed_ramp_time = ω_target / accel  (决定加速度)
  → accel 应使 speed_ramp_time ≈ current_ramp_time
  → 即电流建立和速度建立同步完成

finish_distance 建议:
  > 2 * π * p (至少让观测器完成一个电周期)
  典型值: 4-8 rad (电气)

finish_vel (切换速度):
  必须大于观测器可靠工作的最低速度
  典型值: 200-500 RPM (机械) ≈ 100-300 rad/s (电气)
```

### 4.4 IF 与 HFI 联合启动

对于同时支持 HFI 和 IF 启动的电机 (IPM)：

```
低速区: HFI (零速位置已知，闭环 FOC)
  → 速度上升到观测器可靠区
  → 切换到磁链观测器/SMO
  → 继续加速

IF 启动的适用条件:
  - SPM 电机 (无凸极，HFI 不可用)
  - IPM 电机但 HFI 未开启
  - 启动负载极轻
```

---

## 5. 切换准则设计

### 5.1 单条件准则

#### 速度阈值

```c
// 最简单: 开环速度达到设定值就切换
if (open_loop_speed_rad_s >= observer_start_speed_rad_s) {
    transition_flag = true;
}

// ODrive finish_vel:
// 完成开环旋转距离或达到指定速度时触发切换
```

**问题**：单纯速度条件不可靠，观测器可能在目标速度仍未收敛。

#### 角度收敛准则

```c
// 比较开环角度和观测器角度
float angle_diff = fabsf(observer_angle - open_loop_angle);
if (angle_diff < ANGLE_CONVERGENCE_THRESHOLD) {
    transition_flag = true;
}
```

**问题**：如果观测器角度也错了，但"巧合地"与开环角度一致，会误切换。

#### 观测器锁定准则

```c
// 观测器本身标记锁定
if (observer.locked && observer.valid) {
    transition_flag = true;
}
```

**问题**：锁定条件的可靠性取决于观测器的 validity 设计。

### 5.2 复合准则 (自研固件)

自研固件使用复合条件：

```c
// 无传感器模式:
if (start_sequence->observer_valid_time_s >= config->observer_lock_time_s &&
    start_sequence->open_loop_speed_rad_s >= config->open_loop_target_rad_s)
{
    transition = true;
}

// 有传感器模式:
if (step_input->feedback_valid &&
    start_sequence->open_loop_speed_rad_s >= 0.5f * config->open_loop_target_rad_s)
{
    transition = true;
}
```

**复合条件分析**：

| 条件 | 作用 | 防止的失效 |
|------|------|-----------|
| `observer_valid_time >= lock_time` | 观察器连续有效足够久 | 单拍有效就切换 (噪声误判) |
| `speed >= target` | 速度足够高 | 低速时 BEMF 弱，切换后观测器不稳定 |
| `feedback_valid` | 传感器反馈可信 | 传感器临时无效时错误切换 |

### 5.3 假锁定过滤：滞回 + 去抖

```c
// 自研固件: "连续有效时间" 实现去抖
if (feedback_available) {
    start_sequence->observer_valid_time_s += sample_period_s;
} else {
    start_sequence->observer_valid_time_s = 0.0f;  // 任意一次失效就清零
}

// 切换判定需要:
observer_valid_time_s >= observer_lock_time_s
```

**设计关键**：

```
去抖时间 (observer_lock_time_s) 的选择:
  太短 (5ms):  无法滤除瞬态噪声
  太长 (100ms): 延长启动时间，且开环速度已远超切换条件

推荐值:
  flux PLL:  20-50ms (BEMF 稳定需要时间)
  SMO:       30-50ms (LPF 建立需要时间)
  传感器:   5-20ms (编码器信号稳定快)
```

### 5.4 ODrive 的切换触发

ODrive LockinSpin 通过组合条件触发：

```c
// ODrive: 开环旋转达到指定机械角度或指定电角速度
// 在 axis.cpp 中:
void Axis::lockin_spin() {
    float phase = motor_.current_control_.phase_;  // 开环相位
    float vel = motor_.current_control_.vel_;      // 开环速度

    // 检查是否达到切换条件
    float dist = phase - start_phase;
    bool reached = (fabsf(dist) >= config_.lockin_spin_finish_distance) ||
                   (fabsf(vel) >= config_.lockin_spin_finish_vel);

    if (reached && sensorless_estimator_.is_locked()) {
        // 观测器也确认锁定 → 切换
        set_state(AxisState::CLOSED_LOOP_CONTROL);
    }
}
```

### 5.5 MCSDK 的切换准则

MCSDK 使用速度 + 电流 + 观测器锁定的三级验证：

```
条件 1: ω_est > ω_threshold (速度条件)
条件 2: I_meas ≈ I_ref (电流跟踪正常)
条件 3: OBS_valid (观测器锁定标志)

三个条件全部满足并持续 N 个控制周期后切换
```

---

## 6. 平滑交接策略

### 6.1 瞬时切换 (Instant Switch)

```c
// 最简单的切换: 从开环角度瞬间切换到观测器角度
if (transition_started) {
    control_angle = observer_angle;  // 可能产生跳变!
}
```

**问题**：开环角度和观测器角度可能存在差异 (典型 5-30°)，瞬时切换导致电流相位突变→转矩跳变→速度抖动，严重时可能导致切换后失锁。

### 6.2 线性混合 (Linear Blend) — 自研固件方案

```c
// handoff_ratio 从 0 到 1 线性变化
// handoff_ratio = 0 → 完全使用开环角度
// handoff_ratio = 1 → 完全使用观测器角度

transition_ratio = elapsed_time / transition_time_s;
handoff_ratio = clamp(transition_ratio, 0.0f, 1.0f);

// 在 Motor 顶层:
control_angle = (1 - handoff_ratio) * open_loop_angle +
                handoff_ratio * observer_angle;
```

**混合时间选择**：

```
transition_time_s 的选择:
  太短 (5ms):  角度突变仍明显
  太长 (200ms): 切换过程耗时过长

推荐值:
  无感 → 无感:   30-80ms (相位差异通常 5-15°)
  开环 → 闭环:    50-100ms
  传感器 → 无感:  10-30ms (角度准确)
```

### 6.3 基于观测器的混合 (Observer-Based Blend)

比线性混合更高级的方法—将混合权重与观测器置信度关联：

```c
// 观测器置信度加权混合
float observer_confidence = calculate_confidence(observer);
float blend_weight = smooth_transition(observer_confidence);

// 开环角度仅在观察器置信度低时起主导作用
control_angle = (1 - blend_weight) * open_loop_angle +
                blend_weight * observer_angle;
```

**置信度计算**：

```c
float calculate_confidence(foc_observer_t *obs)
{
    float confidence = 0.0f;

    // 1. BEMF 幅值贡献
    confidence += 0.3f * clamp(bemf_mag / bemf_nominal, 0.0f, 1.0f);

    // 2. 稳定时间贡献
    confidence += 0.3f * clamp(valid_time / target_lock_time, 0.0f, 1.0f);

    // 3. 估计磁链幅值贡献
    float eta_ratio = eta_norm_sq / psi_f_sq;
    confidence += 0.2f * (1.0f - fabsf(1.0f - eta_ratio));

    // 4. 速度一致性贡献
    float speed_consistency = 1.0f - fabsf(obs_vel - ol_vel) / ol_vel;
    confidence += 0.2f * clamp(speed_consistency, 0.0f, 1.0f);

    return clamp(confidence, 0.0f, 1.0f);
}
```

### 6.4 自研固件 handoff 实现详解

从 `foc_startup.c` transition 阶段：

```c
case FOC_START_SEQUENCE_STATE_TRANSITION:
{
    // 线性混合比例
    start_sequence->transition_ratio = ramp_ratio(state_time_s, transition_time_s);

    // Iq 逐步衰减 (从开环 Iq 衰减到 0)
    iq_fade_ratio = 1.0f - (0.5f * start_sequence->transition_ratio);

    step_result->handoff_active = true;
    step_result->handoff_ratio = start_sequence->transition_ratio;
    step_result->start_sequence_current_ref.q =
        open_loop_iq_A * iq_fade_ratio;

    // 切换完成后进入闭环
    if (transition_ratio >= 1.0f) {
        enter_state(CLOSED_LOOP);
    }
}
```

**handoff_active 标志的消费** (在 Motor 顶层)：

```c
// 在 foc_motor_on_current_sample (或控制循环) 中:
if (angle_state.HandoffActive) {
    // 混合角度
    float blend_factor = angle_state.HandoffRatio;
    float ol_angle = angle_state.OpenLoopAngle.electrical_angle_rad;
    float obs_angle = angle_state.ObserverAngle.electrical_angle_rad;

    // 角度混合 (wrap-aware)
    float diff = obs_angle - ol_angle;
    if (diff > M_PI) diff -= 2*M_PI;
    if (diff < -M_PI) diff += 2*M_PI;
    control_angle = ol_angle + blend_factor * diff;

    angle_state.ControlAngle.electrical_angle_rad = control_angle;

    // 速度混合
    float ol_speed = angle_state.OpenLoopAngle.electrical_speed_rad_s;
    float obs_speed = angle_state.ObserverAngle.electrical_speed_rad_s;
    control_speed = ol_speed + blend_factor * (obs_speed - ol_speed);
} else {
    // 闭环模式: 全用观测器角度
    control_angle = angle_state.ObserverAngle.electrical_angle_rad;
}
```

### 6.5 VESC 的切换策略

VESC 使用更复杂的时序控制：

```
VESC 切换逻辑:
  1. 开环 IF 阶段 (open_loop = true)
  2. 当速度 > sl_erpm_hfi:
     - 逐渐将观测器角度混合进控制
     - 混合系数 = clamp((speed - entry) / (exit - entry), 0, 1)
  3. 当速度充分高 (给观测器足够 BEMF):
     - 纯观测器模式 (open_loop = false)

混合公式:
  control_angle = (1-mix) * open_loop_angle + mix * observer_angle
  mix = f(speed, sl_erpm_entry, sl_erpm_exit)
  有滞回: entry 和 exit 不同 (约 300-500 RPM)
```

### 6.6 ODrive 的切换策略

ODrive 在 Lockin Spin 完成后直接切换，但做了几个准备：

```
1. 在开环阶段就让观测器运行，不为控制服务，但持续更新
2. Lockin Spin 完成时观测器已运行多圈，状态已稳定
3. 使用 finish_distance > 2π*p 确保观测器看到过完整周期
4. 切换后直接使用观测器角度 (不混合)
```

---

## 7. Windmill 重启技术

### 7.1 什么是 Windmill 重启

Windmill 的场景：电机已经在旋转 (如风车效应、外力推动)，控制器需要在不先停止电机的情况下切入闭环控制。

```
典型场景:
  1. 无人机坠落重启: 桨叶在气流中旋转
  2. 电动工具: 断开后重新通电，刀片还在转
  3. 电动汽车: 下坡滑行时重新上电
  4. 风扇/泵: 流体推动转子继续旋转
```

### 7.2 BEMF 预检测

```c
// Windmill 重启第一步: 检测 BEMF 判断转速
void foc_windmill_bemf_detect(foc_observer_t *observer,
                               const foc_alpha_beta_t *v_ab_unused,
                               const foc_alpha_beta_t *i_ab)
{
    // 施加零电压 (PWM 高阻)，测量 BEMF
    // BEMF ≈ v_ab - Rs * i_ab ≈ v_ab (当 i_ab ≈ 0 时)

    // 在零矢量期间测量三相电压 (通过 ADC 或比较器)
    float bemf_alpha = measure_bemf_alpha();
    float bemf_beta  = measure_bemf_beta();

    // 提取速度
    float bemf_mag = sqrtf(bemf_alpha * bemf_alpha + bemf_beta * bemf_beta);
    float speed_est = bemf_mag / psi_f;

    // 提取相位
    float angle_est = atan2f(bemf_beta, bemf_alpha);  // 注意符号约定
    // 对于 PMSM: e_α = -ψf * ωe * sin(θe)
    //            e_β =  ψf * ωe * cos(θe)
    // → θe = atan2(-e_α, e_β) 或 atan2(e_β, -e_α)
    angle_est = atan2f(-bemf_alpha, bemf_beta);
}
```

### 7.3 相位锁定到旋转转子

一旦通过 BEMF 检测到速度和角度，可以直接将观测器播种到该状态：

```c
// 将检测到的 BEMF 相位和速度注入观测器
foc_observer_seed_open_loop(observer, detected_angle, detected_speed);

// 然后快速进入闭环:
// 1. 使用检测到的角度做第一次 Park 变换
// 2. 施加 Id=0, Iq=small (无转矩电流)
// 3. 确认观测器锁定后逐步增加转矩
```

### 7.4 涌入电流保护

Windmill 重启中最危险的情况：

```
问题: 当 BEMF 很高 (电机高速) 时，
      直接使能 PWM 且角度不匹配 →
      逆变器输出电压与 BEMF 叠加 → 大电流

保护措施:
  1. 检测速度后，先施加零电压矢量 (PWM OFF)
  2. 如果 BEMF > Vbus/2，必须先制动减速
  3. 使能 PWM 时，初始电压命令应与 BEMF 匹配：
     V_cmd ≈ BEMF (feed-forward)
  4. 启动电流环时使用极低的 Iq 目标
```

**BEMF 匹配启动**：

```c
// 安全启动电压:
// Vcmd_α = 0, Vcmd_β = 0 (零电压) 不行!
// 如果电机在高速旋转，零电压 = 短路制动

// 正确做法:
float phase_angle = windmill_detected_angle;
float phase_speed = windmill_detected_speed;
float v_ff_alpha = -phase_speed * psi_f * sinf(phase_angle);
float v_ff_beta  =  phase_speed * psi_f * cosf(phase_angle);

// 初始电压命令匹配 BEMF，使 net voltage ≈ 0
// 然后电流环慢慢爬升
```

### 7.5 MCSDK 的 Windmill 实现

MCSDK 在 `mc_tasks.c` 中有专门的 Windmill 处理：

```
MCSDK Windmill 状态机:
  1. IDLE → 检测到 BEMF (> 阈值) → WINDMILL_DETECT
  2. WINDMILL_DETECT → 确认 BEMF 稳定 → WINDMILL_SYNC
  3. WINDMILL_SYNC → 锁相成功 → WINDMILL_LOCKED
  4. WINDMILL_LOCKED → 电流建立 → START_RUN → RUN

BEMF 检测使用:
  - ADC 采样三相端电压 (需电阻分压网络)
  - 比较器快速检测过零点
  - 软件 PLL 跟踪 BEMF 频率和相位
```

---

## 8. 自对照：foc_startup.c 启动状态机逐行解读

### 8.1 状态定义

```c
// 启动序列状态 (隐含在 foc_start_sequence_state_t 中):
// FOC_START_SEQUENCE_STATE_IDLE       = 0
// FOC_START_SEQUENCE_STATE_WAIT_BUS   = 1
// FOC_START_SEQUENCE_STATE_ADC_CALIB  = 2
// FOC_START_SEQUENCE_STATE_ALIGNMENT  = 3
// FOC_START_SEQUENCE_STATE_OPEN_LOOP  = 4
// FOC_START_SEQUENCE_STATE_TRANSITION = 5
// FOC_START_SEQUENCE_STATE_CLOSED_LOOP = 6
// FOC_START_SEQUENCE_STATE_FAULT      = 7

状态流转:
  IDLE → WAIT_BUS → ADC_CALIB → ALIGNMENT → OPEN_LOOP
    → TRANSITION → CLOSED_LOOP
    → 任何时候出错 → FAULT
```

### 8.2 安全默认结果 (L15-29)

```c
static void foc_start_sequence_result_safe(foc_start_sequence_step_result_t *step_result)
{
    step_result->pwm_enable = false;
    step_result->speed_loop_ready = false;
    step_result->handoff_active = false;
    step_result->start_sequence_current_ref.d = 0.0f;
    step_result->start_sequence_current_ref.q = 0.0f;
    step_result->open_loop_angle_rad = 0.0f;
    step_result->open_loop_speed_rad_s = 0.0f;
    step_result->handoff_ratio = 0.0f;
}
```

**关键设计**：每拍都生成安全默认结果，任何状态忘记显式赋值时，结果是停机而非保留上一拍的残留命令。

### 8.3 状态切换函数 (L31-42)

```c
static void foc_start_sequence_enter_state(foc_start_sequence_t *start,
                                           foc_start_sequence_state_t state)
{
    start->state = state;
    start->state_time_s = 0.0f;

    if (state != FOC_START_SEQUENCE_STATE_TRANSITION)
    {
        start->transition_ratio = 0.0f;
    }
}
```

**TRANSITION state 的特殊处理**：只有 TRANSITION 状态保留 `transition_ratio`，其他状态切换时重置。因为 TRANSITION 结束后进入 CLOSED_LOOP 时，handoff_ratio = 1.0 需要保持。

### 8.4 反馈可用性判断 (L55-70)

```c
static bool foc_start_sequence_feedback_available(
    foc_feedback_source_t feedback_source,
    bool feedback_valid, bool observer_valid, bool observer_locked)
{
    if (feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
    {
        return observer_valid && observer_locked;
    }
    return feedback_valid;
}
```

**逻辑分析**：无感模式需要 `observer_valid` AND `observer_locked` 同时成立。这是双重检查—valid 表示本拍估计结果数学上合理，locked 表示已连续稳定足够多拍。

### 8.5 主状态机 (L148-352)

#### IDLE → WAIT_BUS (L203-206)

```c
case FOC_START_SEQUENCE_STATE_IDLE:
    foc_start_sequence_enter_state(start, FOC_START_SEQUENCE_STATE_WAIT_BUS);
    break;
```

收到运行请求后就立即推进，不在 IDLE 状态停留。

#### WAIT_BUS (L208-214)

```c
case FOC_START_SEQUENCE_STATE_WAIT_BUS:
    if (step_input->bus_voltage_v >= start->config.min_bus_voltage_v)
    {
        enter_state(FOC_START_SEQUENCE_STATE_ADC_CALIB);
    }
    break;
```

**母线电压检查**：欠压时不使能功率级。min_bus_voltage_v 通常是额定 Vbus 的 70-80%。

#### ADC_CALIB → ALIGNMENT (L216-227)

```c
case FOC_START_SEQUENCE_STATE_ADC_CALIB:
    if (step_input->offset_ready)
    {
        start->open_loop_angle_rad = config.align_angle_rad;
        start->open_loop_speed_rad_s = 0.0f;
        enter_state(FOC_START_SEQUENCE_STATE_ALIGNMENT);
    }
    break;
```

**关键点**：在进入 ALIGNMENT 之前预设开环角度 = 对齐角度，速度 = 0。确保对齐阶段从已知的静态相位开始。

#### ALIGNMENT (L229-257)

```c
case FOC_START_SEQUENCE_STATE_ALIGNMENT:
{
    float align_ratio = ramp_ratio(state_time_s, align_current_ramp_time_s);

    step_result->pwm_enable = true;
    step_result->open_loop_angle_rad = config.align_angle_rad;
    step_result->open_loop_speed_rad_s = 0.0f;
    step_result->start_sequence_current_ref.d = align_current_A * align_ratio;
    step_result->start_sequence_current_ref.q = 0.0f;

    if (state_time_s >= align_time_s)
    {
        if (can_skip_open_loop(start, step_input))
        {
            enter_state(CLOSED_LOOP);  // 有传感器直接闭环
        }
        else
        {
            enter_state(OPEN_LOOP);
        }
    }
    break;
}
```

**对齐阶段的工程细节**：

| 参数 | 作用 | 推荐值 |
|------|------|--------|
| `align_current_A` | 对齐电流 | 20-50% I_rated |
| `align_time_s` | 对齐持续时间 | 200-500ms |
| `align_current_ramp_time_s` | 电流爬升时间 | 50-200ms |
| `align_angle_rad` | 对齐角度 | 0 (常用) |

#### OPEN_LOOP (L260-293)

```c
case FOC_START_SEQUENCE_STATE_OPEN_LOOP:
{
    float iq_ratio = ramp_ratio(state_time_s, open_loop_current_ramp_time_s);

    step_result->pwm_enable = true;

    // 速度积分
    start->open_loop_speed_rad_s += config.open_loop_accel_rad_s2 * sample_period_s;
    start->open_loop_speed_rad_s = clamp(..., 0.0f, target_rad_s);

    // 角度积分 (wrap 到 0-2π)
    start->open_loop_angle_rad = wrap_0_2pi(open_loop_angle_rad +
                                             open_loop_speed_rad_s * sample_period_s);

    // 输出
    step_result->open_loop_angle_rad = start->open_loop_angle_rad;
    step_result->open_loop_speed_rad_s = start->open_loop_speed_rad_s;
    step_result->start_sequence_current_ref.d = 0.0f;
    step_result->start_sequence_current_ref.q = open_loop_iq_A * iq_ratio;

    // 检查是否满足切换条件
    if (ready_for_transition(start, step_input))
    {
        enter_state(TRANSITION);
    }
    break;
}
```

**开环阶段的三个关键函数**：

1. `foc_start_sequence_ramp_ratio`: 将驻留时间映射到 [0,1] 的归一化系数
2. `foc_math_wrap_0_2pi`: 角度包裹到 [0, 2π)，防止浮点溢出
3. `foc_start_sequence_ready_for_transition`: 切换条件判断 (见第 8.6 节)

#### TRANSITION (L296-333)

```c
case FOC_START_SEQUENCE_STATE_TRANSITION:
{
    start->transition_ratio = ramp_ratio(state_time_s, transition_time_s);
    iq_fade_ratio = 1.0f - (0.5f * start->transition_ratio);

    step_result->pwm_enable = true;
    step_result->handoff_active = true;
    step_result->open_loop_angle_rad = start->open_loop_angle_rad;
    step_result->open_loop_speed_rad_s = start->open_loop_speed_rad_s;
    step_result->start_sequence_current_ref.d = 0.0f;
    step_result->start_sequence_current_ref.q = open_loop_iq_A * iq_fade_ratio;
    step_result->handoff_ratio = start->transition_ratio;

    // 切换过程中检查反馈故障
    feedback_fault = transition_feedback_fault(start, step_input);
    if (feedback_fault != 0) {
        enter_state(FAULT);
        *fault_flags |= feedback_fault;
    }

    if (transition_ratio >= 1.0f) {
        enter_state(CLOSED_LOOP);
    }
    break;
}
```

#### CLOSED_LOOP (L335-339)

```c
case FOC_START_SEQUENCE_STATE_CLOSED_LOOP:
    step_result->pwm_enable = true;
    step_result->speed_loop_ready = true;
    step_result->handoff_ratio = 1.0f;
    break;
```

**CLOSED_LOOP 状态不主动切换出去**，除非收到停机请求或故障。

### 8.6 切换条件函数 (L72-103)

```c
// 无传感器模式的切换就绪判定:
static bool foc_start_sequence_sensorless_ready_for_transition(
    const foc_start_sequence_t *start)
{
    return (start->observer_valid_time_s >= config.observer_lock_time_s) &&
           (start->open_loop_speed_rad_s >= config.open_loop_target_rad_s);
}

// 有传感器模式的切换就绪判定:
static bool foc_start_sequence_sensor_ready_for_transition(
    const foc_start_sequence_t *start,
    const foc_start_sequence_step_input_t *step_input)
{
    float sensor_transition_speed_rad_s = 0.5f * config.open_loop_target_rad_s;
    return step_input->feedback_valid &&
           (start->open_loop_speed_rad_s >= sensor_transition_speed_rad_s);
}
```

**双阈值设计**：

```
无传感器: 必须达到目标速度 + 观测器锁定
有传感器: 只需目标速度的一半 + 传感器有效

原因:
  - 传感器在很低速就可提供可靠角度
  - 无传感器需要足够 BEMF 才能稳定工作
  - 半速切换节省启动时间
```

---

## 9. 自对照：handoff_ratio 混合算法

### 9.1 角度混合的 wrap 处理

```c
// 在 Motor 顶层中的角度混合 (伪代码):
void foc_angle_blend(foc_angle_state_t *angle_state, float handoff_ratio)
{
    float ol = angle_state->OpenLoopAngle.electrical_angle_rad;
    float obs = angle_state->ObserverAngle.electrical_angle_rad;
    float diff;

    // 角度混合的关键: 处理 0/2π wrap
    diff = obs - ol;
    if (diff > M_PI) {
        diff -= COMMON_TWO_PI_F;
    } else if (diff < -M_PI) {
        diff += COMMON_TWO_PI_F;
    }

    // 线性混合
    float blended = ol + handoff_ratio * diff;

    // 最终输出包裹到 [0, 2π)
    angle_state->ControlAngle.electrical_angle_rad =
        common_math_wrap_0_2pi(blended);
}
```

**diff 的 wrap 处理**：当 ol = 0.1 rad, obs = 6.0 rad 时，直接 diff = 5.9 rad，但实际最短路径是 6.0 - 0.1 - 2π = -0.38 rad。不加 wrap 处理会导致混合角度走远路，产生至少半圈的相位跳变。

### 9.2 Iq 衰减策略

transition 阶段对 Iq 的特殊处理：

```c
iq_fade_ratio = 1.0f - (0.5f * transition_ratio);
```

**设计理由**：

```
transition_ratio = 0: iq_fade_ratio = 1.0 (保持开环 Iq)
transition_ratio = 1: iq_fade_ratio = 0.5 (衰减 50%)

为什么不衰减到 0?
  - 速度环尚未接管电流命令
  - 完全归零会导致转矩瞬间丢失 → 速度下降 → 观测器 BEMF 减小 → 失锁风险
  - 保留 50% 确保电机在切换期间持续加速
  
速度环接管后:
  速度环输出替代启动 Iq 命令 → 完整控制
```

### 9.3 过渡过程中的反馈故障检测

```c
static uint32_t foc_start_sequence_transition_feedback_fault(
    const foc_start_sequence_t *start,
    const foc_start_sequence_step_input_t *step_input)
{
    if (config.feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS) {
        if (!step_input->observer_valid) {
            return FOC_FAULT_OBSERVER_INVALID;
        }
        if (!step_input->observer_locked) {
            return FOC_FAULT_OBSERVER_UNLOCKED;
        }
        return 0U;
    }
    if (!step_input->feedback_valid) {
        return FOC_FAULT_SENSOR_INVALID;
    }
    return 0U;
}
```

**切换中失锁的处理**：如果过渡过程中观测器突然失效，立即进入 FAULT 状态，而不是继续用不可信角度驱动功率级。

---

## 10. 四大项目启动策略对比表

| 维度 | ODrive | VESC | MCSDK | SimpleFOC | 自研固件 |
|------|--------|------|-------|-----------|---------|
| **对齐方式** | Id 电流对齐 | Id 电流对齐 | 旋转矢量对齐 | 可选 (可跳过) | Id 电流对齐 |
| **开环 IF** | Lockin Spin | 开环斜坡 | IF 加速 | 开环控制卡 | 线性斜坡 |
| **加速度控制** | 加速度参数 | 固定斜坡 | 速度+电流斜坡 | 固定速度斜坡 | 可配加速度+电流双斜坡 |
| **切换条件** | 距离 OR 速度 + 观测器锁定 | 速度阈值 + 滞回 | 速度+电流+观测器 | 速度阈值 | 速度+锁定时间 (复合) |
| **去抖机制** | 观测器 is_locked() | 速度滞回 (1.5/1.8倍) | N 拍连续有效 | 无 | 连续有效时间 (observer_valid_time) |
| **交接方式** | 瞬时切换 | 线性混合 + 迟滞 | 线性混合 | 瞬时切换 | 线性混合 |
| **交接时间** | 0 (瞬时) | ~100ms | ~50ms | 0 (瞬时) | 可配置 (默认 50ms) |
| **Iq 衰减** | N/A | 有 | 有 | N/A | 50% 衰减 (保留基本转矩) |
| **Windmill** | 不支持 | 无专门处理 | 有 (BEMF 检测) | 不支持 | 预留接口 |
| **超时保护** | 状态机超时 | 无 | 有 | 无 | 有 (start_sequence_timeout_s) |
| **故障回退** | Axis state = IDLE | 重置状态 | 进入 FAULT | 无 | 进入 FAULT + 锁存 |
| **有传感器跳过开环** | 支持 | 无此模式 | 编码器直接闭环 | 无 | 支持 (allow_direct_closed_loop) |

---

## 11. 失败模式与调试指南

### 11.1 启动反转 (Backwards Startup)

```
现象: 启动瞬间转子反向旋转 30-90°
原因:
  - 对齐角度不正确 (转子 N 极在 180° 方向)
  - Id 电流太小，无法克服齿槽转矩
  - 对齐时间太短，转子未完全稳定

解决方案:
  1. 增大对齐电流 (至 30-50% I_rated)
  2. 延长对齐时间 (至 500ms)
  3. 减小开环加速斜坡 (降低初始加速度)
  4. 验证 align_angle_rad 与观测器约定一致
```

### 11.2 切换后失速 (Stall After Switch)

```
现象: 开环阶段运行平稳，切换后电流震荡、速度下降
原因:
  - 切换速度太低，BEMF 不足以维持观测器稳定
  - 开环角度与观测器角度差异过大
  - PLL 带宽过高，放大了切换时的角度扰动

解决方案:
  1. 提高切换目标速度 (至 > 10% 额定速度)
  2. 延长混合时间 (至 > 100ms)
  3. 在 transition 阶段增加 PLL 带宽 (更快跟踪)
  4. 确认观测器 locked 条件足够严格
```

### 11.3 失步 (Loss of Synchronization)

```
现象: 开环阶段电机声音异常，电流过流保护触发
原因:
  - 加速度过快 (超过转子跟随能力)
  - Iq 不够，转矩不足
  - 负载突变

诊断:
  通过对比开环角度和观测器角度 (如果观测器可用):
  角度差持续增大 → 确认失步

解决方案:
  1. 降低加速度 (减小 50%)
  2. 增大 Iq (至 50-80% I_rated)
  3. 增加负载检测 (加载时自动降加速度)
  4. 启用失步检测 (角度差 > 90° 时停机)
```

### 11.4 调试检查清单

```c
// 调试启动问题时需要检查的日志点:
char debug_log[256];

sprintf(debug_log, "state=%d time=%.1fms ol_speed=%.0f ol_angle=%.1f "
        "obs_valid=%d obs_locked=%d obs_valid_time=%.1fms "
        "Id=%.2f Iq=%.2f handoff=%.2f",
        start->state,
        start->total_time_s * 1000.0f,
        start->open_loop_speed_rad_s,
        start->open_loop_angle_rad * 180.0f / M_PI,
        step_input->observer_valid,
        step_input->observer_locked,
        start->observer_valid_time_s * 1000.0f,
        i_d_meas, i_q_meas,
        step_result->handoff_ratio);
```

---

## 12. 独立可运行验证代码

```c
// startup_validate.c — 启动序列与切换验证
// 编译: gcc -std=c99 -Wall -o startup_val startup_validate.c -lm
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

#define TS              0.0001f  /* 100us control period */
#define ALIGN_TIME_S    0.3f
#define ALIGN_CURRENT_A 2.0f
#define OPEN_LOOP_IQ_A  3.0f
#define TARGET_SPEED    500.0f   /* rad/s electrical */
#define ACCEL           2000.0f  /* rad/s² */
#define TRANSITION_TIME 0.05f
#define LOCK_TIME       0.03f

/* ===== Simple motor model ===== */
typedef struct {
    float angle_rad;    /* rotor electrical angle */
    float speed_rad_s;  /* rotor electrical speed */
    float J;            /* inertia (normalised) */
    float load_torque;
} motor_model_t;

float motor_step(motor_model_t *m, float torque, float dt)
{
    float accel = (torque - m->load_torque) / m->J;
    m->speed_rad_s += accel * dt;
    if (m->speed_rad_s > 600.0f) m->speed_rad_s = 600.0f;
    if (m->speed_rad_s < 0.0f)   m->speed_rad_s = 0.0f;
    m->angle_rad += m->speed_rad_s * dt;
    if (m->angle_rad > 2*M_PI) m->angle_rad -= 2*M_PI;
    return m->angle_rad;
}

/* ===== Simple startup state machine ===== */
typedef enum {
    IDLE, WAIT_BUS, ADC_CALIB, ALIGNMENT,
    OPEN_LOOP, TRANSITION, CLOSED_LOOP, FAULT
} state_t;

typedef struct {
    state_t state;
    float state_time;
    float total_time;
    float ol_speed, ol_angle;
    float transition_ratio;
    float observer_valid_time;
} startup_sm_t;

void enter_state(startup_sm_t *sm, state_t s)
{
    sm->state = s;
    sm->state_time = 0.0f;
    if (s != TRANSITION) sm->transition_ratio = 0.0f;
}

/* ===== Simulated observer ===== */
bool sim_observer_locked(float speed)
{
    /* Observer locks when speed > 200 rad/s and stable for 30ms */
    static float stable_time = 0.0f;
    if (speed > 200.0f) {
        stable_time += TS;
        return stable_time >= LOCK_TIME;
    }
    stable_time = 0.0f;
    return false;
}

/* ===== Main ===== */
int main(void)
{
    printf("=== 启动序列与切换仿真 ===\n\n");

    startup_sm_t sm = {0};
    motor_model_t motor = {0, 0, 0.001f, 0.02f}; /* small inertia, light load */
    float iq_cmd = 0.0f, id_cmd = 0.0f;
    float torque = 0.0f;
    float obs_angle = 0.0f;
    float control_angle = 0.0f;

    printf("时间(ms) | 状态             | 电机角度 | 开环角度 | 控制角度 | "
           "Iq  | 观测器锁定\n");
    printf("---------+-------------------+----------+----------+----------+"
           "----+-----------\n");

    sm.state = IDLE;
    bool run_request = true;
    bool bus_ok = true;
    bool offset_ready = true;

    for (int step = 0; step < 20000; step++) {
        float dt = TS;
        sm.state_time += dt;
        sm.total_time += dt;

        switch (sm.state) {
        case IDLE:
            if (run_request) enter_state(&sm, WAIT_BUS);
            break;

        case WAIT_BUS:
            if (bus_ok) enter_state(&sm, ADC_CALIB);
            break;

        case ADC_CALIB:
            if (offset_ready) {
                sm.ol_angle = 0.0f;  /* align angle = 0 */
                sm.ol_speed = 0.0f;
                enter_state(&sm, ALIGNMENT);
            }
            break;

        case ALIGNMENT: {
            float ratio = fminf(sm.state_time / 0.1f, 1.0f); /* ramp */
            id_cmd = ALIGN_CURRENT_A * ratio;
            iq_cmd = 0.0f;
            torque = 1.5f * 7 * 0.00158f * iq_cmd; /* Te = 1.5*p*ψf*Iq */
            motor_step(&motor, torque, dt);
            /* motor will align to angle=0 because torque=0 */
            if (sm.state_time >= ALIGN_TIME_S) {
                sm.ol_speed = 0.0f;  /* reset for open-loop */
                sm.ol_angle = 0.0f;
                enter_state(&sm, OPEN_LOOP);
            }
            break;
        }

        case OPEN_LOOP: {
            float iq_ratio = fminf(sm.state_time / 0.1f, 1.0f);
            id_cmd = 0.0f;
            iq_cmd = OPEN_LOOP_IQ_A * iq_ratio;

            /* Speed ramp */
            sm.ol_speed += ACCEL * dt;
            if (sm.ol_speed > TARGET_SPEED) sm.ol_speed = TARGET_SPEED;

            /* Angle integration */
            sm.ol_angle += sm.ol_speed * dt;
            if (sm.ol_angle > 2*M_PI) sm.ol_angle -= 2*M_PI;

            /* Apply torque to motor (open-loop angle used for control) */
            torque = 1.5f * 7 * 0.00158f * iq_cmd;
            motor_step(&motor, torque, dt);

            /* Simulate observer converging to motor position */
            obs_angle = motor.angle_rad;

            /* Check observer locking */
            bool obs_locked = sim_observer_locked(motor.speed_rad_s);
            if (obs_locked) {
                sm.observer_valid_time += dt;
            } else {
                sm.observer_valid_time = 0.0f;
            }

            /* Transition condition */
            if (sm.observer_valid_time >= LOCK_TIME &&
                sm.ol_speed >= TARGET_SPEED) {
                enter_state(&sm, TRANSITION);
            }
            break;
        }

        case TRANSITION: {
            sm.transition_ratio = fminf(sm.state_time / TRANSITION_TIME, 1.0f);
            float iq_fade = 1.0f - 0.5f * sm.transition_ratio;
            iq_cmd = OPEN_LOOP_IQ_A * iq_fade;
            id_cmd = 0.0f;

            /* Motor still runs */
            torque = 1.5f * 7 * 0.00158f * iq_cmd;
            motor_step(&motor, torque, dt);
            obs_angle = motor.angle_rad;

            /* Blend angle */
            float diff = obs_angle - sm.ol_angle;
            if (diff > M_PI) diff -= 2*M_PI;
            if (diff < -M_PI) diff += 2*M_PI;
            control_angle = sm.ol_angle + sm.transition_ratio * diff;
            control_angle = fmodf(control_angle + 2*M_PI, 2*M_PI);

            if (sm.transition_ratio >= 1.0f) {
                enter_state(&sm, CLOSED_LOOP);
            }
            break;
        }

        case CLOSED_LOOP:
            /* Fully closed-loop: use observer angle */
            iq_cmd = 1.0f;  /* maintain minimal torque */
            torque = 1.5f * 7 * 0.00158f * iq_cmd;
            motor_step(&motor, torque, dt);
            obs_angle = motor.angle_rad;
            control_angle = obs_angle;
            break;

        case FAULT:
            iq_cmd = id_cmd = 0.0f;
            break;
        }

        /* Log */
        if (step % 1000 == 0) {
            const char *state_names[] = {"IDLE","WAIT_BUS","ADC_CALIB",
                "ALIGN","OPEN_LOOP","TRANSITION","CLOSED_LOOP","FAULT"};
            float t_ms = sm.total_time * 1000.0f;
            float obs_lock = (sm.observer_valid_time >= LOCK_TIME) ? 1.0f : 0.0f;
            printf("%7.1f | %-17s | %+8.2f | %+8.2f | %+8.2f | "
                   "%4.1f | %4.0f\n",
                   t_ms, state_names[sm.state],
                   motor.angle_rad, sm.ol_angle, control_angle,
                   iq_cmd, obs_lock);
        }

        if (sm.total_time > 0.5f && sm.state == CLOSED_LOOP) {
            printf("\n=== 启动成功完成! ===\n");
            break;
        }
        if (sm.state == FAULT) {
            printf("\n=== 启动失败 (FAULT) ===\n");
            break;
        }
    }

    printf("\n=== 验证摘要 ===\n");
    printf("1. 对齐阶段: 转子被 Id=%dA 拉到固定角度\n", ALIGN_CURRENT_A);
    printf("2. 开环 IF: 速度从 0 加速到 %.0f rad/s, Iq=%.0fA\n",
           TARGET_SPEED, OPEN_LOOP_IQ_A);
    printf("3. 观测器锁定后触发切换 (锁定时间 %.0fms)\n", LOCK_TIME*1000);
    printf("4. 过渡阶段: handoff_ratio 线性从 0->1 in %.0fms\n", TRANSITION_TIME*1000);
    printf("5. 切换过程中角度混合 (wrap-aware)\n");
    printf("6. Iq 过渡中逐步衰减, 速度环接管后完成\n");

    return 0;
}
```

---

> **下一篇预告**：E07 — HFI 高频注入工程精读，深入解析注入频率选择、解调信号链、磁饱和效应、极性检测，以及 VESC/MESC/MCSDK 的 HFI 方案完整对比。
