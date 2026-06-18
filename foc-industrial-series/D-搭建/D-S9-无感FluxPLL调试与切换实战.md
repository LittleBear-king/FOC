# D-S9 - 无感 Flux+PLL 调试与切换实战：从开环拖动到无感闭环

> **目标**：基于 STM32G4 FOC 工程，在已经完成开环转动、电流闭环、Hall 角度验证之后，调试 Flux+PLL 无感观测器，并建立安全切入无感控制的工程流程。  
> **前置条件**：已经完成三相电流采样、SVPWM 输出、电流环闭环、Hall 顺序检测、Hall 角度外插/PLL、开环拖动。  
> **对应工程**：`STM32G4_FOC_template/App/FOC/Observer/Src/foc_observer.c`，`App/FOC/Runtime/Src/foc_motor.c`。  
> **关键词**：无感控制、Flux Observer、Lee-Ortega、PLL、反电动势、相位差、Hall 对比、开环到无感切换。

---

## 目录

1. [本阶段的工程位置](#1-本阶段的工程位置)
2. [Flux+PLL 无感观测器的数学原理](#2-fluxpll-无感观测器的数学原理)
3. [代码实现与数据流](#3-代码实现与数据流)
4. [为什么低速不好，高速变好](#4-为什么低速不好高速变好)
5. [为什么 observer 和 Hall/OpenLoop 会有角度差](#5-为什么-observer-和-hallopenloop-会有角度差)
6. [调试方法：不要看两条 saw 波，要看相位误差](#6-调试方法不要看两条-saw-波要看相位误差)
7. [切入无感控制的工程策略](#7-切入无感控制的工程策略)
8. [参数调试方法](#8-参数调试方法)
9. [常见现象与诊断表](#9-常见现象与诊断表)
10. [推荐的上板验证流程](#10-推荐的上板验证流程)
11. [总结](#11-总结)

---

## 1. 本阶段的工程位置

在 FOC 中，Park 变换和反 Park 变换都需要转子电角度：

```text
三相电流 -> Clarke -> i_alpha_beta
                          |
                          v
                    Park(theta)
                          |
                          v
                       i_d / i_q
                          |
                          v
                      电流 PI
                          |
                          v
                  inverse Park(theta)
                          |
                          v
                       SVPWM
```

如果 `theta` 错，FOC 就会把 d/q 轴放错位置：

```text
角度正确：Iq 主要产生转矩，Id 主要控制磁链
角度错误：Iq/Id 互相串扰，电机抖动、发热、失步甚至过流
```

本工程目前有三类角度：

| 角度来源 | 变量 | 含义 | 当前用途 |
|---|---|---|---|
| OpenLoop | `OpenLoopAngle` | 软件积分生成的旋转磁场角 | 启动、开环拖动、调试基准 |
| Hall | `HallElectricalAngle` | Hall 扇区 + 外插/PLL 得到的转子角 | 有感闭环、观测器真值对比 |
| Observer | `ObserverElectricalAngle` | Flux+PLL 估算出的无感角 | 旁路调试，后续无感接管 |

当前推荐状态是：

```text
控制角仍来自 OpenLoop 或 Hall
Flux+PLL observer 每拍旁路运行
observer 输出只进入 telemetry
```

这样可以先观察观测器是否稳定，而不会因为无感角度尚未锁定导致电机停机。

---

## 2. Flux+PLL 无感观测器的数学原理

### 2.1 PMSM alpha-beta 电压方程

在静止 alpha-beta 坐标系下，PMSM 定子电压方程为：

```text
v_alpha = Rs * i_alpha + d(psi_alpha)/dt
v_beta  = Rs * i_beta  + d(psi_beta)/dt
```

写成向量形式：

```text
v = Rs * i + d(psi_s)/dt
```

因此：

```text
d(psi_s)/dt = v - Rs * i
```

其中：

| 符号 | 含义 |
|---|---|
| `v` | alpha-beta 电压，单位 V |
| `i` | alpha-beta 电流，单位 A |
| `Rs` | 相电阻，单位 ohm |
| `psi_s` | 定子总磁链，单位 Wb 或 V*s |

离散化后：

```text
psi_s[k+1] = psi_s[k] + (v[k] - Rs * i[k]) * Ts
```

这就是磁链观测器的第一层：**用电压减电阻压降，积分得到定子磁链**。

### 2.2 从定子磁链中提取永磁磁链

对于表贴式 PMSM，可以近似认为：

```text
Ld ~= Lq ~= Ls
```

定子总磁链由两部分构成：

```text
psi_s = Ls * i + eta
```

其中 `eta` 是永磁体磁链在 alpha-beta 坐标系下的投影：

```text
eta_alpha = psi_f * cos(theta_e)
eta_beta  = psi_f * sin(theta_e)
```

所以：

```text
eta = psi_s - Ls * i
```

只要能得到 `eta_alpha` 和 `eta_beta`，就能得到转子电角度：

```text
theta_raw = atan2(eta_beta, eta_alpha)
```

这就是 Flux Observer 的核心：

```text
测量 v, i
    -> 积分得到 psi_s
    -> 减去 Ls*i 得到 eta
    -> atan2 得到转子角
```

### 2.3 为什么需要 Lee-Ortega 非线性校正

纯积分会漂：

```text
psi_s += (v - Rs*i) * Ts
```

只要 `v`、`i`、`Rs` 有一点点偏差，积分器就会慢慢积累误差。

Lee-Ortega 观测器利用一个物理约束：

```text
|eta| 应该等于永磁磁链幅值 psi_f
```

也就是：

```text
eta_alpha^2 + eta_beta^2 = psi_f^2
```

如果估计磁链太小：

```text
|eta_hat| < psi_f
```

就把估计值往外推。

如果估计磁链太大：

```text
|eta_hat| > psi_f
```

就把估计值往内拉。

工程中常见形式为：

```text
eta_factor = 0.5 * observer_gain *
             (psi_f^2 - |eta_hat|^2) / psi_f^2

flux_state += eta_factor * eta_hat * Ts
```

这相当于给磁链积分器加了一个非线性“幅值约束”，防止积分漂移。

### 2.4 PLL 锁相环

`atan2(eta_beta, eta_alpha)` 得到的是原始角度，噪声较大。工程上再接一个二阶 PLL：

```text
phase_error = wrap_pm_pi(theta_raw - theta_pll)

omega_pll += Ki * phase_error * Ts
theta_pll += (omega_pll + Kp * phase_error) * Ts
```

其中：

```text
Kp = 2 * pll_bandwidth
Ki = 0.25 * Kp^2
```

含义：

| 量 | 含义 |
|---|---|
| `theta_raw` | 磁链直接计算出的角度 |
| `theta_pll` | 滤波后的观测角度 |
| `omega_pll` | 估计电角速度 |
| `phase_error` | 原始角度与 PLL 角度之间的误差 |

PLL 的作用：

```text
角度：平滑 atan2 噪声
速度：由相位误差积分得到
```

---

## 3. 代码实现与数据流

### 3.1 观测器输入

当前 Runtime 在电流采样快环中调用 observer：

```c
foc_observer_run(pObserver,
                 pCurrentAlphaBetaA,
                 pLastVoltageABV,
                 open_loop_angle_rad,
                 open_loop_speed_rad_s);
```

关键输入：

| 参数 | 来源 | 说明 |
|---|---|---|
| `pCurrentAlphaBetaA` | 本拍 ADC 电流重构后 Clarke 变换 | 当前真实测得电流 |
| `pLastVoltageABV` | 上一拍保存的 alpha-beta 输出电压 | 已经真正作用到电机上的电压命令 |
| `open_loop_angle_rad` | 开环积分角 | observer 未稳定时用于播种/回退 |
| `open_loop_speed_rad_s` | 开环电角速度 | observer 未稳定时用于播种/回退 |

必须注意：

```text
observer 应该用上一拍真实输出电压，而不是本拍刚算出来的电压。
```

原因是：

```text
本拍采样电流 i[k] 反映的是上一拍 PWM 已经施加后的结果。
本拍刚算出的电压 v_cmd[k] 还没作用到电机。
```

如果用未来电压喂观测器，会破坏离散控制的因果关系，导致相位错误。

### 3.2 当前工程中的核心代码逻辑

简化后的 Flux+PLL 路径：

```c
y_alpha = v_ab->alpha - (rs * i_ab->alpha);
y_beta  = v_ab->beta  - (rs * i_ab->beta);

observer->flux_state.alpha += y_alpha * ts;
observer->flux_state.beta  += y_beta  * ts;

observer->eta_state.alpha =
    observer->flux_state.alpha - (ls * i_ab->alpha);
observer->eta_state.beta =
    observer->flux_state.beta - (ls * i_ab->beta);

eta_norm_sq =
    observer->eta_state.alpha * observer->eta_state.alpha +
    observer->eta_state.beta  * observer->eta_state.beta;

eta_factor =
    0.5f * observer_gain *
    ((psi_f_sq - eta_norm_sq) / psi_f_sq);

observer->flux_state.alpha += eta_factor * observer->eta_state.alpha * ts;
observer->flux_state.beta  += eta_factor * observer->eta_state.beta  * ts;

raw_angle = atan2(eta_beta, eta_alpha);
pll_step(raw_angle);
```

### 3.3 旁路运行 observer

调试阶段不建议直接：

```text
ControlAngle = ObserverAngle
```

而是：

```text
ControlAngle 仍来自 OpenLoop 或 Hall
ObserverAngle 只进入 telemetry
```

当前工程已经采用这种方式：

```c
ObserverControlReady =
    foc_motor_update_observer_angle(
        &pMotor->Observer,
        &Frame->CurrentAlphaBetaA,
        &pMotor->LastVoltageABV,
        pMotor->AngleState.OpenLoopAngle.electrical_angle_rad,
        pMotor->AngleState.OpenLoopAngle.electrical_speed_rad_s,
        &Frame->ObserverElectricalAngle);

pMotor->AngleState.ObserverAngle = Frame->ObserverElectricalAngle;
```

只有当反馈源真正切到：

```c
FOC_FEEDBACK_SOURCE_SENSORLESS
```

才检查：

```c
ObserverControlReady
```

并允许 observer 接管控制角。

---

## 4. 为什么低速不好，高速变好

Flux+PLL 的核心可观测信号来自反电动势：

```text
E ~= omega_e * psi_f
```

低速时 `omega_e` 小，反电动势弱。

例如：

```text
omega_e = 20 rad/s
psi_f = 0.01 Wb
E ~= 0.2 V
```

这个量级很容易被以下误差淹没：

| 误差来源 | 影响 |
---|---|
| `Rs * i` 参数误差 | 低速时电阻压降占比很高 |
| 死区电压 | 低电压输出时尤其明显 |
| 母线电压换算误差 | 影响 `v_alpha_beta` |
| 电流采样噪声 | 影响 `Rs*i` 和 `Ls*i` |
| PWM 实际电压和命令电压不一致 | 观测器看到的是理想电压 |
| 开环拖动负载角 | 转子实际角与命令角不同 |

所以低速时会看到：

```text
observer 角度 S 形扭曲
observer speed 有负尖峰或大幅波动
valid/locked 不稳定
ObserverMinusHall 误差漂移
```

速度提高后：

```text
omega_e 增大
反电动势幅值增大
信噪比提高
observer 角度变成稳定斜坡
observer speed 更接近真实速度
```

实测中，低速 `20 rad/s` 时观测器扭曲明显；提高到 `100 rad/s` 后，角度和速度明显稳定。这是 Flux+PLL 的典型表现。

---

## 5. 为什么 Observer 和 Hall/OpenLoop 会有角度差

### 5.1 OpenLoop 角不是转子真实角

OpenLoop 角是软件命令出来的定子旋转磁场角：

```text
theta_open_loop += omega_open_loop * Ts
```

而 observer 估计的是转子永磁磁链角：

```text
theta_observer = angle(eta)
```

电机要产生转矩，转子磁链和定子磁场之间就会存在负载角：

```text
定子磁场角领先转子磁链角
```

所以：

```text
OpenLoopAngle != RotorAngle
```

这是正常的。

### 5.2 Hall 角也有自己的 offset

Hall 角由六个离散扇区得到：

```text
Hall state -> sector 0..5 -> sector angle + electrical_offset
```

实际存在：

```text
安装角偏差
Hall 扇区中心定义偏差
线序定义差异
Park 坐标约定差异
```

所以 Hall 和 observer 也可能有固定相位差。

### 5.3 相位对齐只解决启动瞬间，不保证运行中无相位差

启动前相位对齐的作用是：

```text
把转子吸到一个已知电角位置附近
```

它解决的是：

```text
启动瞬间初始角未知
```

但它不保证：

```text
运行中 OpenLoopAngle == RotorAngle
```

开环运行后仍然可能产生固定负载角。负载、速度、Iq、摩擦都会影响这个差值。

### 5.4 怎么判断这个相位差是正常的

正常的相位差：

```text
基本恒定
随速度/负载缓慢变化
不会周期性乱摆
不会突然跳变
```

异常的相位差：

```text
持续爬坡
周期性大幅波动
频繁跳变
方向忽正忽负
```

实测中：

```text
ObserverMinusHall_rad ~= 0.626 rad
```

约等于：

```text
0.626 rad ~= 35.9 deg
```

如果它保持稳定，说明 observer 与 Hall 的相位关系是稳定的，可以作为 offset 补偿或切换融合的依据。

---

## 6. 调试方法：不要看两条 saw 波，要看相位误差

### 6.1 为什么 saw 波不直观

observer 角度常用：

```text
-pi .. +pi
```

OpenLoop/Hall 角度可能用：

```text
0 .. 2pi
```

直接把两条 saw 波叠在一起，会有 wrap 位置错位，看起来像跳变或错相。

正确做法是看误差：

```c
ObserverMinusHall_rad =
    wrap_pm_pi(observer_angle - hall_angle);

ObserverMinusOpenLoop_rad =
    wrap_pm_pi(observer_angle - open_loop_angle);
```

### 6.2 推荐临时遥测变量

在 `foc_motor.c` 中添加：

```c
float volatile ObserverMinusHall_rad = 0.0f;
float volatile ObserverMinusOpenLoop_rad = 0.0f;
```

在 Hall 和 observer 都更新后计算：

```c
if (Frame->ObserverElectricalAngle.valid &&
    Frame->HallElectricalAngle.valid)
{
    ObserverMinusHall_rad =
        foc_math_wrap_pm_pi(
            Frame->ObserverElectricalAngle.electrical_angle_rad -
            Frame->HallElectricalAngle.electrical_angle_rad);
}

ObserverMinusOpenLoop_rad =
    foc_math_wrap_pm_pi(
        Frame->ObserverElectricalAngle.electrical_angle_rad -
        pMotor->AngleState.OpenLoopAngle.electrical_angle_rad);
```

### 6.3 J-Scope 推荐观察量

建议同时观察：

```c
g_foc_motor.TelemetrySnapshot.ObserverElectricalAngle.electrical_angle_rad
g_foc_motor.TelemetrySnapshot.ObserverElectricalAngle.electrical_speed_rad_s
g_foc_motor.TelemetrySnapshot.ObserverElectricalAngle.valid
g_foc_motor.Observer.output.locked
g_foc_motor.Observer.stable_counter

g_foc_motor.TelemetrySnapshot.HallElectricalAngle.electrical_angle_rad
g_foc_motor.TelemetrySnapshot.HallElectricalAngle.electrical_speed_rad_s

ObserverMinusHall_rad
ObserverMinusOpenLoop_rad
```

### 6.4 判断标准

| 现象 | 说明 | 是否可切无感 |
|---|---|---|
| `ObserverMinusHall` 基本水平 | 相位差稳定 | 可以考虑 |
| `ObserverMinusHall` 缓慢爬坡 | 速度估计不一致或模型误差 | 不建议 |
| `ObserverMinusHall` 周期性大幅摆动 | observer 未锁稳 | 不建议 |
| `Observer speed` 与 Hall 同号且接近 | 方向和速度正确 | 可以考虑 |
| `Observer speed` 有负尖峰 | 低速信噪比不足或参数问题 | 不建议 |
| `valid/locked` 稳定为 1 | 达到接管条件 | 可以考虑 |

---

## 7. 切入无感控制的工程策略

### 7.1 不能硬切

不建议直接：

```c
ControlAngle = ObserverAngle;
```

如果切换前：

```text
ObserverMinusHall = 0.626 rad
```

直接硬切等价于控制坐标系瞬间跳变约 36 度。结果可能是：

```text
Id/Iq 瞬间串扰
电流环输出突变
电机抖动
过流
失步
```

### 7.2 推荐流程

```text
1. OpenLoop 或 Hall 控制电机稳定旋转
2. Flux+PLL observer 旁路运行
3. 检查 valid/locked/stable_counter
4. 计算 ObserverMinusHall_rad
5. 如果误差稳定，记录平均值作为 observer_offset
6. observer 角度先减 offset
7. 使用 handoff blend 从 Hall/OpenLoop 平滑切到 observer
8. 完全切入 sensorless
```

### 7.3 offset 补偿

如果：

```text
ObserverMinusHall_rad = observer_angle - hall_angle
```

稳定在：

```text
observer_offset = 0.626 rad
```

则修正 observer 角：

```c
observer_angle_corrected =
    foc_math_wrap_0_2pi(observer_angle - observer_offset);
```

这样修正后：

```text
observer_angle_corrected ~= hall_angle
```

切换冲击会明显减小。

### 7.4 平滑融合

即使加了 offset，也建议融合：

```text
ControlAngle = blend(HallAngle, ObserverCorrectedAngle, ratio)
ratio: 0 -> 1
```

融合时间建议：

| 场景 | 融合时间 |
|---|---|
| 空载低风险测试 | 20 ms |
| 一般调试 | 50 ms |
| 带负载或参数不确定 | 100 ms |

融合时要同时观察：

```text
Id/Iq 是否突变
Vd/Vq 是否突变
母线电流是否异常
电机声音是否突然变尖
```

---

## 8. 参数调试方法

### 8.1 `pm_flux_linkage_wb`

`pm_flux_linkage_wb` 是最关键参数之一。

影响：

```text
磁链幅值约束
反电动势比例
速度估计比例
角度稳定性
```

如果该值不准，会出现：

```text
observer speed 平均值偏高/偏低
ObserverMinusHall 有稳定偏差
eta_state 幅值长期不接近 psi_f
```

### 8.2 `phase_resistance_ohm`

低速时 `Rs*i` 占比很高，所以 Rs 对低速观测影响大。

如果 Rs 偏差较大：

```text
低速 observer 角度严重扭曲
高速变好
带负载时误差变化明显
```

### 8.3 `ld_h / lq_h`

当前 Flux+PLL 中常用：

```c
Ls = 0.5f * (Ld + Lq)
```

对于表贴电机这个近似通常可接受。对于凸极明显的 IPMSM，误差会变大。

### 8.4 `observer_gain`

`observer_gain` 决定磁链幅值校正速度。

| 值 | 现象 |
|---|---|
| 太小 | 收敛慢，磁链漂移，角度滞后 |
| 合适 | 磁链幅值稳定，角度平滑 |
| 太大 | 噪声放大，角度抖动，速度尖峰 |

初期建议：

```text
500 -> 900 -> 1200
```

### 8.5 `pll_bandwidth`

PLL 带宽决定 raw angle 到输出角/速度的跟随程度。

| 值 | 现象 |
|---|---|
| 太小 | 角度滞后，速度响应慢 |
| 合适 | 平滑且能跟随 |
| 太大 | 追噪声，speed 抖动 |

当前工程中：

```c
Kp = 2 * pll_bandwidth
Ki = 0.25 * Kp * Kp
```

并用：

```c
Kp * Ts < 1
```

作为保守离散稳定约束。

### 8.6 切入速度阈值

Flux+PLL 不适合零速/极低速接管。建议先在高于以下速度测试：

```text
100 electrical rad/s
```

如果电机参数、采样和死区补偿较好，可以再往低速压。

---

## 9. 常见现象与诊断表

| 现象 | 可能原因 | 处理方法 |
|---|---|---|
| 低速 observer 角度 S 形扭曲 | 反电动势太弱 | 提高开环速度再测 |
| 提速后明显变好 | 正常，信噪比提升 | 继续用 Hall 对比误差 |
| observer speed 比 open-loop 高 10%~30% | 参数误差、开环实际转速不同、PLL 偏快 | 用 Hall speed 对比，不只看 open-loop |
| observer angle 与 Hall 有固定差 | offset、负载角、坐标约定差 | 记录 `ObserverMinusHall` 平均值 |
| `ObserverMinusHall` 基本水平 | 可补偿，可准备切换 | 加 offset + blend |
| `ObserverMinusHall` 缓慢爬坡 | 速度估计不一致 | 检查 `pm_flux_linkage`、Rs、采样方向 |
| observer 角度反向 | alpha/beta 符号、相序、电流采样方向错误 | 先确认 Hall/OpenLoop/电流方向 |
| locked 一直不上 | 速度太低、磁链幅值不稳、参数不准 | 提速，降低噪声，调参数 |
| 切无感瞬间抖动 | 角度硬切造成 dq 轴突变 | offset 补偿 + 50ms blend |
| 切无感后逐渐失步 | observer 能短时锁，但模型长期误差大 | 检查电压模型、死区、Rs 温漂 |

---

## 10. 推荐的上板验证流程

### 10.1 阶段 1：保持开环/Hall，旁路观察 observer

```text
控制角：OpenLoop 或 Hall
observer：每拍运行，只看 telemetry
速度：从 50 electrical rad/s 开始，逐步到 100/150/200
```

观察：

```c
ObserverElectricalAngle.electrical_angle_rad
ObserverElectricalAngle.electrical_speed_rad_s
Observer.output.valid
Observer.output.locked
Observer.stable_counter
ObserverMinusHall_rad
```

目标：

```text
ObserverMinusHall 基本水平
Observer speed 与 Hall speed 同号且接近
locked 稳定
```

### 10.2 阶段 2：记录 offset

稳定速度下记录：

```text
observer_offset = average(ObserverMinusHall_rad)
```

例如实测：

```text
observer_offset ~= 0.626 rad
```

### 10.3 阶段 3：只做角度修正，不切控制

先在 telemetry 中增加：

```c
ObserverCorrected_rad =
    foc_math_wrap_0_2pi(observer_angle - observer_offset);

ObserverCorrectedMinusHall_rad =
    foc_math_wrap_pm_pi(ObserverCorrected_rad - hall_angle);
```

确认修正后误差接近 0，并且不乱跳。

### 10.4 阶段 4：小电流、短时间融合切换

条件：

```text
Iq 较小
空载
速度高于无感可用阈值
母线限流保护有效
示波/J-Scope 已连接
```

流程：

```text
ratio = 0
每拍增加 ratio
20~100ms 内 ratio -> 1
ControlAngle = blend(HallAngle, ObserverCorrectedAngle, ratio)
```

观察：

```text
Iq 是否有冲击
Vq 是否突变
电机声音是否异常
observer 是否继续 locked
```

### 10.5 阶段 5：完全 sensorless

当 `ratio = 1` 后：

```text
ControlAngle = ObserverCorrectedAngle
```

继续观察：

```text
ObserverMinusHall 是否仍稳定
速度闭环是否可维持
低速降速过程中何处开始不稳
```

记录最低可靠速度，作为之后自动切换到 Hall/HFI/OpenLoop 的阈值。

---

## 11. 总结

当前这套无感调试路径的核心原则是：

```text
不要直接相信 observer
先让它旁路运行
用 Hall 做真值参考
用 ObserverMinusHall 判断稳定性
稳定后先补 offset
最后用 blend 平滑切入
```

这比直接切 `FOC_FEEDBACK_SOURCE_SENSORLESS` 安全得多。

本次实测得到的关键结论：

```text
低速 20 electrical rad/s：Flux+PLL 信噪比不足，角度扭曲
提高到 100 electrical rad/s：观测器明显稳定
ObserverMinusHall_rad ~= 0.626 rad：相位差约 36°，且基本稳定
```

因此当前状态可以进入下一阶段：

```text
observer offset 补偿
handoff blend
小电流无感切换测试
```

但仍不建议硬切，因为 36° 的角度跳变足以造成明显 dq 电流冲击。

---

## 附录 A：最小调试变量清单

```c
float volatile ObserverMinusHall_rad = 0.0f;
float volatile ObserverMinusOpenLoop_rad = 0.0f;
float volatile ObserverOffset_rad = 0.626f;
```

推荐 J-Scope 添加：

```c
ObserverMinusHall_rad
ObserverMinusOpenLoop_rad
g_foc_motor.TelemetrySnapshot.ObserverElectricalAngle.electrical_angle_rad
g_foc_motor.TelemetrySnapshot.ObserverElectricalAngle.electrical_speed_rad_s
g_foc_motor.Observer.output.valid
g_foc_motor.Observer.output.locked
g_foc_motor.Observer.stable_counter
```

---

## 附录 B：角度范围统一

不要直接比较：

```text
observer: -pi .. +pi
open_loop: 0 .. 2pi
```

应统一为误差：

```c
float err = foc_math_wrap_pm_pi(observer_angle - reference_angle);
```

或者把 observer 角转成：

```c
float observer_0_2pi = foc_math_wrap_0_2pi(observer_angle);
```

用于显示。

---

## 附录 C：切换伪代码

```c
if (observer_locked && speed_above_sensorless_min)
{
    observer_corrected =
        foc_math_wrap_0_2pi(observer_angle - observer_offset);

    handoff_ratio += sample_period_s / handoff_time_s;
    handoff_ratio = foc_math_clampf(handoff_ratio, 0.0f, 1.0f);

    foc_control_angle_blend(&hall_angle,
                            &observer_corrected_angle,
                            handoff_ratio,
                            &control_angle);
}
else
{
    handoff_ratio = 0.0f;
    control_angle = hall_angle;
}
```

注意：真正代码中 `observer_corrected_angle` 应该是 `foc_control_angle_t`，并保持 `valid/source/speed` 等字段一致。

---

*文档版本：v1.0*  
*最后更新：2026-06-18*  
*适用工程：STM32G4_FOC_template 当前 bring-up 分支*
