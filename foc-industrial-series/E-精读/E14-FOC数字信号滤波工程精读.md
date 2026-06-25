# E14 — FOC 数字信号滤波工程精读

> **文档目标**：深入解析 FOC 系统中数字滤波器的工程实践——一阶 IIR 低通滤波器的离散化与 alpha 参数计算、二阶 Butterworth 的预扭曲双线性变换、机械谐振 Notch 滤波器的零极点配置、FIR 与 IIR 在 FOC 各环节的选择标准（HFI 解调用 FIR，速度测量用 IIR），以及滤波器参数在线调试方法与离散时间稳定性验证。
> **精读对象**：ODrive DC calib 滤波 / VESC 速度滤波 / VESC biquad / MCSDK FMAC 加速
> **对照固件**：`STM32G4_FOC_template/App/Common/Src/common_filter.c`、`Tests/host/test_filter.c`
> **目标 MCU**：STM32G431 @170MHz
> **控制频率**：自研 10kHz, VESC 20kHz, ODrive 8kHz

---

## 目录

- [1. 滤波器在 FOC 系统中的角色总览](#1-滤波器在-foc-系统中的角色总览)
- [2. 一阶 IIR 低通滤波器](#2-一阶-iir-低通滤波器)
- [3. 二阶 Butterworth 低通滤波器](#3-二阶-butterworth-低通滤波器)
- [4. 机械谐振陷波滤波器](#4-机械谐振陷波滤波器)
- [5. FIR 与 IIR 在 FOC 中的选择](#5-fir-与-iir-在-foc-中的选择)
- [6. 滤波器参数调节方法](#6-滤波器参数调节方法)
- [7. 自对照：common_filter.c 逐行解读](#7-自对照common_filterc-逐行解读)
- [8. 四大项目滤波器对比表](#8-四大项目滤波器对比表)
- [9. 工程调参指南](#9-工程调参指南)
- [10. 失效模式与故障排查](#10-失效模式与故障排查)
- [11. 独立可运行验证代码](#11-独立可运行验证代码)

---

## 1. 滤波器在 FOC 系统中的角色总览

### 1.1 FOC 各环节的滤波需求

FOC 系统的不同环节对滤波器有截然不同的需求：

```
FOC 信号链路与滤波插入点:

ADC 采样 → 偏移校正 → LPF(可选) → Clarke → Park → PI 控制 → 反 Park → SVPWM → PWM
   ↑                     ↑                      ↑
噪声源:                ADC LPF:              电流反馈:
PWM 开关噪声           一阶 IIR                必须评估相位延迟
ADC 量化噪声           fc = 500-2000Hz        对带宽的影响

速度测量:
  传感器 → 位置差分 → LPF → 速度 PI
   ↑                    ↑
  量化噪声            速度 LPF:
  (编码器/Hall)        fc = 10-100Hz
                       强滤波, 延迟可以接受

HFI (高频注入):
  注入 → 带通滤波(提取载波) → 解调 → LPF(提取包络) → 角度误差
   ↑                          ↑
   FIR 带通                  低通阶数越高延迟越大
   线性相位关键              通常一阶足够

BEMF 观测器:
  Vαβ - Rs×Iαβ → LPF(滤除数字噪声) → PLL
                  ↑
                  二阶 Butterworth
                  相位特性需要已知且稳定
```

### 1.2 滤波器选择的通用原则

```
FOC 中的滤波器选择原则:

1. 电流环反馈滤波:
   必须最小相位延迟 → 优先一阶 IIR 或不用
   如果 fc 设置过低 → 电流环相位裕度降低 → 振荡

2. 速度测量滤波:
   允许较大延迟 → 一阶/二阶 IIR 均可
   主要目标是降低量化噪声

3. HFI 解调滤波:
   需要线性相位 (避免引起角度误差) → FIR 优先
   FIR 延时可预测、可补偿

4. 观测器滤波:
   需要已知相移特性 → 二阶 Butterworth (相位特性平坦)
   用于滤除 PWM 开关噪声而不显著引入相位畸变

5. 谐振抑制:
   必须在谐振频率处提供 > 20dB 衰减
   → Notch 滤波器 (双 T 或二阶 IIR 陷波)
```

### 1.3 滤波器的代价

```c
// 每个滤波器都会引入:
//   1. 幅值衰减 (在截止频率附近)
//   2. 相位延迟 (降低控制环相位裕度)
//   3. 群延迟 (增加系统响应时间)
//   4. CPU 消耗

// 经验法则:
//   - 控制环内部的滤波器: BW_filter >= 5 x BW_control
//   - 如果滤波器导致相位裕度 < 30°, 系统将开始振荡
//   - 每增加一阶 IIR, 在高频处相位额外滞后 90°
```

---

## 2. 一阶 IIR 低通滤波器

### 2.1 物理原理与离散化

一阶 RC 低通滤波器的连续传递函数：

```
H(s) = 1 / (1 + s x RC) = 1 / (1 + s x tau)

其中:
  tau = RC = 1 / (2pi x fc)
  fc = 截止频率 (-3dB)
```

**离散化：阶跃响应不变法**

一阶 LPF 的阶跃响应：

```
y(t) = x(t) x (1 - e^(-t/tau))
```

离散化后：

```
y[n] = y[n-1] + alpha x (x[n] - y[n-1])

其中:
  alpha = 1 - e^(-Ts/tau)
```

**常用的 alpha 近似公式**：

```c
// 方法 1: 精确指数 (推荐)
alpha = 1.0f - expf(-2.0f * (float)M_PI * cutoff_hz * sample_period_s);

// 方法 2: RC 近似 (自研固件使用的方法)
float rc = 1.0f / (2.0f * (float)M_PI * cutoff_hz);
alpha = sample_period_s / (rc + sample_period_s);

// 方法 3: 一阶线性近似 (当 fc x Ts << 1 时)
alpha = 2.0f * (float)M_PI * cutoff_hz * sample_period_s;
```

三种方法在 `fc x Ts = 0.01` 时的比较：

```
精确指数法:    alpha = 0.0623
RC 近似法:     alpha = 0.0590  (误差 5.3%)
一阶近似法:    alpha = 0.0628  (误差 0.8%)

当 fc x Ts < 0.001 时, 三种方法趋于一致
对于 FOC 典型值 fc=100Hz, Ts=0.0001 (fcxTs=0.01):
  推荐使用 RC 近似法, 简单且误差可控
```

### 2.2 频率响应分析

```
一阶 LPF 的幅频和相频:

幅频:  |H(f)| = 1 / sqrt(1 + (f/fc)^2)
  在 fc: -3dB (幅值衰减到 0.707)
  滚降率: -20dB/decade

相频:  angle_H(f) = -arctan(f/fc)
  在 fc: -45 deg
  在 0.1 x fc: -5.7 deg
  
对于 FOC 系统:
  fc = 500Hz, Ts = 100us:
    在 100Hz (电流环带宽): 相位延迟约 -11 deg
    在 500Hz: 相位延迟约 -45 deg (显著影响稳定性)

  fc = 50Hz, Ts = 100us:
    在 100Hz: 相位延迟约 -63 deg (很大)
    所以速度滤波可以 fc 很低, 但电流滤波必须 fc 较高
```

### 2.3 自研固件的实现

`common_filter.c` 第 28-47 行：

```c
void common_lpf_init_cutoff(common_lpf_t *filter, float cutoff_hz, float sample_period_s)
{
    float rc = 0.0f;
    float alpha = 1.0f;

    if ((cutoff_hz > 0.0f) && (sample_period_s > 0.0f))
    {
        rc = 1.0f / (2.0f * COMMON_PI_F * cutoff_hz);
        alpha = sample_period_s / (rc + sample_period_s);
    }

    common_lpf_init_alpha(filter, alpha);
}
```

**滤波器状态结构** (`common_filter.h` 第 20-25 行)：

```c
typedef struct
{
    float alpha;        // 滤波系数, 范围 [0,1], 越大响应越快
    float output;       // 当前滤波输出
    bool initialized;   // 是否已经接收第一个有效输入
} common_lpf_t;
```

**状态管理** (`common_lpf_run` 第 55-67 行)：

```c
float common_lpf_run(common_lpf_t *filter, float input)
{
    if (!filter->initialized)
    {
        // 首个样本直接作为初值, 避免滤波器从 0 爬升产生虚假启动瞬态
        filter->output = input;
        filter->initialized = true;
        return filter->output;
    }

    filter->output += filter->alpha * (input - filter->output);
    return filter->output;
}
```

**关键设计决策**：
- `initialized` 标志避免了启动时的初始瞬态（第一次输出直接等于输入）
- alpha 被钳位到 [0, 1], alpha=1 时输出等于输入（无滤波）
- 没有 NaN 保护——NaN 输入会传播 NaN 输出（在测试中已记录为已知行为）

### 2.4 ODrive DC 校准滤波

ODrive 的 DC 偏移校准使用一阶 IIR：

```c
// ODrive DC 校准滤波 (motor.cpp 简化)
// 用于电流偏移的在线追踪

void Motor::dc_calib_cb(const Iph_ABC_t& current) {
    if (!is_armed_) {
        // alpha = current_meas_period / DC_CALIB_TAU
        // current_meas_period = 125us (8kHz), DC_CALIB_TAU = 0.2s
        // alpha ~= 6.25e-4  -- 非常慢
        const float alpha = current_meas_period / DC_CALIB_TAU;

        dc_calib_.phB = dc_calib_.phB + alpha * (current.phB - dc_calib_.phB);
        dc_calib_.phC = dc_calib_.phC + alpha * (current.phC - dc_calib_.phC);
    }
}
```

**工程分析**：
- alpha ~= 6.25e-4, 对应 fc = alpha / (2pi x Ts) = 6.25e-4 / (2pi x 125e-6) ~= 0.8Hz
- 这是为了抑制 PWM 开关噪声和测量噪声，但温度跟踪速度极慢
- 在快速温升场景（如绕组短路加热）中，这个滤波器无法跟踪偏移漂移

### 2.5 VESC 速度滤波

VESC 的速度测量滤波使用一阶 IIR：

```c
// VESC 速度滤波 (mc_interface.c 简化)
// VESC 的速度来自编码器或 Hall 传感器的位置差分

#define SPEED_FILTER_ALPHA 0.05f  // fc ~= 160Hz @ 20kHz

static float speed_filtered = 0.0f;
void update_speed_filtered(float raw_speed) {
    static bool first = true;
    if (first) {
        speed_filtered = raw_speed;
        first = false;
        return;
    }
    speed_filtered += SPEED_FILTER_ALPHA * (raw_speed - speed_filtered);
}
```

**alpha = 0.05 的分析**：
- 在 20kHz 采样下, fc = 0.05 / (2pi x 50e-6) ~= 159Hz
- 对于速度环（通常带宽 10-50Hz）, 这个滤波器引入的延迟很小
- 足够滤除编码器量化噪声（低速时编码器每拍跳变）

---

## 3. 二阶 Butterworth 低通滤波器

### 3.1 Butterworth 特性

Butterworth 滤波器以最大平坦通带响应著称：

```
二阶 Butterworth LPF:
  H(s) = omega_c^2 / (s^2 + 2 x zeta x omega_c x s + omega_c^2)

  其中:
    zeta = 0.707 (Butterworth 条件: 最大平坦)
    omega_c = 2pi x fc (截止角频率)

  幅频在 omega_c: -3dB
  滚降率: -40dB/decade (一阶的两倍)
  通带: 无纹波
```

**为什么需要二阶？**

一阶 LPF 的衰减率是 -20dB/decade。对于 SMO 的反电势估计，BEMF 信号中的 chattering 频率等于 PWM 频率（20kHz），而基波频率是 0-500Hz。一阶滤波器难以在 500Hz 和 20kHz 之间提供足够的衰减。

```
衰减对比:
  f_signal = 300Hz, f_noise = 20kHz

  一阶 LPF, fc=500Hz:  20kHz -> 衰减 = 20 x log10(20k/500) ~= 32dB
  二阶 LPF, fc=500Hz:  20kHz -> 衰减 = 40 x log10(20k/500) ~= 64dB
  -> 二阶多提供 32dB 的 chattering 抑制
```

### 3.2 双线性变换与预扭曲

将模拟 Butterworth 转换为数字滤波器使用双线性变换：

```
s = (2/Ts) x (1 - z^-1) / (1 + z^-1)

为保证数字截止频率与模拟一致, 需要预扭曲:
  omega_analog = (2/Ts) x tan(omega_digital x Ts / 2)
```

**预扭曲的必要性**：

```c
// 当 fc 远低于采样率 (fc << fs) 时, 预扭曲的影响很小
// fc = 100Hz, fs = 10kHz:
//   w_d = 2pi x 100 = 628.3 rad/s
//   w_a = (2/0.0001) x tan(628.3 x 0.0001 / 2)
//        = 20000 x tan(0.03142) = 628.4 rad/s
//   差异: 0.02%  -- 可忽略

// fc = 1kHz, fs = 10kHz:
//   w_d = 2pi x 1000 = 6283 rad/s
//   w_a = 20000 x tan(0.1571) = 20000 x 0.1584 = 3168 rad/s
//   差异: 约 2 倍! -- 必须预扭曲
```

### 3.3 系数计算与验证

```c
// 二阶 Butterworth LPF 系数计算 (fc=500Hz, fs=10kHz)

float Ts = 0.0001f;
float fc = 500.0f;

// Step 1: 预扭曲
float wc = 2.0f * (float)M_PI * fc;
float wa = (2.0f / Ts) * tanf(wc * Ts / 2.0f);

// Step 2: 模拟滤波器系数
// H(s) = wa^2 / (s^2 + sqrt(2)x wa x s + wa^2)
float wa2 = wa * wa;
float den_a1 = 1.41421356f * wa;  // sqrt(2) * wa
float den_a2 = wa2;

// Step 3: 双线性变换系数
float k = 2.0f / Ts;
float k2 = k * k;
float d = k2 + den_a1 * k + den_a2;

float b0 = wa2 / d;
float b1 = 2.0f * wa2 / d;
float b2 = wa2 / d;
float a1 = 2.0f * (k2 - den_a2) / d;
float a2 = (k2 - den_a1 * k + den_a2) / d;

// DC 增益验证: H(z=1) 应约等于 1
float dc_gain = (b0 + b1 + b2) / (1.0f + a1 + a2);
// dc_gain 应非常接近 1.0 (偏离超过 0.001 说明计算有误)
```

### 3.4 BEMF 观测器 LPF

在 BEMF 观测器中, 二阶 Butterworth LPF 被用于滤除 PWM 开关噪声：

```c
// BEMF 观测器中的滤波器 (foc_observer.c 设计示例)

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float z1_alpha, z2_alpha;
    float z1_beta, z2_beta;
} bemf_lpf_t;

// fc = 2000Hz (BEMF 频率远低于开关频率)
// fs = 10kHz
// 预扭曲后计算系数:
// b0 = 0.2065, b1 = 0.4130, b2 = 0.2065
// a1 = -0.3695, a2 = 0.1958

void bemf_lpf_process(bemf_lpf_t *f, float in_alpha, float in_beta,
                       float *out_alpha, float *out_beta) {
    // 同时处理 alpha 和 beta 两路 (共享相同系数)
    *out_alpha = f->b0 * in_alpha + f->z1_alpha;
    f->z1_alpha = f->b1 * in_alpha - f->a1 * *out_alpha + f->z2_alpha;
    f->z2_alpha = f->b2 * in_alpha - f->a2 * *out_alpha;

    *out_beta = f->b0 * in_beta + f->z1_beta;
    f->z1_beta = f->b1 * in_beta - f->a1 * *out_beta + f->z2_beta;
    f->z2_beta = f->b2 * in_beta - f->a2 * *out_beta;
}
```

**为什么 BEMF 观测器用二阶而不是一阶**：
- 一阶在 fc=2kHz 时在开关频率 (20kHz) 的衰减仅为 -20dB
- 二阶在 20kHz 时有 -40dB 衰减, 开关噪声抑制更好
- 二阶 Butterworth 的相位特性比二阶 Chebyshev 更平坦, 对 PLL 影响更小

### 3.5 HFI 解调输出 LPF

高频注入 (HFI) 解调后需要低通滤波提取角度误差信号：

```c
// HFI 解调滤波器 (foc_motor.c 第 177-179 行)

// 自研固件在 HFI debug 中使用一阶 LPF:
pDebug->DemodLpfA +=
    FOC_HFI_DEBUG_DEMOD_LPF_ALPHA *
    (pDebug->DemodRawA - pDebug->DemodLpfA);

// FOC_HFI_DEBUG_DEMOD_LPF_ALPHA = 0.03
// 在 10kHz 下: fc = 0.03 / (2pi x 0.0001) ~= 48Hz

// HFI 载波频率通常 500-2000Hz
// 解调后的信号包含了:
//   1. 角度误差的直流分量 (需要的)
//   2. 2x 载波频率分量  (需要滤除)
// 48Hz 的截止频率:
//   - 角度误差带宽受限 (< 48Hz)
//   - 但 2x 载波 (1000-4000Hz) 被充分抑制
```

---

## 4. 机械谐振陷波滤波器

### 4.1 问题描述

机械传动系统（同步带、减速齿轮、弹性联轴器）会引入机械谐振：

```
典型频率响应:
幅值
|
|         ---- 谐振峰 (Q=5-20)
|         |
| ---------               -------- 频率
|
+-------------------------------->
          谐振频率 fr

一个 1mHz 测试信号在 fr 处可能被放大 10-20dB
导致速度环在该频率处振荡
产生机械噪声、位置误差, 甚至损坏设备
```

### 4.2 Notch 滤波器传递函数

二阶 IIR Notch 滤波器：

```
H(s) = (s^2 + omega_n^2) / (s^2 + omega_n/Q x s + omega_n^2)

在 omega = omega_n 处增益趋近于 0 (深陷)
Q 控制陷波宽度: Q 大 -> 窄陷波, Q 小 -> 宽陷波
```

### 4.3 VESC 的可配置 Biquad

VESC 实现了可配置的双二次滤波器 (Biquad), 可以运行低通、高通、带通、Notch：

```c
// VESC Biquad 滤波器 (biquad.c 简化)

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
} biquad_t;

// 初始化 Notch 滤波器
void biquad_init_notch(biquad_t *f, float f0, float Q, float fs)
{
    float w0 = 2.0f * (float)M_PI * f0 / fs;  // 归一化角频率
    float alpha = sinf(w0) / (2.0f * Q);
    float cos_w0 = cosf(w0);
    float scale = 1.0f / (1.0f + alpha);

    f->b0 = scale;
    f->b1 = scale * (-2.0f * cos_w0);
    f->b2 = scale;
    f->a1 = scale * (-2.0f * cos_w0);
    f->a2 = scale * (1.0f - alpha);

    f->x1 = f->x2 = 0.0f;
    f->y1 = f->y2 = 0.0f;
}

float biquad_process(biquad_t *f, float x)
{
    float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2
              - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}
```

**VESC 中使用 Biquad 的场景**：

```c
// VESC 将 Biquad 插入到速度环输出到电流环给定之间:
// 速度 PI -> Biquad Notch -> 电流限幅 -> 电流环

// 这样谐振频率处的速度命令分量被衰减
// 不改变电流环本身的设计

// VESC 的配置:
// 用户可以调整:
//   - f0: 谐振频率 (需要扫频测试确定)
//   - Q: 品质因数 (Q 越高陷波越窄, 对参数误差越敏感)
//   - 增益: 可选的增益调整
```

### 4.4 MCSDK 的 Biquad 滤波器

MCSDK 提供标准化的 Biquad 滤波链：

```c
// MCSDK Biquad 滤波器链 (mc_interface.c 简化)
// MCSDK 允许级联多个 Biquad

typedef struct {
    biquad_t sections[BIQUAD_MAX_SECTIONS];
    uint8_t count;
} biquad_chain_t;

void biquad_chain_process(biquad_chain_t *chain, float *data, uint16_t len) {
    uint16_t i;
    for (i = 0; i < len; i++) {
        float x = data[i];
        uint8_t s;
        for (s = 0; s < chain->count; s++) {
            x = biquad_process(&chain->sections[s], x);
        }
        data[i] = x;
    }
}
```

**MCSDK 使用 Biquad 链的典型场景**：
- 第一个 Biquad: 低通 (滤除 Hz 级噪声)
- 第二个 Biquad: Notch (抑制机械谐振)
- 第三个 Biquad: 可选附加滤波

### 4.5 谐振频率自动检测

高级实现可以自动检测谐振频率：

```c
// 谐振频率自动检测方法:

// 方法 1: 扫频激励
//   在速度指令上注入扫频信号 (chirp)
//   测量速度反馈的幅值响应
//   识别幅值最大的频率 = 谐振频率

// 方法 2: FFT 分析
//   在稳态运行中采集速度误差信号
//   计算 FFT
//   寻找幅值异常的频率

// 方法 3: 自激检测
//   在速度环输出中注入小扰动
//   如果观察到持续的频率成分 -> 可能存在谐振
//   通过锁相环跟踪该频率 -> 自动配置 Notch
```

---

## 5. FIR 与 IIR 在 FOC 中的选择

### 5.1 两种滤波器类型的核心区别

| 特性 | IIR (无限冲激响应) | FIR (有限冲激响应) |
|------|-------------------|-------------------|
| 反馈 | 有 (输出反馈到输入) | 无 (只有前馈) |
| 阶数要求 | 低 (2-4 阶即可) | 高 (需要 20-100 阶) |
| 相位特性 | 非线性 (依赖频率) | 线性 (对称系数时) |
| 计算量 | 低 (每拍 5 次乘加/阶) | 高 (每拍 N 次乘加) |
| 稳定性 | 可能不稳定 | 总是稳定 (只有零点) |
| 延迟 | 低 (对应同衰减) | 高 (N/2 拍群延迟) |
| 启动瞬态 | 需要初始化 | 无 |

### 5.2 FOC 中的适用场景

```
电流环反馈滤波:
  ★ IIR 一阶 (或者不用滤波器)
  原因: 电流环带宽 500-2000Hz, 任何额外相位延迟都会降低稳定性
  FIR 的 N/2 拍延迟不可接受 (100 阶 FIR 在 10kHz 下延迟 5ms!)

速度测量滤波:
  ★ IIR 一阶/二阶
  原因: 速度环带宽低 (10-50Hz), 可以容忍较大延迟
  FIR 的计算量在这里不是问题, 但 IIR 实现更简单

HFI 解调:
  ★ FIR 带通 + IIR 低通
  原因:
    - 载波提取需要线性相位 -> FIR 带通
    - 解调后包络提取可以 IIR (但需评估延迟)

  自研固件目前使用 IIR 低通 (DemodLpfA),
  但在载波提取阶段没有专用的 FIR 带通

观测器 BEMF 滤波:
  ★ IIR 二阶 Butterworth
  原因: 已知且平坦的相位特性, 低计算量

Notch 谐振抑制:
  ★ IIR 二阶
  原因: FIR 需要极高阶数才能产生窄带陷波
  二阶 IIR Notch 即可实现 20dB 衰减

ADC 采样前抗混叠:
  ★ 硬件 RC + FIR (可选)
  原因:
    - 硬件 RC 提供第一道抗混叠
    - STM32G4 ADC 采样前有内置的硬件滤波
```

### 5.3 HFI 中的 FIR 带通滤波器

HFI 需要提取载波频率附近的信号分量：

```c
// HFI 载波提取用 FIR 带通 (设计示例)

// HFI 注入频率: f_hfi = 1000Hz
// 采样频率: fs = 10000Hz
// 带通中心: 1000Hz
// 带宽: 200Hz (900-1100Hz)

// 使用窗函数法设计 FIR 带通:
#define FIR_TAPS 51  // 奇数才能对称

static float fir_coeff[FIR_TAPS];
static float fir_buffer[FIR_TAPS];

void hfi_fir_init(float fc_center, float bw, float fs)
{
    float w_low = 2.0f * (float)M_PI * (fc_center - bw/2) / fs;
    float w_high = 2.0f * (float)M_PI * (fc_center + bw/2) / fs;
    int i;

    for (i = 0; i < FIR_TAPS; i++) {
        int n = i - FIR_TAPS/2;
        if (n == 0) {
            fir_coeff[i] = (w_high - w_low) / (float)M_PI;
        } else {
            fir_coeff[i] = (sinf(w_high * n) - sinf(w_low * n)) / ((float)M_PI * n);
        }
        // 加 Hanning 窗
        float window = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (FIR_TAPS - 1));
        fir_coeff[i] *= window;
    }
}

float hfi_fir_process(float x)
{
    // 环形缓冲区实现
    static int idx = 0;
    fir_buffer[idx] = x;
    idx = (idx + 1) % FIR_TAPS;

    float y = 0;
    int i;
    for (i = 0; i < FIR_TAPS; i++) {
        int buf_idx = (idx - 1 - i + FIR_TAPS) % FIR_TAPS;
        y += fir_coeff[i] * fir_buffer[buf_idx];
    }
    return y;
}

// 51 阶 FIR 在 10kHz 下的延迟:
// 群延迟 = (FIR_TAPS - 1) / 2 = 25 拍 = 2.5ms
// 这个延迟在 HFI 解调链中是可预测的, 可以在角度估算中补偿
```

### 5.4 自研固件中的 HFI 调试滤波器

自研固件当前的 HFI 解调使用 IIR：

```c
// foc_motor.c 第 168-183 行 (HFI debug 信号处理)

// IQ 低通: 提取 IQ 直流分量
pDebug->IqLpfA += FOC_HFI_DEBUG_IQ_LPF_ALPHA * (iq_meas_a - pDebug->IqLpfA);
// IQ 高频分量 = IQ 全信号 - IQ 直流
pDebug->IqHfA = iq_meas_a - pDebug->IqLpfA;

// 解调: IQ 高频 x 载波信号 (sin/cos)
demod_sin_raw_a = 2.0f * pDebug->IqHfA * sin_hfi;
demod_cos_raw_a = 2.0f * pDebug->IqHfA * cos_hfi;

// 解调后低通: 提取包络
pDebug->DemodLpfA += FOC_HFI_DEBUG_DEMOD_LPF_ALPHA *
                     (pDebug->DemodRawA - pDebug->DemodLpfA);
```

**当前实现的局限**：
- `IqHfA` 是通过减去低通分量分离的, 不是专用的带通滤波
- 这会包含非载波频率分量, 在高次谐波丰富的场景中不准确
- 改进方向：使用 FIR 带通提取载波附近分量

---

## 6. 滤波器参数调节方法

### 6.1 截止频率选择方法论

```
电流环 LPF 截止频率选择:
  Step 1: 确定电流环目标带宽 f_bw
  Step 2: 选择 LPF 的 fc = (3-10) x f_bw
  Step 3: 检查相位裕度

  例如: f_bw = 200Hz
    fc = 1000Hz -> 在 200Hz 处的相移约 -11 deg
    系统原有的相位裕度如果是 45 deg, 还剩 34 deg
    通常可接受

速度 LPF 截止频率选择:
  Step 1: 确定速度环带宽 (通常是电流环的 1/10-1/20)
  Step 2: fc = (2-5) x f_bw_speed
  Step 3: 滤波器延迟不应超过速度环周期的 1/3

  例如: f_bw_speed = 20Hz
    fc = 80Hz -> 在 20Hz 处相移约 -14 deg
    速度环周期 50ms, 滤波器延迟约 2ms, 可接受

Notch 滤波器参数:
  Step 1: 确定谐振频率 fr (通过扫频或 FFT)
  Step 2: 选择 Q = 5-20 (窄陷波 vs 宽陷波)
  Step 3: 验证陷波深度 > 谐振峰高度

  Q 的选择:
    高 Q (=20): 窄陷波, 对 fr 变化敏感
    低 Q (=5): 宽陷波, 鲁棒性好但影响更宽的频率范围
```

### 6.2 滤波器稳定性验证

```c
// IIR 滤波器稳定性验证 (所有极点必须在单位圆内)

// 对于二阶 IIR: H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
// 极点是方程: z^2 + a1*z + a2 = 0 的解
// 稳定性条件: |z| < 1

// 朱利准则 (Jury's test) 对于二阶:
// 1. |a2| < 1
// 2. |a1| < 1 + a2

bool biquad_is_stable(float a1, float a2)
{
    if (fabsf(a2) >= 1.0f) return false;       // 条件 1
    if (fabsf(a1) >= 1.0f + a2) return false;   // 条件 2
    return true;
}

// 例如, 一个 Butterworth LPF (fc=500Hz, fs=10kHz):
// a1 = -0.3695, a2 = 0.1958
// |0.1958| < 1  OK
// |-0.3695| < 1.1958  OK
// -> 稳定

// 一个高 Q Notch (f0=200Hz, Q=20, fs=10kHz):
// a1 = -1.9876, a2 = 0.9877
// |0.9877| < 1  OK
// |-1.9876| < 1.9877  OK
// -> 稳定 (刚好在边界内)
// Q 更高可能导致不稳定!
```

### 6.3 在线调试方法

```
滤波器在线调试:
  1. 先不加任何滤波器运行电流环
  2. 增加电流反馈 LPF, 观察 Iq 纹波变化
  3. 如果纹波变小, 电流环没有振荡 -> 可以继续保持
  4. 如果电流环开始振荡 (声音异常或 Iq 示波显示高频振荡) -> 滤波器延迟太大了

  速度环同理:
  1. 先不加速度滤波, 在目标速度下观察速度误差
  2. 逐步降低 fc, 直到速度误差 RMS 不再改善
  3. 如果速度环开始振荡 (速度过冲/欠调) -> fc 太低

  Notch 滤波器调试:
  1. 用手转动电机轴, 感受机械谐振频率
  2. 注入扫频信号或 FFT 分析确定精确频率
  3. 从 Q=10 开始, 逐步降低 Q 直到谐振被抑制
  4. 检查: 加入 Notch 后, 速度环带宽是否有显著变化
```

### 6.4 频率响应速查表

```
频率响应速查 (一阶 IIR, 10kHz 采样):

fc(Hz)    alpha    100Hz相移    1000Hz衰减   时间常数
─────────────────────────────────────────────────────
10        0.0063   -5.7deg      -0.04dB      15.9ms
50        0.0314   -26.6deg     -1.0dB       3.2ms
100       0.0623   -45.0deg     -3.0dB       1.6ms   <- 常用速度滤波
500       0.271    -78.7deg     -14.0dB      0.32ms
1000      0.456    -84.3deg     -20.0dB      0.16ms
2000      0.704    -87.1deg     -26.0dB      80us
```

---

## 7. 自对照：common_filter.c 逐行解读

### 7.1 文件结构

`common_filter.c` (67 行) 是一个极简的一阶 LPF 实现：

| 函数 | 行号 | 功能 |
|------|------|------|
| `common_lpf_init_alpha()` | 16-26 | 用固定 alpha 初始化 |
| `common_lpf_init_cutoff()` | 28-47 | 用截止频率初始化 |
| `common_lpf_reset()` | 49-52 | 复位滤波器状态 |
| `common_lpf_run()` | 55-67 | 执行一拍滤波 |

### 7.2 核心实现逐行分析

**common_lpf_init_alpha (第 16-26 行)**：

```c
void common_lpf_init_alpha(common_lpf_t *filter, float alpha)
{
    memset(filter, 0, sizeof(*filter));
    filter->alpha = common_math_clampf(alpha, 0.0f, 1.0f);
}
```

- `memset` 把 `output` 归零, `initialized` 设为 false
- `alpha` 被钳位到 [0,1], 防止非法参数导致的不稳定

**common_lpf_init_cutoff (第 28-47 行)**：

```c
void common_lpf_init_cutoff(common_lpf_t *filter, float cutoff_hz, float sample_period_s)
{
    float rc = 0.0f;
    float alpha = 1.0f;

    if ((cutoff_hz > 0.0f) && (sample_period_s > 0.0f))
    {
        rc = 1.0f / (2.0f * COMMON_PI_F * cutoff_hz);
        alpha = sample_period_s / (rc + sample_period_s);
    }

    common_lpf_init_alpha(filter, alpha);
}
```

- cutoff_hz 或 sample_period_s 为 0 时, alpha 默认为 1.0 (无滤波)
- 使用 RC 近似法计算 alpha, 实现简单, 误差在 fc x Ts < 0.1 时 < 5%
- 对于自研固件 10kHz 采样 + 常用 fc 范围 (10-1000Hz), 误差完全可接受

**common_lpf_run (第 55-67 行)**：

```c
float common_lpf_run(common_lpf_t *filter, float input)
{
    if (!filter->initialized)
    {
        filter->output = input;
        filter->initialized = true;
        return filter->output;
    }

    filter->output += filter->alpha * (input - filter->output);
    return filter->output;
}
```

- `y += alpha * (x - y)` 比等效的 `y = alpha*x + (1-alpha)*y` 少一次乘法
- 在 Cortex-M4F 上只需要 3 条 FPU 指令: SUB + MLA + STR
- `initialized` 标志解决了启动瞬态问题——相比输出从 0 开始爬升的方式, 首次直通减少了约 3-5 个时间常数的建立时间

### 7.3 测试覆盖 (test_filter.c)

```c
// test_filter.c 中的测试用例:

// 1. test_lpf_init_alpha_first_pass_through
//    alpha=1 -> 输出=输入, 验证: 首次调用输出 = 5.0

// 2. test_lpf_init_alpha_steady_state
//    alpha=0.1, 输入=10, 验证: 200 次后输出约等于 10

// 3. test_lpf_init_cutoff_first_init_with_input
//    fc=60Hz, fs=1kHz, 验证: 首次返回输入值

// 4. test_lpf_reset_clears_state
//    验证: reset 后 initialized = false

// 5. test_lpf_alpha_clamped
//    alpha=5 被钳位到 1, 验证: alpha=1 -> 直通

// 6. test_lpf_nan_propagates
//    验证: NaN 输入 -> NaN 输出 (记录已知行为)
```

### 7.4 未实现但值得改进的特性

```c
// 1. NaN 保护
float common_lpf_run_safe(common_lpf_t *filter, float input)
{
    if (!isfinite(input)) {
        // NaN 或 Inf 输入 -> 保持上次输出
        if (filter->initialized) return filter->output;
        return 0.0f;
    }
    return common_lpf_run(filter, input);
}

// 2. 多通道批量处理
typedef struct {
    common_lpf_t alpha;
    common_lpf_t beta;
} common_lpf_2ch_t;

void common_lpf_2ch_run(common_lpf_2ch_t *f,
                         float in_a, float in_b,
                         float *out_a, float *out_b)
{
    *out_a = common_lpf_run(&f->alpha, in_a);
    *out_b = common_lpf_run(&f->beta, in_b);
    // 比分别调用两次 lpf_run 省去了函数调用开销
}

// 3. 参数在线更新
void common_lpf_update_alpha(common_lpf_t *filter, float new_alpha)
{
    // 运行时切换 alpha 不会导致状态突变
    filter->alpha = common_math_clampf(new_alpha, 0.0f, 1.0f);
}
```

---

## 8. 四大项目滤波器对比表

| 特性 | ODrive | VESC | MCSDK | 自研 common_filter.c |
|------|--------|------|-------|---------------------|
| 一阶 IIR LPF | 有 (DC calib) | 有 (速度/电压) | 有 (通用) | 有 (通用) |
| alpha 配置 | 从 tau 计算 | 固定常量 | 从 fc 计算 | 从 fc 或 alpha 均可 |
| 二阶 Butterworth | 无 | 无 (有通用 Biquad) | 有 | 无 (暂无) |
| Biquad 通用结构 | 无 | 有 (LP/HP/NOTCH/ALL) | 有 (链式) | 无 |
| Notch 滤波器 | 无 | 有 (Biquad Notch) | 有 (Biquad) | 无 |
| FIR 滤波器 | 无 | 无 | 有 (HFI) | 无 |
| 启动瞬态处理 | 无特别处理 | first 标志 | 无特别处理 | initialized 标志 |
| 截止频率方法 | tau->alpha | 固定的 alpha | fc->alpha | fc->alpha 或直接 alpha |
| 相位特性预测 | 一阶已知 | 取决于配置 | 可计算 | 一阶已知 |
| 多通道批量 | 无 | 无 | 有 (3 相) | 无 |
| FMAC 加速 | 无 | 无 | STM32G4 FMAC | 无 |
| 支持的滤波器 | 一阶 IIR | Biquad 全系列 | Biquad 全系列 | 一阶 IIR |

---

## 9. 工程调参指南

### 9.1 参考试用值

```c
// 电流环反馈 LPF:
// 如果电流噪声明显, 建议从 fc=2000Hz 开始, 逐步降低
// 当前自研默认: FOC_CFG_CURRENT_FILTER_ALPHA = 1.0 (不滤波)

// 速度滤波:
// 自研固件未在 common_filter 中实现速度滤波
// 建议在速度环输入端添加一阶 IIR, fc=20-100Hz

// HFI 解调滤波 (自研当前值):
// FOC_HFI_DEBUG_DEMOD_LPF_ALPHA = 0.03 -> fc ~= 48Hz
// 对于 HFI 解调, 建议 fc = 载波频率 / (20-50)
// 载波 1000Hz -> fc = 20-50Hz
```

### 9.2 多滤波器级联的注意事项

```c
// 不要级联两个截止频率相同的滤波器!
//
// 相同 fc 的两个一阶 IIR 级联:
//   总传递函数 = H(s)^2
//   在 fc 处: 不是 -3dB, 而是 -6dB
//   相位延迟加倍
//   截止频率实际上移到了 fc x sqrt(2^(1/2) - 1) ~= 0.64 x fc
//   -> 不要级联! 直接用一个二阶 Butterworth 代替

// 不同 fc 的滤波器级联:
//   先通过 fc 高的, 再通过 fc 低的
//   高 fc 滤除高频噪声, 低 fc 进一步平滑
//   例: 电流环 LPF (fc=1000Hz) -> 速度环 LPF (fc=50Hz)
//   两个滤波器作用在不同环路上, 互不影响
```

### 9.3 MCSDK 的 FMAC 硬件加速

STM32G4 的 FMAC (滤波器数学加速器) 专为 IIR/FIR 滤波设计：

```c
// STM32G4 FMAC 特性:
// - 硬件卷积加速器
// - 自动处理环形缓冲区和系数乘法
// - 每次滤波器更新只需写入输入, 读取输出
// - 不占用 CPU 的 FPU 周期

// FMAC 初始化 (HAL 驱动):
void fmac_init_biquad(FMAC_HandleTypeDef *hfmac, biquad_t *f) {
    // 配置 FMAC 为 Biquad 模式
    // 写入系数 b0, b1, b2, a1, a2
    // 设置输入/输出缓冲区
}

// FMAC 执行滤波 (硬件加速):
float fmac_process(FMAC_HandleTypeDef *hfmac, float x) {
    // 写输入到 FMAC 数据寄存器
    // 等待 3 个周期
    // 读输出
    // 整个过程约 4 个 CPU 周期
    // 而纯软件 Biquad 需要约 15-20 个周期
}
```

---

## 10. 失效模式与故障排查

| 失效模式 | 根因 | 排查方法 |
|---------|------|---------|
| 电流环振荡 | 反馈 LPF 截止频率太低导致相位裕度不足 | 逐步提高 fc 或完全关闭 LPF |
| 速度测量延迟大 | 速度 LPF fc 太低 | 在示波器上对比原始速度和滤波后速度的过零时间差 |
| HFI 角度收敛慢或不收敛 | 解调后 LPF fc 太低 | 增大 alpha (提高 fc), 检查解调信号幅度 |
| Notch 滤波器引起振荡 | Q 值太高, 极点接近单位圆 | 降低 Q, 或重新确认谐振频率 |
| 启动时出现瞬态过冲 | 滤波器初始化为 0, 第一个有效输入产生瞬态 | 使用 initialized 标志 (自研固件已实现) |
| ADC 读数噪声大但滤波无效 | alpha = 1.0 (不滤波) 或 fc 太高 | 检查 FOC_CFG_CURRENT_FILTER_ALPHA 配置 |
| 滤波器输出 NaN | 输入 NaN 传播 | 在 LPF 前添加 isfinite 检查 |
| 级联滤波器频率响应异常 | 相同 fc 级联导致实际截止频率偏移 | 用一个二阶 Butterworth 代替两个一阶 |

---

## 11. 独立可运行验证代码

```c
/**
 * filter_standalone_test.c
 *
 * 独立验证: FOC 数字滤波器模块
 * - 一阶 IIR LPF (alpha 和 cutoff 初始化)
 * - 启动瞬态处理
 * - 二阶 Butterworth LPF (预扭曲 + 稳定性)
 * - IIR Notch 滤波器
 * - FIR 带通滤波器 (HFI)
 * - 滤波器响应对比
 *
 * 编译: gcc -lm filter_standalone_test.c -o test_filter && ./test_filter
 */

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

/* ── 一阶 IIR LPF ───────────────────────────────────────────────── */

#define COMMON_PI_F 3.14159265358979323846f

typedef struct {
    float alpha;
    float output;
    bool initialized;
} common_lpf_t;

void common_lpf_init_alpha(common_lpf_t *filter, float alpha)
{
    memset(filter, 0, sizeof(*filter));
    filter->alpha = (alpha < 0.0f) ? 0.0f : (alpha > 1.0f) ? 1.0f : alpha;
}

void common_lpf_init_cutoff(common_lpf_t *filter, float cutoff_hz, float sample_period_s)
{
    float rc = 0.0f;
    float alpha = 1.0f;
    if ((cutoff_hz > 0.0f) && (sample_period_s > 0.0f)) {
        rc = 1.0f / (2.0f * COMMON_PI_F * cutoff_hz);
        alpha = sample_period_s / (rc + sample_period_s);
    }
    common_lpf_init_alpha(filter, alpha);
}

void common_lpf_reset(common_lpf_t *filter)
{
    filter->output = 0.0f;
    filter->initialized = false;
}

float common_lpf_run(common_lpf_t *filter, float input)
{
    if (!filter->initialized) {
        filter->output = input;
        filter->initialized = true;
        return filter->output;
    }
    filter->output += filter->alpha * (input - filter->output);
    return filter->output;
}

/* ── 二阶 IIR Biquad ─────────────────────────────────────────────── */

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
} biquad_t;

void biquad_init_lpf_butterworth(biquad_t *f, float fc, float fs)
{
    float Ts = 1.0f / fs;
    float wc = 2.0f * COMMON_PI_F * fc;
    float wa = (2.0f / Ts) * tanf(wc * Ts / 2.0f);
    float wa2 = wa * wa;
    float den_a1 = 1.41421356f * wa;  /* sqrt(2) * wa */
    float den_a2 = wa2;
    float k = 2.0f / Ts;
    float k2 = k * k;
    float d = k2 + den_a1 * k + den_a2;

    f->b0 = wa2 / d;
    f->b1 = 2.0f * wa2 / d;
    f->b2 = wa2 / d;
    f->a1 = 2.0f * (k2 - den_a2) / d;
    f->a2 = (k2 - den_a1 * k + den_a2) / d;
    f->x1 = f->x2 = f->y1 = f->y2 = 0.0f;
}

void biquad_init_notch(biquad_t *f, float f0, float Q, float fs)
{
    float w0 = 2.0f * COMMON_PI_F * f0 / fs;
    float alpha = sinf(w0) / (2.0f * Q);
    float cos_w0 = cosf(w0);
    float scale = 1.0f / (1.0f + alpha);

    f->b0 = scale;
    f->b1 = scale * (-2.0f * cos_w0);
    f->b2 = scale;
    f->a1 = scale * (-2.0f * cos_w0);
    f->a2 = scale * (1.0f - alpha);
    f->x1 = f->x2 = f->y1 = f->y2 = 0.0f;
}

float biquad_run(biquad_t *f, float x)
{
    float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2
              - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1; f->x1 = x;
    f->y2 = f->y1; f->y1 = y;
    return y;
}

bool biquad_is_stable(biquad_t *f)
{
    if (fabsf(f->a2) >= 1.0f) return false;
    if (fabsf(f->a1) >= 1.0f + f->a2) return false;
    return true;
}

/* ── FIR 滤波器 (HFI 带通) ───────────────────────────────────────── */

#define FIR_TAPS 31

typedef struct {
    float coeff[FIR_TAPS];
    float buf[FIR_TAPS];
    int idx;
} fir_t;

void fir_init_bandpass(fir_t *f, float f_center, float bw, float fs)
{
    float w_low = 2.0f * COMMON_PI_F * (f_center - bw / 2.0f) / fs;
    float w_high = 2.0f * COMMON_PI_F * (f_center + bw / 2.0f) / fs;
    int i;

    memset(f, 0, sizeof(*f));

    for (i = 0; i < FIR_TAPS; i++) {
        int n = i - FIR_TAPS / 2;
        if (n == 0) {
            f->coeff[i] = (w_high - w_low) / COMMON_PI_F;
        } else {
            f->coeff[i] = (sinf(w_high * n) - sinf(w_low * n)) / (COMMON_PI_F * n);
        }
        /* Hanning 窗 */
        float window = 0.5f - 0.5f * cosf(2.0f * COMMON_PI_F * i / (FIR_TAPS - 1));
        f->coeff[i] *= window;
    }
}

float fir_run(fir_t *f, float x)
{
    f->buf[f->idx] = x;
    f->idx = (f->idx + 1) % FIR_TAPS;
    float y = 0.0f;
    int i;
    for (i = 0; i < FIR_TAPS; i++) {
        int buf_idx = (f->idx - 1 - i + FIR_TAPS) % FIR_TAPS;
        y += f->coeff[i] * f->buf[buf_idx];
    }
    return y;
}

/* ── 测试 ─────────────────────────────────────────────────────────── */

static int tests_passed = 0, tests_failed = 0;
#define TEST(name, expr) do { \
    if (!(expr)) { printf("  FAIL: %s\n", name); tests_failed++; } \
    else { printf("  PASS: %s\n", name); tests_passed++; } \
} while(0)

int main(void)
{
    printf("=== FOC 数字滤波器独立测试 ===\n");
    int i;

    /* ── Test 1: 一阶 IIR 基本功能 ── */
    printf("\n--- 一阶 IIR LPF ---\n");

    common_lpf_t lpf;
    common_lpf_init_alpha(&lpf, 1.0f);
    TEST("alpha1_pass_through", common_lpf_run(&lpf, 5.0f) == 5.0f);

    common_lpf_init_cutoff(&lpf, 60.0f, 0.001f);
    float out = common_lpf_run(&lpf, 1.0f);
    TEST("first_call_direct", out == 1.0f);

    common_lpf_reset(&lpf);
    TEST("reset_clears", !lpf.initialized);

    /* ── Test 2: 一阶 IIR 稳态响应 ── */
    printf("\n--- 一阶 IIR 稳态 ---\n");
    common_lpf_init_alpha(&lpf, 0.1f);
    for (i = 0; i < 200; i++) {
        out = common_lpf_run(&lpf, 10.0f);
    }
    TEST("steady_state", fabsf(out - 10.0f) < 0.01f);

    /* ── Test 3: 一阶 IIR 阶跃响应 ── */
    printf("\n--- 一阶 IIR 阶跃响应 ---\n");
    common_lpf_init_cutoff(&lpf, 100.0f, 0.0001f);
    printf("  alpha = %.4f\n", lpf.alpha);

    common_lpf_run(&lpf, 0.0f);
    out = 0.0f;
    for (i = 0; i < 100; i++) {
        float in = (i >= 10) ? 1.0f : 0.0f;
        out = common_lpf_run(&lpf, in);
        if (i == 10) printf("  10拍 (1ms): output = %.4f\n", out);
        if (i == 30) printf("  30拍 (3ms): output = %.4f\n", out);
        if (i == 60) printf("  60拍 (6ms): output = %.4f\n", out);
        if (i == 99) printf("  100拍(10ms): output = %.4f\n", out);
    }
    TEST("step_final_close_to_1", fabsf(out - 1.0f) < 0.05f);

    /* ── Test 4: 二阶 Butterworth ── */
    printf("\n--- 二阶 Butterworth ---\n");
    biquad_t bwf;
    biquad_init_lpf_butterworth(&bwf, 500.0f, 10000.0f);
    printf("  Coefficients: b0=%.4f b1=%.4f b2=%.4f a1=%.4f a2=%.4f\n",
           bwf.b0, bwf.b1, bwf.b2, bwf.a1, bwf.a2);
    TEST("butterworth_stable", biquad_is_stable(&bwf));

    float dc_gain = (bwf.b0 + bwf.b1 + bwf.b2) / (1.0f + bwf.a1 + bwf.a2);
    printf("  DC gain = %.6f (expected 1.0)\n", dc_gain);
    TEST("butterworth_dc_gain", fabsf(dc_gain - 1.0f) < 0.001f);

    /* ── Test 5: Notch 滤波器 ── */
    printf("\n--- Notch 滤波器 ---\n");
    biquad_t notch;
    biquad_init_notch(&notch, 200.0f, 10.0f, 10000.0f);
    printf("  Notch coefficients: b0=%.4f b1=%.4f b2=%.4f a1=%.4f a2=%.4f\n",
           notch.b0, notch.b1, notch.b2, notch.a1, notch.a2);
    TEST("notch_stable", biquad_is_stable(&notch));

    dc_gain = (notch.b0 + notch.b1 + notch.b2) / (1.0f + notch.a1 + notch.a2);
    printf("  Notch DC gain = %.4f\n", dc_gain);
    TEST("notch_dc_gain_near_1", fabsf(dc_gain - 1.0f) < 0.01f);

    /* 验证在 200Hz 处有陷波 */
    biquad_t notch2;
    biquad_init_notch(&notch2, 200.0f, 10.0f, 10000.0f);
    float peak_out = 0.0f;
    for (i = 0; i < 1000; i++) {
        float t = i / 10000.0f;
        float notch_in = sinf(2.0f * COMMON_PI_F * 200.0f * t);
        float notch_out = biquad_run(&notch2, notch_in);
        if (fabsf(notch_out) > peak_out) peak_out = fabsf(notch_out);
    }
    printf("  Notch peak output at 200Hz: %.4f (input amplitude=1.0)\n", peak_out);
    TEST("notch_attenuation", peak_out < 0.5f);

    /* ── Test 6: FIR 带通 ── */
    printf("\n--- FIR 带通 (HFI) ---\n");
    fir_t fir;
    fir_init_bandpass(&fir, 1000.0f, 200.0f, 10000.0f);

    fir_t fir_500, fir_1k, fir_1k5;
    memcpy(&fir_500, &fir, sizeof(fir));
    memcpy(&fir_1k, &fir, sizeof(fir));
    memcpy(&fir_1k5, &fir, sizeof(fir));

    float amp_500 = 0, amp_1k = 0, amp_1k5 = 0;
    for (i = 0; i < 500; i++) {
        float t = i / 10000.0f;
        float v;
        v = fir_run(&fir_500, sinf(2.0f * COMMON_PI_F * 500.0f * t));
        if (fabsf(v) > amp_500) amp_500 = fabsf(v);
        v = fir_run(&fir_1k, sinf(2.0f * COMMON_PI_F * 1000.0f * t));
        if (fabsf(v) > amp_1k) amp_1k = fabsf(v);
        v = fir_run(&fir_1k5, sinf(2.0f * COMMON_PI_F * 1500.0f * t));
        if (fabsf(v) > amp_1k5) amp_1k5 = fabsf(v);
    }
    printf("  500Hz amplitude: %.4f\n", amp_500);
    printf("  1000Hz amplitude: %.4f (should be largest)\n", amp_1k);
    printf("  1500Hz amplitude: %.4f\n", amp_1k5);
    TEST("fir_bandpass_center_greater",
         amp_1k > amp_500 && amp_1k > amp_1k5);

    /* ── Test 7: 滤波器响应对比 ── */
    printf("\n--- 滤波器响应对比 ---\n");
    printf("  Comparing 1st-order vs 2nd-order Butterworth (fc=500Hz):\n");

    common_lpf_t lpf_a;
    common_lpf_init_cutoff(&lpf_a, 500.0f, 0.0001f);

    float lpf_peak_100 = 0, lpf_peak_2000 = 0;
    float bwf_peak_100 = 0, bwf_peak_2000 = 0;

    for (i = 0; i < 500; i++) {
        float t = i / 10000.0f;
        float v = common_lpf_run(&lpf_a, sinf(2.0f * COMMON_PI_F * 100.0f * t));
        if (fabsf(v) > lpf_peak_100) lpf_peak_100 = fabsf(v);
    }
    common_lpf_reset(&lpf_a);
    for (i = 0; i < 500; i++) {
        float t = i / 10000.0f;
        float v = common_lpf_run(&lpf_a, sinf(2.0f * COMMON_PI_F * 2000.0f * t));
        if (fabsf(v) > lpf_peak_2000) lpf_peak_2000 = fabsf(v);
    }

    biquad_t bwf2;
    biquad_init_lpf_butterworth(&bwf2, 500.0f, 10000.0f);
    for (i = 0; i < 500; i++) {
        float t = i / 10000.0f;
        float v = biquad_run(&bwf2, sinf(2.0f * COMMON_PI_F * 100.0f * t));
        if (fabsf(v) > bwf_peak_100) bwf_peak_100 = fabsf(v);
    }
    biquad_t bwf3;
    biquad_init_lpf_butterworth(&bwf3, 500.0f, 10000.0f);
    for (i = 0; i < 500; i++) {
        float t = i / 10000.0f;
        float v = biquad_run(&bwf3, sinf(2.0f * COMMON_PI_F * 2000.0f * t));
        if (fabsf(v) > bwf_peak_2000) bwf_peak_2000 = fabsf(v);
    }

    printf("  1st-order: 100Hz=%.4f, 2000Hz=%.4f, atten=%.1fdB\n",
           lpf_peak_100, lpf_peak_2000,
           20 * log10f(lpf_peak_2000 / (lpf_peak_100 + 1e-6f)));
    printf("  2nd-order: 100Hz=%.4f, 2000Hz=%.4f, atten=%.1fdB\n",
           bwf_peak_100, bwf_peak_2000,
           20 * log10f(bwf_peak_2000 / (bwf_peak_100 + 1e-6f)));
    TEST("butterworth_better",
         (bwf_peak_2000 / bwf_peak_100) < (lpf_peak_2000 / lpf_peak_100));

    printf("\n=== 结果: %d passed, %d failed ===\n",
           tests_passed, tests_failed);

    return tests_failed > 0 ? 1 : 0;
}
```

**编译运行**：
```bash
gcc -lm -o test_filter filter_standalone_test.c && ./test_filter
```

---

*这是 E-精读系列最后一篇。从 E01 的电流检测校准到 E14 的数字滤波, 本系列覆盖了 FOC 驱动器中从模拟前端到数字算法的全部核心环节。14 篇文章对照 ODrive/VESC/MCSDK/自研固件 `STM32G4_FOC_template` 四个项目的工程实现, 从物理原理到代码实践, 从参数标定到失效分析, 建立了覆盖 FOC 完整技术栈的工程知识体系。*
