# D-S2 — 电机参数自辨识与调试实战

> **目标**：实现FOC控制器的自动参数辨识（Rs/Ld/Lq/磁链/惯量），并建立完整的硬件调试方法论——从"上电不转"到"稳定运行"的系统化排错流程。
> **前置条件**：已完成 [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md)、[D-S1-电机启动与校准流程](D-S1-电机启动与校准流程.md)，具备可用的电流环、启动状态机和SIL仿真平台。
> **参考源码**：ODrive `Firmware/MotorControl/motor.cpp` 的 `run_calibration` 函数；VESC `mc_interface.c` 的 `mc_interface_detect_motor_param`；ST MCSDK `r3_2_f30x_pwm_curr_fdbk.c` 和 Motor Profiler 算法。
> **目标平台**：STM32G431 / STM32G474 (Cortex-M4F + FPU)
> **交付物**：`motor_identify.h` / `motor_identify.c` (参数辨识库), `debug_guide.md` (调试手册), Python SIL验证脚本
> **预计耗时**：4～6 天（含理解辨识原理 + C编码 + 上板验证 + 调试方法论）
> **代码行数参考**：~2000 行 C 代码 + ~1500 行 Python 测试

---

## 目录

1. [为什么参数辨识是实际落地的第一道坎](#1-为什么参数辨识是实际落地的第一道坎)
2. [参数辨识总体策略](#2-参数辨识总体策略)
3. [定子电阻 Rs 辨识](#3-定子电阻-rs-辨识)
4. [定子电感 Ld/Lq 辨识](#4-定子电感-ldlq-辨识)
5. [永磁磁链 λpm 辨识](#5-永磁磁链-λpm-辨识)
6. [转动惯量 J 辨识](#6-转动惯量-j-辨识)
7. [完整自动辨识状态机](#7-完整自动辨识状态机)
8. [参数辨识 SIL 验证](#8-参数辨识-sil-验证)
9. [调试实战：系统化排错方法论](#9-调试实战系统化排错方法论)
10. [实际硬件调试全流程](#10-实际硬件调试全流程)
11. [从原型到产品的差距清单](#11-从原型到产品的差距清单)

---

## 1. 为什么参数辨识是实际落地的第一道坎

### 1.1 仿真 vs 现实的鸿沟

在SIL仿真中，电机参数是"上帝视角"已知的——你在Python里用 `Rs=6.97` 建模，用同样的 `6.97` 做控制器参数，闭环自然完美。

但实际硬件上，你面对的是一台**参数完全未知**的电机：

```
你知道的                       你实际面对的
─────────────────────────────────────────────────
仿真: Rs = 6.97 Ω     →    实际: Rs = ? (±20% datasheet tolerance)
仿真: Ld = Lq = 5.36 mH →  实际: Ld ≠ Lq (?), 且随电流饱和变化
仿真: λpm = 0.0256 Wb  →    实际: λpm = ? (随温度衰减 ~0.2%/°C)
仿真: J = 0.00005      →    实际: J = ? (含负载惯量)
仿真: 没有死区          →    实际: 死区 + 管压降 + PCB寄生参数
```

### 1.2 参数不准确的连锁反应

```
Rs 偏大 20% → 电流环PI参数基于错误模型计算 → 电流环带宽不足
                                          → 速度环响应慢
                                          → 位置跟踪超调
Ld/Lq 错误  → Park变换解耦失败 → dq轴交叉耦合
                                → 高速时力矩输出错误
                                → 弱磁控制失稳
λpm 偏小     → 观测器增益偏小 → 低速角度误差大
                              → 启动切换失败风险增加
J 未知       → 速度环无法正确整定 → 响应过慢或振荡
```

### 1.3 自动辨识 vs 手动测量

| 方法 | 优点 | 缺点 | 适用场景 |
|------|------|------|---------|
| **LCR表手动测量** | 精确、一致性好 | 需要昂贵仪器、离线上操作 | 实验室/研发 |
| **datasheet值** | 零成本 | 容差±20%, 不含实际工况 | 初期估算 |
| **自动辨识 (推荐)** | 在线、无需仪器、含实际工况 | 需要辨识算法、有误差 | 量产/现场调试 |

自动辨识的目标：**在电机安装完毕后，上电自动运行一段辨识序列，30秒内获得所有关键参数，精度优于 ±5%。**

---

## 2. 参数辨识总体策略

### 2.1 辨识顺序与依赖关系

```
辨识顺序 (必须按此执行，因为后一步依赖前一步的结果):

Step 0: ADC偏移校准  (已在D-S1中实现)
   ↓
Step 1: Rs 辨识      ← 需要: ADC已校准
   ↓                  方法: 注入直流电压脉冲，测量稳态电流
Step 2: Ld/Lq 辨识   ← 需要: Rs已知
   ↓                  方法: 注入高频电压，测量电流响应 (dI/dt)
Step 3: λpm 辨识     ← 需要: Rs, Ld/Lq已知
   ↓                  方法: 开环旋转 + 反电动势测量
Step 4: J 辨识       ← 需要: 以上全部
                      方法: 速度环阶跃响应 + 最小二乘拟合
```

### 2.2 辨识状态机

```c
// motor_identify.h

typedef enum {
    IDENTIFY_IDLE = 0,
    IDENTIFY_ADC_CALIB,        // 0. ADC偏移 (复用D-S1的校准)
    IDENTIFY_RS,               // 1. 定子电阻
    IDENTIFY_LD,               // 2. d轴电感
    IDENTIFY_LQ,               // 3. q轴电感
    IDENTIFY_FLUX,             // 4. 永磁磁链
    IDENTIFY_INERTIA,          // 5. 转动惯量
    IDENTIFY_DONE,
    IDENTIFY_FAULT,
    IDENTIFY_NUM_STATES
} motor_identify_state_t;

typedef struct {
    // 辨识结果
    float Rs_ohm;
    float Ld_H;
    float Lq_H;
    float lambda_pm_Wb;        // 永磁磁链 (Wb)
    float J_kgm2;              // 转动惯量 (kg·m²)
    float B_nms;               // 粘性摩擦系数 (Nm·s)
    float Ke_Vpk_per_krpm;     // 反电动势常数 (Vpeak/kRPM)
    
    // 辨识质量指标
    float Rs_confidence;       // 0.0 ~ 1.0
    float Ld_confidence;
    float Lq_confidence;
    float flux_confidence;
    float J_confidence;
    
    // 配置
    float Rs_test_voltage_V;          // Rs辨识注入电压
    float Ld_test_voltage_V;          // Ld辨识注入电压幅值
    float Ld_test_freq_hz;            // Ld辨识注入频率
    float flux_test_speed_rps;        // 磁链辨识测试速度
    float J_test_torque_Nm;           // 惯量辨识测试力矩
    float J_test_duration_s;          // 惯量辨识持续时间
    
    // 运行时状态
    motor_identify_state_t state;
    uint32_t step_count;
    float start_time_s;
    float data_buffer[1024];   // 通用数据缓存
    uint32_t buffer_idx;
    uint32_t fault_code;
} motor_identify_t;
```

---

## 3. 定子电阻 Rs 辨识

### 3.1 原理

向电机任意两相（如U-V相）施加一个固定的直流电压，测量稳态电流，利用欧姆定律计算电阻：

```
R_phase = V_applied / I_steady      (单相电阻)
Rs = R_phase / 2                    (星形等效每相电阻)

注意: 
  - 施加的电压必须足够大使电流可测 (>50mA)，但不能太大导致过热
  - 需要等待电流稳定 (5τ = 5 × L/R, 对于mH级电感通常是几ms)
  - 多次测量取平均值减小噪声
```

### 3.2 为什么不能简单地用万用表

- 万用表测的是**直流电阻**，包含了连接器、PCB走线、焊点的接触电阻
- 电机在开关频率下还有**交流电阻**（趋肤效应+邻近效应），虽然在中低速FOC中通常可忽略
- **在线辨识**直接测量整个功率回路（MOSFET Rdson + PCB + 连接器 + 绕组），结果更准确

### 3.3 C实现

```c
/**
 * @brief Rs辨识 - 直流电压注入法
 * 
 * 步骤:
 *  1. 将转子锁在已知角度 (Id=0, Iq=0 的状态)
 *  2. 向 d轴 注入固定电压 Vd_test，保持 Vq=0
 *  3. 等待电流稳定 (延时 > 5*L/R)
 *  4. 读取稳态 Id 电流
 *  5. Rs = Vd_test / Id_steady
 *  6. 重复3次取中位数
 * 
 * 为什么用d轴而不是相间:
 *  - d轴注入不会产生力矩，转子保持静止
 *  - 相间注入会产生力矩，转子可能转动
 * 
 * @return true=辨识完成, false=进行中
 */
bool identify_Rs_step(motor_identify_t *id, 
                      float vbus_V,
                      float Id_measured,
                      float *Vd_out, float *Vq_out) {
    
    const float settle_delay_s = 0.05f;  // 50ms 稳定时间 (L/R*5 ≈ 0.00536/6.97*5 ≈ 4ms, 取50ms非常充裕)
    const float hold_duration_s = 0.03f; // 30ms 采样保持
    const int32_t settle_steps = (int32_t)(settle_delay_s / Ts);
    const int32_t hold_steps = (int32_t)(hold_duration_s / Ts);
    
    static float Id_accum = 0.0f;
    static int32_t accum_count = 0;
    static float results[3];
    static int result_count = 0;
    
    switch (id->step_count) {
    case 0: // 第1次测量
        *Vd_out = id->Rs_test_voltage_V;
        *Vq_out = 0.0f;
        if (id->step_count > settle_steps) {
            // 稳定后开始采样
            if (accum_count < hold_steps) {
                Id_accum += Id_measured;
                accum_count++;
            } else {
                // 完成一次测量
                float Id_avg = Id_accum / (float)accum_count;
                results[result_count++] = id->Rs_test_voltage_V / Id_avg;
                // 复位，准备下一次
                Id_accum = 0.0f;
                accum_count = 0;
                id->step_count = 0;
                
                if (result_count >= 3) {
                    // 3次完成，取中位数
                    id->Rs_ohm = median_of_3(results[0], results[1], results[2]);
                    id->Rs_confidence = compute_rs_confidence(results, 3);
                    id->state = IDENTIFY_LD;
                    return true;
                }
            }
        }
        break;
    }
    
    id->step_count++;
    return false;
}

/**
 * @brief 评估Rs辨识质量
 */
static float compute_rs_confidence(float results[3], int n) {
    // 1. 测量值之间的离散度
    float mean = (results[0] + results[1] + results[2]) / 3.0f;
    float std = sqrtf(((results[0]-mean)*(results[0]-mean) +
                       (results[1]-mean)*(results[1]-mean) +
                       (results[2]-mean)*(results[2]-mean)) / 3.0f);
    float cv = std / mean;  // 变异系数
    
    // 2. 物理合理性检查
    if (mean < 0.01f || mean > 100.0f) return 0.0f;  // 不合理
    
    // 3. 置信度评分
    if (cv < 0.01f) return 0.95f;   // CV < 1%, 高置信
    if (cv < 0.03f) return 0.85f;   // CV < 3%
    if (cv < 0.05f) return 0.70f;   // CV < 5%
    return 0.50f;                    // 勉强可用
}

static float median_of_3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}
```

### 3.4 辨识结果验证

```python
# Python验证脚本
def verify_rs_identification(measured_Rs, expected_Rs, tol=0.05):
    """验证Rs辨识结果"""
    error = abs(measured_Rs - expected_Rs) / expected_Rs
    assert error < tol, f"Rs误差过大: {error*100:.1f}%"
    print(f"✅ Rs辨识: 测量={measured_Rs:.2f}Ω, 期望={expected_Rs:.2f}Ω, 误差={error*100:.1f}%")
```

---

## 4. 定子电感 Ld/Lq 辨识

### 4.1 原理 — 高频电压注入法

在dq轴上注入高频正弦电压，由于电感对高频电流的阻碍作用（V = L × dI/dt），通过测量电流响应即可反算电感。

```
注入: Vd(t) = V_test * sin(2π * f_test * t)
响应: Id(t) = I_amp * sin(2π * f_test * t - φ)

电感计算:
  Z = V_test / I_amp            (阻抗幅值)
  X_L = sqrt(Z² - Rs²)          (感抗)
  Ld = X_L / (2π * f_test)      (电感)

为什么注入高频:
  - 频率越高，感抗越大（X_L = 2πfL），电流响应中电感成分更明显
  - 频率不能太高，否则受PWM频率限制（Nyquist: f_test < f_pwm/2）
  - 推荐: f_test = 200-500 Hz (远高于机械时间常数，远低于PWM频率)
```

### 4.2 获取Ld和Lq的差异化方法

对于SPMSM（表贴式），Ld ≈ Lq，只需辨识一个值。
对于IPMSM（内嵌式），Ld < Lq（因为d轴磁路上有永磁体，磁阻更大），需要分别辨识：

```c
/**
 * @brief Ld辨识 — d轴高频注入法
 * 
 * 步骤:
 *  1. 确保转子在已知位置 (对齐到θ=0)
 *  2. 在d轴注入高频正弦电压: Vd = V_test * sin(2πft)
 *  3. 保持Vq = 0 (防止转子转动)
 *  4. 测量Id电流响应的幅值
 *  5. Ld = sqrt((V_test/I_amp)² - Rs²) / (2πf)
 */
bool identify_Ld_step(motor_identify_t *id, float Id_measured,
                      float *Vd_out, float *Vq_out) {
    const float f_test = id->Ld_test_freq_hz;      // 如 300 Hz
    const float V_amp = id->Ld_test_voltage_V;     // 如 1.0 V
    const float total_time = 0.2f;                  // 200ms
    const int32_t steps = (int32_t)(total_time / Ts);
    
    static float Id_peak = 0.0f;
    
    float t = id->step_count * Ts;
    float omega = 2.0f * M_PI * f_test;
    
    // 注入正弦电压到d轴
    *Vd_out = V_amp * sinf(omega * t);
    *Vq_out = 0.0f;
    
    // 峰值检测
    float abs_Id = fabsf(Id_measured);
    if (abs_Id > Id_peak) {
        Id_peak = abs_Id;  // 注意: 需要去除直流分量后的交流峰值
    }
    
    id->step_count++;
    
    if (id->step_count >= steps) {
        // 计算Ld
        float Id_amp = Id_peak;  // 交流电流幅值
        float Z = V_amp / fmaxf(Id_amp, 1e-6f);
        float Z_sq = Z * Z;
        float Rs_sq = id->Rs_ohm * id->Rs_ohm;
        
        if (Z_sq > Rs_sq) {
            float X_L = sqrtf(Z_sq - Rs_sq);
            id->Ld_H = X_L / (2.0f * M_PI * f_test);
        } else {
            // 阻抗太小，说明电感非常小或测量有问题
            id->Ld_H = 0.0001f;  // 最小 0.1 mH
        }
        
        id->Ld_confidence = 0.85f;
        return true;
    }
    
    return false;
}

/**
 * @brief Lq辨识 — q轴高频注入法
 * 
 * 与Ld辨识类似，但注入到q轴。
 * 
 * ⚠️ 注意: q轴注入会产生力矩! 
 *    必须确保电机轴被机械锁定或转子被足够强的d轴电流"吸住"。
 *    否则转子会摆动导致辨识失败。
 */
bool identify_Lq_step(motor_identify_t *id, 
                      float Iq_measured,
                      float *Vd_out, float *Vq_out) {
    const float f_test = id->Ld_test_freq_hz;
    const float V_amp = id->Ld_test_voltage_V;
    const float total_time = 0.2f;
    const int32_t steps = (int32_t)(total_time / Ts);
    
    // 同时注入直流Id以锁住转子
    const float Id_lock = 0.5f;  // 0.5A直流锁轴
    
    static float Iq_peak = 0.0f;
    
    float t = id->step_count * Ts;
    float omega = 2.0f * M_PI * f_test;
    
    *Vd_out = Id_lock * id->Rs_ohm;  // 锁轴电压
    *Vq_out = V_amp * sinf(omega * t);  // 叠加高频测试信号
    
    float abs_Iq = fabsf(Iq_measured);
    if (abs_Iq > Iq_peak) Iq_peak = abs_Iq;
    
    id->step_count++;
    
    if (id->step_count >= steps) {
        float Iq_amp = Iq_peak;
        float Z = V_amp / fmaxf(Iq_amp, 1e-6f);
        float X_L = sqrtf(fmaxf(Z*Z - id->Rs_ohm*id->Rs_ohm, 0.0f));
        id->Lq_H = X_L / (2.0f * M_PI * f_test);
        id->Lq_confidence = 0.80f;  // Lq辨识比Ld难，置信度略低
        return true;
    }
    
    return false;
}
```

### 4.3 电感辨识的注意事项

```
1. 频率选择:
   - 太低 (<100Hz): 感抗小，电阻成分主导，精度差
   - 太高 (>1kHz): PWM滤波不充分，电流谐波干扰大
   - 推荐: 200-500Hz

2. 电压幅值选择:
   - 太小: 电流信噪比低
   - 太大: 可能触发过流保护或导致磁饱和
   - 目标: 使电流响应幅值在额定电流的10-20%

3. 趋肤效应和邻近效应:
   - 在几kHz以下通常可忽略
   - 如果PWM频率很高 (>40kHz)，需要额外补偿

4. 磁饱和补偿:
   - 电感随电流增大而减小（饱和效应）
   - 建议在不同Id/Iq电流水平下多次测量
   - 建立 Ld(Id), Lq(Iq) 查找表
```

---

## 5. 永磁磁链 λpm 辨识

### 5.1 原理 — 反电动势法

当电机被外力拖动旋转时（或自身开环旋转），永磁体在定子绕组中产生反电动势（BEMF），其幅值与转速成正比：

```
BEMF_peak = λpm × ω_elec = λpm × 2π × f_elec

因此:
  λpm = BEMF_peak / (2π × f_elec)
  Ke (Vpeak/kRPM) = λpm × 2π × 1000/60 = λpm × 104.72
```

### 5.2 两种实现方式

**方式A: 外力拖动法** (最精确，需要另一台电机拖动)
**方式B: 开环自旋转法** (不需要额外设备，本项目采用)

```c
/**
 * @brief λpm辨识 — 开环自旋转 + BEMF测量法
 * 
 * 步骤:
 *  1. 执行直流对齐 (已知角度)
 *  2. 开环IF加速到测试速度 (如 5 rps 机械)
 *  3. 保持恒定速度，暂时关闭电流环输出
 *  4. 在零电流状态下测量反电动势 (Vα, Vβ = BEMF)
 *  5. λpm = sqrt(Vα² + Vβ²) / (2π × f_elec)
 * 
 * ⚠️ 关键: 在测量瞬间需要关闭PWM输出（或设置I=0），
 *    否则电流环会试图维持电流，覆盖了BEMF信号。
 *    测量窗口极短 (<1ms)，不会导致明显速度变化。
 */
bool identify_flux_step(motor_identify_t *id,
                        float V_alpha, float V_beta,
                        float f_elec_hz,
                        float *Vd_out, float *Vq_out) {
    const float test_speed_rps = id->flux_test_speed_rps;  // 如 5 rps
    const float test_freq_hz = test_speed_rps * pole_pairs; // 如 5*4 = 20 Hz
    const float ramp_time = 1.0f;
    const float hold_time = 0.5f;     // 速度稳定时间
    
    float elapsed = id->step_count * Ts;
    
    if (elapsed < ramp_time) {
        // 开环加速阶段
        float progress = elapsed / ramp_time;
        float freq = test_freq_hz * progress;
        float Iq_openloop = 0.5f;  // 小电流推转
        
        // IF控制
        id->openloop_angle += 2.0f * M_PI * freq * Ts;
        *Vd_out = 0.0f;
        *Vq_out = Iq_openloop * id->Rs_ohm;  // 简化的电压前馈
        return false;
        
    } else if (elapsed < ramp_time + hold_time) {
        // 恒速保持阶段 — 在最后100ms执行BEMF采样
        static float bemf_accum = 0.0f;
        static int bemf_count = 0;
        
        if (elapsed > ramp_time + hold_time - 0.1f) {
            // ⚠️ 关键操作: 短暂关闭PWM，读取BEMF
            // 在真实硬件上，这是通过设置 Id=Iq=0 实现的
            *Vd_out = 0.0f;
            *Vq_out = 0.0f;
            
            // 此时 Vα≈BEMF_α, Vβ≈BEMF_β
            // (由于没有电流，电阻和电感上的压降为零)
            float bemf_mag = sqrtf(V_alpha*V_alpha + V_beta*V_beta);
            bemf_accum += bemf_mag;
            bemf_count++;
        } else {
            // 正常IF运行
            *Vd_out = 0.0f;
            *Vq_out = 0.5f * id->Rs_ohm;
        }
        
        id->step_count++;
        
        if (elapsed >= ramp_time + hold_time) {
            float bemf_avg = bemf_accum / fmaxf((float)bemf_count, 1.0f);
            // λpm = BEMF_peak / ω_elec = BEMF_peak / (2π × f_elec)
            id->lambda_pm_Wb = bemf_avg / (2.0f * M_PI * test_freq_hz);
            id->Ke_Vpk_per_krpm = id->lambda_pm_Wb * (2.0f * M_PI * 1000.0f / 60.0f);
            id->flux_confidence = 0.85f;
            return true;
        }
        return false;
    }
    
    id->step_count++;
    return false;
}
```

### 5.3 磁链与反电动势常数换算

```c
// 常用换算关系
// Ke_Vpk_per_krpm = λpm × (2π × 1000 / 60) = λpm × 104.72
// Ke_Vrms_ph_ph_per_krpm = Ke_Vpk_per_krpm × √3 / √2 = Ke_Vpk_per_krpm × 1.225
//
// 例: λpm = 0.0256 Wb (欧拉BLDC)
// Ke_Vpk_per_krpm = 0.0256 × 104.72 = 2.68 Vpeak/kRPM
// Ke_Vrms_ph_ph_per_krpm = 2.68 × 1.225 = 3.28 Vrms/kRPM
```

---

## 6. 转动惯量 J 辨识

### 6.1 原理 — 速度阶跃响应法

对电机施加已知力矩阶跃，测量速度响应的斜率：

```
运动方程: J × dω/dt = T_electromagnetic - T_load - B × ω

在空载且低速时 (T_load≈0, B×ω≈0):
  J ≈ T_em / (dω/dt) = T_em / α

步骤:
  1. 闭环速度控制到低速 (如 2 rps)
  2. 施加阶跃力矩 ΔT
  3. 测量速度变化率 dω/dt
  4. J = ΔT / (dω/dt)
  
  为了提高精度:
  - 施加正反两个方向的阶跃 (消除摩擦不对称)
  - 取多个速度段的斜率求平均
```

### 6.2 C实现

```c
/**
 * @brief 转动惯量辨识 — 速度阶跃响应法
 * 
 * 假设:
 *  - 电机已经处于闭环速度控制模式
 *  - 负载力矩可忽略 (空载)
 *  - 摩擦系数小
 */
bool identify_inertia_step(motor_identify_t *id,
                           float speed_rps,
                           float Iq_cmd,     // 力矩指令电流
                           float *Iq_out) {
    const float T_test = id->J_test_torque_Nm;  // 如 0.05 Nm
    const float duration = id->J_test_duration_s;  // 如 1.0s
    
    // 力矩常数: Kt = 1.5 × pole_pairs × λpm  (Nm/A)
    float Kt = 1.5f * pole_pairs * id->lambda_pm_Wb;
    float Iq_test = T_test / fmaxf(Kt, 1e-6f);
    
    static float speed_start, speed_end;
    static float Iq_before_test;
    static float time_start;
    
    float elapsed = id->step_count * Ts;
    
    if (elapsed < 0.2f) {
        // 阶段1: 速度稳定
        *Iq_out = speed_pi_output();  // 速度环正常输出
        Iq_before_test = *Iq_out;
        return false;
    } else if (elapsed < 0.2f + duration) {
        // 阶段2: 施加阶跃力矩
        if (id->step_count == (int32_t)(0.2f / Ts)) {
            speed_start = speed_rps;
            time_start = elapsed;
        }
        *Iq_out = Iq_before_test + Iq_test;  // 叠加测试力矩
        id->step_count++;
        return false;
    } else {
        // 阶段3: 计算
        speed_end = speed_rps;
        float dt = elapsed - time_start - 0.2f;  // 实际加速时间
        float dv = speed_end - speed_start;      // 速度变化 (rps)
        float alpha = dv / fmaxf(dt, 1e-6f);     // 角加速度 (rps/s)
        // J = T / α (注意单位)
        // T = Iq_test * Kt (Nm)
        // α_rad = α_rps * 2π (rad/s²)
        float alpha_rad = alpha * 2.0f * M_PI;
        id->J_kgm2 = (Iq_test * Kt) / fmaxf(alpha_rad, 1e-6f);
        
        // 验证合理性
        if (id->J_kgm2 < 1e-7f || id->J_kgm2 > 0.1f) {
            id->J_confidence = 0.0f;
            id->fault_code = FAULT_INERTIA_OUT_OF_RANGE;
        } else {
            id->J_confidence = 0.80f;
        }
        
        *Iq_out = speed_pi_output();  // 恢复正常速度控制
        return true;
    }
}
```

---

## 7. 完整自动辨识状态机

```c
// motor_identify.c — 完整自动辨识状态机

motor_identify_state_t motor_identify_step(
    motor_identify_t *id,
    float vbus_V,
    float ia_A, float ib_A,
    float Id_measured, float Iq_measured,
    float V_alpha, float V_beta,
    float f_elec_hz,
    float speed_rps,
    float *Vd_out, float *Vq_out)
{
    switch (id->state) {
    
    case IDENTIFY_IDLE:
        // 等待启动指令
        break;
    
    case IDENTIFY_ADC_CALIB:
        // 复用D-S1的ADC校准
        if (calibrate_adc_offset(...)) {
            id->state = IDENTIFY_RS;
            id->step_count = 0;
        }
        break;
    
    case IDENTIFY_RS:
        if (identify_Rs_step(id, vbus_V, Id_measured, Vd_out, Vq_out)) {
            printf("[IDENTIFY] Rs = %.3f Ω (confidence=%.0f%%)\n",
                   id->Rs_ohm, id->Rs_confidence * 100.0f);
            id->state = IDENTIFY_LD;
            id->step_count = 0;
        }
        break;
    
    case IDENTIFY_LD:
        if (identify_Ld_step(id, Id_measured, Vd_out, Vq_out)) {
            printf("[IDENTIFY] Ld = %.4f mH (confidence=%.0f%%)\n",
                   id->Ld_H * 1000.0f, id->Ld_confidence * 100.0f);
            id->state = IDENTIFY_LQ;
            id->step_count = 0;
        }
        break;
    
    case IDENTIFY_LQ:
        if (identify_Lq_step(id, Iq_measured, Vd_out, Vq_out)) {
            printf("[IDENTIFY] Lq = %.4f mH (confidence=%.0f%%)\n",
                   id->Lq_H * 1000.0f, id->Lq_confidence * 100.0f);
            // SPMSM: 如果 Ld≈Lq (<5%差异), 取平均值
            if (fabsf(id->Ld_H - id->Lq_H) / id->Ld_H < 0.05f) {
                id->Lq_H = id->Ld_H;
            }
            id->state = IDENTIFY_FLUX;
            id->step_count = 0;
        }
        break;
    
    case IDENTIFY_FLUX:
        if (identify_flux_step(id, V_alpha, V_beta, f_elec_hz, Vd_out, Vq_out)) {
            printf("[IDENTIFY] λpm = %.4f Wb, Ke = %.2f Vpeak/kRPM (confidence=%.0f%%)\n",
                   id->lambda_pm_Wb, id->Ke_Vpk_per_krpm, id->flux_confidence * 100.0f);
            id->state = IDENTIFY_INERTIA;
            id->step_count = 0;
        }
        break;
    
    case IDENTIFY_INERTIA:
        if (identify_inertia_step(id, speed_rps, Iq_measured, Vq_out)) {
            printf("[IDENTIFY] J = %.6f kg·m² (confidence=%.0f%%)\n",
                   id->J_kgm2, id->J_confidence * 100.0f);
            id->state = IDENTIFY_DONE;
        }
        break;
    
    case IDENTIFY_DONE:
        // 辨识完成，将结果写入Flash
        save_identify_results_to_flash(id);
        printf("\n========== 辨识完成 ==========\n");
        printf("Rs  = %.3f Ω\n", id->Rs_ohm);
        printf("Ld  = %.4f mH\n", id->Ld_H * 1000.0f);
        printf("Lq  = %.4f mH\n", id->Lq_H * 1000.0f);
        printf("λpm = %.4f Wb\n", id->lambda_pm_Wb);
        printf("Ke  = %.2f Vpeak/kRPM\n", id->Ke_Vpk_per_krpm);
        printf("J   = %.6f kg·m²\n", id->J_kgm2);
        printf("==============================\n");
        break;
    
    case IDENTIFY_FAULT:
        printf("[IDENTIFY] 辨识失败! fault_code=0x%08lX\n", id->fault_code);
        *Vd_out = 0.0f;
        *Vq_out = 0.0f;
        break;
    }
    
    return id->state;
}
```

---

## 8. 参数辨识 SIL 验证

```python
#!/usr/bin/env python3
"""
test_identify_sil.py — 参数辨识 SIL 仿真验证

验证项目:
  1. Rs辨识: 直流注入 → 测量稳态电流 → 计算电阻
  2. Ld/Lq辨识: 高频注入 → 测量电流幅值 → 计算电感
  3. λpm辨识: 开环旋转 → 零电流BEMF测量 → 计算磁链
  4. J辨识: 力矩阶跃 → 测量速度斜率 → 计算转动惯量
"""

import numpy as np
import matplotlib.pyplot as plt
from pmsm_model import PMSM, PMSMConfig

def test_rs_identification():
    """测试Rs辨识"""
    print("=" * 60)
    print("测试1: Rs 定子电阻辨识")
    print("=" * 60)
    
    # 创建电机模型 (已知参数)
    true_Rs = 6.97  # Ω
    cfg = PMSMConfig(Rs=true_Rs, Ld=0.00536, Lq=0.00536,
                     pm_flux=0.0256, J=5e-5, pole_pairs=4)
    motor = PMSM(cfg)
    
    # 模拟直流电压注入
    V_test = 2.0  # V (d轴)
    ts = 100e-6
    settle_time = 0.05  # 50ms
    
    # 等待电流稳定
    for _ in range(int(settle_time / ts)):
        motor.step_dq(V_test, 0.0, ts)
    
    # 采样
    Id_samples = []
    for _ in range(100):
        motor.step_dq(V_test, 0.0, ts)
        Id_samples.append(motor.id)
    
    Id_avg = np.mean(Id_samples)
    Rs_measured = V_test / Id_avg
    
    error_pct = abs(Rs_measured - true_Rs) / true_Rs * 100
    print(f"  V_test = {V_test:.1f} V")
    print(f"  Id_avg = {Id_avg:.4f} A")
    print(f"  Rs_measured = {Rs_measured:.3f} Ω")
    print(f"  Rs_true = {true_Rs:.3f} Ω")
    print(f"  误差 = {error_pct:.2f}%")
    
    assert error_pct < 2.0, f"Rs辨识误差过大: {error_pct:.2f}%"
    print("✅ Rs辨识测试通过\n")
    return Rs_measured


def test_ld_identification(Rs_measured):
    """测试Ld辨识"""
    print("=" * 60)
    print("测试2: Ld 电感辨识 (高频注入)")
    print("=" * 60)
    
    true_Ld = 5.36e-3  # H
    cfg = PMSMConfig(Rs=Rs_measured, Ld=true_Ld, Lq=true_Ld,
                     pm_flux=0.0256, J=5e-5, pole_pairs=4)
    motor = PMSM(cfg)
    
    # 高频注入参数
    f_test = 300.0        # Hz
    omega = 2 * np.pi * f_test
    V_amp = 1.0           # V
    duration = 0.2        # s
    ts = 100e-6
    
    t = np.arange(0, duration, ts)
    Id_measured = np.zeros_like(t)
    
    for i, ti in enumerate(t):
        Vd = V_amp * np.sin(omega * ti)
        Vq = 0.0
        motor.step_dq(Vd, Vq, ts)
        Id_measured[i] = motor.id
    
    # 提取交流分量的幅值 (去除直流偏置)
    Id_ac = Id_measured - np.mean(Id_measured)
    Id_amp = np.max(np.abs(Id_ac[-int(0.1/ts):]))  # 取最后0.1s的稳态幅值
    
    # 计算Ld
    Z = V_amp / Id_amp
    X_L = np.sqrt(max(Z**2 - Rs_measured**2, 0))
    Ld_measured = X_L / (2 * np.pi * f_test)
    
    error_pct = abs(Ld_measured - true_Ld) / true_Ld * 100
    print(f"  f_test = {f_test} Hz, V_amp = {V_amp} V")
    print(f"  Id_amp = {Id_amp*1000:.2f} mA")
    print(f"  Ld_measured = {Ld_measured*1000:.3f} mH")
    print(f"  Ld_true = {true_Ld*1000:.3f} mH")
    print(f"  误差 = {error_pct:.2f}%")
    
    assert error_pct < 10.0, f"Ld辨识误差过大: {error_pct:.2f}%"
    print("✅ Ld辨识测试通过\n")
    return Ld_measured


def test_flux_identification(Rs_measured, Ld_measured):
    """测试λpm辨识"""
    print("=" * 60)
    print("测试3: λpm 磁链辨识 (反电动势法)")
    print("=" * 60)
    
    true_flux = 0.0256  # Wb
    cfg = PMSMConfig(Rs=Rs_measured, Ld=Ld_measured, Lq=Ld_measured,
                     pm_flux=true_flux, J=5e-5, pole_pairs=4)
    motor = PMSM(cfg)
    
    # 开环旋转到 5 rps
    test_speed_rps = 5.0
    test_freq_hz = test_speed_rps * 4  # 20 Hz
    ts = 100e-6
    
    # IF加速
    ramp_time = 1.0
    Iq_openloop = 0.5
    openloop_angle = 0.0
    
    for i in range(int(ramp_time / ts)):
        progress = i / (ramp_time / ts)
        freq = test_freq_hz * progress
        openloop_angle += 2 * np.pi * freq * ts
        Vd = 0.0
        Vq = Iq_openloop * Rs_measured
        Va, Vb, Vc = inv_park_svpwm(Vd, Vq, openloop_angle)
        motor.step(Va, Vb, Vc, ts)
    
    # 恒速，零电流BEMF采样
    bemf_samples = []
    for i in range(200):  # 20ms @ 100μs
        Vd, Vq = 0.0, 0.0  # 零电流!
        Va, Vb, Vc = inv_park_svpwm(Vd, Vq, openloop_angle)
        motor.step(Va, Vb, Vc, ts)
        
        # 测量αβ电压 (即BEMF)
        bemf_samples.append(np.sqrt(motor.valpha**2 + motor.vbeta**2))
    
    bemf_avg = np.mean(bemf_samples)
    flux_measured = bemf_avg / (2 * np.pi * test_freq_hz)
    
    error_pct = abs(flux_measured - true_flux) / true_flux * 100
    print(f"  测试速度 = {test_speed_rps} rps, f_elec = {test_freq_hz} Hz")
    print(f"  BEMF幅值 = {bemf_avg:.3f} V")
    print(f"  λpm_measured = {flux_measured*1000:.3f} mWb")
    print(f"  λpm_true = {true_flux*1000:.3f} mWb")
    print(f"  误差 = {error_pct:.2f}%")
    
    assert error_pct < 10.0, f"λpm辨识误差过大: {error_pct:.2f}%"
    print("✅ λpm辨识测试通过\n")
    return flux_measured


def test_inertia_identification(flux_measured):
    """测试J辨识"""
    print("=" * 60)
    print("测试4: J 转动惯量辨识 (速度阶跃)")
    print("=" * 60)
    
    true_J = 5e-5  # kg·m²
    cfg = PMSMConfig(Rs=6.97, Ld=5.36e-3, Lq=5.36e-3,
                     pm_flux=flux_measured, J=true_J, pole_pairs=4)
    motor = PMSM(cfg)
    
    ts = 100e-6
    Kt = 1.5 * 4 * flux_measured  # 力矩常数
    
    # 速度闭环稳定到 2 rps
    # (简化: 直接设置初始速度为2 rps)
    motor.omega_mech = 2.0 * 2 * np.pi  # rad/s
    
    # 施加阶跃力矩
    test_torque = 0.05  # Nm
    Iq_test = test_torque / Kt
    duration = 0.5  # s
    
    speed_start = motor.omega_mech
    for i in range(int(duration / ts)):
        Vq = Iq_test * cfg.Rs  # 简化
        Vd = 0.0
        motor.step_dq(Vd, Vq, ts)
    speed_end = motor.omega_mech
    
    # 计算J
    alpha = (speed_end - speed_start) / duration  # rad/s²
    J_measured = test_torque / alpha
    
    error_pct = abs(J_measured - true_J) / true_J * 100
    print(f"  T_test = {test_torque:.3f} Nm, duration = {duration:.1f}s")
    print(f"  ω_start = {speed_start:.2f}, ω_end = {speed_end:.2f} rad/s")
    print(f"  α = {alpha:.2f} rad/s²")
    print(f"  J_measured = {J_measured*1e6:.1f} × 10⁻⁶ kg·m²")
    print(f"  J_true = {true_J*1e6:.1f} × 10⁻⁶ kg·m²")
    print(f"  误差 = {error_pct:.2f}%")
    
    assert error_pct < 15.0, f"J辨识误差过大: {error_pct:.2f}%"
    print("✅ J辨识测试通过\n")
    return J_measured


if __name__ == "__main__":
    print("\n" + "=" * 60)
    print("   FOC 电机参数自动辨识 — SIL 仿真验证套件")
    print("=" * 60 + "\n")
    
    Rs = test_rs_identification()
    Ld = test_ld_identification(Rs)
    flux = test_flux_identification(Rs, Ld)
    J = test_inertia_identification(flux)
    
    print("=" * 60)
    print("   全部参数辨识 SIL 测试通过 ✅")
    print("=" * 60)
```

---

## 9. 调试实战：系统化排错方法论

### 9.1 FOC调试的三层隔离法

FOC调试最忌讳"一把梭"——把所有模块堆在一起然后通电祈祷。正确的做法是**逐层隔离验证**：

```
调试金字塔:

           ┌─────────────┐
           │ 第3层: 全闭环  │  ← 速度/位置闭环运行
           │ (集成测试)    │
           └──────┬──────┘
                  │
           ┌──────┴──────┐
           │ 第2层: 电流环  │  ← PWM输出 → 电流采样 → PI → 闭环电流控制
           │ (核心功能)    │
           └──────┬──────┘
                  │
           ┌──────┴──────┐
           │ 第1层: 外设层  │  ← GPIO, PWM, ADC, OPAMP, TIMER 逐个验证
           │ (硬件基础)    │
           └─────────────┘

  规则: 下层不通过，绝不上移!
```

### 9.2 第1层调试：外设逐个击破

#### 1A. PWM输出验证

```c
// 最简单的PWM验证: 输出50%固定占空比
void debug_pwm_50_percent(void) {
    // 设置占空比 = ARR/2 (中心对齐)
    TIM1->CCR1 = ARR / 2;  // U相上桥
    TIM1->CCR2 = ARR / 2;  // V相上桥
    TIM1->CCR3 = ARR / 2;  // W相上桥
    
    // 用示波器测量:
    // - PA8, PA9, PA10: 应该看到50%方波
    // - PB13, PB14, PB15: 互补输出 (反相50%)
    // - 频率 = PWM频率 (如20kHz)
    // - 死区: 上升沿/下降沿之间应有~900ns的间隙
}
```

**示波器检查清单**：
| 信号 | 预期 | 常见问题 |
|------|------|---------|
| 上桥U (PA8) | 50%占空比, 20kHz | 无输出 → TIM1未使能 / GPIO未配置AF |
| 下桥U (PB13) | 互补输出, ~900ns死区 | 与上桥同时导通 → 死区配置错误 |
| 三相输出 | 相位相同(50%时) | 某相无输出 → 对应通道配置问题 |

#### 1B. ADC采样验证

```c
// 验证ADC读数: 连接已知电压 (如1.65V到ADC输入)
void debug_adc_sampling(void) {
    // 注入组采样
    HAL_ADCEx_InjectedStart(&hadc1);
    
    for (int i = 0; i < 100; i++) {
        uint32_t adc_val = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
        float voltage = adc_val * 3.3f / 4096.0f;
        printf("ADC: %lu → %.3f V\n", adc_val, voltage);
        HAL_Delay(100);
    }
}
```

#### 1C. OPAMP验证

```c
// 验证运放输出: OPAMP输入接固定电压，ADC读取OPAMP输出
// 对于欧拉G4: 外部增益=7.33, 输入差分电压ΔV → 输出 = 1.65V + 7.33 × ΔV
void debug_opamp(void) {
    // 短接运放差分输入 (ΔV=0)
    // 预期: ADC读数 ≈ 2048 (对应1.65V)
    // 实际会有几个LSB的偏移
    
    // 注入已知电流 (如1A)，用万用表测采样电阻两端的电压
    // ΔV_shunt = 1A × 0.005Ω = 5mV
    // 运放输出 = 1.65V + 7.33 × 5mV = 1.65V + 36.7mV = 1.6867V
    // 预期ADC读数 = 1.6867 / 3.3 × 4096 ≈ 2094
}
```

### 9.3 第2层调试：电流环

#### 2A. 开环电压输出测试

```c
// 用固定角度输出固定电压，观察电流
void debug_openloop_voltage(void) {
    float theta_elec = 0.0f;  // 固定电角度
    float Vd = 1.0f;          // 1V d轴电压
    float Vq = 0.0f;
    
    // 经过逆Park → SVPWM → 输出PWM
    // 用电流探头测量电机一相电流:
    // 预期: 直流电流 I = Vd / Rs = 1.0 / 6.97 ≈ 143mA (稳态)
    //       电流应稳定不振荡
    //       如果电流有50Hz/100Hz纹波 → 电源滤波问题
    //       如果电流剧烈振荡 → PI参数或ADC噪声问题
}
```

#### 2B. 电流环阶跃响应

```c
// 电流环阶跃测试: Iq_ref: 0 → 0.5A
// 用Motor Pilot示波器观察 Iq_measured 的响应
void debug_current_step_response(void) {
    // 期望: <500μs settling time, <5% overshoot
    // 如果超调过大 → 降低KP
    // 如果有稳态误差 → 增大KI
    // 如果振荡 → 可能是KP过大或ADC噪声过大
}
```

### 9.4 第3层调试：全闭环

#### 3A. 速度环调试

```
步骤:
1. 设置速度环 KP=0, KI=0
2. 手动施加电流让电机旋转 → 验证速度测量正确
3. 逐步增大KP (每次×1.5)
   → 观察速度阶跃响应
   → 出现第一次超调时停止
   → 取当前KP的 60-70%
4. 逐步增大KI (每次×1.5)
   → 观察稳态误差是否消除
   → 出现振荡时回退50%
5. 加载/卸载测试
   → 验证速度能快速恢复
```

---

## 10. 实际硬件调试全流程

### 10.1 上电前检查 (每次上电必做!)

```
□ 万用表二极管档测电源入口: 正反向正常 (不成短路)
□ 万用表测VBAT→GND电阻: 应在kΩ~MΩ级 (不成短路)
□ 万用表测3.3V→GND电阻: 应在kΩ级 (不成短路)
□ 视觉检查: 无虚焊/连锡/元件烧毁痕迹
□ 24V电源限流设置: 建议初始0.5A限流
□ USB转串口连接: TX→RX, RX→TX, GND→GND
□ ST-LINK连接: 4线正确 (3.3V可选)
```

### 10.2 首次上电序列

```c
/**
 * 首次上电安全序列
 * 
 * 目标: 逐步验证硬件，任何一步失败立即断电排查
 */
void first_power_on_sequence(void) {
    // Step 1: 仅上3.3V (USB或ST-LINK供电)
    //   - 检查MCU能否被ST-LINK识别
    //   - 烧录空循环程序，确认MCU工作
    printf("Step 1 ✅: MCU alive\n");
    
    // Step 2: 上24V (限流0.5A)
    //   - 测量各电源轨电压: 24V, 12V(如有), 5V, 3.3V
    //   - 电流应 < 100mA (空载，无PWM)
    printf("Step 2 ✅: Power rails OK, I_standby = %.0f mA\n", I_standby*1000);
    
    // Step 3: 使能PWM (占空比=50%, 三相相同)
    //   - 三相上桥输出相同占空比 (无电流)
    //   - 验证死区: 示波器测上下桥之间的死区时间
    //   - 电流应为 0A (三相电压相同，无电流)
    printf("Step 3 ✅: PWM output OK, deadtime = %d ns\n", deadtime_ns);
    
    // Step 4: ADC校准 + 读取电流偏置
    //   - 验证三相电流偏置 < ±50mA (ADC噪声水平)
    printf("Step 4 ✅: ADC offsets: %.1f, %.1f, %.1f mA\n",
           ia_offset*1000, ib_offset*1000, ic_offset*1000);
    
    // Step 5: 开环电压输出 (Vd=1.0V, θ=0)
    //   - 保持PWM低占空比
    //   - 查看电流探头: 应有稳定直流
    //   - 如果电流剧烈波动 → 运放振荡/PCB布局问题
    printf("Step 5 ✅: Openloop voltage, I = %.0f mA\n", I_measured*1000);
    
    // Step 6: 直流对齐
    //   - 电机应轻微抖动后停止
    //   - 对齐电流应稳定
    printf("Step 6 ✅: DC alignment done\n");
    
    // Step 7: 首次开环旋转 (低速)
    //   - 设置 IF加速度=5Hz/s, 目标速度=1rps
    //   - 电机应平稳旋转
    //   - 用示波器观察相电流: 应是平滑正弦波
    printf("Step 7 ✅: First openloop rotation\n");
    
    // Step 8: 闭环切换
    //   - 观察切换瞬间: 不应有过流或速度突变
    printf("Step 8 ✅: Closed-loop transition\n");
    
    // Step 9: 速度阶跃测试
    printf("Step 9 ✅: Speed step response OK\n");
}
```

### 10.3 常见故障速查表

| 现象 | 第一排查点 | 第二排查点 | 第三排查点 |
|------|-----------|-----------|-----------|
| **完全无反应** | 24V电源是否上电 | 栅极驱动EN是否拉高 | MCU是否正常工作 |
| **上电即过流** | 死区配置: 太小→上下桥直通 | 采样电阻/运放焊接短路 | MOSFET损坏(DS短路) |
| **电机抖动不转** | 三相相序错误 (UVW接错) | 霍尔/编码器信号不对 | 极对数设置错误 |
| **转动但电流噪声大** | ADC采样点不在PWM中心 | 采样时间太短 | 运放振荡(检查反馈电容) |
| **低速抖动** | 观测器低速性能差 | 死区补偿不足 | 电机参数(RS)不准 |
| **高速失速** | 弱磁未使能或参数不对 | 母线电压不足 | Ld/Lq参数不准 |
| **切换时过流** | 观测器角度跳变 | 切换太快 (增大过渡时间) | 编码器/霍尔偏移错误 |
| **运行中突然停机** | 过温保护 (检查MOSFET温度) | 过流保护 (I²t累积) | 通信超时看门狗 |
| **Motor Pilot连不上** | 串口线TX/RX是否交叉 | 波特率是否匹配 | USART3 DMA是否配置 |

---

## 11. 从原型到产品的差距清单

以下是在 D01-D10 + D-S1 + D-S2 全部完成之后，还需要补齐才能达到**工业商用级**的关键项目：

### 11.1 功能完整性

| 功能 | 状态 | 优先级 | 说明 |
|------|------|--------|------|
| FOC电流环 (有感/无感) | ✅ 已有 | — | D01+D02 |
| 速度/位置环 + 轨迹规划 | ✅ 已有 | — | D03 |
| 观测器 (磁链/PLL) | ✅ 已有 | — | D04 |
| HFI高频注入 (零速) | ✅ 已有 | — | D05 |
| 弱磁 + MTPA | ✅ 已有 | — | D06 |
| 通信协议 (CANopen/EtherCAT) | ✅ 已有 | — | D07 |
| 安全保护 (STO/过流/过温) | ✅ 已有 | — | D08 |
| 硬件适配 (STM32G4) | ✅ 已有 | — | D09 |
| 产品化测试 | ✅ 已有 | — | D10 |
| 电机启动与校准 | ✅ 现已补充 | — | D-S1 |
| 参数自辨识 | ✅ 现已补充 | — | D-S2 |
| **在线参数自适应** | ❌ 缺失 | 中 | Rs随温度变化(0.4%/°C), λpm随温度衰减(0.2%/°C) → 需要在线修正 |
| **自适应陷波滤波器** | ❌ 缺失 | 中 | 机械谐振抑制 (双惯量系统常见) |
| **摩擦力前馈** | ❌ 缺失 | 低 | 库仑+粘性+Stribeck模型 |
| **齿槽力矩补偿** | ❌ 缺失 | 低 | 低速平稳性提升 |
| **惯量在线辨识** | ❌ 缺失 | 中 | 负载变化时自动调整速度环增益 |
| **多电机同步** | ❌ 缺失 | 中 | 机器人双关节交叉耦合控制 |

### 11.2 工程化

| 项目 | 状态 | 优先级 | 说明 |
|------|------|--------|------|
| 参数持久化 (Flash存储) | ⚠️ 部分 | 高 | 辨识结果/配置参数需写入Flash并在上电时加载 |
| Bootloader (DFU/CAN升级) | ⚠️ 部分 | 高 | D10提及，需要实现完整的固件升级流程 |
| 错误日志 (Flash环形缓冲) | ❌ 缺失 | 高 | 记录故障发生前后的关键变量，便于现场分析 |
| 运行时数据记录 (Blackbox) | ❌ 缺失 | 中 | 类似飞机黑匣子，记录最后N秒数据 |
| 参数校验 (CRC/范围检查) | ❌ 缺失 | 高 | 防止Flash损坏导致跑飞 |
| 配置工具 (GUI/CLI) | ⚠️ 部分 | 中 | Motor Pilot基础功能，需扩展自定义功能 |
| CI/CD自动化测试 | ❌ 缺失 | 中 | SIL回归测试 + HIL硬件在环 |

### 11.3 行业认证 (按需)

| 认证 | 说明 | 适用范围 |
|------|------|---------|
| IEC 61800-5-1 | 可调速电力驱动系统安全 | 工业驱动器强制 |
| IEC 61800-5-2 | 功能安全 (STO/SBC) | SIL等级评定 |
| ISO 13849-1 | 机械安全 — 控制系统安全相关部件 | 机器人/自动化 |
| CiA 402 | CANopen驱动与运动控制设备行规 | CANopen设备互操作 |
| EtherCAT Conformance | EtherCAT一致性测试 | EtherCAT从站认证 |

---

> **返回索引**: [README](../README.md)
> **上一章**: [D-S1-电机启动与校准流程](D-S1-电机启动与校准流程.md)
> **相关文档**: [D02-电流环搭建与SIL验证](D02-电流环搭建与SIL验证.md) | [D04-观测器集成](D04-观测器集成.md) | [D10-产品化与测试](D10-产品化与测试.md)
