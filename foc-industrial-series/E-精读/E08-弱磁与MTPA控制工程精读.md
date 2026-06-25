# E08 — 弱磁与 MTPA 控制工程精读

> **文档目标**：深入分析电压闭环弱磁、前馈弱磁、MTPA 轨迹的工程实现，对比 MCSDK/VESC/ODrive 的弱磁方案，重点解决深度弱磁稳定性、参数敏感度和转矩精度问题。
> **精读对象**：MCSDK `mc_field_weakening.c` (电压闭环 FW)、VESC `foc_math.c::foc_run_fw()` (前馈 FW + 电压环)、ODrive `controller.cpp` (电流限幅 + 无专门弱磁)
> **对照固件**：`STM32G4_FOC_template/App/FOC/Control/Src/foc_torque.c`
> **目标 MCU**：STM32G431 (Cortex-M4F @ 170MHz, FPU)

---

## 目录

- [1. 弱磁与 MTPA 的工程意义](#1-弱磁与-mtpa-的工程意义)
- [2. 电压极限椭圆与电流极限圆的物理基础](#2-电压极限椭圆与电流极限圆的物理基础)
- [3. 电压闭环弱磁—MCSDK 方案](#3-电压闭环弱磁mcsdk-方案)
- [4. 前馈弱磁—VESC 方案](#4-前馈弱磁vesc-方案)
- [5. MTPA 轨迹工程实现](#5-mtpa-轨迹工程实现)
- [6. 深度弱磁稳定](#6-深度弱磁稳定)
- [7. 自对照：foc_torque.c 逐行解读](#7-自对照foc_torquec-逐行解读)
- [8. 弱磁策略对比表](#8-弱磁策略对比表)
- [9. 工程调参与标定指南](#9-工程调参与标定指南)
- [10. 独立可运行验证代码](#10-独立可运行验证代码)

---

## 1. 弱磁与 MTPA 的工程意义

### 1.1 为什么需要弱磁

PMSM 在高速时受限于母线电压：

$$V_{dq} = \sqrt{V_d^2 + V_q^2} \leq V_{max} = \frac{V_{bus}}{\sqrt{3}}$$

忽略电阻和电感瞬态项，稳态电压方程近似：

$$V_d \approx -\omega_e L_q I_q, \quad V_q \approx \omega_e (L_d I_d + \psi_f)$$

$$V_{dq} \approx \omega_e \sqrt{(L_q I_q)^2 + (L_d I_d + \psi_f)^2}$$

**基速**：当 $V_{dq}$ 达到 $V_{max}$ 时的速度。超过基速后，必须注入负 $I_d$ 来抵消 $\psi_f$ 以降低反电动势，这就是**弱磁控制 (Field Weakening)**。

```
基速 (额定转速):
  ω_base ≈ V_max / sqrt(ψf² + (Lq*Iq_max)²)
  
  对于 Vbus=24V, ψf=1.58mWb, Lq=0.5mH, Iq=10A:
  Vmax = 24/√3 ≈ 13.86V
  ω_base ≈ 13.86 / sqrt(0.00158² + (0.0005*10)²)
          ≈ 13.86 / sqrt(2.5e-6 + 25e-6)
          ≈ 13.86 / 0.00524 ≈ 2645 rad/s (电气)
  
  对 p=7: ~3600 RPM (机械)
```

### 1.2 MTPA 的意义

MTPA (Maximum Torque Per Ampere) 在给定电流下最大化输出转矩：

```
对于 IPMSM (Ld < Lq):
  Te = 1.5 * p * [ψf * Iq + (Ld - Lq) * Id * Iq]
  
  Id=0 时: Te = 1.5 * p * ψf * Iq (仅永磁转矩)
  负 Id 时: 增加磁阻转矩分量 → 同 Iq 下更高效

MTPA 节省的电流量级:
  ξ=1.5, Iq=10A: MTPA 可减少 ~10% 电流
  ξ=3.0, Iq=10A: MTPA 可减少 ~25% 电流
```

### 1.3 弱磁与 MTPA 的工作区域

```
                          Id
                          |
           弱磁区 (+)     |   MTPA 区
           (Id > 0,      |   (Id < 0,
            增磁方向)     |    弱磁方向)
                          |
    ──────────────────────┼──────────────────────→ Iq
                          |
           Id=0           |
           (基速以下)      |
                          |
```

---

## 2. 电压极限椭圆与电流极限圆的物理基础

### 2.1 稳态电压方程

忽略微分项 ($\frac{d}{dt}=0$) 后的稳态 dq 电压：

$$V_d = R_s I_d - \omega_e L_q I_q$$
$$V_q = R_s I_q + \omega_e (L_d I_d + \psi_f)$$

对于弱磁分析，通常忽略 $R_s$ (高速时 $R_s \ll \omega L$)：

$$V_d \approx -\omega_e L_q I_q$$
$$V_q \approx \omega_e (L_d I_d + \psi_f)$$

### 2.2 电压极限椭圆

电压幅值约束 $V_{dq}^2 \leq V_{max}^2$：

$$(L_q I_q)^2 + (L_d I_d + \psi_f)^2 \leq \left(\frac{V_{max}}{\omega_e}\right)^2$$

这是 dq 平面的一个椭圆方程：

```
中心: (Id_center, Iq_center) = (-ψf/Ld, 0)
半轴:
  a_Id = Vmax / (ωe * Ld)     (d 轴方向)
  a_Iq = Vmax / (ωe * Lq)     (q 轴方向)

速度增大时椭圆缩小:
  ωe ↑ → a_Id ↓, a_Iq ↓ → 可用的 Id/Iq 范围减小
```

### 2.3 电流极限圆

逆变器和电机热限制：

$$I_d^2 + I_q^2 \leq I_{max}^2$$

圆心在原点，半径为 $I_{max}$ 的圆。

**工作区**：电压极限椭圆与电流极限圆的交集。

### 2.4 三个工作区

```
区域 1: MTPA 区 (低速)
  电压椭圆远大于电流圆
  → 约束来自热限制 (电流圆)
  → 可以使用 MTPA 优化效率

区域 2: 弱磁区 I (中速)
  电压椭圆变小, 开始约束
  → 需要负 Id 满足电压限制
  → MTPA 轨迹 + 弱磁 Id 叠加

区域 3: 深度弱磁区 (高速)
  电压椭圆显著缩小
  → Id 占主导, Iq 被压缩
  → 最大功率控制
```

---

## 3. 电压闭环弱磁—MCSDK 方案

### 3.1 电压闭环架构总览

MCSDK 使用**电压闭环**弱磁 (详见 B08 第 2 节)：

```
电压参考计算:
  V_ref² = Vd_ref² + Vq_ref²    (由电流环 PI 输出计算)

电压裕量:
  ΔV = V_max - V_ref
  V_max = Vbus / √3 × 0.95 (留 5% 裕量)

PI 控制器:
  Id_fw = PI(ΔV)   (当 ΔV < 0 时激活)
  
  当电压命令超过 Vmax:
  → ΔV < 0 → PI 输出负 Id → 降低反电动势 → V_ref 下降
```

### 3.2 PI 参数设计

```c
// MCSDK 弱磁 PI (简化):
typedef struct {
    float Kp_fw;
    float Ki_fw;
    float integrator;
    float output_min;   // -Id_max (负的最大弱磁电流)
    float output_max;   // 0 (仅输出负 Id)
} fw_pi_t;

float fw_pi_update(fw_pi_t *pi, float v_ref, float v_max)
{
    float err = v_max - v_ref;  // 负值表示过调制
    float p_term = pi->Kp_fw * err;
    float i_term = pi->integrator + pi->Ki_fw * err * Ts;

    // 条件积分 (只在不饱和时积分)
    float u = p_term + i_term;
    if (u > pi->output_max || u < pi->output_min) {
        u = CLAMP(u, pi->output_min, pi->output_max);
    } else {
        pi->integrator = i_term;
    }
    return u;
}
```

**带宽选择**：

```
弱磁 PI 带宽选择:
  FW 带宽 << 电流环带宽 (通常是 1/10)
  
  电流环 BW = 1200 rad/s
  弱磁环 BW ≈ 100-200 rad/s

Reason: 弱磁环过度干涉电流环可能导致振荡
```

### 3.3 前馈项在 MCSDK 方案中的应用

MCSDK 将前馈弱磁和电压闭环结合：

```c
// MCSDK 组合方法:
// Id_fw = Id_fw_ff + Id_fw_pi

// 前馈项 (开环估计):
float id_ff = -(psi_f / Ld) + Vmax / (Ld * omega_e);
// 这是电压极限椭圆在 Iq=0 时的 Id 边界

// 闭环项 (电压 PI 修正, 补偿参数误差):
float id_pi = fw_pi->output;

// 总 Id_fw:
float id_fw = id_ff + id_pi;
id_fw = CLAMP(id_fw, -Id_max, 0);
```

### 3.4 MCSDK 的去饱和机制

弱磁激活后电流环可能饱和 (电流环 PI 输出受限)：

```
MCSDK 去饱和:
  1. 检测电流环饱和:
     Vd/Vq 超过限幅 → 饱和标志
  2. 重新分配电压:
     Vd 和 Vq 按比例缩减到 Vmax 以内
  3. 弱磁 PI 的输出限幅:
     Id_fw 被限制在 [-Id_max, 0]

反算抗饱和:
  Vd/Vq 饱和后, 弱磁 PI 的误差持续存在
  → 积分器持续累积 → 输出持续负 Id → 最终去饱和
```

---

## 4. 前馈弱磁—VESC 方案

### 4.1 VESC 的混合策略

VESC 使用前馈计算 + 电压裕量修正的组合方法：

```c
// VESC 弱磁实现 (foc_math.c::foc_run_fw):
void foc_run_fw(motor_all_state_t *motor, float v_bus, float speed_est)
{
    // 1. 计算基速
    float base_speed = v_bus / (sqrtf(3) * motor->p_psi_f * 0.95f);

    // 2. 计算前馈弱磁 Id
    if (fabsf(speed_est) > base_speed) {
        float ratio = base_speed / fabsf(speed_est);
        float id_ff = motor->p_lq * ratio - motor->p_lq;
        // 实际上: id_ff = -(psi_f/Ld) * (1 - base_speed/speed)
        id_ff *= motor->m_conf->foc_fw_current;  // 缩放因子
    }

    // 3. 电压闭环修正
    float v_mag = sqrtf(Vd² + Vq²);
    float v_max = v_bus * 0.95f / sqrtf(3);
    if (v_mag > v_max) {
        // 减小 Iq 限制 (dereating)
        motor->fw_iq_max *= (v_max / v_mag);
    }
}
```

### 4.2 VESC 前馈公式推导

VESC 的前馈弱磁基于电压极限椭圆：

$$(L_q I_q)^2 + (L_d I_d + \psi_f)^2 \leq \left(\frac{V_{max}}{\omega_e}\right)^2$$

在 Iq=0 的边界上：

$$|L_d I_d + \psi_f| \leq \frac{V_{max}}{\omega_e}$$

解得负 Id 需求：

$$I_{d,ff} \leq -\frac{\psi_f}{L_d} + \frac{V_{max}}{L_d \omega_e}$$

当 $\omega_e \to \infty$ 时，$I_{d,ff} \to -\frac{\psi_f}{L_d}$ (完全抵消永磁磁链)。

### 4.3 VESC 的参数敏感度

前馈弱磁的**主要劣势**：依赖于精确的 Ld 和 ψf。

```
参数误差对前馈 Id 的影响:

Ld 误差 +20%:
  Id_ff 偏小 → 弱磁不足 → V 超出 → 电流环饱和 → 电流失控

psi_f 误差 +20%:
  Id_ff 偏小 (需要更多 Id) → 同上

VESC 缓解: 引入电压闭环修正 (Iq 限制)
```

### 4.4 VESC vs MCSDK 核心差异

```
MCSDK: 电压闭环为主, 前馈可选
  → 鲁棒性高 (不依赖精确参数)
  → 响应慢 (受限于弱磁 PI 带宽)
  → 适合参数未知或变化的场景

VESC: 前馈为主, 电压裕量修正
  → 响应快 (前馈直接计算)
  → 对参数敏感 (需要精确的 Ld, ψf)
  → 适合参数已知且稳定的场景
```

---

## 5. MTPA 轨迹工程实现

### 5.1 MTPA 解析公式

对于 IPMSM，最大化转矩/电流比的条件：

$$\frac{\partial(T_e / I_s)}{\partial I_d} = 0$$

求解得 MTPA 的 Id 与 Iq 关系：

$$I_d = \frac{\psi_f}{2(L_q - L_d)} - \sqrt{\frac{\psi_f^2}{4(L_q - L_d)^2} + I_q^2}$$

或者写成：

$$I_d = \frac{\psi_f - \sqrt{\psi_f^2 + 8 \Delta L^2 I_q^2}}{4 \Delta L}$$

其中 $\Delta L = L_q - L_d$。

### 5.2 解析法实现 (自研固件)

当前 `foc_torque.c` 的 MTPA 实现：

```c
static float foc_torque_mtpa_id(const foc_torque_config_t *config, float iq_a)
{
    float delta_l = config->motor.lq_h - config->motor.ld_h;
    float flux = config->motor.pm_flux_linkage_wb;
    float root_term = 0.0f;

    if (common_math_absf(delta_l) < 1.0e-8f)
    {
        return 0.0f;  // SPM: Ld ≈ Lq → Id=0
    }

    root_term = (flux * flux) + (8.0f * delta_l * delta_l * iq_a * iq_a);
    return (flux - common_math_sqrtf(root_term)) / (4.0f * delta_l);
}
```

**精度验证**：

```c
// 典型参数下 MTPA Id 值:
// ψf=1.58mWb, Ld=0.4mH, Lq=0.5mH → ΔL=0.1mH

// Iq=5A:
// root = sqrt(1.58e-3² + 8*1e-4²*5²) = sqrt(2.5e-6 + 2e-6) = 0.00212
// Id = (0.00158 - 0.00212) / (4*1e-4) = -1.35A
// 转矩: Te = 1.5*7*(0.00158*5 + (-1e-4)*(-1.35)*5) = 0.083 + 0.007 = 0.090 Nm
// Id=0 时: Te = 1.5*7*(0.00158*5) = 0.083 Nm
// MTPA 增益: (0.090-0.083)/0.083 = 8.4%
```

### 5.3 查表法 (MCSDK)

MCSDK 使用预计算的 LUT 避免运行时计算：

```c
// MCSDK MTPA LUT (预计算)
// 输入: Iq (或 Te*)
// 输出: Id_mtpa

// LUT 大小: 32 或 64 点 (取决于 flash 预算)
// 线性插值:
float mtpa_lut_iq[32] = {0, 0.5, 1.0, ..., I_max};
float mtpa_lut_id[32] = {0, -0.3, -0.7, ..., -Id_max};

float get_mtpa_id(float iq_target)
{
    // 查表 + 线性插值
    return interpolate_1d(mtpa_lut_id, mtpa_lut_iq, 32, iq_target);
}
```

**解析法 vs 查表法**：

| 维度 | 解析法 | 查表法 |
|------|--------|--------|
| 计算量 | ~5μs (含 sqrt) | ~0.2μs (查表) |
| 精度 | 理论精确 | 取决于表密度 (32 点 ≈ 1% 误差) |
| 适应性 | 参数变化自动适应 | 需要重新生成表 |
| 存储 | 无 | 64×4 = 256 bytes (32 点) |
| 维护 | 简单 | 标定复杂 |

### 5.4 VESC 的在线信号注入 MTPA

VESC 实现了更高级的在线 MTPA 搜索方法：

```
信号注入法原理:
  1. 在当前 Id 上叠加一个小幅高频信号
  2. 监测转矩 (或其代理) 对 Id 扰动的响应
  3. 如果 dTe/dId > 0 → Id 偏小 (需更负)
  4. 如果 dTe/dId < 0 → Id 偏负 (需恢复)

代理信号选择 (无需扭矩传感器):
  - 机械速度波动 (低速时)
  - 电流幅值变化
  - 功率变化

停止条件:
  dTe/dId ≈ 0 (MTPA 点)
```

**在线搜索的优点**：
- 自动适应参数变化 (温度、饱和)
- 不依赖精确的 Ld, Lq, ψf
- 低速时也能找到最优工作点

**在线搜索的缺点**：
- 需要持续的扰动 → 额外损耗和噪声
- 搜索速度慢 (受限于机械时间常数)
- 在转矩快速变化时可能不稳定

---

## 6. 深度弱磁稳定

### 6.1 深度弱磁的物理极限

深度弱磁指转速远超过基速时的工作状态：

```
电流角 β = atan(-Id/Iq)
  基速: β ≈ 0° (Id ≈ 0, 仅永磁转矩)
  弱磁区: β = 30-60° (Id 和 Iq 都显著)
  深度弱磁: β → 90° (Iq → 0, 几乎纯 Id)

极限点:
  β = 90°: Id = -Imax, Iq = 0
  → 转矩为零! (因为 Te ∝ Iq)
  → 物理极限: 电流全部用于抵消磁链, 不产生转矩

实际极限:
  β_max ≈ 80° (留 10° 裕量, 保留基本转矩)
```

### 6.2 六步运行边界

当 $V_{dq}$ 需求持续超过 $V_{max}$ 时，逆变器进入**六步运行** (Six-Step / Square-Wave)：

```
六步运行的特征:
  1. 调制比 = 1.0 (不再使用 SVPWM)
  2. 输出电压在六个非零矢量间切换
  3. 电压利用率提高 10.4% (vs SVPWM 线性区)
  4. 电流谐波显著增加

六步对控制的影响:
  - 电流环去饱和 (PI 输出钳位)
  - 电流 THD 大幅上升
  - 转矩脉动增加
  - 需要特殊的磁链/转矩控制
```

### 6.3 深度弱磁的稳定性风险

```
风险 1: 参数正反馈
  Ld 误差导致 Id 计算偏差
  → 弱磁不够 → V 继续超出 → 电流环饱和
  → 更大幅度降低 Id → 可能过流

风险 2: Iq 塌缩
  深度弱磁时 Id 已被推到 -Id_max
  系统需要通过降 Iq 来满足电压限制
  → Iq 被自动降低 → 转矩输出骤降
  → 可能导致速度控制不稳定

风险 3: 永磁体退磁
  大负 Id 产生反向磁场
  可能使永磁体部分退磁 (尤其高温时)
  → ψf 下降 → 需要更多 Id → 正反馈
```

### 6.4 稳定性增强措施

```c
// 1. Id 限幅保护 (防止退磁):
if (id_ref < -config.flux_weakening_safe_id_max) {
    id_ref = -config.flux_weakening_safe_id_max;
    // safe_id_max = 80% * Id_demag (退磁电流)
}

// 2. Iq 降额 (dereating) 防止转矩消失:
if (v_mag > v_max) {
    float v_ratio = v_max / v_mag;
    iq_limit *= v_ratio;  // 按比例降额
    // 或更平滑: iq_limit *= (v_ratio + 0.5) / 1.5
}

// 3. 限制 Id 变化率 (防止 PI 震荡):
float max_id_step = Id_max * 0.01f;  // 每拍最大变化
id_ref = CLAMP(id_ref, id_prev - max_id_step, id_prev + max_id_step);
id_prev = id_ref;

// 4. 速度阈值保护:
if (speed > max_safe_speed) {
    // 降低 Iq 目标, 防止进一步加速进入不可控区
    iq_target *= 0.9f;
}
```

---

## 7. 自对照：foc_torque.c 逐行解读

### 7.1 数据结构

```c
// 文件: foc_torque.h

typedef struct {
    foc_torque_strategy_t strategy;  /* IQ_ONLY / MTPA / FIELD_WEAKENING / MTPA_FW */
    foc_motor_params_t motor;        /* 电机参数 (Rs, Ld, Lq, ψf) */
    foc_limits_t limits;             /* 电流、速度、弱磁限制 */
} foc_torque_config_t;

// foc_torque_strategy_t:
// FOC_TORQUE_STRATEGY_IQ_ONLY       = 0  (Id=0, 仅用 Iq)
// FOC_TORQUE_STRATEGY_MTPA          = 1  (MTPA 优化 Id)
// FOC_TORQUE_STRATEGY_FIELD_WEAKENING = 2 (仅弱磁, 无 MTPA)
// FOC_TORQUE_STRATEGY_MTPA_FW       = 3  (MTPA + 弱磁叠加)

// foc_limits_t (扩展定义):
typedef struct {
    float max_phase_current_a;
    float max_iq_current_a;
    float field_weakening_current_a;      /* Id 弱磁电流上限 */
    float base_electrical_speed_rad_s;    /* 基速 [rad/s] */
} foc_limits_t;
```

### 7.2 MTPA Id 计算 (L14-35)

```c
static float foc_torque_mtpa_id(const foc_torque_config_t *config, float iq_a)
{
    float delta_l = config->motor.lq_h - config->motor.ld_h;
    float flux = config->motor.pm_flux_linkage_wb;
    float root_term = 0.0f;

    if (common_math_absf(delta_l) < 1.0e-8f)
    {
        return 0.0f;  // SPM: Id=0
    }

    root_term = (flux * flux) + (8.0f * delta_l * delta_l * iq_a * iq_a);
    return (flux - common_math_sqrtf(root_term)) / (4.0f * delta_l);
}
```

**数值精度分析**：

```c
// 对小 delta_l 的数值稳定性:
// delta_l = 0.01 mH (SPM, Lq-Ld 极小)
// iq = 10A:
// root_term = (1.58e-3)² + 8*(1e-5)²*100
//           = 2.5e-6 + 8e-8 = 2.58e-6
// root = 0.001606
// Id = (0.00158 - 0.001606) / (4*1e-5)
//    = -0.000026 / 0.00004 = -0.65A
// 对于 SPM, 这个 Id 很小但非零
// → 数学上需要, 但工程上可以忽略

// delta_l = 0.1 mH (典型 IPM)
// root_term = (1.58e-3)² + 8*(1e-4)²*100
//           = 2.5e-6 + 8e-6 = 1.05e-5
// root = 0.00324
// Id = (0.00158 - 0.00324) / (4*1e-4) = -4.15A (显著!)
```

**除法保护**：当 `delta_l < 1e-8` 时返回 0，防止除零。这适用于 SPM (Ld ≈ Lq)。

### 7.3 弱磁 Id 计算 (L37-59)

```c
static float foc_torque_field_weakening_id(const foc_torque_config_t *config,
                                           float electrical_speed_rad_s)
{
    float speed_abs = common_math_absf(electrical_speed_rad_s);
    float ratio = 0.0f;

    if (speed_abs <= config->limits.base_electrical_speed_rad_s)
    {
        return 0.0f;  // 低于基速, 不需要弱磁
    }

    ratio = (speed_abs - config->limits.base_electrical_speed_rad_s) /
            config->limits.base_electrical_speed_rad_s;

    return -common_math_clampf(ratio * config->limits.field_weakening_current_a,
                               0.0f,
                               config->limits.field_weakening_current_a);
}
```

**前馈弱磁线性公式**：

$$I_{d,fw} = -\min\left( \frac{\omega_e - \omega_{base}}{\omega_{base}} \cdot I_{fw,max}, \; I_{fw,max} \right)$$

**公式分析**：

```
在基速点: ratio=0 → Id_fw=0 (尚未弱磁)
在 2× 基速: ratio=1 → Id_fw=-I_fw_max (完全弱磁)
在 3× 基速: ratio=2 → Id_fw=-I_fw_max (限幅, 不能更深)

参数含义:
  field_weakening_current_a = 允许的最大负 Id
  通常 = 50-100% * Id_max
  受退磁电流限制
```

**与前馈方案对比**：

```
自研固件的弱磁:
  纯前馈 (线性爬升), 无电压闭环
  优点: 简单, 稳定
  缺点: 对参数和 Vbus 变化无自适应
  适用: 固定 Vbus, 参数已知的应用

MCSDK:
  电压闭环 + 可选前馈
  优点: 自适应 Vbus 和参数变化
  缺点: 复杂, PI 调参

VESC:
  前馈 + 电压裕量修正
  优点: 响应快, 有自适应
  缺点: 介于两者之间
```

### 7.4 主调度函数 (L61-132)

```c
void foc_torque_build_current_ref(const foc_torque_config_t *config,
                                  float iq_command_a,
                                  float electrical_speed_rad_s,
                                  foc_dq_t *current_ref_out)
{
```

**第 69-79 行 — 边界预处理**：

```c
float id_limit = common_math_minf(config->limits.field_weakening_current_a,
                                  config->limits.max_phase_current_a);

float iq_ref = common_math_clampf(iq_command_a,
                                  -config->limits.max_iq_current_a,
                                  config->limits.max_iq_current_a);
```

**Id 边界**：弱磁电流限幅取 `field_weakening_current_a` 和 `max_phase_current_a` 的较小值。这确保 Id 不会因为弱磁配置过大而超出系统电流能力。

**第 82-104 行 — 策略分发**：

```c
switch (config->strategy)
{
    case FOC_TORQUE_STRATEGY_MTPA:
        id_ref = foc_torque_mtpa_id(config, iq_ref);
        break;

    case FOC_TORQUE_STRATEGY_FIELD_WEAKENING:
        id_ref = foc_torque_field_weakening_id(config, electrical_speed_rad_s);
        break;

    case FOC_TORQUE_STRATEGY_MTPA_FW:
        id_ref = foc_torque_mtpa_id(config, iq_ref) +
                 foc_torque_field_weakening_id(config, electrical_speed_rad_s);
        break;

    case FOC_TORQUE_STRATEGY_IQ_ONLY:
    default:
        id_ref = 0.0f;
        break;
}
```

**策略组合分析**：

```
MTPA_FW (MTPA + FW) 的关键设计:
  id_ref = MTPA_id + FW_id
  MTPA_id 为负值 (对 IPM)
  FW_id 也为负值 (在基速以上)
  → 两者叠加可能超过 Id 限幅 → 后面对 Id 做 clamp

隐含冲突:
  MTPA 优化效率, FW 扩展转速
  两者需求可能矛盾:
    MTPA 希望 Id 刚合适 (不过度弱磁)
    FW 希望更负的 Id 来提升转速
  → 叠加后的取舍: 优先满足 FW 的转速需求
  → MTPA 的 Id 被 FW 的 Id "淹没"
```

**第 107-109 行 — Id 限幅**：

```c
current_ref_out->d = common_math_clampf(id_ref,
                                        -id_limit,
                                        id_limit);
```

**第 120-132 行 — 电流圆约束 (核心保护)**：

```c
if (config->limits.max_phase_current_a > common_math_absf(current_ref_out->d))
{
    iq_limit_from_circle = common_math_sqrtf(
        (config->limits.max_phase_current_a *
         config->limits.max_phase_current_a) -
        (current_ref_out->d * current_ref_out->d));
}

iq_limit_from_circle = common_math_minf(iq_limit_from_circle,
                                        config->limits.max_iq_current_a);
current_ref_out->q = common_math_clampf(iq_ref,
                                         -iq_limit_from_circle,
                                         iq_limit_from_circle);
```

**电流圆约束**：

```c
// 保护逻辑:
// Id 被设置为 id_ref (负值)
// 为避免 sqrt(Id² + Iq²) > Imax
// → 计算可用 Iq: Iq_max_circle = sqrt(Imax² - Id²)
// → 用这个值裁剪 Iq 命令

// 关键检查: sqrt(x) 的参数不能为负
if (max_phase_current_a > fabsf(id_ref)) { ... }
// → 确保 Imax > |Id|
// → 否则说明 Imax 太小或 Id 太大 — 工程配置错误
```

**数值示例**：

```c
// Imax=15A, Id=-10A, Iq_cmd=12A:
//   Iq_max_circle = sqrt(225-100) = sqrt(125) = 11.18A
//   → Iq_ref = min(12, 11.18) = 11.18A ✓

// 深度弱磁: Imax=15A, Id=-14A:
//   Iq_max_circle = sqrt(225-196) = sqrt(29) = 5.39A
//   → 转矩输出严重受限
```

### 7.5 当前实现的局限性

```c
// 局限 1: 无电压闭环
//   Id_fw 完全基于前馈公式
//   Vbus 变化时 (电池放电), 弱磁效果不符合实际

// 局限 2: 非线性速度->Id 映射
//   当前使用简单的线性: Id_fw ∝ (ω-ω_base)
//   实际电压椭圆是双曲线: Id_fw ∝ 1/ω

// 局限 3: 无 Iq 降额
//   深度弱磁时 Iq 被电流圆约束
//   但不会主动降额

// 局限 4: 无退磁保护
//   没有 Id 下限检查和温度相关限制
```

### 7.6 改进建议

```c
// 1. 增加电压闭环修正:
float v_mag = sqrtf(vd* vd + vq* vq);
float v_max = bus_voltage / SQRT3 * 0.95f;
if (v_mag > v_max) {
    // 增大弱磁 Id
    id_ref -= (v_mag - v_max) * 0.01f;  // 比例修正
}

// 2. 更好的弱磁前馈公式:
// 使用双曲线而非线性:
if (speed_abs > base_speed) {
    id_ff = -psi_f / Ld * (1.0f - base_speed / speed_abs);
    id_ff = CLAMP(id_ff, -Id_fw_max, 0);
}

// 3. 主动 Iq 降额:
if (v_mag > v_max * 0.95f) {
    float derate = v_max / v_mag;
    iq_limit *= derate;  // 防止电压环 PI 饱和
}
```

---

## 8. 弱磁策略对比表

| 维度 | MCSDK | VESC | ODrive | 自研固件 |
|------|-------|------|--------|---------|
| **弱磁类型** | 电压闭环 | 前馈+电压修正 | 无 (电流限幅) | 前馈 (线性) |
| **Id 来源** | PI(ΔV) | 前馈计算 + 限幅 | 0 (仅 MTPA) | `f(ω)` 线性 |
| **MTPA** | 查表法 (LUT) | 解析公式 / 信号注入 | 解析公式 | 解析公式 |
| **MTPA+FW 叠加** | 切换 (MTPA→FW) | 叠加 | 无 | 叠加 |
| **电压检测** | Vd²+Vq² | Vd²+Vq² | 无 (过调制保护) | 无 |
| **Iq 降额** | 自动 (电压闭环) | 按比例降额 (v_max/v_mag) | 无 | 仅电流圆 |
| **退磁保护** | 有 (Id 限幅) | 无 | 无 | 无 (Id 限幅) |
| **参数敏感度** | 低 (闭环) | 中 (前馈需要参数) | 高 (MTPA 需 ΔL) | 高 (前馈需 ω_base) |
| **计算量** | ~2μs | ~3μs | ~1μs | ~1μs |
| **调参复杂度** | 高 (PI+前馈) | 中 | 低 | 低 |

---

## 9. 工程调参与标定指南

### 9.1 基速标定

基速 $\omega_{base}$ 是弱磁启动的关键阈值：

```c
// 理论基速:
float base_speed_theory = (Vbus / SQRT3 * 0.95f) /
    sqrtf(psi_f * psi_f + (Lq * Iq_rated) * (Lq * Iq_rated));

// 实验标定:
// 1. 电机空载加速, 监控 Vdq_mag
// 2. 当 Vdq_mag ≈ Vmax 时的速度 = ω_base
// 3. 在此速度点注入少量负 Id
// 4. 确认 Vdq_mag 下降

// 标定步骤:
printf("标定基速:\n");
for (speed = 1000; speed < 5000; speed += 100) {
    set_speed(speed);
    delay_ms(500);
    float v_mag = sqrt(vd* vd + vq* vq);
    if (v_mag > Vmax * 0.95) {
        printf("基速 ≈ %d RPM (Vmag=%.2f)\n", speed, v_mag);
        break;
    }
}
```

### 9.2 MTPA 验证 (如需使用)

MTPA 的正确性需要验证：

```
方法 1: 固定 Iq, 扫描 Id
  让电机在恒速下空载运行
  设定 Iq = 5A, 改变 Id (0, -1, -2, -3, -4, -5)
  测量各 Id 下的电流幅值 Is = sqrt(Id² + Iq²)
  MTPA 点 = Is 最小的 Id 值

方法 2: 转矩传感器直接测量
  使用扭矩传感器, 固定 Iq, 扫描 Id
  MTPA = 转矩最大的 Id 值

方法 3: 加速测试
  在拖动机 (测功机) 上恒速
  扫描 Id, 测量定子功率
  MTPA = 输入功率最小的 Id 值
```

### 9.3 弱磁 PI 调参 (如使用电压闭环)

```c
// 弱磁 PI 参数 (经验值):
// 电流环 BW = 1200 rad/s
// 弱磁环 BW = 电流环 BW / 10 = 120 rad/s

// Kp_fw 设计:
// ΔV 到 Id 的传递函数 ≈ Kp * K_v (K_v ≈ 1/(ω*Ld))
// 目标: 闭环带宽 120 rad/s
// Kp_fw = 120 * Ld / (omega_base * Vbus_rated)

// Ki_fw 设计:
// Ki_fw = Kp_fw * BW_fw / 5 (阻尼比 ≈ 1)

// 示例 (Ld=0.4mH, ω_base=2645, Vbus=24):
// Kp_fw = 120 * 0.0004 / (2645 * 24) ≈ 7.6e-7 (极小)
// Ki_fw = 7.6e-7 * 24 ≈ 1.8e-5

// 实际中通常直接调试 (经验法):
// Kp_fw = 0.001-0.01, Ki_fw = 0.01-0.1
// 从小的 Kp 开始, 增加直到电压在弱磁区被控制住
```

### 9.4 调试检查清单

```
步骤 1: 基础配置
  □ 确认 base_electrical_speed_rad_s 与电机匹配
  □ 确认 field_weakening_current_a < Id_demag
  □ 确认 max_phase_current_a 与硬件匹配

步骤 2: 基速以下测试
  □ 运行到 80% 基速, 确认 Id≈0 (MTPA 或 IQ_ONLY)
  □ Vdq_mag 在合理范围 (< 80% Vmax)

步骤 3: 弱磁区测试 (轻载)
  □ 运行到 120% 基速, 确认 Id_fw < 0
  □ Vdq_mag 被控制在 Vmax 附近
  □ 电流圆约束正常工作

步骤 4: 弱磁区测试 (加载)
  □ 在 120% 基速加载, 确认 Iq 被自动降额
  □ Id_fw 不超出 field_weakening_current_a
  □ 速度控制稳定, 无不正常振荡

步骤 5: 深度弱磁 (安全边界)
  □ 记录最高安全转速
  □ 确认在最高转速时 Id < 退磁电流
  □ 确认控温正常 (弱磁区铁损增加)
```

---

## 10. 独立可运行验证代码

```c
// fw_mtpa_validate.c — 弱磁与 MTPA 验证
// 编译: gcc -std=c99 -Wall -o fw_val fw_mtpa_validate.c -lm
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

#define RS       0.20f
#define LD       0.00040f
#define LQ       0.00050f
#define PSI_F    0.00158f
#define POLE_PAIRS 7
#define VBUS     24.0f
#define VMAX     (VBUS / 1.732f * 0.95f)  /* ~13.1V */
#define I_MAX    15.0f
#define BASE_SPEED 2645.0f  /* rad/s electrical */

/* ===== MTPA Id calculation ===== */
float mtpa_id(float iq, float delta_l, float psi_f)
{
    if (fabsf(delta_l) < 1e-8f) return 0.0f;
    float root = sqrtf(psi_f * psi_f + 8.0f * delta_l * delta_l * iq * iq);
    return (psi_f - root) / (4.0f * delta_l);
}

/* ===== Field weakening Id (linear ramp) ===== */
float fw_id_linear(float speed, float base_speed, float fw_current_max)
{
    if (speed <= base_speed) return 0.0f;
    float ratio = (speed - base_speed) / base_speed;
    return -fminf(ratio * fw_current_max, fw_current_max);
}

/* ===== Field weakening Id (hyperbolic, more accurate) ===== */
float fw_id_hyperbolic(float speed, float base_speed, float psi_f, float ld, float v_max)
{
    if (speed <= base_speed) return 0.0f;
    float id_ff = -(psi_f / ld) * (1.0f - base_speed / speed);
    return fmaxf(id_ff, -I_MAX);  /* clamp at -I_MAX */
}

/* ===== Current circle limit ===== */
float iq_limit_from_circle(float id, float i_max)
{
    if (i_max <= fabsf(id)) return 0.0f;
    return sqrtf(i_max * i_max - id * id);
}

/* ===== Torque calculation ===== */
float torque(float id, float iq, float psi_f, float ld, float lq, float pp)
{
    return 1.5f * pp * (psi_f * iq + (ld - lq) * id * iq);
}

int main(void)
{
    printf("=== 弱磁与 MTPA 控制验证 ===\n\n");

    float delta_l = LQ - LD;
    float fw_max = I_MAX * 0.8f;  /* 80% Imax for FW */

    printf("电机参数:\n");
    printf("  Ld=%.3f mH  Lq=%.3f mH  ΔL=%.3f mH  ξ=%.2f\n",
           LD*1000, LQ*1000, delta_l*1000, LQ/LD);
    printf("  ψf=%.4f Wb  Vmax=%.1fV  ω_base=%.0f rad/s\n\n",
           PSI_F, VMAX, BASE_SPEED);

    /* === Test 1: MTPA trajectory === */
    printf("--- 测试1: MTPA 轨迹 ---\n");
    printf("Iq(A)   | Id_mtpa(A) | Is(A)    | Te(Nm)    | Vs(Id=0)\n");
    printf("--------+------------+----------+-----------+---------\n");
    for (float iq = 0.0f; iq <= 15.0f; iq += 2.0f) {
        float id_m = mtpa_id(iq, delta_l, PSI_F);
        float is = sqrtf(id_m * id_m + iq * iq);
        float te_mtpa = torque(id_m, iq, PSI_F, LD, LQ, POLE_PAIRS);
        float te_id0 = torque(0.0f, iq, PSI_F, LD, LQ, POLE_PAIRS);
        printf("%6.1f   | %+10.3f | %8.3f | %9.4f | %+9.4f\n",
               iq, id_m, is, te_mtpa, te_id0);
    }

    /* === Test 2: FW at various speeds (Iq=5A fixed) === */
    printf("\n--- 测试2: 弱磁特性 (Iq=5A) ---\n");
    printf("ω(rad/s) | Id_fw_lin | Id_fw_hyp | Vmag_est  | Iq_limit\n");
    printf("---------+-----------+-----------+-----------+---------\n");
    for (float w = 1000; w <= 12000; w += 1000) {
        float id_lin = fw_id_linear(w, BASE_SPEED, fw_max);
        float id_hyp = fw_id_hyperbolic(w, BASE_SPEED, PSI_F, LD, VMAX);

        /* Estimate Vmag */
        float iq_test = 5.0f;
        float vd = -w * LQ * iq_test;
        float vq = w * (LD * id_hyp + PSI_F);
        float vmag = sqrtf(vd * vd + vq * vq);

        float iq_lim = iq_limit_from_circle(id_hyp, I_MAX);

        printf("%8.0f | %+9.3f | %+9.3f | %+9.1f | %8.2f\n",
               w, id_lin, id_hyp, vmag, iq_lim);
    }

    /* === Test 3: Full torque-speed curve === */
    printf("\n--- 测试3: 转矩-速度特性 (full MTPA+FW) ---\n");
    printf("ω(rad/s) | Id(A)     | Iq(A)     | Te(Nm)    | P(W)\n");
    printf("---------+-----------+-----------+-----------+------\n");
    for (float w = 1000; w <= 12000; w += 1000) {
        float id, iq, te, p;

        if (w <= BASE_SPEED) {
            /* MTPA region (Iq = I_MAX for max torque) */
            iq = I_MAX;
            id = mtpa_id(iq, delta_l, PSI_F);
        } else {
            /* FW region */
            id = fw_id_hyperbolic(w, BASE_SPEED, PSI_F, LD, VMAX);
            iq = iq_limit_from_circle(id, I_MAX);
        }

        te = torque(id, iq, PSI_F, LD, LQ, POLE_PAIRS);
        p = te * w / POLE_PAIRS;  /* Mechanical power */

        printf("%8.0f | %+9.3f | %+9.3f | %+9.4f | %6.1f\n",
               w, id, iq, te, p);
    }

    /* === Test 4: Stability analysis === */
    printf("\n--- 测试4: 深度弱磁角度分析 ---\n");
    printf("ω(rad/s) | Id(A)   | Iq(A)   | β(deg) | 状态\n");
    printf("---------+---------+---------+--------+-------\n");
    for (float w = 1000; w <= 15000; w += 2000) {
        float id, iq;
        if (w <= BASE_SPEED) {
            iq = I_MAX * 0.5f;
            id = mtpa_id(iq, delta_l, PSI_F);
        } else {
            id = fw_id_hyperbolic(w, BASE_SPEED, PSI_F, LD, VMAX);
            iq = iq_limit_from_circle(id, I_MAX) * 0.5f;
        }
        float beta = atan2f(-id, iq) * 180.0f / M_PI;
        const char *status;
        if (beta < 30.0f) status = "MTPA";
        else if (beta < 60.0f) status = "FW";
        else if (beta < 80.0f) status = "Deep FW";
        else status = "LIMIT!";
        printf("%8.0f | %+7.3f | %+7.3f | %6.1f | %s\n",
               w, id, iq, beta, status);
    }

    printf("\n=== 验证摘要 ===\n");
    printf("1. MTPA 显著提升 IPMSM 转矩密度 (尤其在重载)\n");
    printf("2. 双曲线弱磁公式比线性更符合物理规律\n");
    printf("3. 高速时 Iq 被电流圆自动限制\n");
    printf("4. 深度弱磁 (β>60°) 转矩效率下降\n");
    printf("5. β=90° 时 Iq=0, 转矩为零 — 物理极限\n");
    printf("6. 当前自研固件使用线性弱磁, 可升级为双曲线\n");

    return 0;
}
```

---

> **下一篇预告**：E09 — [待定]，计划覆盖死区补偿高级话题、PWM 调制与过调制、电流环带宽极限分析，或根据需要选择其他深度工程主题。
