# -*- coding: utf-8 -*-
"""Append sections 2-4 to C05 FW comparison document."""
target = r"C:\baidunetdiskdownload\ODrive-master\ODrive-master\docs\foc-industrial-series\C-对比\C05-弱磁控制策略对比.md"

def section2():
    return """

## 2. 前馈法：公式直接计算

### 2.1 原理

前馈法(Feedforward FW)直接基于电机稳态模型计算弱磁所需的 $i_d$ 电流，无需反馈调节。
在忽略电阻压降的稳态条件下，电压极限椭圆方程可直接求解 $i_d$：

$$i_d = -\\frac{\\psi_m}{L_d} + \\frac{1}{L_d} \\sqrt{\\left(\\frac{V_{max}}{\\omega_e}\\right)^2 - (L_q i_q)^2}$$

**推导过程**：

从稳态电压方程出发（忽略 $R_s$ 和微分项）：

$$V_d = -\\omega_e L_q i_q$$
$$V_q = \\omega_e (L_d i_d + \\psi_m)$$

电压幅值约束：

$$V_d^2 + V_q^2 \\leq V_{max}^2$$

代入并整理：

$$\\omega_e^2 (L_q i_q)^2 + \\omega_e^2 (L_d i_d + \\psi_m)^2 \\leq V_{max}^2$$

解出 $i_d$：

$$L_d i_d + \\psi_m = \\pm \\sqrt{\\left(\\frac{V_{max}}{\\omega_e}\\right)^2 - (L_q i_q)^2}$$

取负根（弱磁方向，$i_d$ 更负）：

$$i_d = -\\frac{\\psi_m}{L_d} - \\frac{1}{L_d} \\sqrt{\\left(\\frac{V_{max}}{\\omega_e}\\right)^2 - (L_q i_q)^2}$$

**SPM简化**：对于SPM电机（$L_d = L_q = L_s$），公式简化为：

$$i_d = -\\frac{\\psi_m}{L_s} - \\frac{1}{L_s} \\sqrt{\\left(\\frac{V_{max}}{\\omega_e}\\right)^2 - (L_s i_q)^2}$$

### 2.2 对参数精度的依赖

前馈法对电机参数极为敏感：

| 参数 | 误差影响 | 典型容差 |
|------|---------|---------|
| $\\psi_m$ (磁链) | 10%误差 -> id偏差可达20-30% | 需热补偿(系数~-0.1%/°C) |
| $L_d$ (d轴电感) | 10%误差 -> 基速偏移/~双向影响 | 需考虑磁饱和 |
| $L_q$ (q轴电感) | 5%误差 -> id在高速段偏差显著 | IPM饱和效应强 |
| $V_{max}$ (母线电压) | 可直接测量，精度高 | ±2% |
| $\\omega_e$ (电角速) | 可直接测量，精度高 | ±0.1% |

**在线参数辨识**的需求：由于 $\\psi_m$ 随温度变化（钕铁硼磁体温度系数约 -0.1%/°C），
以及 $L_d, L_q$ 随电流饱和变化，纯前馈法在实际应用中难以做到精确。

### 2.3 SimpleFOC中的前馈弱磁实现

SimpleFOC库提供了基于前馈公式的弱磁实现。核心代码位于 `BLDCMotor.cpp` 的
`FWvoltage()` 方法中（SimpleFOC v2.3+版本）。

**SimpleFOC的前馈弱磁伪代码**：

```cpp
// SimpleFOC: BLDCMotor.cpp - FWvoltage() 前馈弱磁
float BLDCMotor::FWvoltage(float Uq, float Ud) {
    // 计算当前电压幅值
    float Ua = sqrt(Ud*Ud + Uq*Uq);
    
    // 如果电压未饱和，不需要弱磁
    if (Ua < voltage_limit) {
        return 0; // 不需要弱磁电流
    }
    
    // 电压已饱和，计算所需弱磁电流
    // 基于简化公式: id_fw = (psi_m/Ld) * (1 - Vmax/(omega_e*psi_m))
    float omega_e = abs(electrical_angle_vel);
    if (omega_e < 1.0f) omega_e = 1.0f;
    
    // 前馈计算
    float id_fw = -(psi_m / Ld) * (1.0f - voltage_limit / (omega_e * psi_m));
    
    // 限制id_fw范围
    id_fw = constrain(id_fw, -current_limit, 0);
    
    return id_fw;
}
```

**SimpleFOC FW的局限性**：
- 仅考虑SPM ($L_d = L_q$) 情况，未处理IPM的凸极性
- 未与MTPA结合（SimpleFOC当前版本MTPA也较基础）
- 开关控制：要么正常模式要么FW模式，缺少平滑过渡
- 无抗积分饱和机制

### 2.4 前馈法的优缺点总结

| 维度 | 评价 | 说明 |
|------|------|------|
| **响应速度** | ★★★★★ | 无反馈延迟，瞬时响应 |
| **参数敏感性** | ★☆☆☆☆ | 极依赖 $\\psi_m, L_d, L_q$ 精度 |
| **实现复杂度** | ★★★★★ | 几行公式即可实现 |
| **稳态精度** | ★★☆☆☆ | 参数漂移导致持续偏差 |
| **鲁棒性** | ★☆☆☆☆ | 温度/饱和变化直接影响准确性 |
| **适用电机类型** | SPM可用，IPM精度差 | IPM电感非线性强 |
| **MTPA兼容性** | 需要额外叠加 | MTPA控制 $i_d$ 与FW $i_d$ 需协调 |
| **安全性** | ★★★☆☆ | 过弱磁($i_d$过负)可导致去磁风险 |

> **结论**：前馈法适合作为混合方案中的快速通道，但不应作为唯一的弱磁策略。
> 在需要精确转矩控制的应用（机器人、伺服）中，必须配合闭环修正。

"""
    return section2()

def section3():
    return """

## 3. 电压闭环法

### 3.1 原理概述

电压闭环弱磁控制(Voltage-Closed-Loop FW)是目前工业界最主流的方法，
核心思想是：**检测dq坐标系电压矢量幅值与母线电压极限之间的裕量，
通过PI调节器闭环修正 $i_d$ 参考值**。

电压闭环法的系统框图：

```
  omega_e --------> [前馈id计算] ----> id_ff -------
                         |                          |
  +-------+      +-------v--------+        +--------v--------+
  | Vd,Vq |----->| 电压幅值检测   |------->| 电压裕量PI调节  |---> id_fb
  +-------+      | |V| = sqrt(Vd2+Vq2)|   |   (负向输出)    |
                 +-----------------+        +-----------------+
                                                    |
                         +--------------------------+
                         |
                         v
  Iq_ref ---------> [MTPA/Iq限幅] ----> Idq_final
```

### 3.2 电压裕量定义

电压裕量 $V_{margin}$ 定义为最大可用电压与当前指令电压幅值之差：

$$V_{margin} = V_{max} - \\sqrt{V_d^2 + V_q^2}$$

其中：
- $V_{max} = k_{mod} \\cdot V_{bus} / \\sqrt{3}$（$k_{mod}$ 为调制系数，SVPWM取1.0，SPWM取0.866）
- $V_d, V_q$ 为电流调节器输出的d、q轴电压指令

当 $V_{margin} > 0$：有电压裕量，不需要弱磁（PI输出应回零）
当 $V_{margin} < 0$：电压饱和，需要增强弱磁（PI输出负向Id增量）

### 3.3 PI调节器设计

FW PI控制器的目标：将 $V_{margin}$ 调节到零（或小的正裕量）

**PI传递函数**：

$$i_{d,fw} = K_p \\cdot V_{margin} + K_i \\int V_{margin} \\, dt$$

**限制条件**：
- PI输出仅允许负向（$i_d$ 只能更负，不能为正）
- 上限clamp到0（MTPA输出的 $i_d$ 已是最大效率点，FW只能在此基础上减量）
- 下限clamp到 $-I_{max}$（防止过度弱磁导致去磁或反转失控）

### 3.4 MCSDK中的电压闭环弱磁总览

ST MCSDK的弱磁控制是最成熟的工业级实现之一，核心文件 `MC_FieldWeakening.c`
实现了：电压闭环PI + 前馈 + MTPA查表 + MTPV的完整方案。

**MCSDK FW架构**：

```
MC_FieldWeakening.c
  |
  +-- FW_Calc()              主入口：每FOC周期调用
  |     |
  |     +-- FW_GetAvVAmpl()  计算当前电压幅值（滤波后）
  |     +-- FW_PI_Calc()     电压闭环PI调节 -> Id_fw_pi
  |     +-- FW_GetIdref()    前馈id计算 -> Id_fw_ff
  |     +-- FW_IdRefLim()    Id_fw总限幅
  |     +-- FW_IqRefLim()    根据Id修正Iq限幅（电流圆约束）
  |
  +-- FW_Data_t              状态结构体
        +-- hFWVoltage        当前电压幅值（LPF后）
        +-- hAvVPercentage    电压利用率百分比
        +-- hIdfw             FW PI输出
        +-- hIdref            最终Id参考
        +-- hIqfw_max         限制后的最大Iq
```

**MCSDK FW PI的关键参数**：

| 参数 | 含义 | 典型值 (F4) |
|------|------|------------|
| `FW_KP_GAIN` | FW电压环比例增益 | 100-500 (Q15) |
| `FW_KI_GAIN` | FW电压环积分增益 | 5-20 (Q15) |
| `FW_VTHRESHOLD` | 电压激活阈值(%母线) | 90-95% |
| `FW_VOLTAGE_RATE` | 电压利用率变化率限制 | 1-5%/ms |
| `FW_IDREF_RATE` | Id参考变化率限制 | 1-10 A/ms |

### 3.5 FW_PI_Calc 伪代码逐行解读

基于MCSDK v5.x `MC_FieldWeakening.c` 的完整FW PI流程：

```c
// MCSDK: MC_FieldWeakening.c - FW_PI_Calc()
// 电压闭环PI弱磁调节器

void FW_PI_Calc(FW_Data_t *pFW, float Vbus, float Vd, float Vq)
{
    // Step 1: 计算电压幅值（经过低通滤波）
    float V_amplitude = sqrtf(Vd*Vd + Vq*Vq);
    pFW->hFWVoltage += FW_VOLTAGE_FILTER_COEFF * 
                       (V_amplitude - pFW->hFWVoltage);
    
    // Step 2: 计算电压利用率 (%)
    float Vmax = Vbus * ONE_BY_SQRT3; // SVPWM最大线性电压
    pFW->hAvVPercentage = (pFW->hFWVoltage / Vmax) * 100.0f;
    
    // Step 3: 判断是否需要激活FW
    if (pFW->hAvVPercentage < FW_VTHRESHOLD) {
        // 电压裕量充足，积分递减（不直接清零，防止抖动）
        pFW->hFWIntegral += FW_KI_GAIN * FW_INTEGRAL_DECAY;
        pFW->hFWIntegral = CLAMP(pFW->hFWIntegral, 0, FW_INTEGRAL_MAX);
        pFW->hIdfw = 0; // FW不激活时输出0
        return;
    }
    
    // Step 4: 计算电压误差（期望电压利用率-实际）
    float V_error = FW_VTHRESHOLD - pFW->hAvVPercentage;
    // V_error > 0 => 裕量不足，需要弱磁 (id更负)
    // V_error < 0 => 裕量充足，退出弱磁
    
    // Step 5: PI计算
    // P项
    float P_term = FW_KP_GAIN * V_error;
    // I项（单向积分：仅当V_error>0即裕量不足时积分）
    // 注意：I项输出为负值（弱磁方向），这里max函数确保不积分正向
    if (V_error > 0) {
        pFW->hFWIntegral += FW_KI_GAIN * V_error;
        pFW->hFWIntegral = MAX(pFW->hFWIntegral, 0); // 积分≥0
    }
    float I_term = pFW->hFWIntegral;
    
    // Step 6: 输出Id_fw（负值 = 弱磁方向）
    // PI输出越大 -> id越负 -> 弱磁越深
    pFW->hIdfw = -(P_term + I_term);
    
    // Step 7: 限幅（叠加MTPA Id后不能超过总电流限）
    float Id_min = -pFW->hMaxCurrent;
    float Id_max = pFW->hIdMTPA; // 不能超过MTPA的Id（MTPA已经是最正Id）
    pFW->hIdfw = CLAMP(pFW->hIdfw, Id_min, 0); // FW输出≤0
}
```

### 3.6 电压闭环法的优缺点

| 维度 | 评价 | 说明 |
|------|------|------|
| **响应速度** | ★★★★☆ | PI带宽可调，通常5-10ms建立 |
| **参数敏感性** | ★★★★☆ | 不直接依赖 $\\psi_m, L_d$，鲁棒性好 |
| **实现复杂度** | ★★★☆☆ | 需要PI调参和抗积分饱和逻辑 |
| **稳态精度** | ★★★★★ | 闭环调节，稳态零静差 |
| **鲁棒性** | ★★★★★ | 对参数变化不敏感，自适应调节 |
| **适用电机类型** | 全部PMSM | 不依赖电机类型假设 |
| **MTPA兼容性** | ★★★★☆ | 叠加在MTPA Id之上，协调清晰 |
| **安全性** | ★★★★☆ | 限幅机制完善，过渡平滑 |

"""
    return section3()

def section4():
    return """

## 4. 查表法 (LUT)

### 4.1 原理

查表法(Look-Up Table, LUT)通过实验标定将弱磁电流轨迹预存为表格，
运行时根据转速和转矩指令直接查表获得 $i_d, i_q$ 参考值。

**标定流程**：

```
   实验电机 + 测功机
        |
   [转速扫描: 0 -> omega_max]
        |
   每个转速点:
   [电流扫描: 0 -> Imax]
        |
   [测量: 转矩, 电压利用率, 效率]
        |
   [寻优: 最大转矩/效率工作点]
        |
   [建立LUT: (omega, T_ref) -> (id, iq)]
```

### 4.2 二维LUT结构

典型的弱磁LUT是一个二维表格：

```
   LUT[转速索引][转矩索引] = {id_ref, iq_ref}

   转速轴:  n_bins = 32 (线性或对数间隔)
   转矩轴:  T_bins = 32 (0 to Tmax)
   
   总表大小: 32 x 32 x 2 x 4bytes = 8KB
```

**LUT生成算法**（离线）：

```python
# 伪代码: 生成弱磁LUT
def generate_fw_lut(motor_params, v_bus, n_speeds=32, n_torques=32):
    """
    motor_params: {Rs, Ld, Lq, psi_m, pole_pairs, I_max}
    """
    lut = np.zeros((n_speeds, n_torques, 2))  # [id, iq]
    
    omega_max = v_bus / (np.sqrt(3) * motor_params.psi_m) * 3  # 3x基速
    speeds = np.linspace(0, omega_max, n_speeds)
    
    for i, omega in enumerate(speeds):
        # 电压椭圆在当前转速的id,iq可行域
        feasible_points = find_feasible_points(motor_params, v_bus, omega)
        
        for j, T_req in enumerate(np.linspace(0, max_torque(feasible_points), n_torques)):
            # 在可行域内寻找满足T_req的最优(id,iq)
            id_opt, iq_opt = optimize_operating_point(
                feasible_points, T_req, motor_params
            )
            lut[i, j] = [id_opt, iq_opt]
    
    return lut
```

### 4.3 VESC中的LUT弱磁思路

VESC的弱磁实现（`foc_math.c::foc_run_fw()`）虽然不是纯LUT方案，
但其思想接近：将FW激活阈值（`fw_duty_start`）、最大弱磁电流（`fw_current_max`）、
参考电压（`fw_voltage`）作为可配置参数，通过在线调节实现类似LUT的效果。
实际上，VESC的FW配置本质上是一个简化的"自适应单行LUT"。

**VESC FW关键配置项**（详见第6节）：

| 参数 | 默认值 | 含义 |
|------|-------|------|
| `fw_current_max` | -30A | 最大弱磁电流（最负Id） |
| `fw_voltage` | 30V | 期望维持的电压幅值 |
| `fw_duty_start` | 0.90 | 占空比阈值（90%母线） |
| `fw_ramp_time` | 0.2s | Id上升/下降斜坡时间 |

### 4.4 查表法的优缺点

| 维度 | 评价 | 说明 |
|------|------|------|
| **响应速度** | ★★★★★ | 查表即出，零延迟 |
| **参数敏感性** | ★★★★★ | 实验标定，不依赖解析参数 |
| **实现复杂度** | ★★☆☆☆ | 标定工作量大，需测功机 |
| **稳态精度** | ★★★★★ | 标定即精度 |
| **鲁棒性** | ★★★☆☆ | 温度/Vbus变化后LUT需更新 |
| **内存占用** | ★★★☆☆ | 典型8-16KB (32x32x2)，F4可接受 |
| **适用电机类型** | 全部PMSM | 逐台标定，无法通用 |
| **MTPA兼容性** | ★★★★★ | 天然同时标定，最优工作点 |
| **可维护性** | ★☆☆☆☆ | 换电机需重新标定，量产一致性要求高 |

> **结论**：LUT法适合量产产品（标定一次，批量使用），
> 但不适合开源/DIY项目（电机多样性太高）。
> 工业伺服通常结合LUT（MTPA/MTPV基础轨迹）+ 电压闭环（在线修正）。

"""
    return section4()

all_sections = [section2(), section3(), section4()]
with open(target, 'a', encoding='utf-8') as f:
    f.write(''.join(all_sections))

total = sum(s.count('\n') for s in all_sections)
print(f'Appended {total} lines')
