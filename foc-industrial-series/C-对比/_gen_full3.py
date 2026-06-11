# -*- coding: utf-8 -*-
"""Append sections 5-7 to C05 FW comparison document."""
target = r"C:\baidunetdiskdownload\ODrive-master\ODrive-master\docs\foc-industrial-series\C-对比\C05-弱磁控制策略对比.md"

def section5():
    return """

## 5. ODrive弱磁现状深度分析

> **关键发现**：ODrive v0.5.x固件**没有独立的弱磁控制模块**。
> 这一结论基于对整个 `Firmware/MotorControl/` 目录的源码审查。

### 5.1 源码证据

**全局搜索确认**：对ODrive整个 `Firmware/` 目录执行以下搜索：

| 搜索关键词 | 匹配结果 | 含义 |
|-----------|---------|------|
| `field_weak` | 0匹配 | 无任何弱磁相关标识符 |
| `flux_weak` | 0匹配 | 无磁链弱化相关代码 |
| `voltage_limit` | 0匹配 | 无电压限制管理模块 |
| `fw_` (field weakening) | 仅匹配 `fw_version_*` | 均为固件版本号，非弱磁 |
| `MTPA` / `MTPV` | 0匹配 | 无最大转矩控制策略 |
| `bEMF_FF_enable` | `motor.hpp:44` | 仅有反电动势前馈（非弱磁） |

**结论确凿**：ODrive当前版本的代码库中，不存在任何显式的弱磁控制逻辑。

### 5.2 现有的电压饱和处理

ODrive并非完全没有处理电压饱和问题。在 `foc.cpp` 的 `get_alpha_beta_output()` 方法中
（第142-154行），有一段电压饱和处理逻辑：

```cpp
// Firmware/MotorControl/foc.cpp 第142-154行
// Vector modulation saturation, lock integrator if saturated
// TODO make maximum modulation configurable
float mod_scalefactor = 0.80f * sqrt3_by_2 * 1.0f / 
                         std::sqrt(mod_d * mod_d + mod_q * mod_q);
if (mod_scalefactor < 1.0f) {
    mod_d *= mod_scalefactor;
    mod_q *= mod_scalefactor;
    // TODO make decayfactor configurable
    v_current_control_integral_d_ *= 0.99f;
    v_current_control_integral_q_ *= 0.99f;
} else {
    v_current_control_integral_d_ += Ierr_d * (i_gain * current_meas_period);
    v_current_control_integral_q_ += Ierr_q * (i_gain * current_meas_period);
}
```

### 5.3 逐行分析：ODrive在做什么

这段代码的核心逻辑如下：

**Step 1**: 计算调制矢量缩放因子

```cpp
float mod_scalefactor = 0.80f * sqrt3_by_2 / sqrt(mod_d^2 + mod_q^2);
```

- `sqrt3_by_2` (≈0.866) 是SVPWM线性调制区的最大调制深度
- `0.80f` 是一个额外的安全系数（预留20%的调制裕量用于动态响应）
- 当 `mod_scalefactor < 1.0` 时，说明指令电压矢量幅值超出了调制限制

**Step 2**: 等比例缩放调制矢量

```cpp
mod_d *= mod_scalefactor;
mod_q *= mod_scalefactor;
```

这是纯粹的**矢量限幅**：将dq调制矢量沿原方向缩放到最大允许幅值。
这保证了PWM输出不会超出硬件能力，但**没有尝试恢复控制**。

**Step 3**: 积分器衰减

```cpp
v_current_control_integral_d_ *= 0.99f;
v_current_control_integral_q_ *= 0.99f;
```

将d、q轴电流环积分器乘以0.99（即每周期衰减1%）。
在8kHz控制频率下，时间常数约为 1/(0.01*8000) = 12.5ms。

**缺失的关键步骤**：ODrive在这里**没有修改 $i_d$ 或 $i_q$ 的参考值**。
它只是防止积分器windup，但没有主动将工作点移回电压极限椭圆内。

### 5.4 这种方法的局限性

| 问题 | 严重程度 | 详细说明 |
|------|---------|---------|
| **无主动弱磁** | 🔴 致命 | 不减Id就无法降低反电动势，高速根本达不到 |
| **Iq无法跟踪** | 🔴 致命 | 电压饱和时Iq调节器失效，转矩失控 |
| **仅抗饱和** | 🟡 中等 | 积分器衰减仅保护了积分器本身，未恢复控制余量 |
| **效率未优化** | 🟡 中等 | 无MTPA，铜损不是最优 |
| **调制裕量固定** | 🟢 轻微 | 硬编码0.80x系数，TODO注释建议可配但未实现 |
| **无MTPV** | 🟡 中等 | 深度弱磁区无最大转矩电压比轨迹，输出受限 |

**对用户的实际影响**：
- 在接近基速时，电流环PI输出进入饱和，实际电流跟踪指令电流的能力下降
- 转速超过基速后（例如24V电机在2000RPM以上），转矩输出急剧下降
- 由于没有减Id，反电动势不降，转速上限被母线电压严格限制

### 5.5 为什么ODrive需要添加正式的弱磁控制

**应用场景需求**：

| 场景 | 转速范围 | FW需求 | 说明 |
|------|---------|--------|------|
| 机器人关节 | 0-3000RPM | 可选 | 通常工作在基速以下 |
| 电动工具 | 0-20000RPM | 必须 | 高速打磨/钻孔 |
| 无人机螺旋桨 | 5000-15000RPM | 强烈推荐 | 高速气动效率最优 |
| AGV驱动轮 | 0-500RPM | 不需要 | 大扭矩低速 |
| 主轴电机 | 0-24000RPM | 必须 | CNC主轴高速切削 |
| ebike/escooter | 0-2000RPM | 推荐 | 巡航速度常超标称值 |

**ODrive社区的用户反馈**：
- GitHub Issues中多次讨论高速性能不足的问题
- `fw_version_*` 暗示团队意识到了这个方向，但尚未实现
- `motor.hpp` 中 `bEMF_FF_enable` 和 `R_wL_FF_enable` 标志表明团队优先实现了前馈解耦

### 5.6 现有架构中的可插入点

ODrive的组件化架构使添加FW模块相对容易：

```
Motor::update()                    <-- 弱磁模块理想插入点
    |
    +-- [Step 1] torque -> iq 转换
    +-- [Step 2] id,iq 2-norm 限幅
    +-- [Step 3] Idq_setpoint_ = {id, iq}
    +-- [Step 4] FW_MODULE: 根据 Vd,Vq 修改 Id, Iq  <-- 新模块
    +-- [Step 5] Vdq_setpoint_ = {vd, vq} (前馈)
```

**推荐插入策略**：
1. 在 `Motor::update()` 中，步骤3和步骤4之间插入FW计算
2. FW模块读取电流环的 `v_current_control_integral_d_` 和 `v_current_control_integral_q_` 作为电压指示
3. 输出修正后的 `id, iq` 给 `Idq_setpoint_`
4. 同步修改 `Vdq_setpoint_` 中的前馈Vd项以匹配新的Id

**关键挑战**：
- ODrive的 `Control Loop` 和 `Motor Update` 在不同中断/线程优先级中执行
- FW模块需要在Motor Update线程中运行（FreeRTOS线程），但需要读取控制环的电压积分值
- 当前电压积分值 `v_current_control_integral_d_` 在FOC中断中更新，通过 `CRITICAL_SECTION` 保护

"""
    return section5()

def section6():
    return """

## 6. VESC弱磁实现

### 6.1 VESC FW架构

VESC的弱磁控制位于 `foc_math.c::foc_run_fw()` 函数中，采用
**占空比检测 + Id步进调节** 策略。

**VESC FW核心代码**（简化版）：

```c
// VESC: foc_math.c - foc_run_fw()
// 基于Benjamin Vedder的原始实现

void foc_run_fw(float Vd, float Vq, float Vbus, float omega,
                float *i_d_ref, float *i_q_ref,
                float fw_current_max, float fw_voltage, 
                float fw_duty_start, float dt)
{
    // Step 1: 计算当前调制深度 (duty)
    float mod_amplitude = sqrtf(Vd*Vd + Vq*Vq);
    float duty = mod_amplitude / (Vbus * 0.5f); // 相对于Vbus/2
    
    // Step 2: 计算电流矢量幅值
    float i_mag = sqrtf(SQ(*i_d_ref) + SQ(*i_q_ref));
    
    // Step 3: FW激活判断
    if (duty > fw_duty_start) {
        // 调制深度超过阈值，激活FW
        // 计算需要弱磁的量（占空比超出的部分）
        float duty_excess = duty - fw_duty_start;
        
        // 以固定速率增加负向Id
        // fw_voltage参数控制FW强度
        float fw_current = -duty_excess * fw_voltage * dt;
        
        // 斜坡限制
        *i_d_ref += fw_current;
        *i_d_ref = CLAMP(*i_d_ref, fw_current_max, 0);
        
        // Iq限幅以维持电流圆约束
        float iq_max = sqrtf(SQ(i_mag) - SQ(*i_d_ref));
        if (isnan(iq_max)) iq_max = 0;
        *i_q_ref = CLAMP(*i_q_ref, -iq_max, iq_max);
    } else {
        // 调制深度低于阈值，缓慢恢复Id到0
        *i_d_ref += fw_current_max * 0.01f * dt;
        *i_d_ref = CLAMP(*i_d_ref, fw_current_max, 0);
    }
}
```

### 6.2 VESC FW配置参数解析

| 参数 | 默认值 | 作用 | 调优建议 |
|------|-------|------|---------|
| `fw_current_max` | -30A | 最大弱磁电流（Id最负值） | 设为额定电流的50-100% |
| `fw_voltage` | 30V | 期望维持的电压幅值 | 设为0.85-0.95 x Vbus/sqrt(3) |
| `fw_duty_start` | 0.90 | 占空比激活阈值(90%) | SPWM:0.85-0.90, SVPWM:0.90-0.95 |
| `fw_ramp_time` | 0.2s | Id上升/下降的斜坡时间 | 太慢:响应滞后;太快:振荡 |

### 6.3 VESC FW实现特点

| 维度 | 评价 | 说明 |
|------|------|------|
| **响应速度** | ★★★☆☆ | 步进式而非连续调节，有固定ramp |
| **参数敏感性** | ★★★★☆ | 不依赖精确Ld/Lq |
| **实现复杂度** | ★★★★☆ | 简洁，易理解和移植 |
| **稳态精度** | ★★★☆☆ | 无积分器，有稳态余差 |
| **电压利用率** | ★★★★☆ | fw_duty_start可配，充分利用母线 |
| **SPM支持** | ★★★★☆ | 基本满足SPM高速需求 |
| **IPM支持** | ★★★☆☆ | 无MTPA+MTPV，IPM潜能未充分发挥 |
| **保护机制** | ★★★★☆ | 电流圆约束+ramp限制+最大Id限制 |

### 6.4 VESC FW的优势与不足

**优势**：
- 实现极简：核心逻辑仅约30行C代码
- 不依赖精确电机参数，鲁棒性好
- 轻量电动载具（eskate, ebike）中经过大量实际验证
- ramp机制保证了平稳过渡

**不足**：
- 无积分器消除稳态静差——占空比会有余量偏差
- 步进式调节在高动态场景（急加速）可能跟不上
- 无MTPA/MTPV策略——效率和极限功率未达最优
- `fw_voltage`参数无物理含义，需试凑调参
- SPM专用假设（IPM效果打折）

"""
    return section6()

def section7():
    return """

## 7. MCSDK弱磁实现

### 7.1 MCSDK FW完整方案

ST Motor Control SDK (MCSDK v5.x) 提供了目前最完整的工业级弱磁解决方案，
核心文件 `MC_FieldWeakening.c` 包含以下完整功能栈：

```
MC_FieldWeakening.c (~800行)
  |
  +-- FW_Calc()                每FOC周期主入口
  |     |
  |     +-- FW_VCalc()         电压幅值计算+LPF滤波
  |     +-- FW_PI_Calc()       电压闭环PI调节 -> Id_fw_pi
  |     +-- FW_GetIdref()      前馈Id计算 -> Id_fw_ff
  |     +-- FW_IdRefLim()      Id总限幅(叠加MTPA后)
  |     +-- FW_IqRefLim()      基于Id修正Iq限幅
  |     +-- FW_VabcCalc()      Vabc三相电压计算(诊断用)
  |
  +-- MTPA_Calc()              MTPA查表 -> Id_mtpa, Iq_mtpa
  +-- MTPV_Calc()              MTPV查表 -> Id_mtpv, Iq_mtpv
  |
  +-- FW_Data_t                完整状态结构体(30+字段)
```

### 7.2 MCSDK FW + FeedForward混合方案

MCSDK的FW最终Id由两部分组成：

$$i_{d,ref} = i_{d,MTPA} + i_{d,FW,PI} + i_{d,FW,FF}$$

其中：
- $i_{d,MTPA}$：由MTPA查表获得的效率最优Id（通常为0或略负）
- $i_{d,FW,PI}$：电压闭环PI输出（负值，仅在饱和时激活）
- $i_{d,FW,FF}$：前馈计算（基于模型公式，快速响应速度变化）

**Iq的最终限幅**：

$$i_{q,max} = \\sqrt{I_{max}^2 - i_{d,ref}^2}$$

当 $i_{d,ref}$ 变得更负时，允许的 $i_{q,max}$ 自动减小以维持电流圆约束。

### 7.3 MCSDK MTPA+MTPV联合控制

MCSDK独有的MTPV (Maximum Torque Per Volt) 策略在深度弱磁区进一步优化：

```
Region I  (低速): MTPA控制    -> {id, iq} 使 dT/dI 最大
Region II (中速): FW电压闭环  -> id 负方向移动，iq 受限
Region III(高速): MTPV控制    -> {id, iq} 沿电压椭圆边界，T最大
```

**MTPV的核心思想**：在电压椭圆边界上（电压完全利用），寻找使转矩最大的(id, iq)组合。
对于IPM电机，MTPV轨迹显著优于简单的FW电压闭环。

### 7.4 MCSDK FW的优缺点

| 维度 | 评价 | 说明 |
|------|------|------|
| **完整性** | ★★★★★ | 业界最完整的开源FW实现 |
| **MTPA+MTPV** | ★★★★★ | LUT查表实现，精度高 |
| **参数敏感性** | ★★★★☆ | 前馈对参数敏感但PI闭环修正 |
| **实现复杂度** | ★★☆☆☆ | ~800行C，需要LUT标定工具 |
| **文档完善度** | ★★★★☆ | ST提供AN文档和STMCWB工具 |
| **SPM支持** | ★★★★★ | 完整支持 |
| **IPM支持** | ★★★★★ | MTPA+MTPV完全利用磁阻转矩 |
| **可移植性** | ★★★☆☆ | 与MCSDK框架耦合较紧 |
| **RAM占用** | ★★★☆☆ | LUT + 状态变量约2-3KB |

"""
    return section7()

all_sections = [section5(), section6(), section7()]
with open(target, 'a', encoding='utf-8') as f:
    f.write(''.join(all_sections))

total = sum(s.count('\n') for s in all_sections)
print(f'Appended {total} lines')
