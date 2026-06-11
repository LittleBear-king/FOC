# ST MCSDK 弱磁控制深度精读

> **文档目标**：从PMSM电压极限椭圆的物理推导出发，深入剖析ST MCSDK电压闭环弱磁控制的完整实现，对比VESC开源弱磁方案，分析稳定性与参数敏感性，并给出RoboFOC的弱磁模块工程设计方案。
> **参考固件**：ST MCSDK v5.x (MotorControl SDK), VESC bldc-master (Benjamin Vedder)
> **目标MCU**：STM32F405 / STM32G431 / STM32G474
> **控制频率**：16kHz (PWM), 16kHz (FOC), 与电流环同频
> **核心参考文件**：`MC_FieldWeakening.c`, VESC `foc_math.c::foc_run_fw()`, `05-MTPA与弱磁控制.md`

---

## 目录

- [1. 弱磁控制的物理原理和数学推导](#1-弱磁控制的物理原理和数学推导)
  - [1.1 PMSM在dq坐标系下的电压方程](#11-pmsm在dq坐标系下的电压方程)
  - [1.2 稳态电压方程简化](#12-稳态电压方程简化)
  - [1.3 电压极限椭圆的推导](#13-电压极限椭圆的推导)
  - [1.4 电流极限圆](#14-电流极限圆)
  - [1.5 工作区划分](#15-工作区划分)
  - [1.6 基速公式推导](#16-基速公式推导)
  - [1.7 各区id、iq理论轨迹推导](#17-各区idiq理论轨迹推导)
  - [1.8 功率-速度特性曲线](#18-功率-速度特性曲线)
- [2. MCSDK的弱磁实现](#2-mcsdk的弱磁实现)
  - [2.1 电压闭环弱磁架构总览](#21-电压闭环弱磁架构总览)
  - [2.2 电压裕量计算](#22-电压裕量计算)
  - [2.3 FW PI控制器详解](#23-fw-pi控制器详解)
  - [2.4 前馈弱磁计算](#24-前馈弱磁计算)
  - [2.5 Id_fw的限幅与抗积分饱和](#25-id_fw的限幅与抗积分饱和)
  - [2.6 Iq dereate当前限制](#26-iq-derate当前限制)
  - [2.7 FW状态机](#27-fw状态机)
  - [2.8 完整FW_PI_Calc伪代码逐行解读](#28-完整fw_pi_calc伪代码逐行解读)
- [3. VESC的弱磁实现对比](#3-vesc的弱磁实现对比)
  - [3.1 VESC FW架构](#31-vesc-fw架构)
  - [3.2 foc_run_fw() 逐行解读](#32-foc_run_fw-逐行解读)
  - [3.3 VESC FW配置参数解析](#33-vesc-fw配置参数解析)
  - [3.4 MCSDK vs VESC 核心差异表](#34-mcsdk-vs-vesc-核心差异表)
  - [3.5 VESC FW的优势](#35-vesc-fw的优势)
  - [3.6 MCSDK FW的优势](#36-mcsdk-fw的优势)
- [4. MTPA+弱磁的联合控制策略](#4-mtpa弱磁的联合控制策略)
  - [4.1 MTPA基础回顾](#41-mtpa基础回顾)
  - [4.2 MCSDK的MTPA查表法](#42-mcsdk的mtpa查表法)
  - [4.3 VESC的MTPA解析公式法](#43-vesc的mtpa解析公式法)
  - [4.4 LUT vs 公式法对比](#44-lut-vs-公式法对比)
  - [4.5 MTPA→FW平滑过渡策略](#45-mtpafw平滑过渡策略)
  - [4.6 Id/Iq参考值的最终生成流程](#46-idiq参考值的最终生成流程)
- [5. 弱磁控制的稳定性分析](#5-弱磁控制的稳定性分析)
  - [5.1 电压饱和问题](#51-电压饱和问题)
  - [5.2 电流调节器在FW区的去饱和](#52-电流调节器在fw区的去饱和)
  - [5.3 FW不稳定性机理](#53-fw不稳定性机理)
  - [5.4 缓解策略汇总](#54-缓解策略汇总)
- [6. RoboFOC的弱磁方案设计](#6-robofoc的弱磁方案设计)
  - [6.1 设计需求分析](#61-设计需求分析)
  - [6.2 推荐架构](#62-推荐架构)
  - [6.3 MTPA实现选择](#63-mtpa实现选择)
  - [6.4 FW参数工程设计](#64-fw参数工程设计)
  - [6.5 启动与FW接合序列](#65-启动与fw接合序列)
  - [6.6 测试与验证计划](#66-测试与验证计划)
  - [6.7 FW模块代码骨架](#67-fw模块代码骨架)

---

## 1. 弱磁控制的物理原理和数学推导

### 1.1 PMSM在dq坐标系下的电压方程

在转子同步旋转dq坐标系中，PMSM的定子电压方程（电动机惯例）为：

```
Vd = Rs·id + Ld·(did/dt) - ωe·Lq·iq      ... (1.1a)
Vq = Rs·iq + Lq·(diq/dt) + ωe·(Ld·id + ψf)  ... (1.1b)
```

其中各物理量定义如下：

| 符号 | 含义 | 单位 |
|------|------|------|
| Vd, Vq | d、q轴定子电压 | V |
| id, iq | d、q轴定子电流 | A |
| Rs | 定子相电阻 | Ω |
| Ld, Lq | d、q轴电感 | H |
| ωe | 电角速度 = p·ωm | rad/s |
| ψf | 永磁体磁链 (峰值) | Wb |
| p | 极对数 | — |

**方程物理含义逐项解析**：

```
Vd = Rs·id           +  Ld·(did/dt)       -  ωe·Lq·iq
      ↑                   ↑                    ↑
    电阻压降           电感瞬态压降         旋转反电动势
                                              (q轴电流耦合到d轴)

Vq = Rs·iq           +  Lq·(diq/dt)       +  ωe·(Ld·id + ψf)
      ↑                   ↑                    ↑
    电阻压降           电感瞬态压降         旋转反电动势
                                              (d轴磁链耦合 + 永磁体)
```

> **关键理解**：在高速运行时，旋转反电动势项 `ωe·Lq·iq` 和 `ωe·(Ld·id+ψf)` 占据主导地位，
> 电阻压降和瞬态电感压降变得可以忽略。这是理解弱磁控制中电压极限椭圆的物理基础。

### 1.2 稳态电压方程简化

在稳态条件下（`did/dt = 0`, `diq/dt = 0`），忽略电阻压降项后的简化方程：

```
Vd ≈ -ωe·Lq·iq                           ... (1.2a)
Vq ≈ +ωe·(Ld·id + ψf)                    ... (1.2b)
```

合成电压矢量幅值：

```
|Vs|² = Vd² + Vq²
      = (ωe·Lq·iq)² + ωe²·(Ld·id + ψf)²
      = ωe²·[(Lq·iq)² + (Ld·id + ψf)²]    ... (1.2c)
```

> **物理直觉**：从式(1.2c)可以看出，合成电压幅值|Vs|与电角速度ωe成正比。
> 当ωe升高到使得|Vs|达到逆变器能输出的最大电压Vs_max时，速度就无法继续提升了——
> 除非我们减小 `(Ld·id+ψf)²` 这一项。而减小它的唯一方法就是让 `id < 0`。

### 1.3 电压极限椭圆的推导

逆变器受直流母线电压Vdc限制，在线性调制区（SVPWM）最大可输出的基波相电压幅值为：

```
Vs_max = Vdc / √3     (SVPWM线性区)
Vs_max = 2·Vdc / π    (过调制/六步法极限)
```

对于MCSDK通常使用SVPWM，因此：

```
Vs_max_linear = Vdc / √3

更精确地，考虑到死区和管压降：
Vs_max = (Vdc - 2·V_IGBT_drop) / √3 · η_deadtime
```

其中 `η_deadtime` 为死区时间利用率 ≈ 0.95。

**电压极限椭圆方程推导**：

由式(1.2c)和电压约束 `|Vs| ≤ Vs_max`：

```
ωe²·[(Lq·iq)² + (Ld·id + ψf)²] ≤ Vs_max²

⇒ (Ld·id + ψf)² + (Lq·iq)² ≤ (Vs_max / ωe)²    ... (1.3)
```

这就是**电压极限椭圆**方程。随着ωe增大，右端项 `(Vs_max/ωe)²` 减小，
椭圆逐渐向中心(0, -ψf/Ld)收缩。

更完整地考虑电阻压降后的形式：

```
(ωe·Ld·id + ωe·ψf)² + (ωe·Lq·iq)² = (Vs_max - Rs·Is)²

简化为（当ωe较大，电阻项可忽略）：
(Ld·id + ψf)² + (Lq·iq)² ≤ (Vs_max / ωe)²

展开：
Ld²·id² + 2Ld·ψf·id + ψf² + Lq²·iq² ≤ (Vs_max / ωe)²

移项：
Ld²·id² + 2Ld·ψf·id + Lq²·iq² ≤ (Vs_max / ωe)² - ψf²    ... (1.3b)
```

在Id-Iq平面上的电压极限椭圆：

```
           Iq ↑
              │
      Is_max ─┤········· 电流极限圆 (id²+iq² ≤ Is_max²)
              │    ···
              │  · · · · ·
              │· · · · · ·       ← ω=ω1 电压极限椭圆
              │ · ··●·· ·        ← ω=ω2 > ω1 (更小的椭圆)
              │  · · · · ·
     ─────────┼──────────────→ Id
              │  ← 中心 = (-ψf/Ld, 0)
              │
    (-ψf/Ld,0)
```

### 1.4 电流极限圆

逆变器和电机的最大允许电流限制了电流矢量的幅值：

```
id² + iq² ≤ Is_max²   ... (1.4)
```

其中 `Is_max` 由以下因素决定：
- 逆变器IGBT/MOSFET的最大连续电流
- 电机绕组的热容量
- 永磁体的退磁极限电流

### 1.5 工作区划分

根据速度和电压/电流约束，PMSM的工作区可以分为以下4个区域：

#### 1.5.1 恒转矩区 (Constant Torque Region) — MTPA区

```
条件：ωe < ωbase
特征：电压极限椭圆足够大，工作点由电流极限圆和MTPA轨迹决定
控制策略：MTPA (最大转矩电流比) 或 id=0
```

在此区域，逆变器有能力输出MTPA所需的任意电压，工作点由转矩需求决定，
约束仅为 `id² + iq² ≤ Is_max²`。

```
      Iq ↑
         │    ● 工作点 (id_mtpa, iq_mtpa)
         │    │
 Is_max ─┤····●··· 电流极限圆
         │   ·/··
         │  ·/····    ← 电压极限椭圆 (很大，工作点在内)
         │ ·/······
         │/········
    ─────┼──────────→ Id
         │
```

**转矩方程**：

```
Te = 1.5·p·[ψf·iq + (Ld-Lq)·id·iq]   ... (1.5)
     ↑                  ↑
   永磁转矩          磁阻转矩 (仅IPMSM有)

对SPMSM (Ld=Lq): Te = 1.5·p·ψf·iq  (与Id无关)
对IPMSM (Ld<Lq): id<0可以获得额外磁阻转矩
```

#### 1.5.2 弱磁一区 (Field Weakening Region I)

```
条件：ωbase < ωe < ω_crit
特征：电压极限椭圆收缩到不足以支撑MTPA工作点
控制策略：id负向增大，iq保持MTPA水平或略有降低
```

工作点沿着电流极限圆从MTPA点向d轴负方向移动。

```
      Iq ↑
         │
 Is_max ─┤··●·· 电流极限圆  ● = MTPA点
         │ ·/ ··              ◇ = 弱磁工作点 (ω>ωbase)
         │·/··◇··  ← 电压极限椭圆 (收缩)
         │/······
    ─────┼──────────→ Id
      (-ψf/Ld)
```

**数学描述**：
联立电流极限圆和电压极限椭圆：

```
id² + iq² = Is_max²                             ... (1.6)
(Ld·id + ψf)² + (Lq·iq)² = (Vs_max / ωe)²
```

解这个二元二次方程组即可得到在给定ωe下的最优(id, iq)。

#### 1.5.3 弱磁二区 (Field Weakening Region II)

```
条件：ωe > ω_crit
特征：电压极限椭圆进一步收缩，椭圆中心(-ψf/Ld, 0)落在电流极限圆内
控制策略：MTPV (Maximum Torque Per Voltage) 
```

**关键转折点条件**：当 `ψf/Ld < Is_max` 时（即电压极限椭圆中心在电流极限圆内部），
存在弱磁二区入口速度ω_crit：

```
ω_crit = Vs_max / sqrt((ψf - Ld·Is_max)² + (Lq·0)²)
```

工作点沿电压极限椭圆移动，目标是在电压约束下最大化转矩。

```
      Iq ↑
         │
 Is_max ─┤····· 电流极限圆
         │ ·/ ··
         │·/··◇··  ← 电压极限椭圆 (更小)
         │/······      ◇ = MTPV工作点
    ─────┼──●───→ Id   ● = 椭圆中心(-ψf/Ld, 0)
         │  (在电流圆内)
```

#### 1.5.4 MTPV区 (Maximum Torque Per Voltage)

MTPV的物理意义：在电压极限椭圆的约束下，寻找使转矩最大的(id, iq)组合。

使用拉格朗日乘子法：

```
目标函数：max Te(id, iq) = 1.5·p·[ψf·iq + (Ld-Lq)·id·iq]
约束：    (Ld·id + ψf)² + (Lq·iq)² = (Vs_max/ωe)²

解拉格朗日方程得到MTPV条件：
2·(Ld-Lq)·Ld²·id² + ψf·(3Ld-2Lq)·Ld·id + ψf²·Ld - Lq²·(Ld-Lq)·iq² = 0
```

**简化形式（对SPMSM, Ld=Lq）**：
MTPV退化为电压极限椭圆上iq最大的点，即id直接取椭圆中心 `id = -ψf/Ld`。

### 1.6 基速公式推导

基速ωbase定义为：在MTPA最优工作点(id_mtpa, iq_mtpa)处，电压幅值首次达到Vs_max时的电角速度。

```python
# 伪代码：基速计算
def calc_base_speed(Vs_max, psi_f, Ld, Lq, id_mtpa, iq_mtpa):
    """
    计算基速
    Vs_max: 最大相电压幅值 [V]
    psi_f: 永磁体磁链 [Wb]
    Ld, Lq: dq电感 [H]
    id_mtpa, iq_mtpa: MTPA工作点 [A]
    """
    # 稳态电压方程
    Vd = -omega_e * Lq * iq_mtpa
    Vq = omega_e * (Ld * id_mtpa + psi_f)
    
    # 电压幅值约束
    # Vd² + Vq² = Vs_max²
    # omega_e² * [(Lq*iq_mtpa)² + (Ld*id_mtpa + psi_f)²] = Vs_max²
    
    omega_base = Vs_max / sqrt((Ld * id_mtpa + psi_f)**2 + (Lq * iq_mtpa)**2)
    
    # 转为机械角速度
    omega_base_mech = omega_base / pole_pairs
    rpm_base = omega_base_mech * 60 / (2 * pi)
    
    return omega_base, rpm_base
```

**结果公式**：

```
ωbase = Vs_max / √[(ψf + Ld·id_mtpa)² + (Lq·iq_mtpa)²]    ... (1.7)

对SPMSM (id_mtpa=0):
ωbase = Vs_max / √[ψf² + (Lq·iq_mtpa)²]
```

> **物理直觉**：Ψf越大、Ld越大、Lq越大、iq_mtpa越大，基速越低。
> 这是为什么高转矩电机（高磁链，大电流）的基速往往较低，需要弱磁来扩速。

### 1.7 各区id、iq理论轨迹推导

#### 1.7.1 恒转矩区 (MTPA) id、iq计算公式

对于给定的转矩指令Te_ref，在恒转矩区寻找最优(id, iq)：

**MTPA条件方程**：

```
id² + (ψf/(Ld-Lq))·id - iq² = 0    ... (1.8a)
```

**以iq表示的MTPA id** (对IPMSM, Ld≠Lq)：

```
id_mtpa = (ψf / (2·(Lq-Ld))) - sqrt((ψf / (2·(Lq-Ld)))² + iq²)   ... (1.8b)
```

注意这里(Lq-Ld) > 0（对IPMSM），所以id_mtpa < 0。

**以转矩表示的MTPA (联立解)**：
由转矩方程和MTPA条件组成的方程组，通常用数值方法或查表法求解。

#### 1.7.2 弱磁一区的id、iq轨迹

联立电流极限圆和电压极限椭圆：

```
系统方程组:
  id² + iq² = Is_max²                                ... (1.9a)
  (Ld·id + ψf)² + (Lq·iq)² = (Vs_max / ωe)²         ... (1.9b)

代入 iq² = Is_max² - id² 到(1.9b):
  (Ld·id + ψf)² + Lq²·(Is_max² - id²) = (Vs_max / ωe)²

展开:
  Ld²·id² + 2Ld·ψf·id + ψf² + Lq²·Is_max² - Lq²·id² = (Vs_max / ωe)²

整理:
  (Ld² - Lq²)·id² + 2Ld·ψf·id + [ψf² + Lq²·Is_max² - (Vs_max / ωe)²] = 0
```

这是一个关于id的一元二次方程：

```
A·id² + B·id + C = 0

其中:
A = Ld² - Lq²  (注意：对IPMSM, Ld<Lq, 所以A<0)
B = 2·Ld·ψf
C = ψf² + Lq²·Is_max² - (Vs_max / ωe)²

id = [-B - sqrt(B² - 4AC)] / (2A)   (取较小/更负的根)
```

然后 `iq = sqrt(Is_max² - id²)`。

#### 1.7.3 MTPV区的id、iq轨迹

当电压极限椭圆中心(-ψf/Ld, 0)位于电流极限圆内部时，工作点沿电压极限椭圆移动。
id参考值直接由电压极限椭圆导出（假设iq由电压约束决定）：

```
由电压极限椭圆解id:
(Ld·id + ψf)² + (Lq·iq)² = (Vs_max / ωe)²

在MTPV区, iq逐渐减小到0:
id_mtpv → -ψf/Ld  (当ωe → ∞, iq → 0)
```

**三个区域的Id-Iq理论轨迹汇总表**：

| 区域 | 速度范围 | Id范围 | Iq范围 | 控制目标 |
|------|----------|--------|--------|----------|
| 恒转矩 | ω < ωbase | id_mtpa ~ 0 | 0 ~ Is_max | MTPA |
| 弱磁一区 | ωbase < ω < ω_crit | id_mtpa ~ 更负 | Is_max ~ 减小 | 电压闭环 |
| MTPV区 | ω > ω_crit | 更负 ~ -ψf/Ld | 减小 ~ 0 | MTPV |

### 1.8 功率-速度特性曲线

```
转矩Te
  ^
  │  ┌────────┐
  │  │ 恒转矩区│  (MTPA, Te = T_rated)
  │  │        │
  │  │        ╲
  │  │         ╲  弱磁一区  (Te ∝ 1/ω, P ≈ constant)
  │  │          ╲
  │  │           ╲
  │  │            ╲─────── 弱磁二区/MTPV  (Te ∝ 1/ω²)
  │  └─────────────┴────────────────────→ ω
  │  ωbase       ω_crit
  

功率P = Te·ωm
  ^
  │           ┌─────────┐
  │          / 恒功率区  \     (FW区, P≈const)
  │         /              \
  │   ────/                \────  (功率下降)
  │   /                       \
  │  / 恒转矩区 P∝ω             \
  │ /                            \
  └──────────────────────────────→ ω
  ωbase                      ω_crit
```

**PMSM转矩-速度外特性曲线解释**：

1. **低速段 (ω<ωbase)**：恒转矩输出，受电流极限限制。功率线性增长。
2. **中速段 (ωbase<ω<ω_crit)**：近似恒功率输出。Te ∝ 1/ω。这是弱磁一区。
3. **高速段 (ω>ω_crit)**：功率开始下降。Te ∝ 1/ω²。这是深度弱磁/MTPV区。

```
理论极限分析（理想逆变器 + 理想电机）：

最大基速倍速比 = ω_max / ωbase
             ≈ ψf / (ψf - Ld·Is_max)   [当 ψf > Ld·Is_max]
             → ∞                        [当 ψf ≤ Ld·Is_max, i.e. 中心在电流圆内]
```

对于大多数商用PMSM，实际可达倍速比为 2~4x 基速。

---

## 2. MCSDK的弱磁实现

### 2.1 电压闭环弱磁架构总览

ST MCSDK采用的默认弱磁方法是**电压闭环PI控制法**（Voltage Closed-Loop Field Weakening）。
架构如下：

```
                          ┌──────────────────────────────────────────┐
                          │        MCSDK FW Module                    │
                          │                                           │
   Vdc ─────────┐         │  ┌─────────┐                             │
                ▼         │  │ Vs_max  │ = Vdc/√3 (or with margin)   │
          ┌──────────┐    │  └────┬────┘                             │
          │  Vs_max  │    │       │                                   │
          └────┬─────┘    │       ├──── V_margin = Vs_max - |Vdq*|   │
               │          │       ▼                                   │
               │    ┌─────┴──────┐                                    │
               │    │  FW PI     │  Kp_fw, Ki_fw                     │
               │    │ Controller │                                    │
               │    └─────┬──────┘                                    │
               │          │                                           │
   Vd_ref* ────┼──────────┤                                           │
   Vq_ref* ────┼──────────┤                                           │
               │    |Vdq*|=√(Vd²+Vq²)                                 │
               │          │                                           │
               │          ▼                                           │
               │    ┌──────────┐                                      │
               │    │  Id_fw   │  (≤ 0, clamped)                     │
               │    └────┬─────┘                                      │
               │         │                                            │
               │         ├──── Id_ref = Id_mtpa + Id_fw              │
               │         │                                            │
               │         ▼                                            │
               │    ┌──────────┐                                      │
               │    │Iq limit  │  (dereate when Id_fw active)        │
               │    └──────────┘                                      │
               │                                                      │
               └──────────────────────────────────────────────────────┘
```

**工作原理一句话总结**：PI控制器监测电流环输出的Vd_ref和Vq_ref合成幅值，
当超过Vs_max时，PI输出负的Id_fw，叠加到Id参考值上，从而削弱磁链、降低反电动势，
使电压需求回到Vs_max以内。

### 2.2 电压裕量计算

**Vs_max计算**：

```c
// MCSDK典型代码 (MC_FieldWeakening.c 简化版)

// 方式1：基于Vdc实时计算
float Vs_max = Vdc / sqrtf(3.0f);

// 方式2：带安全边际
float Vs_max = Vdc / sqrtf(3.0f) * 0.95f;  // 保留5%的电流控制余量

// 方式3：MCSDK实际实现——使用MC_GetPhaseVoltageAmplitude()
// 此函数返回当前母线电压下SVPWM线性调制区的最大相电压幅值
// 内部已考虑死区补偿、调制指数限制等
float Vs_max = MC_GetPhaseVoltageAmplitude();
```

**电压裕量V_margin计算**：

```c
// 方案A：PI输入为电压裕量差
float Vq_ref = MC_GetQVoltage();   // 来自电流环PI输出后的最终Vq
float Vd_ref = MC_GetDVoltage();   // 来自电流环PI输出后的最终Vd

float Vdq_amplitude = sqrtf(Vd_ref * Vd_ref + Vq_ref * Vq_ref);
float V_margin = Vs_max - Vdq_amplitude;  // >0: 有裕量, <0: 电压不足

// 方案B：使用归一化调制指数
float modulation_index = Vdq_amplitude / Vs_max;
// modulation_index > 0.95时触发弱磁
```

> **注意**：MCSDK中使用的是**电流环PI输出之后、SVPWM之前**的Vd/Vq，
> 而不是环路任意中间值。这确保了FW反馈的是真实的电压饱和度。

### 2.3 FW PI控制器详解

#### 2.3.1 PI结构

```c
// MCSDK FW PI控制器简化实现
typedef struct {
    float Kp;             // 比例增益 [A/V]
    float Ki;             // 积分增益 [A/(V·s)]
    float integral;       // 积分累加器
    float out_max;        // 输出上限 (= 0, FW只产生负Id)
    float out_min;        // 输出下限 (= -Id_fw_max)
    float V_margin_ref;   // 电压裕量参考值 (通常=0, 即工作在极限边界)
} FW_PI_Handle_t;

float FW_PI_Calc(FW_PI_Handle_t *h, float Vdq_amplitude, float Vs_max, float Ts) {
    // 1. 计算电压误差 (负反馈：电压超限→增大Id_fw负值→降低反电动势→电压回落)
    float V_error = Vs_max - Vdq_amplitude;   // >0: 电压不足, <0: 电压过冲
    
    // 2. 死区处理（可选）
    if (fabsf(V_error) < h->deadband) {
        V_error = 0.0f;  // 小幅误差不响应，减少抖动
    }
    
    // 3. PI计算
    float P_term = h->Kp * V_error;
    h->integral += h->Ki * V_error * Ts;
    
    // 4. 积分钳位 (抗积分饱和)
    if (h->integral > h->out_max)  h->integral = h->out_max;
    if (h->integral < h->out_min)  h->integral = h->out_min;
    
    // 5. 输出合成与限幅
    float Id_fw = P_term + h->integral;
    if (Id_fw > h->out_max) Id_fw = h->out_max;   // FW输出不应为正
    if (Id_fw < h->out_min) Id_fw = h->out_min;   // 不超过退磁极限
    
    return Id_fw;  // 返回值 ≤ 0
}
```

#### 2.3.2 PI增益整定

FW PI的增益整定不同于电流环PI。FW外环的带宽通常设为电流环带宽的1/5到1/10：

```c
// 推荐整定公式（经验值）
float BW_fw = BW_current * 0.1f;  // e.g. BW_current=2000 rad/s → BW_fw=200 rad/s

// 比例增益：将电压误差[V]映射为Id修正[A]
// Kp = -1 / (ωe·Ld)   ← 物理含义：1V额外电压需要增加多少Id来释放
// 更简单的方式：直接用电气时间常数
float Kp_fw = 1.0f / (omega_e_base * Ld);  // 粗略值

// 积分增益
float Ki_fw = Kp_fw * BW_fw * 0.5f;  // 典型阻尼

// MCSDK默认值示例（需要根据电机参数调整）
float Kp_fw = 0.01f;   // [A/V] 每V电压裕量产生0.01A Id修正
float Ki_fw = 0.5f;    // [A/(V·s)] 积分速率
```

**整定指南**：

| 现象 | 原因 | 解决方案 |
|------|------|----------|
| FW接合时Id振荡 | Kp太大 | 减小Kp_fw |
| 速度波动大 | Ki太小/太大 | 调整Ki_fw |
| FW响应慢 | Kp+Ki都太小 | 同比例增大 |
| 加载时电压掉出极限 | Ki太大导致超调 | 减小Ki, 增加积分钳位 |

### 2.4 前馈弱磁计算

除了闭环PI，MCSDK也支持可选的**前馈弱磁**计算。前馈值提供初始Id_fw估测，
PI控制器仅需修正剩余误差。

#### 2.4.1 SPMSM前馈公式 (Ld = Lq = Ls)

```c
// SPMSM: Vdq² = (ωe·Ls·iq)² + ωe²·(Ls·id + ψf)² = ωe²·[Ls²·iq² + (Ls·id+ψf)²]
// 约束: Vdq² = Vs_max²
// 设id = Id_fw_ff:
// Ls²·iq² + (Ls·Id_fw_ff + ψf)² = (Vs_max/ωe)²
// → (Ls·Id_fw_ff + ψf)² = (Vs_max/ωe)² - Ls²·iq²
// → Id_fw_ff = (-ψf ± sqrt((Vs_max/ωe)² - Ls²·iq²)) / Ls
//   取负解(更负的那个):

float Id_fw_ff_spmsm(float Vs_max, float omega_e, float Ls, float psi_f, float iq) {
    float RHS = (Vs_max / omega_e) * (Vs_max / omega_e) - (Ls * iq) * (Ls * iq);
    if (RHS < 0.0f) RHS = 0.0f;  // 安全保护
    return (-psi_f - sqrtf(RHS)) / Ls;
}
```

#### 2.4.2 IPMSM前馈公式 (Ld ≠ Lq)

```c
// IPMSM: 解电压极限椭圆关于id的二次方程
// (Ld·id + ψf)² + (Lq·iq)² = (Vs_max/ωe)²
// → Ld²·id² + 2Ld·ψf·id + [ψf² + Lq²·iq² - (Vs_max/ωe)²] = 0
// → id = [-2Ld·ψf ± sqrt(4Ld²·ψf² - 4Ld²·(ψf²+Lq²·iq²-(Vs_max/ωe)²))] / (2Ld²)
// → id = [-ψf ± sqrt((Vs_max/ωe)² - Lq²·iq²)] / Ld

float Id_fw_ff_ipmsm(float Vs_max, float omega_e, float Ld, float Lq, float psi_f, float iq) {
    float term = (Vs_max / omega_e) * (Vs_max / omega_e) - (Lq * iq) * (Lq * iq);
    if (term < 0.0f) term = 0.0f;
    return (-psi_f - sqrtf(term)) / Ld;  // 取负解
}
```

#### 2.4.3 MCSDK的混合前馈+反馈方案

```c
// MCSDK FW混合方案
float Id_fw_final = Id_fw_ff + Id_fw_pi;

// 其中:
// Id_fw_ff = 前馈计算值 (快速响应负载变化)
// Id_fw_pi  = PI修正值 (补偿参数误差和模型不准确)
```

在实践中，前馈可以显著改善FW的动态响应，特别是在负载突变的场景。
PI则保证稳态精度。

### 2.5 Id_fw的限幅与抗积分饱和

```c
// MCSDK 完整Id_fw限幅逻辑
typedef struct {
    float Id_fw_max;        // FW最大负Id幅值
    float Id_mtpa_min;      // MTPA最负Id (作为下限)
    float Id_demag_limit;   // 退磁电流限制 (最重要的硬限制)
} FW_Limit_Config_t;

float clamp_Id_fw(float Id_fw, FW_Limit_Config_t *cfg, float Id_mtpa) {
    // 限幅1: Id_fw只能为负 (或零)
    if (Id_fw > 0.0f) Id_fw = 0.0f;
    
    // 限幅2: 不超过FW最大允许值
    if (Id_fw < -cfg->Id_fw_max) Id_fw = -cfg->Id_fw_max;
    
    // 限幅3: 退磁保护——绝对最重要的限幅！
    // Id_total = Id_mtpa + Id_fw 不能超过退磁极限
    float Id_total = Id_mtpa + Id_fw;
    if (Id_total < -cfg->Id_demag_limit) {
        Id_fw = -cfg->Id_demag_limit - Id_mtpa;
    }
    
    return Id_fw;
}
```

**抗积分饱和 (Anti-Windup)**：

MCSDK中的FW PI使用**条件积分**法进行抗饱和：

```c
// 条件积分抗饱和
void FW_PI_Calc_AntiWindup(FW_PI_Handle_t *h, float V_error, float Ts) {
    // P项始终计算
    float P_term = h->Kp * V_error;
    
    // I项条件更新
    float tentative_integral = h->integral + h->Ki * V_error * Ts;
    float tentative_output = P_term + tentative_integral;
    
    // 检测饱和 (输出超出限幅范围)
    if (tentative_output > h->out_max || tentative_output < h->out_min) {
        // 输出已饱和，不更新积分器 (防止无意义的积分累加)
        // do nothing: h->integral stays unchanged
    } else {
        // 输出在线性区，正常更新积分
        h->integral = tentative_integral;
    }
    
    // 合成并限幅
    float Id_fw = P_term + h->integral;
    CLAMP(Id_fw, h->out_min, h->out_max);
    return Id_fw;
}
```

### 2.6 Iq Dereate当前限制

当Id_fw增大（负向）时，总电流矢量幅值被电流极限圆约束，因此需要限制Iq：

```c
// Id_fw激活时的Iq降额逻辑
float derate_iq_for_fw(float Iq_ref, float Id_total, float Is_max) {
    // 电流极限圆: Id_total² + Iq_ref² ≤ Is_max²
    float Iq_max_allowed = sqrtf(Is_max * Is_max - Id_total * Id_total);
    
    if (Iq_ref > Iq_max_allowed) {
        Iq_ref = Iq_max_allowed;
    }
    if (Iq_ref < -Iq_max_allowed) {
        Iq_ref = -Iq_max_allowed;
    }
    
    return Iq_ref;
}

// 完整的Id/Iq限幅
void limit_Id_Iq_for_fw(float *Id_ref, float *Iq_ref, float Is_max) {
    float Is_sq = (*Id_ref) * (*Id_ref) + (*Iq_ref) * (*Iq_ref);
    
    if (Is_sq > Is_max * Is_max) {
        float scale = Is_max / sqrtf(Is_sq);
        *Id_ref *= scale;
        *Iq_ref *= scale;
    }
}
```

**MCSDK中的电流限制优先级** (MTPA vs FW)：

```
1. Id_mtpa + Id_fw → Id_ref (FW修改Id)
2. Iq_mtpa → Iq_ref (MTPA计算所得)
3. 检查 Id_ref² + Iq_ref² ≤ Is_max²
4. 若不满足，优先保证Id (FW需要)，限幅Iq
```

> **设计原则**：在FW区，Id的优先权高于Iq。因为Id直接关系到电压安全。
> 如果Iq过大导致电压不足，可能会导致电流环失控。

### 2.7 FW状态机

MCSDK内部使用一个简单的状态机管理FW的启停：

```
      ┌──────────┐
      │          │
      ▼          │
  ┌────────┐    │ (modulation_idx < threshold_low)
  │  FW    │    │ 持续N个周期
  │DISABLED│────┘
  └───┬────┘
      │ (modulation_idx > threshold_high)
      │ 持续N个周期 (debounce)
      ▼
  ┌────────┐
  │  FW    │
  │ENABLED │
  └───┬────┘
      │
      ▼
  ┌────────┐
  │  FW    │  ← PI正常输出, Id_fw < 0
  │ ACTIVE │
  └───┬────┘
      │ (modulation_idx < threshold_low && Id_fw ≈ 0)
      │ 持续M个周期
      ▼
  ┌────────┐
  │  FW    │
  │DISABLED│
  └────────┘
```

```c
// FW状态机枚举
typedef enum {
    FW_STATE_DISABLED = 0,  // FW功能关闭
    FW_STATE_ENABLED  = 1,  // FW功能开启但未激活(无输出)
    FW_STATE_ACTIVE   = 2   // FW正在输出负Id
} FW_State_t;

// FW状态转移条件
FW_State_t FW_StateMachine(FW_State_t current_state, 
                           float modulation_index,
                           float Id_fw, 
                           uint32_t duration) {
    
    switch (current_state) {
        case FW_STATE_DISABLED:
            // 触发条件：调制指数超过0.95的滞回上限
            if (modulation_index > FW_ENABLE_THRESH_HIGH && duration > FW_DEBOUNCE_CNT) {
                return FW_STATE_ENABLED;
            }
            break;
            
        case FW_STATE_ENABLED:
            // PI自动接管，产生Id_fw
            if (Id_fw < -ID_FW_MIN_THRESHOLD) {
                return FW_STATE_ACTIVE;
            }
            // 如果调制指数回落到低于下限，退出
            if (modulation_index < FW_ENABLE_THRESH_LOW && duration > FW_DEBOUNCE_CNT) {
                return FW_STATE_DISABLED;
            }
            break;
            
        case FW_STATE_ACTIVE:
            // 退出条件：Id_fw已经接近零(&调制指数足够低)
            if (fabsf(Id_fw) < ID_FW_EXIT_THRESHOLD && 
                modulation_index < FW_ENABLE_THRESH_LOW && 
                duration > FW_EXIT_DEBOUNCE_CNT) {
                return FW_STATE_DISABLED;
            }
            break;
    }
    return current_state;
}
```

**滞回参数**：

| 参数 | 典型值 | 说明 |
|------|--------|------|
| FW_ENABLE_THRESH_HIGH | 0.98 | 调制指数超过此值触发FW |
| FW_ENABLE_THRESH_LOW | 0.92 | 调制指数低于此值退出FW |
| ID_FW_MIN_THRESHOLD | 0.01 A | Id_fw低于此值视为非活跃 |
| ID_FW_EXIT_THRESHOLD | 0.005 A | Id_fw低于此值允许退出 |
| FW_DEBOUNCE_CNT | 5 | 去抖周期数 |
| FW_EXIT_DEBOUNCE_CNT | 20 | 退出去抖周期数(更长, 防止抖动) |

### 2.8 完整FW_PI_Calc伪代码逐行解读

以下是MCSDK的`MC_FieldWeakening.c`核心函数`MC_FW_Calc()`的完整逐行伪代码解读：

```c
// ============ 行1-30: 函数声明与参数获取 ============
void MC_FW_Calc(FW_Handle_t *pHandle) {
    // 行1-3: 获取电机参数
    float Ld      = pHandle->pMotor->Ld;           // d轴电感 [H]
    float Lq      = pHandle->pMotor->Lq;           // q轴电感 [H]  
    float Rs      = pHandle->pMotor->Rs;           // 定子电阻 [Ω]
    float Psi_f   = pHandle->pMotor->FluxLinkage;  // 永磁体磁链 [Wb]
    float omega_e = pHandle->pMotor->ElSpeedRad;   // 电角速度 [rad/s]
    float Ts      = pHandle->Ts;                   // 控制周期 [s]
    
    // 行5-7: 获取电流环PI输出的电压参考值 (这是关键: 用的电流环输出, 不是设定值)
    float Vd_ref  = pHandle->pPID_Id->Out;  // d轴电流PI输出电压
    float Vq_ref  = pHandle->pPID_Iq->Out;  // q轴电流PI输出电压
    
    // 行9-10: 计算当前电压矢量幅值
    float Vdq_amplitude = sqrtf(Vd_ref * Vd_ref + Vq_ref * Vq_ref);
    
    // 行12-13: 获取最大可用电压 (考虑死区和调制限制)
    float Vs_max = MC_GetPhaseVoltageAmplitude();  // ≈ Vdc/√3 * η
    
    // ============ 行15-40: 电压裕量计算 ============
    // 行15-16: 计算电压裕量
    float V_margin = Vs_max - Vdq_amplitude;
    // >0: 有裕量 (不需要弱磁或需要减少弱磁)
    // <0: 电压不足 (需要增加弱磁)
    
    // 行18-22: 死区处理 (可选, 防止小幅波动引起PI反复调整)
    if (fabsf(V_margin) < pHandle->DeadbandVoltage) {
        V_margin = 0.0f;
    }
    
    // 行24-26: 低通滤波电压幅值 (减少噪声)
    float alpha = Ts / (Ts + pHandle->FilterTimeConstant);
    pHandle->Vdq_filtered = (1.0f - alpha) * pHandle->Vdq_filtered + alpha * Vdq_amplitude;
    
    // ============ 行42-70: FW PI 计算 ============
    // 行42-44: P项
    float P_term = pHandle->Kp_Gain * V_margin;  // Kp_Gain > 0
    // 注意: V_margin为负时, P_term为负, 即产生负Id
    
    // 行46-54: I项 (带抗积分饱和)
    float I_term_prev = pHandle->Integral;
    float I_term_new = I_term_prev + pHandle->Ki_Gain * V_margin * Ts;
    
    // 行56-66: 条件积分 (Anti-Windup) 
    float Id_fw_unclamped = P_term + I_term_new;
    // 如果非钳位输出在限制范围内, 则正常更新积分
    if (Id_fw_unclamped <= pHandle->Id_fw_max && 
        Id_fw_unclamped >= pHandle->Id_fw_min) {
        pHandle->Integral = I_term_new;  // 正常更新
    }
    // 如果在钳位范围内但正在往回走 (积分正在减小误差), 也允许更新
    else if ((Id_fw_unclamped > pHandle->Id_fw_max && V_margin > 0) ||
             (Id_fw_unclamped < pHandle->Id_fw_min && V_margin < 0)) {
        // 条件积分: 输出已饱和但误差方向有利于退出饱和
        pHandle->Integral = I_term_new;
    }
    // 否则: 保持积分器不变 (标准anti-windup)
    
    // 行68-70: 最终Id_fw计算与钳位
    float Id_fw = P_term + pHandle->Integral;
    if (Id_fw > pHandle->Id_fw_max)  Id_fw = pHandle->Id_fw_max;
    if (Id_fw < pHandle->Id_fw_min)  Id_fw = pHandle->Id_fw_min;
    
    // ============ 行72-90: 前馈计算 (可选) ============
    float Id_fw_ff = 0.0f;
    if (pHandle->FeedforwardEnable) {
        // 行75-78: 调用前馈函数
        if (pHandle->MotorType == SPMSM) {
            Id_fw_ff = FW_Feedforward_SPMSM(Vs_max, omega_e, Ld, Psi_f, pHandle->Iq_ref);
        } else { // IPMSM
            Id_fw_ff = FW_Feedforward_IPMSM(Vs_max, omega_e, Ld, Lq, Psi_f, pHandle->Iq_ref);
        }
        // 行80-81: 限幅前馈值
        CLAMP(Id_fw_ff, pHandle->Id_fw_min, pHandle->Id_fw_max);
    }
    
    // ============ 行92-110: Id_fw最终合成与限幅 ============
    // 行92-94: 合前馈和反馈
    float Id_fw_final = Id_fw_ff + Id_fw;
    CLAMP(Id_fw_final, pHandle->Id_fw_min, pHandle->Id_fw_max);
    
    // 行96-100: 变化率限制 (防止Id阶跃)
    float Id_fw_rate = pHandle->Id_fw_rate_limit * Ts;  // e.g. 100 A/s
    float Id_fw_prev = pHandle->Id_fw_output;
    if (Id_fw_final > Id_fw_prev + Id_fw_rate)  Id_fw_final = Id_fw_prev + Id_fw_rate;
    if (Id_fw_final < Id_fw_prev - Id_fw_rate)  Id_fw_final = Id_fw_prev - Id_fw_rate;
    
    // 行102-106: 退磁保护 (绝对不能超)
    float Id_total = pHandle->Id_mtpa + Id_fw_final;
    if (Id_total < -pHandle->Id_demag_limit) {
        Id_fw_final = -pHandle->Id_demag_limit - pHandle->Id_mtpa;
    }
    
    // 行108-110: 输出
    pHandle->Id_fw_output = Id_fw_final;
    pHandle->Id_ref = pHandle->Id_mtpa + Id_fw_final;  // Id最终参考值
    
    // ============ 行112-130: Iq降额 ============
    // 行112-115: 检查电流极限圆
    float Id_total_sq = pHandle->Id_ref * pHandle->Id_ref;
    float Iq_avail_sq = Is_max * Is_max - Id_total_sq;
    
    if (Iq_avail_sq < 0.0f) {
        // 电流超出极限! Id优先, Iq清零
        pHandle->Iq_ref = 0.0f;
    } else {
        float Iq_max = sqrtf(Iq_avail_sq);
        if (pHandle->Iq_mtpa > Iq_max)  pHandle->Iq_ref = Iq_max;
        else if (pHandle->Iq_mtpa < -Iq_max) pHandle->Iq_ref = -Iq_max;
        else pHandle->Iq_ref = pHandle->Iq_mtpa;
    }
    
    // ============ 行132-140: 状态机更新 ============
    // 行132-135: 更新状态机
    pHandle->FW_State = FW_StateMachine(
        pHandle->FW_State, 
        pHandle->Vdq_filtered / Vs_max,  // modulation_index
        Id_fw_final,
        pHandle->StateDuration
    );
    
    // 行137-140: 如果FW已禁用, 清零内部状态
    if (pHandle->FW_State == FW_STATE_DISABLED) {
        pHandle->Integral = 0.0f;
        pHandle->Id_fw_output = 0.0f;
    }
}
```

**MCSDK FW的关键设计要点**：

1. **PI输入用的是电流环输出Vd/Vq**，不是中间值，确保反馈真实饱和度。
2. **条件积分抗饱和**：不能简单冻结积分，需要检测是否在"向好"方向。
3. **前馈+反馈**：前馈快速补偿，PI修正误差，两者互补。
4. **变化率限制**：防止Id_fw阶跃导致电流冲击。
5. **退磁保护是最后一道防线**，优先级最高。
6. **Iq降额保证电流极限圆约束**，Id优先于Iq。

---

## 3. VESC的弱磁实现对比

### 3.1 VESC FW架构

VESC使用一种**开环线性映射**的弱磁方法，与MCSDK的PI闭环方式形成鲜明对比。

核心思想：检测调制占空比(duty cycle)，当超过阈值后，线性地将超出部分映射为Id_fw。

```
                         ┌────────────────────────────────────┐
                         │       VESC foc_run_fw()             │
                         │                                     │
  m_duty_abs_filtered ───┤                                     │
  (滤波后的占空比)        │                                     │
                         │   if (duty > fw_duty_start):        │
                         │       ┌──────────────────────┐      │
                         │       │  i_err_backoff        │      │
                         │       │  = sign(ω)·(iq-iq*)/  │      │
                         │       │    i_fw_max·foc_fw_   │      │
                         │       │    backoff             │      │
                         │       │  clamp 0..1            │      │
                         │       │  i_fw_max *= (1-backoff)│     │
                         │       └──────────────────────┘      │
                         │                                     │
                         │       ┌──────────────────────┐      │
                         │       │  fw_current =         │      │
                         │       │    utils_map(duty,    │      │
                         │       │      fw_duty_start,   │      │
                         │       │      1.0,             │      │
                         │       │      0, i_fw_max)     │      │
                         │       └──────────────────────┘      │
                         │                                     │
                         │   ramp: utils_step_towards(         │
                         │     m_i_fw_set, fw_current,         │
                         │     dt/fw_ramp_time * fw_current_max)│
                         │                                     │
                         └────────────────────────────────────┘
```

### 3.2 foc_run_fw() 逐行解读

以下是VESC `foc_math.c:702-758` 的逐行分析（基于官方bldc-master源码）：

```c
// 文件: motor/foc_math.c, 函数: foc_run_fw()
// 版本: bldc-master (Benjamin Vedder)

void foc_run_fw(motor_all_state_t *motor, float dt) {

    // ====== 行703-705: 前置条件检查 ======
    // 如果fw_current_max ≤ 最小电流阈值，直接return
    // 这是FW的"总开关"——设fw_current_max=0即可禁用FW
    if (motor->m_conf->foc_fw_current_max < fmaxf(motor->m_conf->cc_min_current, 0.001)) {
        return;
    }

    volatile motor_state_t *state_m = &motor->m_motor_state;
    volatile mc_configuration *conf = motor->m_conf;

    // ====== 行714-718: FW使能条件 ======
    // FW仅在以下模式下激活:
    //   - CONTROL_MODE_CURRENT (电流模式)
    //   - CONTROL_MODE_CURRENT_BRAKE (电流制动模式)
    //   - CONTROL_MODE_SPEED (速度模式)
    // 或者: 当前FW电流 > cc_min_current (保持FW在模式切换时不突变)
    if (motor->m_state == MC_STATE_RUNNING &&
            (motor->m_control_mode == CONTROL_MODE_CURRENT ||
             motor->m_control_mode == CONTROL_MODE_CURRENT_BRAKE ||
             motor->m_control_mode == CONTROL_MODE_SPEED ||
             motor->m_i_fw_set > conf->cc_min_current)) {

        float fw_current_now = 0.0;
        float duty_abs = motor->m_duty_abs_filtered;  // ★ 关键：使用滤波后的占空比

        // ====== 行722-723: 占空比阈值检测 ======
        // foc_fw_duty_start: FW开始占空比 (默认0.8, 即80%调制深度)
        // l_max_duty: 最大占空比 (通常=0.95)
        // 例如: duty > 0.8 * 0.95 = 0.76 时触发FW
        if (conf->foc_fw_duty_start < 0.99 && 
            duty_abs > conf->foc_fw_duty_start * conf->l_max_duty) {

            float i_fw_max = conf->foc_fw_current_max;

            // ====== 行730-735: Iq误差回退 (Backoff) ======
            // ★ VESC独有的创新设计！
            // 当Iq实际值 > Iq目标值时，减小FW强度
            // 原理: Iq过冲表示Q轴电压头room不足，需要减少FW来释放电压给Q轴
            if (conf->foc_fw_backoff > 0.001) {
                // 计算归一化Iq误差
                float i_err_backoff = SIGN(motor->m_speed_est_fast) * 
                    (state_m->iq - state_m->iq_target) / i_fw_max;
                i_err_backoff *= conf->foc_fw_backoff;
                // 钳位到[0, 1]
                utils_truncate_number(&i_err_backoff, 0.0, 1.0);
                // 减小FW最大允许值
                i_fw_max *= (1.0 - i_err_backoff);
            }

            // ====== 行737-740: 线性映射 ======
            // ★ VESC的FW核心：占空比→Id_fw线性映射
            // duty在 [fw_duty_start*l_max_duty, l_max_duty] 映射到 [0, i_fw_max]
            fw_current_now = utils_map(duty_abs,
                    conf->foc_fw_duty_start * conf->l_max_duty,  // in_min
                    conf->l_max_duty,                              // in_max
                    0.0, i_fw_max);                                // out_min, out_max

            // ====== 行748: 延迟关断标记 ======
            // 设置调制保持标记，防止FW退出时调制立即关断
            // 如果调制关断太快，MOSFET体二极管会承受大电流
            motor->m_current_off_delay = 1.0;
        }

        // ====== 行751-756: 斜坡过渡 ======
        // 如果斜坡时间 < dt (即一步到位)，直接赋值
        if (motor->m_conf->foc_fw_ramp_time < dt) {
            motor->m_i_fw_set = fw_current_now;
        } else {
            // 否则使用utils_step_towards进行斜坡过渡
            // step = (dt / ramp_time) * fw_current_max
            // 这是显式的速率限制，比PI的隐式积分更透明
            utils_step_towards((float*)&motor->m_i_fw_set, fw_current_now,
                    (dt / motor->m_conf->foc_fw_ramp_time) * 
                    motor->m_conf->foc_fw_current_max);
        }
    }
}
```

**关键函数utils_map()的实现**（`util/utils_math.h`）：

```c
// 标准线性映射: x在[in_min, in_max]映射到[out_min, out_max]
static inline float utils_map(float x, float in_min, float in_max, 
                               float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
```

**关键函数utils_step_towards()的实现**：

```c
// 向目标值步进，步长step
static inline void utils_step_towards(float *value, float goal, float step) {
    if (*value < goal) {
        if ((*value + step) < goal) {
            *value += step;
        } else {
            *value = goal;
        }
    } else if (*value > goal) {
        if ((*value - step) > goal) {
            *value -= step;
        } else {
            *value = goal;
        }
    }
}
```

### 3.2.1 VESC FW在电流环中的调用

FW输出 `m_i_fw_set` 在电流参考值计算中如何被使用（`mcpwm_foc.c:3630-3659`）：

```c
// ====== MTPA计算 (行3611-3624) ======
// VESC的MTPA使用解析公式
const float ld_lq_diff = conf_now->foc_motor_ld_lq_diff;
if (conf_now->foc_mtpa_mode != MTPA_MODE_OFF && ld_lq_diff != 0.0) {
    const float lambda = conf_now->foc_motor_flux_linkage;
    float iq_ref = iq_set_tmp;
    if (conf_now->foc_mtpa_mode == MTPA_MODE_IQ_MEASURED) {
        iq_ref = utils_min_abs(iq_set_tmp, state_now->iq_filter);
    }
    // VESC MTPA解析公式
    id_set_tmp = (lambda - sqrtf(SQ(lambda) + 
        8.0 * SQ(ld_lq_diff * iq_ref))) / (4.0 * ld_lq_diff);
    iq_set_tmp = SIGN(iq_set_tmp) * sqrtf(SQ(iq_set_tmp) - SQ(id_set_tmp));
}

// ====== FW调用 (行3631-3635) ======
// 如果有FW override，直接使用；否则调用foc_run_fw()
if (motor_now->m_i_fw_override > 0.01) {
    motor_now->m_i_fw_set = motor_now->m_i_fw_override;
} else {
    foc_run_fw(motor_now, dt);
}

// ====== Id_fw叠加: 取更大(更负)的值 (行3637-3639) ======
// ★ 注意：VESC使用max(abs, neg)方式而非直接相加
// id_set_tmp = utils_max_abs(id_set_tmp, -motor_now->m_i_fw_set);
// 含义：如果MTPA给出的id_mtpa已经比FW要求的id更负，则保持MTPA值
// 否则使用FW的值（取两者中更负的）
id_set_tmp = utils_max_abs(id_set_tmp, -motor_now->m_i_fw_set);

// ====== Iq降额 (行3639) ======
// ★ VESC的独特设计：在FW时也用一定比例的FW电流来驱动Iq
// 用于在零电流指令时产生制动效果
// SIGN(mod_q) * m_i_fw_set * foc_fw_q_current_factor
// 例如: q_current_factor=0.05 → 5%的FW电流用于q轴
iq_set_tmp -= SIGN(mod_q) * motor_now->m_i_fw_set * conf_now->foc_fw_q_current_factor;

// ====== 电流极限圆约束 (行3657-3659) ======
float current_max_abs = fabsf(utils_max_abs(conf_now->lo_current_max, conf_now->lo_current_min));
utils_truncate_number_abs(&id_set_tmp, current_max_abs);
utils_truncate_number_abs(&iq_set_tmp, sqrtf(SQ(current_max_abs) - SQ(id_set_tmp)));
```

### 3.3 VESC FW配置参数解析

| 参数 | 默认值 | 示例(大功率) | 说明 |
|------|--------|-------------|------|
| `foc_fw_current_max` | 0.0 | 7.0 ~ 30.0 A | FW最大负Id电流。设0则禁用FW |
| `foc_fw_duty_start` | 0.8 | 0.9 | FW开始占空比阈值。0.8=80%调制时开始 |
| `foc_fw_ramp_time` | 0.0 | 0.2 ~ 0.3 s | FW电流斜坡时间。0=瞬时 |
| `foc_fw_q_current_factor` | 0.05 | 0.02 ~ 0.3 | Iq降额因子 |
| `foc_fw_backoff` | 2.0 | 2.0 | Iq误差回退增益 |

**参数调优建议**（来自VESC社区）：

```
1. foc_fw_current_max: 设为电机额定电流的30%~50%
   太小 → 弱磁不足，达不到目标速度
   太大 → 浪费电流容量，电机发热

2. foc_fw_duty_start: 通常0.8~0.9
   太小 → FW过早接合，不必要地消耗电流
   太大 → FW接合太晚，速度提升迟钝

3. foc_fw_ramp_time: 0.1~0.3s
   太小 → Id阶跃，电流冲击
   太大 → FW响应慢

4. foc_fw_q_current_factor: 0.02~0.05
   用于FW区的Iq制动，太大影响效率

5. foc_fw_backoff: 1.0~3.0
   太小 → Iq过冲保护不够
   太大 → FW过于保守，速度上不去
```

### 3.4 MCSDK vs VESC 核心差异表

| 特性 | MCSDK | VESC |
|------|-------|------|
| **控制方法** | PI闭环控制 | 开环线性映射 |
| **反馈量** | Vdq幅值 (来自电流PI输出) | 调制占空比 (滤波后) |
| **Id_fw生成** | PI(Vs_max - Vdq) | utils_map(duty, start, max, 0, i_fw_max) |
| **Id斜坡** | PI积分器隐式斜坡 | utils_step_towards显式斜坡 |
| **Iq回退机制** | 无专门的backoff | foc_fw_backoff (基于Iq误差) |
| **Q轴电流处理** | 电流极限圆约束 | q_current_factor + 极限圆约束 |
| **MTPA集成** | 外部查表LUT | 内联解析公式 |
| **抗积分饱和** | 条件积分法 | 不适用 (开环) |
| **前馈支持** | 支持(可选的FFWD) | 不支持 (开环本身就是"全前馈") |
| **状态机** | 3状态 (DISABLED/ENABLED/ACTIVE) | 无状态机(条件判断) |
| **调试工具** | ST Motor Pilot | VESC Tool实时监控 |
| **代码复杂度** | 高 (~150行C, 含状态机) | 低 (~55行C) |
| **参数数量** | ~8个关键参数 | ~5个关键参数 |

### 3.5 VESC FW的优势

1. **透明性**：占空比→Id的线性映射直观易懂，不存在闭环振荡问题。
2. **显式斜坡**：`utils_step_towards`提供确定的Id变化速率，不依赖积分器。
3. **Iq Backoff机制**：直接根据Iq误差减小FW强度，有效防止Q轴电压不足导致的失控。
4. **Q轴制动**：`foc_fw_q_current_factor`在零指令时提供自然的制动效果。
5. **简单可靠**：代码量少，不易出bug，适合资源受限的MCU。
6. **无积分饱和**：开环不存在积分风up问题。

### 3.6 MCSDK FW的优势

1. **理论最优**：PI闭环理论上可以达到电压极限椭圆上的最优工作点。
2. **动态响应更好**：PI可以在负载突变时更快调整Id_fw。
3. **前馈支持**：前馈+反馈的混合方案既有速度又有精度。
4. **参数鲁棒性**：闭环对电机参数误差有一定容忍度。
5. **工业认可**：ST的FW方案经过大量工业验证。
6. **状态机管理**：规范化的启停逻辑，有滞回防止抖动。

---

## 4. MTPA+弱磁的联合控制策略

### 4.1 MTPA基础回顾

#### 4.1.1 转矩方程与磁阻转矩

PMSM电磁转矩完整方程：

```
Te = 1.5·p·[ψf·iq + (Ld - Lq)·id·iq]    ... (4.1)
     └─────────┘   └──────────────────┘
      永磁转矩          磁阻转矩
```

| 电机类型 | Ld vs Lq | 磁阻转矩 | MTPA意义 |
|----------|----------|----------|----------|
| SPMSM | Ld ≈ Lq | ≈ 0 | MTPA = id=0 (无区别) |
| IPMSM | Ld < Lq | > 0 (当id<0) | MTPA提升10~40%转矩 |

#### 4.1.2 MTPA条件方程

在电流矢量幅值约束下最大化转矩，使用拉格朗日乘子法得到：

```
id² + (ψf/(Ld-Lq))·id - iq² = 0    ... (4.2)
```

或等价地（以id表示iq）：

```
iq = sqrt(id² + (ψf/(Ld-Lq))·id)   ... (4.3)
```

或（以iq表示id，负根取更小的id）：

```
id = (ψf/(2(Lq-Ld))) - sqrt((ψf/(2(Lq-Ld)))² + iq²)   ... (4.4)
```

在Id-Iq平面上，MTPA轨迹是一条从原点出发，偏向第三象限（id<0, iq>0）的曲线。

```
Iq ↑
   │     ··MTPA轨迹
   │  ··
   │ ·  ← id<0区产生磁阻转矩
   │·
   │·
  ─┼────────→ Id
   │
```

### 4.2 MCSDK的MTPA查表法

MCSDK在Motor Control Workbench中支持MTPA LUT的自动生成：

#### 4.2.1 LUT生成流程

```python
# MCSDK Motor Control Workbench MTPA LUT生成过程 (概念)

def generate_mtpa_lut(motor_params, Is_max, N_points=256):
    """
    生成MTPA查表: Te → (id_opt, iq_opt)
    
    motor_params: Ld, Lq, Psi_f, Rs, pole_pairs
    Is_max: 最大电流幅值
    N_points: LUT点数
    """
    lut = []
    
    for k in range(N_points):
        # 电流幅值从0线性扫描到Is_max
        Is = Is_max * k / (N_points - 1)
        
        # 在Is约束下搜索最大转矩的电流角γ
        best_Te = 0
        best_gamma = 0
        for gamma in range(0, 90):  # γ从0°扫描到90° (id<0区域)
            gamma_rad = gamma * pi / 180
            id_test = -Is * sin(gamma_rad)
            iq_test = Is * cos(gamma_rad)
            
            # 计算转矩
            Te = 1.5 * pole_pairs * (
                Psi_f * iq_test + (Ld_effective(id_test) - Lq_effective(iq_test)) * id_test * iq_test
            )
            
            if Te > best_Te:
                best_Te = Te
                best_gamma = gamma_rad
        
        # 存储最优(id, iq)
        id_opt = -Is * sin(best_gamma)
        iq_opt = Is * cos(best_gamma)
        lut.append({
            'Te': best_Te,
            'Is': Is,
            'id_ref': id_opt,
            'iq_ref': iq_opt,
            'gamma_opt_deg': best_gamma * 180 / pi
        })
    
    return lut
```

#### 4.2.2 LUT的数据结构

```c
// MCSDK MTPA查表结构
typedef struct {
    int16_t N_points;           // 表点数 (e.g., 128 or 256)
    float   *Te_table;          // 转矩轴 [Nm]
    float   *Id_ref_table;      // Id参考值 [A]
    float   *Iq_ref_table;      // Iq参考值 [A]
    float   Te_min;             // 最小转矩
    float   Te_max;             // 最大转矩
} MTPA_LUT_t;

// 运行时查询
void MTPA_GetRef(MTPA_LUT_t *lut, float Te_ref, float *id_ref, float *iq_ref) {
    // 二分查找Te_table
    int idx = binary_search(lut->Te_table, lut->N_points, fabsf(Te_ref));
    
    // 线性插值
    float frac = ...;  // 插值因子
    *id_ref = lerp(lut->Id_ref_table[idx], lut->Id_ref_table[idx+1], frac);
    *iq_ref = lerp(lut->Iq_ref_table[idx], lut->Iq_ref_table[idx+1], frac);
    
    // 保持符号
    if (Te_ref < 0) {
        *iq_ref = -*iq_ref;
    }
}
```

#### 4.2.3 LUT多项式拟合替代

为节省Flash空间，可以用多项式拟合替代完整LUT：

```c
// MTPA多项式拟合 (3阶)
// id_mtpa = a1·Te + a2·Te² + a3·Te³
// 系数由Motor Control Workbench生成

typedef struct {
    float a1, a2, a3;    // 多项式系数
    float Te_max;        // 有效范围
} MTPA_PolyFit_t;

float MTPA_GetId_Poly(MTPA_PolyFit_t *fit, float Te_abs) {
    float t = Te_abs;
    // 注意：id为负值
    return -(fit->a1 * t + fit->a2 * t * t + fit->a3 * t * t * t);
}
```

### 4.3 VESC的MTPA解析公式法

VESC使用解析公式在线计算MTPA，无需查表：

```c
// VESC MTPA公式 (来自 mcpwm_foc.c:3611-3624)
// 
// 输入:
//   lambda = ψf (磁链)
//   ld_lq_diff = Ld - Lq (注意VESC定义: 正值表示Ld>Lq, IPMSM取绝对值)
//   iq_ref = Iq参考值
//
// 输出:
//   id_set_tmp = 负值 (产生磁阻转矩)
//   iq_set_tmp = 正/负 (调整后的Iq, 满足MTPA条件)

const float ld_lq_diff = conf_now->foc_motor_ld_lq_diff;
if (conf_now->foc_mtpa_mode != MTPA_MODE_OFF && ld_lq_diff != 0.0) {
    const float lambda = conf_now->foc_motor_flux_linkage;
    
    float iq_ref = iq_set_tmp;
    if (conf_now->foc_mtpa_mode == MTPA_MODE_IQ_MEASURED) {
        // 使用实测Iq而非目标Iq (更保守)
        iq_ref = utils_min_abs(iq_set_tmp, state_now->iq_filter);
    }
    
    // ★ MTPA核心公式:
    // id = [λ - sqrt(λ² + 8·(Ld-Lq)²·iq²)] / [4·(Ld-Lq)]
    // 推导详见下面数学分析
    id_set_tmp = (lambda - sqrtf(SQ(lambda) + 8.0 * SQ(ld_lq_diff * iq_ref))) 
                 / (4.0 * ld_lq_diff);
    
    // 调整Iq以满足MTPA条件
    // iq_new = sign(iq) * sqrt(iq_old² - id²)
    iq_set_tmp = SIGN(iq_set_tmp) * sqrtf(SQ(iq_set_tmp) - SQ(id_set_tmp));
}

// VESC MTPA模式枚举
// MTPA_MODE_OFF (0): 不启用MTPA
// MTPA_MODE_IQ_TARGET (1): 使用速度环输出的Iq目标值
// MTPA_MODE_IQ_MEASURED (2): 使用滤波器测量的Iq值 (更保守)
```

**VESC MTPA公式的数学推导**：

```
从MTPA条件出发:
  id² + (ψf/(Ld-Lq))·id - iq² = 0

设 ΔL = Ld - Lq (注意符号: 对IPMSM, ΔL<0)
 MTPA条件改写为:
  id² + (ψf/ΔL)·id - iq² = 0

对id解二次方程:
  id = -(ψf/ΔL) / 2 ± sqrt((ψf/ΔL)²/4 + iq²)
     = [-ψf ± sqrt(ψf² + 4·ΔL²·iq²)] / (2·ΔL)

取负根(使id更负, 产生更大磁阻转矩):
  id = [-ψf - sqrt(ψf² + 4·ΔL²·iq²)] / (2·ΔL)

VESC代码中 ld_lq_diff = |Ld-Lq| = -ΔL (对IPMSM):
  id = [ψf - sqrt(ψf² + 8·|ld_lq_diff|²·iq²)] / (4·|ld_lq_diff|)
     = (lambda - sqrtf(SQ(lambda) + 8.0 * SQ(ld_lq_diff * iq_ref))) / (4.0 * ld_lq_diff)

结果id为负值 (因为 lambda - sqrt(λ²+...) < 0)。
```

### 4.4 LUT vs 公式法对比

| 维度 | LUT查表法 (MCSDK) | 解析公式法 (VESC) |
|------|-------------------|-------------------|
| **Flash占用** | 高 (每参数2KB~4KB) | 低 (约200bytes代码) |
| **CPU开销** | 低 (二分查找+插值, ~50周期) | 中等 (sqrt + 乘加, ~150周期) |
| **精度** | 高 (可包含饱和效应) | 中等 (假设恒Ld/Lq) |
| **电感饱和** | 可建模 | 不建模 |
| **灵活性** | 离线更改LUT | 运行时改公式参数 |
| **维护** | 需要外部工具 | 代码自包含 |
| **适用场景** | 精密伺服 | 通用应用 |

### 4.5 MTPA→FW平滑过渡策略

#### 4.5.1 过渡区问题

当速度接近基速时，MTPA工作点开始触及电压极限椭圆。简单地从MTPA切换到FW会导致
Id参考值不连续，引发转矩脉动。

```
问题图示:
         Iq ↑
            │
            │  ● MTPA工作点 (电压开始不足)
            │   ╲
            │    ╲ FW修正 (Id突然跳变)
            │     ◇ 新工作点
            │
       ─────┼──────────→ Id
            │
```

#### 4.5.2 MCSDK的平滑过渡方案

```c
// MCSDK过渡区策略: 前馈+PI自然过渡
// Id_fw由PI逐渐产生，从0平滑变负

// 1. MTPA正常计算Id_mtpa (始终在线)
float Id_mtpa = MTPA_Lookup(LUT, Te_ref);

// 2. FW PI计算Id_fw
//    在基速以下: V_margin > 0 → PI输出 = 0 (被0钳位)
//    基速以上:   V_margin < 0 → PI输出 = 负值
float Id_fw = FW_PI_Calc(Vdq, Vs_max, Ts);
CLAMP(Id_fw, -Id_fw_max, 0.0f);  // 只能为负

// 3. 直接叠加 (PI的自然积分产生平滑过渡)
float Id_ref = Id_mtpa + Id_fw;  // 从Id_mtpa逐渐变负

// 4. 电流极限圆约束
float Iq_ref_limit = limit_iq_by_id(Id_ref, Is_max);
```

**优点**：PI的积分器自然产生斜坡，不需要额外的混合因子。

#### 4.5.3 备选：显式混合因子法

```c
// 显式混合过渡 (更透明但更复杂)
float V_margin_norm = (Vs_max - Vdq) / Vs_max;  // 归一化电压裕量

// α_fw: FW权重, 从0(V_margin>0)渐变到1(V_margin<0)
float alpha_fw;
if (V_margin_norm > ALPHA_START) {
    alpha_fw = 0.0f;           // 裕量充足, 纯MTPA
} else if (V_margin_norm < -ALPHA_START) {
    alpha_fw = 1.0f;           // 电压不足, 纯FW
} else {
    // 过渡区: α从0→1线性插值
    alpha_fw = (ALPHA_START - V_margin_norm) / (2.0f * ALPHA_START);
}

// 混合
float Id_ref = (1.0f - alpha_fw) * Id_mtpa + alpha_fw * Id_fw_pure;
```

#### 4.5.4 Iq Dereate的动态平滑

```c
// 过渡区Iq降额
// 不使用瞬间硬限制，而是使用斜坡过渡
void smooth_iq_limit(float *Iq_ref, float Id_ref, float Is_max, float dt, float rate) {
    float Iq_allowed = sqrtf(fmaxf(0.0f, Is_max * Is_max - Id_ref * Id_ref));
    float Iq_target = CLAMP(*Iq_ref, -Iq_allowed, Iq_allowed);
    
    // 使用rate限制Iq的变化速率，避免转矩跳变
    utils_step_towards(Iq_ref, Iq_target, rate * dt);
}
```

### 4.6 Id/Iq参考值的最终生成流程

完整的MTPA+FW联合控制流程图：

```
                     ┌─────────┐
   Speed Error ─────→│ Speed PI├────→ Te_ref
                     └─────────┘          │
                                          ▼
                     ┌─────────┐    ┌──────────┐
                     │  MTPA   │←───│ Te_ref   │
                     │  LUT    │    └──────────┘
                     └────┬────┘
                          │
                   Id_mtpa, Iq_mtpa
                          │
                          ▼
   ┌─────────────────────────────────────────┐
   │            FW Module                     │
   │                                          │
   │  Vd_ref,Vq_ref ─→ Vdq ─→ V_margin       │
   │                            │             │
   │                   ┌────────▼──────────┐  │
   │                   │ FW PI + FFWD      │  │
   │                   └────────┬──────────┘  │
   │                            │             │
   │                         Id_fw (≤0)       │
   │                            │             │
   │  Id_ref = Id_mtpa + Id_fw               │
   │  Iq_ref = Iq_mtpa (then limited)        │
   └──────────────┬──────────────────────────┘
                  │
                  ▼
   ┌─────────────────────────────────────────┐
   │          Current Limit Check             │
   │                                          │
   │  Is = sqrt(Id_ref² + Iq_ref²)            │
   │  if (Is > Is_max):                       │
   │      Id first (FW needs it)              │
   │      Iq = sqrt(Is_max² - Id_ref²)        │
   └──────────────┬──────────────────────────┘
                  │
                  ▼
   ┌─────────────────────────────┐
   │    Current PI (Id, Iq)      │
   │    → Vd_ref, Vq_ref         │
   └─────────────────────────────┘
```

**关键点总结**：

| 步骤 | 操作 | 关键约束 |
|------|------|----------|
| 1 | 速度环输出Te_ref | 限幅: 0 ~ Te_max |
| 2 | MTPA: Te_ref → Id_mtpa, Iq_mtpa | LUT或公式 |
| 3 | FW: Vdq → Id_fw | Id_fw ≤ 0, |Id_fw| ≤ Id_demag |
| 4 | 叠加: Id_ref = Id_mtpa + Id_fw | Id_ref > -Id_demag |
| 5 | 电流极限: Iq_ref ≤ sqrt(Is² - Id_ref²) | Id优先 |
| 6 | 电流PI执行 | 闭环带宽 ~2000 rad/s |

---

## 5. 弱磁控制的稳定性分析

### 5.1 电压饱和问题

#### 5.1.1 饱和的定义与检测

当电流PI输出的Vd/Vq合成幅值超过逆变器最大输出能力时，发生**电压饱和**：

```
Vdq = sqrt(Vd_ref² + Vq_ref²) > Vs_max   →  饱和!
```

**饱和检测方法**：

```c
// 方法1：直接比较幅值
bool is_saturated = (sqrtf(Vd_ref*Vd_ref + Vq_ref*Vq_ref) > Vs_max);

// 方法2：观察调制指数
float modulation_index = Vdq_amplitude / Vs_max;
bool is_saturated = (modulation_index > 1.0f);

// 方法3：观察SVPWM输出是否被钳位
// 在SVPWM函数中检查Tα, Tβ是否超出限制
bool is_saturated = (Talpha > Ts || Tbeta > Ts);
```

#### 5.1.2 饱和后的物理后果

```
正常SVPWM:
  Vref = 0.9*Vs_max → 输出Vdq = 0.9*Vs_max (线性)
  
饱和SVPWM (过调制):
  Vref = 1.1*Vs_max → 输出Vdq < 1.1*Vs_max (幅值被钳位)
                      → 相位也可能偏移
                      → 电流环无法正确跟踪目标

极端饱和 (六步法):
  Vref >> Vs_max → 输出电压近似方波
                  → 基波幅值 ≈ 2·Vdc/π
                  → 谐波大, 电流畸变严重
```

**过调制区的电压增益特性**：

| 调制指数 | 调制方式 | 电压利用 | 电流THD |
|----------|----------|----------|---------|
| 0 ~ 0.907 | 线性SVPWM | 100% | < 5% |
| 0.907 ~ 0.952 | 过调制I | ~105% | 5~15% |
| 0.952 ~ 1.0 | 过调制II | ~110% | 15~30% |

### 5.2 电流调节器在FW区的去饱和

#### 5.2.1 交叉耦合项的放大效应

回顾dq电压方程中的交叉耦合项：

```
Vd_cross = -ωe·Lq·iq    (q轴电流耦合到d轴, 负号)
Vq_cross = +ωe·Ld·id    (d轴电流耦合到q轴, 正号)
```

在高速FW区：
- ωe很大 (2~4x 基速)
- id为负值大 (弱磁电流)
- iq可能也大 (维持转矩)

→ 交叉耦合项成为主导，传统的解耦前馈效果减弱。

```
交叉耦合对电流环带宽的影响:

BW_effective = BW_current · sqrt(1 - (ωe·L·I / Vs_max)²)

当 ωe·L·I → Vs_max 时, BW_effective → 0
即：电流环失去控制力！
```

#### 5.2.2 电压余量(Voltage Headroom)的重要性

```c
// 保留电压余量用于电流控制
float voltage_for_current_control = Vs_max * VOLTAGE_MARGIN;  // 通常5~10%

// FW目标不是Vs_max = Vdq, 而是:
// Vdq ≤ Vs_max · (1 - VOLTAGE_MARGIN)
// 即: V_margin_ref = Vs_max * VOLTAGE_MARGIN

// 修改后的FW PI
float V_error = (Vs_max * 0.95f) - Vdq_amplitude;  // 目标: Vdq≤0.95·Vs_max
// 这保留了5%电压余量给电流环做动态调节
```

**电压余量与电流环性能的关系**：

| 余量 | 电流环效果 | FW效果 | 推荐场景 |
|------|-----------|--------|----------|
| 0% | 无控制力, 易失控 | 最大 | 不推荐 |
| 3% | 勉强可控 | 好 | 极限扩速 |
| 5% | 基本正常 | 良好 | **推荐默认** |
| 10% | 良好 | 略有牺牲 | 保守应用 |
| 15% | 优秀 | 削弱 | 安全优先 |

### 5.3 FW不稳定性机理

#### 5.3.1 正反馈环路分析

弱磁控制存在一个固有的正反馈倾向：

```
负载增加 → Iq增大 → Vdq增大 → 电压饱和 → PI增大Id_fw(更负)
  → 总电流增大 → 如果接近电流极限 → Iq被迫减小
  → 转矩减小 → 速度下降 → 对速度环而言需要更多转矩
  → 速度环增大Iq_ref → 但已被FW抑制 → 形成恶性循环
```

**正反馈增益分析**：

```
闭环FW传递函数 (简化):

G_fw(s) = Kp_fw + Ki_fw/s

环路增益:
L(s) = G_fw(s) · ∂Vdq/∂Id · G_current(s)

其中 ∂Vdq/∂Id ≈ ωe·Ld  (在高速区, Vd的变化主要来自ωe·Ld·id)

当 ωe 较大时, ∂Vdq/∂Id 很大 → L(s) 很大 → 潜在不稳定!
```

#### 5.3.2 参数敏感性级联

```
Ld误差 (±20%)
  → 前馈Id_fw计算错误
    → PI需要更大/更小的修正
      → 电压误差增大/振荡
        → 调制指数超出线性区
          → 电流畸变
            → 转矩脉动
              → 速度振荡
```

**敏感性示例计算**：

```
假设真实Ld=1.0mH, 但程序中使用Ld_est=0.8mH (-20%误差):

前馈Id_fw (SPMSM):
  Id_fw_true = (-ψf - sqrt((Vs/ωe)² - Ls²·iq²)) / Ls_true
  Id_fw_est  = (-ψf - sqrt((Vs/ωe)² - Ls²·iq²)) / Ls_est

误差: Id_fw_est / Id_fw_true ≈ Ls_true / Ls_est = 1.0/0.8 = 1.25
→ Id_fw估计比真实值多25%!
→ PI必须补偿 -25%
→ 补偿过程中可能引起过渡超调
```

#### 5.3.3 暂态过载恢复

场景：突然加载 → 电压瞬间超限 → FW介入但需要时间 → 期间电流环失控。

```
时间线:
 t=0ms: 负载突加
 t=0.1ms: Iq上升, Vdq上升
 t=0.2ms: Vdq > Vs_max, 饱和开始
 t=0.5ms: FW PI开始增大Id_fw (但积分器有时间常数)
 t=1~2ms: Id_fw足够大, Vdq回落到Vs_max以内
 t=3~5ms: 电流环恢复控制

问题: 在0.2~2ms期间, 电流环失配可能导致:
  - 电流过冲触发保护
  - PWM饱和时的不可控状态
  - 位置/速度跟踪误差
```

### 5.4 缓解策略汇总

| 策略 | 方法 | 效果 | 代价 |
|------|------|------|------|
| **电压余量** | FW目标Vdq=0.95·Vs_max | 保留电流控制headroom | FW范围略微缩小 |
| **前馈补偿** | FW_FFWD提供初始值 | 减少PI暂态误差 | 依赖参数精度 |
| **速率限制** | dId_fw/dt ≤ 100 A/s | 防止Id跳变 | FW接合稍慢 |
| **退磁硬限制** | Id_total ≥ -Id_demag | 保护永磁体 | 极限性能受限 |
| **电流极限圆** | Id²+Iq² ≤ Is_max² | 保护逆变器/电机 | 转矩受限 |
| **条件积分** | 饱和时不更新积分 | 防积分饱和 | PI输出可能保守 |
| **低通滤波** | 对Vdq和占空比滤波 | 降噪声 | 引入相位延迟 |
| **死区** | 小幅电压误差不响应 | 防抖动 | 稳态有微小误差 |
| **Iq Backoff** | Iq误差→减小FW | 防Q轴失控 | 仅VESC有 |
| **调制保持** | FW退出后延时关调制 | 防体二极管续流 | 增加少量损耗 |

---

## 6. RoboFOC的弱磁方案设计

### 6.1 设计需求分析

#### 6.1.1 硬件平台

| 项目 | 规格 |
|------|------|
| **MCU** | STM32G474RET6 @ 170MHz (Cortex-M4F + FPU + CORDIC + HRTIM) |
| **FPU** | 单精度硬件浮点 (ARM FPv4-SP) |
| **CORDIC** | 硬件三角函数加速器 |
| **HRTIM** | 高分辨率定时器 (184ps分辨率) |
| **ADC** | 5个独立ADC, 12-bit, 最高采样率4MSPS |
| **PWM频率** | 20~30kHz (HRTIM中心对齐) |
| **控制频率** | 16kHz (FOC电流环) |
| **速度环频率** | 2kHz (8:1降采样) |

#### 6.1.2 电机参数范围

| 参数 | 范围 | 典型值 |
|------|------|--------|
| 极对数 | 4 ~ 21 | 7 (机器人关节) |
| Ld | 0.1 ~ 5.0 mH | 0.5 mH |
| Lq | 0.1 ~ 8.0 mH | 0.8 mH |
| ψf | 0.01 ~ 0.15 Wb | 0.05 Wb |
| Rs | 0.05 ~ 2.0 Ω | 0.2 Ω |
| Is_max | 1 ~ 40 A | 20 A |
| Vdc | 12 ~ 60 V | 48 V |

#### 6.1.3 功能需求

```
1. 基速倍速比: ≥ 3x (e.g. 3000rpm基速 → 9000rpm最大)
2. FW接合/退出: 无缝, 无转矩冲击
3. MTPA: 支持IPMSM (参数自整定获取Ld/Lq后启用)
4. 退磁保护: 绝对可靠
5. 过调制: 可选 (FW区自动开启)
6. 调试: 实时Id_fw, modulation_index, Vdq在线观测
```

### 6.2 推荐架构

```
                         ┌───────────────────────────────────────┐
                         │         RoboFOC FW Architecture        │
                         │                                        │
  ω_ref ──→[Speed PI]───→ Te_ref                                 │
               ↑              │                                   │
               │              ▼                                   │
               │     ┌──────────────────┐                         │
               │     │   MTPA Module     │                        │
               │     │  ┌──────────────┐ │                        │
               │     │  │ IPMSM: 2D LUT│ │→ Id_mtpa, Iq_mtpa    │
               │     │  │ SPMSM: id=0  │ │                        │
               │     │  └──────────────┘ │                        │
               │     └──────────────────┘                         │
               │              │                                   │
               │              ▼                                   │
               │     ┌──────────────────────────────┐             │
               │     │       FW Module               │            │
               │     │                               │            │
               │     │  Vd_ref,Vq_ref (from CurrPI)  │            │
               │     │       │                       │            │
               │     │  ┌────▼─────────────┐        │            │
               │     │  │ Vdq = √(Vd²+Vq²) │        │            │
               │     │  └────┬─────────────┘        │            │
               │     │       │                       │            │
               │     │  ┌────▼───────────────────┐  │            │
               │     │  │ FFWD: Id_fw_ff(ω,iq)  │  │            │
               │     │  └────┬───────────────────┘  │            │
               │     │       │                       │            │
               │     │  ┌────▼────┐  ┌────────────┐ │            │
               │     │  │FW PI    │  │V_margin_ref│ │            │
               │     │  │Kp,Ki    │  │=0.95·Vs_max│ │            │
               │     │  └────┬────┘  └────────────┘ │            │
               │     │       │                       │            │
               │     │  ┌────▼─────┐                │            │
               │     │  │Id_fw=PI+FF│ (clamped≤0)  │            │
               │     │  └────┬─────┘                │            │
               │     │       │                       │            │
               │     │  Id_ref = Id_mtpa + Id_fw    │            │
               │     │  Iq_ref = Iq_mtpa (limited)  │            │
               │     └──────────────┬───────────────┘             │
               │                    │                              │
               │                    ▼                              │
               │           ┌───────────────┐                      │
               └───────────┤  Current PI   │                      │
      ω_meas ←────────────┤  (Id, Iq)     │──→ Vd_ref, Vq_ref   │
                           └───────────────┘                      │
                                 │                                 │
                                 ▼                                 │
                          ┌──────────┐                            │
                          │  SVPWM   │──→ PWM duty                │
                          └──────────┘                            │
                                                                    │
                         └───────────────────────────────────────┘
```

### 6.3 MTPA实现选择

对于RoboFOC，推荐**混合策略**：

```c
// RoboFOC MTPA混合策略
typedef enum {
    MTPA_MODE_ID_ZERO = 0,    // SPMSM: id=0
    MTPA_MODE_FORMULA = 1,    // IPMSM轻负载: 解析公式
    MTPA_MODE_LUT    = 2,     // IPMSM重负载: 查表 (含饱和)
} RoboFOC_MTPA_Mode_t;

RoboFOC_MTPA_Mode_t select_mtpa_mode(float ld_lq_ratio, float iq_ratio) {
    // iq_ratio = |Iq| / Is_max (当前负载率)
    
    if (ld_lq_ratio > 0.95f) {
        // Ld≈Lq → SPMSM, 不需要MTPA
        return MTPA_MODE_ID_ZERO;
    } else if (iq_ratio < LUT_THRESHOLD) {
        // 轻载, Ld/Lq饱和不明显, 公式法够用
        return MTPA_MODE_FORMULA;
    } else {
        // 重载, 电感可能饱和, 使用LUT
        return MTPA_MODE_LUT;
    }
}

// SPMSM: id=0 (最简单)
float mtpa_id_spmsm(void) {
    return 0.0f;
}

// IPMSM轻载: VESC公式 (前面4.3节推导)
float mtpa_id_formula(float lambda, float ld_lq_diff, float iq_ref) {
    if (fabsf(ld_lq_diff) < 1e-9f) return 0.0f;
    return (lambda - sqrtf(lambda*lambda + 8.0f*ld_lq_diff*ld_lq_diff*iq_ref*iq_ref)) 
           / (4.0f * ld_lq_diff);
}

// IPMSM重载: LUT (2D: [speed][torque])
float mtpa_id_lut_2d(const MTPA_LUT_2D_t *lut, float omega, float Te) {
    // 双线性插值
    return bilinear_interpolate_2d(lut, omega, Te);
}
```

### 6.4 FW参数工程设计

#### 6.4.1 FW PI增益计算

```c
// 基于电机电气时间常数设计FW PI增益
typedef struct {
    float Ld;        // d轴电感 [H]
    float Lq;        // q轴电感 [H]
    float Psi_f;     // 磁链 [Wb]
    float omega_base; // 基速 [rad/s electrical]
    float Vs_max;    // 最大电压 [V]
    float Is_max;    // 最大电流 [A]
} FW_Tuning_Params_t;

void calc_fw_gains(FW_Tuning_Params_t *p, float *Kp, float *Ki, float Ts) {
    // Step 1: 估算电压到Id的增益
    // ΔVdq ≈ ωe·Ld·ΔId (稳态, 忽略耦合变化)
    // ∂Vdq/∂Id ≈ ωe·Ld
    // 在基速处: ∂Vdq/∂Id ≈ ωbase·Ld
    float dV_dId = p->omega_base * p->Ld;  // [V/A]
    
    // Step 2: Kp = 1 / (dV_dId) 的衰减版
    // 物理含义: 1V电压误差产生多少Id修正
    // 取1/10以避免过激
    *Kp = 1.0f / (dV_dId * 10.0f);  // [A/V]
    
    // Step 3: 带宽设计
    // FW带宽 = 电流环带宽 / 5 ~ /10
    float BW_fw = 2000.0f / 10.0f;  // 200 rad/s (电流环~2000)
    
    // Step 4: Ki = Kp * BW_fw * 0.5 (临界阻尼)
    *Ki = *Kp * BW_fw * 0.5f;
    
    // 限制范围
    CLAMP(*Kp, 0.001f, 0.1f);
    CLAMP(*Ki, 0.01f, 10.0f);
}

// 初始化示例 (典型机器人关节电机):
// Ld=0.5mH, omega_base=1000rad/s, Vs_max=27.7V (Vdc=48V)
// dV_dId = 1000 * 0.0005 = 0.5 V/A
// Kp = 1/(0.5*10) = 0.2 A/V
// Ki = 0.2 * 200 * 0.5 = 20 A/(V·s)  → 钳位到10
```

#### 6.4.2 关键配置参数

```c
// RoboFOC FW配置结构体
typedef struct {
    // === PI参数 ===
    float Kp_fw;                // 比例增益 [A/V]
    float Ki_fw;                // 积分增益 [A/(V·s)]
    float Id_fw_max;            // FW最大负Id [A] (正数, 表示幅值)
    
    // === 电压设置 ===
    float V_margin_ratio;       // 电压余量 [0.9~0.98] 推荐0.95
    float Vdq_filter_tc;        // Vdq滤波时间常数 [s] 推荐0.001
    
    // === 斜坡限制 ===
    float Id_fw_rate_limit;     // Id_fw变化率 [A/s] 推荐100
    
    // === 保护 ===
    float Id_demag_limit;       // 退磁电流 [A] (正数)
    float Is_max_limit;         // 最大电流矢量 [A]
    
    // === 状态机 ===
    float modulation_threshold_high;  // 触发FW调制阈值 推荐0.98
    float modulation_threshold_low;   // 退出FW调制阈值 推荐0.90
    uint16_t fw_debounce_cnt;         // 去抖周期 推荐5
    uint16_t fw_exit_debounce_cnt;    // 退出去抖 推荐20
    
    // === 前馈 ===
    bool ffwd_enable;           // 启用前馈
    MotorType_t motor_type;     // SPMSM or IPMSM
} RoboFOC_FW_Config_t;

// 默认配置
static const RoboFOC_FW_Config_t FW_Config_Default = {
    .Kp_fw = 0.01f,
    .Ki_fw = 0.5f,
    .Id_fw_max = 10.0f,          // 默认最大FW电流10A
    .V_margin_ratio = 0.95f,     // 5%电压余量
    .Vdq_filter_tc = 0.001f,     // 1ms滤波
    .Id_fw_rate_limit = 100.0f,  // 100 A/s
    .Id_demag_limit = 20.0f,     // 退磁极限
    .Is_max_limit = 30.0f,
    .modulation_threshold_high = 0.98f,
    .modulation_threshold_low = 0.90f,
    .fw_debounce_cnt = 5,
    .fw_exit_debounce_cnt = 20,
    .ffwd_enable = true,
    .motor_type = MOTOR_TYPE_SPMSM,
};
```

### 6.5 启动与FW接合序列

```c
// RoboFOC FW接合序列状态机
typedef enum {
    FW_SEQ_IDLE = 0,           // 空闲
    FW_SEQ_PRE_CHARGE,         // 预充电Id (可选的平滑过渡)
    FW_SEQ_ACTIVE,             // FW运行中
    FW_SEQ_DEACTIVATING,       // 正在退出
} RoboFOC_FW_SeqState_t;

typedef struct {
    RoboFOC_FW_SeqState_t state;
    float Id_fw_target;
    float Id_fw_current;
    float precharge_ramp_rate;  // 预充电速率 [A/s]
    uint32_t state_timer;
} RoboFOC_FW_Seq_t;

void RoboFOC_FW_Sequence(RoboFOC_FW_Seq_t *seq, 
                         RoboFOC_FW_Config_t *cfg,
                         bool fw_needed, 
                         float dt) {
    
    switch (seq->state) {
        case FW_SEQ_IDLE:
            if (fw_needed) {
                seq->state = FW_SEQ_PRE_CHARGE;
                seq->state_timer = 0;
            }
            break;
            
        case FW_SEQ_PRE_CHARGE:
            // 平滑过渡期: Id从0渐变到FW目标值
            seq->state_timer++;
            float alpha = (float)seq->state_timer * dt / FW_PRECHARGE_TIME;
            if (alpha >= 1.0f || seq->state_timer > 50) {
                seq->state = FW_SEQ_ACTIVE;
            }
            break;
            
        case FW_SEQ_ACTIVE:
            if (!fw_needed) {
                seq->state = FW_SEQ_DEACTIVATING;
                seq->state_timer = 0;
            }
            break;
            
        case FW_SEQ_DEACTIVATING:
            seq->state_timer++;
            // 确认退出条件稳定 (防抖动)
            if (seq->state_timer > cfg->fw_exit_debounce_cnt) {
                seq->state = FW_SEQ_IDLE;
            }
            break;
    }
}
```

### 6.6 测试与验证计划

```
RoboFOC FW验证清单:

□ 1. 开环测试
   □ 1.1 Id阶跃响应 (0 → -5A, 观察Vdq变化)
   □ 1.2 占空比映射验证 (duty vs Id_fw)
   
□ 2. 闭环基速测试
   □ 2.1 空载加速到基速, 确认FW不触发
   □ 2.2 满载加速到基速, 确认FW不触发
   □ 2.3 验证基速与理论值一致(±10%)
   
□ 3. FW接合测试
   □ 3.1 从基速以下平滑加速通过基速
   □ 3.2 观察Id_ref和Vdq无突变
   □ 3.3 转矩无脉动 (<5%额定)
   
□ 4. FW扩速测试
   □ 4.1 2x基速稳态运行1分钟
   □ 4.2 3x基速稳态运行30秒
   □ 4.3 记录Id_fw, Vdq, modulation_index
   
□ 5. 暂态测试
   □ 5.1 在FW区突加/突卸50%负载
   □ 5.2 速度斜坡 2x/s 通过基速
   □ 5.3 转矩方向反转 (在FW区)
   
□ 6. 极限测试
   □ 6.1 Vdc降低20% (模拟电池亏电)
   □ 6.2 Is_max逐渐减小到0 (模拟过温降额)
   □ 6.3 退磁电流保护验证
   
□ 7. 诊断
   □ 7.1 在线参数调整 (Kp_fw, Ki_fw)
   □ 7.2 数据记录: Vd, Vq, Id, Iq, Id_fw, modulation_index
   □ 7.3 FOC报警/故障触发时FW状态一致性
```

### 6.7 FW模块代码骨架

```c
// =============================================
// 文件: robo_foc_fw.h
// 描述: RoboFOC Field Weakening Module Interface
// =============================================

#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

// === 类型定义 ===
typedef enum {
    MOTOR_TYPE_SPMSM = 0,
    MOTOR_TYPE_IPMSM = 1,
} MotorType_t;

typedef struct {
    float Kp_fw, Ki_fw;
    float Id_fw_max;
    float V_margin_ratio;
    float Vdq_filter_tc;
    float Id_fw_rate_limit;
    float Id_demag_limit;
    float Is_max_limit;
    float modulation_threshold_high;
    float modulation_threshold_low;
    uint16_t fw_debounce_cnt;
    uint16_t fw_exit_debounce_cnt;
    bool ffwd_enable;
    MotorType_t motor_type;
} RoboFOC_FW_Config_t;

typedef struct {
    float integral;
    float Vdq_filtered;
    float Id_fw_output;
    uint16_t debounce_counter;
    bool fw_active;
} RoboFOC_FW_State_t;

// === API ===
void RoboFOC_FW_Init(RoboFOC_FW_State_t *state, RoboFOC_FW_Config_t *cfg);
float RoboFOC_FW_Calc(RoboFOC_FW_State_t *state, RoboFOC_FW_Config_t *cfg,
                      float Vd_ref, float Vq_ref, float Vs_max,
                      float omega_e, float iq_ref, float Te_ref, float dt);

// =============================================
// 文件: robo_foc_fw.c
// 描述: RoboFOC Field Weakening Module Implementation
// =============================================

#include "robo_foc_fw.h"

// 辅助宏
#define SQ(x) ((x)*(x))
#define CLAMP(v, lo, hi) do { \
    if ((v) < (lo)) (v) = (lo); \
    if ((v) > (hi)) (v) = (hi); \
} while(0)

// === 前馈计算 ===
static float FW_FFWD_SPMSM(float Vs_max, float omega_e, float Ld, 
                            float Psi_f, float iq) {
    if (omega_e < 1e-6f) return 0.0f;
    float RHS = SQ(Vs_max / omega_e) - SQ(Ld * iq);
    if (RHS < 0.0f) RHS = 0.0f;
    return (-Psi_f - sqrtf(RHS)) / Ld;
}

static float FW_FFWD_IPMSM(float Vs_max, float omega_e, float Ld, float Lq,
                            float Psi_f, float iq) {
    if (omega_e < 1e-6f) return 0.0f;
    float term = SQ(Vs_max / omega_e) - SQ(Lq * iq);
    if (term < 0.0f) term = 0.0f;
    return (-Psi_f - sqrtf(term)) / Ld;
}

// === 初始化 ===
void RoboFOC_FW_Init(RoboFOC_FW_State_t *state, RoboFOC_FW_Config_t *cfg) {
    state->integral = 0.0f;
    state->Vdq_filtered = 0.0f;
    state->Id_fw_output = 0.0f;
    state->debounce_counter = 0;
    state->fw_active = false;
}

// === 核心计算函数 ===
float RoboFOC_FW_Calc(RoboFOC_FW_State_t *st, RoboFOC_FW_Config_t *cfg,
                      float Vd_ref, float Vq_ref, float Vs_max,
                      float omega_e, float iq_ref, float Te_ref, float dt) {
    
    // Step 1: 计算电压幅值与滤波
    float Vdq = sqrtf(SQ(Vd_ref) + SQ(Vq_ref));
    float alpha = dt / (dt + cfg->Vdq_filter_tc);
    st->Vdq_filtered = (1.0f - alpha) * st->Vdq_filtered + alpha * Vdq;
    
    // Step 2: 调制指数与FW需求判断
    float mod_idx = st->Vdq_filtered / Vs_max;
    float V_margin_ref = Vs_max * cfg->V_margin_ratio;
    float V_error = V_margin_ref - st->Vdq_filtered;  // >0:裕量充足, <0:需要FW
    
    // Step 3: 状态机检测
    if (mod_idx > cfg->modulation_threshold_high) {
        st->debounce_counter++;
    } else if (mod_idx < cfg->modulation_threshold_low) {
        if (st->debounce_counter > 0) st->debounce_counter--;
    }
    
    bool fw_needed = (st->debounce_counter >= cfg->fw_debounce_cnt);
    
    if (fw_needed && !st->fw_active) {
        st->fw_active = true;  // FW接合
    } else if (!fw_needed && st->fw_active && 
               st->debounce_counter == 0 &&
               fabsf(st->Id_fw_output) < 0.01f) {
        st->fw_active = false; // FW退出
        st->integral = 0.0f;
        return 0.0f;
    }
    
    if (!st->fw_active) {
        // FW未激活, 输出0
        st->integral *= 0.95f;  // 缓慢衰减积分
        st->Id_fw_output = 0.0f;
        return 0.0f;
    }
    
    // Step 4: FW PI计算
    float P_term = cfg->Kp_fw * V_error;
    
    // 带抗饱和的积分
    float I_new = st->integral + cfg->Ki_fw * V_error * dt;
    float Id_fw_unclamped = P_term + I_new;
    
    if (Id_fw_unclamped < 0.0f && Id_fw_unclamped > -cfg->Id_fw_max) {
        st->integral = I_new;  // 线性区, 正常更新
    } else if ((Id_fw_unclamped > 0.0f && V_error > 0.0f) ||
               (Id_fw_unclamped < -cfg->Id_fw_max && V_error < 0.0f)) {
        st->integral = I_new;  // 向好的方向, 允许更新
    }
    // 否则: 保持积分不变 (anti-windup)
    
    float Id_fw_pi = P_term + st->integral;
    CLAMP(Id_fw_pi, -cfg->Id_fw_max, 0.0f);
    
    // Step 5: 前馈 (可选)
    float Id_fw_ff = 0.0f;
    if (cfg->ffwd_enable) {
        // 注: Ld, Lq, Psi_f需要从全局电机参数获取
        // 这里简化为函数调用
        if (cfg->motor_type == MOTOR_TYPE_SPMSM) {
            Id_fw_ff = FW_FFWD_SPMSM(Vs_max, omega_e, Ld, Psi_f, iq_ref);
        } else {
            Id_fw_ff = FW_FFWD_IPMSM(Vs_max, omega_e, Ld, Lq, Psi_f, iq_ref);
        }
        CLAMP(Id_fw_ff, -cfg->Id_fw_max, 0.0f);
    }
    
    // Step 6: 合成与速率限制
    float Id_fw_target = Id_fw_ff + Id_fw_pi;
    CLAMP(Id_fw_target, -cfg->Id_fw_max, 0.0f);
    
    float max_step = cfg->Id_fw_rate_limit * dt;
    if (Id_fw_target < st->Id_fw_output - max_step) {
        st->Id_fw_output -= max_step;
    } else if (Id_fw_target > st->Id_fw_output + max_step) {
        st->Id_fw_output += max_step;
    } else {
        st->Id_fw_output = Id_fw_target;
    }
    
    // Step 7: 退磁保护 (最终安全网)
    // Id_total = Id_mtpa + st->Id_fw_output
    // if (Id_total < -cfg->Id_demag_limit)
    //    st->Id_fw_output = -cfg->Id_demag_limit - Id_mtpa;
    
    return st->Id_fw_output;
}

// =============================================
// 集成示例 (在主FOC循环中调用)
// =============================================
//
// // 在FOC主循环中 (16kHz):
// void foc_control_loop(void) {
//     // ...前序处理 (ADC, Clarke, Park, 速度环)...
//     
//     float Id_mtpa = mtpa_get_id(Te_ref, motor_params);
//     float Iq_mtpa = mtpa_get_iq(Te_ref, motor_params);
//     
//     float Id_fw = RoboFOC_FW_Calc(
//         &fw_state, &fw_config,
//         Vd_ref_prev, Vq_ref_prev,  // 上一周期的电流PI输出
//         Vs_max,
//         omega_e, Iq_mtpa, Te_ref,
//         dt_seconds
//     );
//     
//     float Id_ref = Id_mtpa + Id_fw;
//     float Iq_ref = Iq_mtpa;
//     
//     // 电流极限圆约束
//     float Is_mag = sqrtf(SQ(Id_ref) + SQ(Iq_ref));
//     if (Is_mag > Is_max) {
//         float scale = Is_max / Is_mag;
//         // Id优先 (FW需要)
//         Iq_ref = sqrtf(fmaxf(0.0f, SQ(Is_max) - SQ(Id_ref)));
//         Iq_ref = copysignf(Iq_ref, Iq_mtpa);
//     }
//     
//     // 电流PI
//     float Vd_ref, Vq_ref;
//     current_pi(Id_ref, Iq_ref, Id_meas, Iq_meas, &Vd_ref, &Vq_ref);
//     
//     // 保存Vd/Vq供下一周期FW使用
//     Vd_ref_prev = Vd_ref;
//     Vq_ref_prev = Vq_ref;
//     
//     // ...后序处理 (逆Park, SVPWM)...
// }

