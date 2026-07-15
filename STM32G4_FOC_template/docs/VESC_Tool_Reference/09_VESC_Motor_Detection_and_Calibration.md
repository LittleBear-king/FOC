# VESC 电机检测与校准协议参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 09 |
| **文档主题** | VESC 电机检测与校准协议 |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **日期** | 2026-07-15 |

---

## 目录

1. [电机检测体系概述](#1-电机检测体系概述)
2. [FOC 参数检测（R/L/λ）](#2-foc-参数检测rlλ)
3. [霍尔传感器检测](#3-霍尔传感器检测)
4. [编码器校准](#4-编码器校准)
5. [电机类型与传感器模式](#5-电机类型与传感器模式)
6. [检测通信协议详解](#6-检测通信协议详解)
7. [检测向导 UI 设计](#7-检测向导-ui-设计)
8. [检测结果验证](#8-检测结果验证)
9. [故障排查指南](#9-故障排查指南)
10. [STM32G4 项目实现指南](#10-stm32g4-项目实现指南)

---

## 1. 电机检测体系概述

### 1.1 检测目的

VESC 的电机检测系统自动测量电机的关键物理参数，这些参数是 FOC（磁场定向控制）算法正确运行的基础：

| 参数 | 符号 | 单位 | 用途 |
|------|------|------|------|
| 相电阻 | R | Ω | 电流控制器 Ki = R × Bandwidth |
| 相电感 | L | H | 电流控制器 Kp = L × Bandwidth |
| 磁链 | λ (lambda) | Wb | 观测器增益 ≈ 1.0e-3 / λ² |
| 霍尔扇区映射 | Hall Table | - | 霍尔传感器→电角度映射 |
| 编码器偏移 | Encoder Offset | 度 | 编码器零位→电角度零位对齐 |

### 1.2 检测流程总览

```
┌─────────────────────────────────────────────────────┐
│              电机检测与校准完整流程                    │
├─────────────────────────────────────────────────────┤
│                                                     │
│  [1] 连接电机相线 → 连接电池 → USB 连接 VESC       │
│       │                                             │
│       ▼                                             │
│  [2] VESC Tool → 自动连接 → 固件版本确认            │
│       │                                             │
│       ▼                                             │
│  [3] 电机设置向导 / FOC → 通用 → 检测菜单            │
│       │                                             │
│       ├──────────────────────────────────────┐      │
│       ▼                                      ▼      │
│  [4a] FOC 参数检测                      [4b] 高级   │
│  ├─ Step 1: R & L 检测 (电机静止)               │
│  ├─ Step 2: Flux Linkage 检测 (电机旋转)        │
│  ├─ Apply → Write                               │
│       │                                             │
│       ├──────────────────────────────────────┐      │
│       ▼                                      ▼      │
│  [5a] 霍尔传感器检测 (如果有)      [5b] 编码器校准   │
│  ├─ FOC Hall Detection               ├─ 偏移检测    │
│  ├─ Apply → Write                    ├─ 方向检测    │
│                                      ├─ Apply→Write │
│       │                                             │
│       ▼                                             │
│  [6] 设置电流/速度限制 → 验证方向 → 备份配置        │
│                                                     │
└─────────────────────────────────────────────────────┘
```

### 1.3 检测命令一览

| 命令 ID | 枚举名 | 方向 | 描述 |
|---------|--------|------|------|
| 24 | COMM_DETECT_MOTOR_PARAM | VESC→PC | 电机参数检测结果 |
| 25 | COMM_DETECT_MOTOR_R_L | VESC→PC | R/L 检测结果 |
| 26 | COMM_DETECT_MOTOR_FLUX_LINKAGE | VESC→PC | 磁链检测结果 |
| 27 | COMM_DETECT_ENCODER | VESC→PC | 编码器检测结果 |
| 28 | COMM_DETECT_HALL_FOC | VESC→PC | 霍尔 FOC 检测结果 |
| 11 | COMM_SET_DETECT | PC→VESC | 启动检测流程 |

---

## 2. FOC 参数检测（R/L/λ）

### 2.1 检测原理

#### 2.1.1 电阻 R 检测

**方法**：向电机绕组注入已知幅值的直流电流脉冲（电机保持静止），测量稳态电压响应。

```
物理原理：V = I × R（电机静止时，BEMF = 0）

检测过程：
1. 锁定转子（注入固定角度的电流矢量 Id_ref）
2. 测量 Id 和 Vd 的稳态值
3. R = Vd / Id
4. 多次测量取平均值

电流注入示意图：
    Id ↑
       │  ┌─┐  ┌─┐  ┌─┐
       │  │ │  │ │  │ │    (多个电流阶梯)
       │──┘ └──┘ └──┘ └───
       └─────────────────────→ 时间

    Vd ↑
       │     ┌─────
       │  ┌──┘          (电压响应)
       │──┘
       └─────────────────────→ 时间
```

#### 2.1.2 电感 L 检测

**方法**：向电机绕组注入高频正弦或方波电压，测量电流响应的时间常数。

```
物理原理：V = L × dI/dt（忽略电阻压降，高频时 ωL >> R）

检测过程：
1. 注入高频电压方波
2. 测量电流上升/下降斜率
3. L = V × dt / dI
4. 多次周期平均

高频注入示意图：
    Vd ↑
       │  ┌──┐  ┌──┐  ┌──┐  ┌──┐
       │  │  │  │  │  │  │  │  │   (高频方波)
    ───┘  └──┘  └──┘  └──┘  └──┘
       └─────────────────────────→ 时间

    Id ↑
       │   ╱╲  ╱╲  ╱╲  ╱╲
       │  ╱  ╲╱  ╲╱  ╲╱  ╲
    ───┘                      (电流响应，含 dI/dt 信息)
       └─────────────────────────→ 时间
```

#### 2.1.3 磁链 λ 检测

**方法**：驱动电机旋转到一定转速，测量反电动势（BEMF），根据 BEMF = λ × ω 计算磁链。

```
物理原理：BEMF = λ × ω_e（ω_e 为电角速度）

检测过程：
1. 使用电流环驱动电机旋转到目标 ERPM
2. 测量空载情况下的 Vq 电压
3. λ = Vq / ω_e
4. 多次速度点测量并线性拟合

转速斜坡示意图：
    RPM ↑
        │        ┌──────────
        │      ╱            (目标转速)
        │    ╱
        │  ╱
    ────┘╱
        └─────────────────────→ 时间
```

### 2.2 检测通信协议

#### 2.2.1 启动检测 (COMM_SET_DETECT)

```cpp
// PC → VESC: 启动检测
void Commands::setDetect(COMM_SET_DETECT_MODE mode, float current, 
                         float min_rpm, float max_rpm, float duty) {
    VByteArray vb;
    vb.vbAppendInt8(COMM_SET_DETECT);
    vb.vbAppendInt32(static_cast<int32_t>(mode * 1000));  // 检测模式，缩放到×1000
    vb.vbAppendInt32(static_cast<int32_t>(current * 1000)); // 检测电流[A]
    vb.vbAppendInt32(static_cast<int32_t>(min_rpm));        // 最低转速
    vb.vbAppendInt32(static_cast<int32_t>(max_rpm));        // 最高转速
    vb.vbAppendInt32(static_cast<int32_t>(duty * 1000));    // 占空比
    emit sendPacket(vb);
}

// 检测模式枚举
enum COMM_SET_DETECT_MODE {
    DETECT_MODE_R = 0,           // 仅电阻
    DETECT_MODE_L = 1,           // 仅电感
    DETECT_MODE_R_L = 2,         // R + L
    DETECT_MODE_FLUX_LINKAGE = 3,// 仅磁链
    DETECT_MODE_ENCODER = 4,     // 编码器
    DETECT_MODE_HALL = 5,        // 霍尔传感器
    DETECT_MODE_R_L_FLUX = 6,    // 全参数（R+L+λ）
};
```

#### 2.2.2 检测结果接收

```cpp
// VESC → PC: 检测结果（用于 COMM_DETECT_MOTOR_PARAM, 旧版）
void Commands::processDetectMotorParam(VByteArray &vb) {
    DETECT_MOTOR_PARAM result;
    result.cycle_int_limit = vb.vbPopFrontDouble32(1e3);      // 电流限制
    result.cycle_int_limit_coupling = vb.vbPopFrontDouble32(1e3);
    result.hall_table[0] = vb.vbPopFrontInt8();               // 霍尔表
    result.hall_table[1] = vb.vbPopFrontInt8();
    // ... hall_table[2-7]
    result.hall_res = vb.vbPopFrontInt8();                    // 霍尔分辨率
    emit detectMotorParamReceived(result);
}

// VESC → PC: R/L 检测结果 (COMM_DETECT_MOTOR_R_L)
void Commands::processDetectMotorRL(VByteArray &vb) {
    DETECT_MOTOR_R_L result;
    result.cycle_int_limit = vb.vbPopFrontDouble32(1e3);
    result.cycle_int_limit_coupling = vb.vbPopFrontDouble32(1e3);
    result.resistance = vb.vbPopFrontDouble32(1e6);             // R [Ω], scale 1e6
    result.inductance = vb.vbPopFrontDouble32(1e6);             // L [H], scale 1e6
    result.flux_linkage = vb.vbPopFrontDouble32(1e6);           // λ [Wb], scale 1e6
    emit detectMotorRLReceived(result);
}

// VESC → PC: 磁链检测结果 (COMM_DETECT_MOTOR_FLUX_LINKAGE)
void Commands::processDetectFluxLinkage(VByteArray &vb) {
    DETECT_MOTOR_FLUX_LINKAGE result;
    result.cycle_int_limit = vb.vbPopFrontDouble32(1e3);
    result.flux_linkage = vb.vbPopFrontDouble32(1e6);           // λ [Wb]
    result.flux_linkage_openloop = vb.vbPopFrontDouble32(1e6);  // 开环测量的 λ
    result.flow_flux_linkage_undriven = vb.vbPopFrontDouble32(1e6);
    result.flow_flux_linkage_undriven2 = vb.vbPopFrontDouble32(1e6);
    result.flow_flux_linkage_error = vb.vbPopFrontInt32();      // 误差估计
    emit detectFluxLinkageReceived(result);
}
```

### 2.3 检测参数配置

在 VESC Tool 中，检测参数可以通过以下配置调整：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| 检测电流 | 5.0 A | 注入的电流幅值，大电机可增至 10A |
| 最低 ERPM | 600 | 磁链检测的最小转速 |
| 最大 ERPM | 2000 | 磁链检测的最大转速 |
| 最大占空比 | 0.5 | 检测时的占空比上限 |
| 低占空比 | 0.05 | R/L 检测时的小占空比 |
| 电阻超时 | 5.0 s | 电阻检测超时 |
| 电感超时 | 5.0 s | 电感检测超时 |
| 磁链超时 | 60.0 s | 磁链检测超时（需要电机旋转） |

### 2.4 检测结果解读

```cpp
// 检测结果验证
struct DetectionValidator {
    // 合理的参数范围
    static constexpr double MIN_RESISTANCE = 0.001;   // 1 mΩ
    static constexpr double MAX_RESISTANCE = 10.0;    // 10 Ω
    static constexpr double MIN_INDUCTANCE = 1e-7;    // 0.1 μH
    static constexpr double MAX_INDUCTANCE = 1.0;     // 1 H
    static constexpr double MIN_FLUX_LINKAGE = 0.001;  // 1 mWb
    static constexpr double MAX_FLUX_LINKAGE = 1.0;   // 1 Wb

    static bool validateResistance(double R) {
        return R >= MIN_RESISTANCE && R <= MAX_RESISTANCE;
    }

    static bool validateInductance(double L) {
        return L >= MIN_INDUCTANCE && L <= MAX_INDUCTANCE;
    }

    static bool validateFluxLinkage(double lambda) {
        return lambda >= MIN_FLUX_LINKAGE && lambda <= MAX_FLUX_LINKAGE;
    }

    // 计算派生的 PI 参数
    static double calculateCurrentKp(double L, double bandwidth = 1000.0) {
        return L * bandwidth;
    }

    static double calculateCurrentKi(double R, double bandwidth = 1000.0) {
        return R * bandwidth;
    }

    static double calculateObserverGain(double lambda) {
        // 经验公式，超出 1.0 建议减半
        return 1.0e-3 / (lambda * lambda);
    }
};
```

---

## 3. 霍尔传感器检测

### 3.1 霍尔传感器原理

三相无刷电机通常配备 3 个霍尔传感器，它们根据转子永磁体的位置输出 3 位二进制编码：

```
         ┌──────────────────────────────────┐
         │        霍尔传感器与电机换向        │
         ├──────────────────────────────────┤
         │                                  │
         │    H1  ──┐                       │
         │    H2  ──┼── 3-bit 编码          │
         │    H3  ──┘                       │
         │                                  │
         │  扇区编码（典型 120° 霍尔）：       │
         │  ┌────┬───┬───┬───┐              │
         │  │扇区│ H1│ H2│ H3│  电角度范围    │
         │  ├────┼───┼───┼───┼──────────┤   │
         │  │ 1  │ 1 │ 0 │ 1 │  0°-60°  │   │
         │  │ 2  │ 1 │ 0 │ 0 │  60°-120°│   │
         │  │ 3  │ 1 │ 1 │ 0 │ 120°-180°│  │
         │  │ 4  │ 0 │ 1 │ 0 │ 180°-240°│  │
         │  │ 5  │ 0 │ 1 │ 1 │ 240°-300°│  │
         │  │ 6  │ 0 │ 0 │ 1 │ 300°-360°│  │
         │  └────┴───┴───┴───┘              │
         │  无效: [0]=000, [7]=111           │
         └──────────────────────────────────┘
```

### 3.2 霍尔检测过程

```
步骤 1: 电流矢量旋转
  - 注入 Id 电流（保持 Iq = 0）
  - 缓慢旋转电流矢量角度（360° 电角度）
  - 转子被 Id 电流产生的磁场拖动跟随旋转

步骤 2: 采样霍尔状态
  - 在每个电角度位置记录霍尔传感器的 3-bit 输出
  - 对每个霍尔码（1-6）累积对应的电角度

步骤 3: 计算霍尔表
  - 对每个霍尔码，计算对应的平均电角度
  - hall_table[code] = (平均电角度 × 200 / 360)
  - hall_table[0] = hall_table[7] = 255（无效）

步骤 4: 验证
  - 检查所有 6 个有效霍尔码都被观测到
  - 检查角度序列单调递增
```

### 3.3 霍尔检测通信协议

```cpp
// VESC → PC: 霍尔检测结果 (COMM_DETECT_HALL_FOC)
void Commands::processDetectHallFoc(VByteArray &vb) {
    DETECT_HALL_FOC result;

    result.cycle_int_limit = vb.vbPopFrontDouble32(1e3);
    result.cycle_int_limit_coupling = vb.vbPopFrontDouble32(1e3);

    // 霍尔表：8 个 uint8 条目
    for (int i = 0; i < 8; i++) {
        result.hall_table[i] = vb.vbPopFrontInt8();
    }

    result.hall_res = vb.vbPopFrontInt8(); // 检测分辨率

    emit detectHallFocReceived(result);
}

// 霍尔表数据结构
struct DETECT_HALL_FOC {
    float cycle_int_limit;
    float cycle_int_limit_coupling;
    uint8_t hall_table[8];  // 索引 0-7, [0]和[7]应为 255
    uint8_t hall_res;       // 分辨率
};
```

### 3.4 霍尔表手动构建

当自动检测失败时（电机跳极、大电机 BEMF 畸变严重），可以手动构建霍尔表：

```
手动构建方法：
1. 使用示波器同时捕获 3 个霍尔信号 + 1 相反电动势
2. 手动旋转电机
3. 记录霍尔状态序列（例如：2→6→1→4→3→5）
4. 记录每次状态变化时的 BEMF 过零点
5. 计算每次状态到下一次状态之间的中间角度
6. 填充 hall_table[1] 到 hall_table[6]

示例（120° 霍尔，6 步序列）：
霍尔状态变化：  2  →  6  →  1  →  4  →  3  →  5  →  2(循环)
对应电角度：   30°  90°  150°  210°  270°  330°
hall_table[2] = 30  × 200/360 ≈ 17
hall_table[6] = 90  × 200/360 ≈ 50
hall_table[1] = 150 × 200/360 ≈ 83
hall_table[4] = 210 × 200/360 ≈ 117
hall_table[3] = 270 × 200/360 ≈ 150
hall_table[5] = 330 × 200/360 ≈ 183
hall_table[0] = 255
hall_table[7] = 255
```

---

## 4. 编码器校准

### 4.1 支持的编码器类型

| 编码器类型 | 接口 | 分辨率 | 检测方法 |
|-----------|------|--------|----------|
| **ABI 增量式** | A/B/I 三个数字信号 | PPR × 4 (正交解码) | 电流注入旋转 + 脉冲计数 |
| **SPI 绝对式 (AS5047P)** | SPI (MOSI/MISO/SCK/CS) | 14-bit (16384 CPR) | 读取绝对角度寄存器 |
| **SPI 绝对式 (AS5048)** | SPI | 14-bit | 与 AS5047P 类似 |
| **SSI (MT6701)** | SSI (CLK/DATA/CS) | 16-bit | 读取绝对角度 |
| **Sin/Cos 模拟式** | 正弦/余弦模拟信号 | 理论无限 | 采样 ADC + atan2 |
| **Resolver** | 励磁 + Sin/Cos 输出 | 由 RDC 芯片决定 | 专用解码芯片 |

### 4.2 编码器偏移检测原理

编码器校准的核心是找到**编码器零位与电机电角度零位之间的偏移角**。

```
原理：
1. 注入 Id 电流矢量，将转子锁定到已知电角度 (通常 0°)
2. 等待转子稳定（0.5-2 秒）
3. 读取编码器的当前角度值
4. 编码器偏移 = 当前编码器角度 - 电角度 (0°)
5. 如果偏移为负，加 360°

步骤详解：
┌────────────────────────────────────────────┐
│  1. 锁定转子到电角度 0° (Id = 检测电流)      │
│  2. 等待 2 秒让转子稳定                     │
│  3. 多次读取编码器角度 (如 100 次)           │
│  4. 计算平均角度                            │
│  5. 偏移 = 平均角度                         │
│  6. 验证偏移稳定性 (标准偏差 < 阈值)          │
│  7. 检测编码器方向 (正转时角度增加/减少？)    │
└────────────────────────────────────────────┘
```

### 4.3 编码器检测通信协议

```cpp
// VESC → PC: 编码器检测结果 (COMM_DETECT_ENCODER)
void Commands::processDetectEncoder(VByteArray &vb) {
    DETECT_ENCODER result;

    result.cycle_int_limit = vb.vbPopFrontDouble32(1e3);
    result.cycle_int_limit_coupling = vb.vbPopFrontDouble32(1e3);
    result.offsets[0] = vb.vbPopFrontDouble32(1e6);      // 偏移角 1
    result.offsets[1] = vb.vbPopFrontDouble32(1e6);      // 偏移角 2
    result.offsets_ok[0] = vb.vbPopFrontInt32();         // 偏移 1 有效
    result.offsets_ok[1] = vb.vbPopFrontInt32();         // 偏移 2 有效
    result.offsets_ratio = vb.vbPopFrontDouble32(1e6);   // 比率
    result.enc_signal_ok = vb.vbPopFrontInt32();         // 信号 OK

    emit detectEncoderReceived(result);
}

struct DETECT_ENCODER {
    float cycle_int_limit;
    float cycle_int_limit_coupling;
    float offsets[2];        // 编码器偏移角度 [度]
    int offsets_ok[2];       // 偏移有效性标志
    float offsets_ratio;     // 偏移比率
    int enc_signal_ok;       // 编码器信号有效标志
};
```

### 4.4 编码器验证

校准完成后，必须验证编码器功能：

```cpp
bool validateEncoder(float offset, float noiseFloor) {
    // 1. 偏移检查
    if (offset < -180.0 || offset > 180.0) {
        qWarning() << "Encoder offset out of range:" << offset;
        return false;
    }

    // 2. 噪声检查
    if (noiseFloor > 1.0) {  // 大于 1° 的噪声
        qWarning() << "Encoder noise too high:" << noiseFloor << "degrees";
        return false;
    }

    return true;
}
```

---

## 5. 电机类型与传感器模式

### 5.1 传感器模式选择

```cpp
// FOC 传感器模式（mc_configuration 中）
enum mc_foc_sensor_mode {
    FOC_SENSOR_MODE_SENSORLESS = 0,  // 无传感器（高频注入可选）
    FOC_SENSOR_MODE_ENCODER = 1,     // 编码器
    FOC_SENSOR_MODE_HALL = 2,        // 霍尔传感器
    FOC_SENSOR_MODE_HFI = 3,         // 高频注入 (HFI) + 无传感器
    FOC_SENSOR_MODE_HFI_START = 4,   // HFI 启动 → 无传感器切换
    FOC_SENSOR_MODE_HFI_V2 = 5,      // HFI v2
    FOC_SENSOR_MODE_HFI_V3 = 6,      // HFI v3
    FOC_SENSOR_MODE_HFI_V4 = 7,      // HFI v4
    FOC_SENSOR_MODE_HFI_V5 = 8,      // HFI v5
    FOC_SENSOR_MODE_INDUCTANCE = 9,  // 基于电感的无传感器
};
```

### 5.2 传感器模式特性对比

| 模式 | 零速力矩 | 最高速度 | 复杂度 | 需要传感器 | 适用场景 |
|------|----------|----------|--------|-----------|----------|
| Sensorless | 无 | 极高 | 低 | 无 | 风扇、螺旋桨、高速应用 |
| Hall | 有（粗糙） | 高 | 低 | 3 霍尔 | 低成本电动车、滑板 |
| Encoder | 有（精确） | 高 | 中 | ABI/SPI 编码器 | 精密定位、机器人 |
| HFI | 有 | 中 | 高 | 无（需凸极电机） | 低速大扭矩（无传感器） |
| HFI + Sensorless | 有 | 极高 | 最高 | 无（需凸极电机） | 全速度范围无传感器 |

---

## 6. 检测通信协议详解

### 6.1 完整检测状态机

```
   ┌─────────┐
   │  IDLE   │ ← 初始状态
   └────┬────┘
        │ COMM_SET_DETECT
        ▼
   ┌─────────┐
   │ DETECTING│ ← 检测进行中
   └────┬────┘
        │
        ├──→ COMM_DETECT_MOTOR_R_L (R/L 检测完成)
        │         │
        │         ▼
        │    检查结果 → 有效：Apply
        │              → 无效：重试或报告错误
        │
        ├──→ COMM_DETECT_MOTOR_FLUX_LINKAGE (磁链检测完成)
        │         │
        │         ▼
        │    检查结果 → 有效：Apply
        │              → 无效：重试或报告错误
        │
        ├──→ COMM_DETECT_ENCODER (编码器检测完成)
        │         │
        │         ▼
        │    设置编码器偏移和方向
        │
        └──→ COMM_DETECT_HALL_FOC (霍尔检测完成)
                  │
                  ▼
             设置霍尔表
```

### 6.2 检测超时与重试

```cpp
class DetectionManager : public QObject {
    Q_OBJECT

public:
    enum DetectionState {
        IDLE,
        DETECTING_R_L,
        DETECTING_FLUX_LINKAGE,
        DETECTING_ENCODER,
        DETECTING_HALL,
        DETECTION_COMPLETE,
        DETECTION_FAILED
    };

    void startRLDetection(float current) {
        mState = DETECTING_R_L;
        mRetryCount = 0;
        mCurrentParam = current;

        // 设置超时
        QTimer::singleShot(mRLTimeout, this, [this]() {
            if (mState == DETECTING_R_L) {
                onDetectionTimeout();
            }
        });

        mCommands->setDetect(DETECT_MODE_R_L, current, 0, 0, 0.05);
    }

private slots:
    void onDetectionTimeout() {
        if (mRetryCount < MAX_RETRIES) {
            mRetryCount++;
            qDebug() << "Detection timeout, retry" << mRetryCount;
            mCommands->setDetect(mCurrentMode, mCurrentParam, 0, 0, 0.05);
        } else {
            mState = DETECTION_FAILED;
            emit detectionFailed("Timeout after " + QString::number(MAX_RETRIES) + " retries");
        }
    }

    void onRLDetectionResult(DETECT_MOTOR_R_L result) {
        if (DetectionValidator::validateResistance(result.resistance) &&
            DetectionValidator::validateInductance(result.inductance)) {

            // 自动计算 PI 参数
            double kp = DetectionValidator::calculateCurrentKp(result.inductance);
            double ki = DetectionValidator::calculateCurrentKi(result.resistance);

            emit detectionStepComplete(DETECTING_R_L, result, kp, ki);

            // 自动进入下一步
            mState = DETECTING_FLUX_LINKAGE;
            mCommands->setDetect(DETECT_MODE_FLUX_LINKAGE, mCurrentParam, 600, 2000, 0.5);
        } else {
            onDetectionTimeout();
        }
    }

private:
    DetectionState mState = IDLE;
    DetectionState mCurrentMode;
    int mRetryCount = 0;
    float mCurrentParam = 5.0;
    static const int MAX_RETRIES = 3;
    int mRLTimeout = 10000;  // 10 秒
    int mFluxLinkageTimeout = 60000;  // 60 秒
    Commands *mCommands;
};
```

---

## 7. 检测向导 UI 设计

### 7.1 向导式 UI 流程

```
┌──────────────────────────────────────────────────┐
│             FOC 设置向导 (Wizard Mode)             │
├──────────────────────────────────────────────────┤
│                                                  │
│  Page 0: Welcome                                 │
│  ┌────────────────────────────────────────┐     │
│  │  Welcome to FOC Setup Wizard           │     │
│  │  This wizard will guide you through:   │     │
│  │  ☑ Motor Resistance & Inductance       │     │
│  │  ☑ Flux Linkage                        │     │
│  │  ☐ Encoder Calibration (if present)    │     │
│  │  ☐ Hall Sensor Detection (if present)  │     │
│  │                                        │     │
│  │  [Next >]                              │     │
│  └────────────────────────────────────────┘     │
│                                                  │
│  Page 1: R & L Detection                        │
│  ┌────────────────────────────────────────┐     │
│  │  Step 1: Measure Resistance & Inductance│     │
│  │                                        │     │
│  │  Detection Current: [5.0] A            │     │
│  │  ⚠ Motor must remain stationary        │     │
│  │                                        │     │
│  │  Status: ● Detecting...                │     │
│  │  Progress: [████████░░] 80%            │     │
│  │                                        │     │
│  │  Results:                              │     │
│  │    R = 0.152 Ω                         │     │
│  │    L = 0.000045 H (45 μH)              │     │
│  │                                        │     │
│  │  [< Back]  [Next >]                    │     │
│  └────────────────────────────────────────┘     │
│                                                  │
│  Page 2: Flux Linkage Detection                 │
│  ┌────────────────────────────────────────┐     │
│  │  Step 2: Measure Flux Linkage          │     │
│  │                                        │     │
│  │  Target ERPM: [600] - [2000]           │     │
│  │  ⚠ Motor will spin! Remove load!       │     │
│  │                                        │     │
│  │  Status: ⬤ Spinning... (1200 ERPM)     │     │
│  │                                        │     │
│  │  Results:                              │     │
│  │    λ = 0.0234 Wb                       │     │
│  │    Observer Gain = 1.8 (⚠ High! Halve?)│     │
│  │                                        │     │
│  │  [< Back]  [Apply & Next >]            │     │
│  └────────────────────────────────────────┘     │
│                                                  │
│  Page 3: Summary & Apply                       │
│  ┌────────────────────────────────────────┐     │
│  │  Detection Summary                     │     │
│  │                                        │     │
│  │  Resistance:  0.152 Ω                  │     │
│  │  Inductance:  0.000045 H               │     │
│  │  Flux Linkage: 0.0234 Wb               │     │
│  │                                        │     │
│  │  Derived Parameters:                   │     │
│  │  Current Kp: 0.045 ← L × 1000          │     │
│  │  Current Ki: 152.0 ← R × 1000          │     │
│  │  Observer Gain: 0.9 ← 1e-3 / λ² / 2    │     │
│  │                                        │     │
│  │  ☑ Apply parameters to RAM             │     │
│  │  ☑ Write parameters to Flash           │     │
│  │                                        │     │
│  │  [< Back]  [Finish]                    │     │
│  └────────────────────────────────────────┘     │
└──────────────────────────────────────────────────┘
```

### 7.2 向导实现框架

```cpp
class SetupWizardMotor : public QWizard {
    Q_OBJECT

public:
    enum PageId {
        PAGE_WELCOME = 0,
        PAGE_RL_DETECTION = 1,
        PAGE_FLUX_LINKAGE = 2,
        PAGE_ENCODER = 3,
        PAGE_HALL = 4,
        PAGE_SUMMARY = 5
    };

    SetupWizardMotor(VescInterface *vescIf, QWidget *parent = nullptr) {
        mVescIf = vescIf;

        // 添加页面
        addPage(new WelcomePage(this));
        addPage(new RLDetectionPage(mVescIf, this));
        addPage(new FluxLinkagePage(mVescIf, this));
        addPage(new EncoderDetectionPage(mVescIf, this));
        addPage(new HallDetectionPage(mVescIf, this));
        addPage(new SummaryPage(this));

        setWindowTitle("FOC Motor Setup Wizard");
        setWizardStyle(QWizard::ModernStyle);

        connect(this, &QWizard::currentIdChanged,
                this, &SetupWizardMotor::onPageChanged);
    }

private:
    VescInterface *mVescIf;
};
```

---

## 8. 检测结果验证

### 8.1 自动验证规则

```cpp
struct DetectionQuality {
    enum Level { EXCELLENT, GOOD, ACCEPTABLE, POOR, FAILED };

    static Level assessResistance(double R, double stdDev) {
        if (stdDev / R < 0.02) return EXCELLENT;  // <2% 变异
        if (stdDev / R < 0.05) return GOOD;       // <5% 变异
        if (stdDev / R < 0.10) return ACCEPTABLE;  // <10% 变异
        if (stdDev / R < 0.20) return POOR;        // <20% 变异
        return FAILED;
    }

    static Level assessInductance(double L, double stdDev) {
        // 电感测量通常比电阻噪声大
        if (stdDev / L < 0.05) return EXCELLENT;
        if (stdDev / L < 0.10) return GOOD;
        if (stdDev / L < 0.20) return ACCEPTABLE;
        if (stdDev / L < 0.30) return POOR;
        return FAILED;
    }

    static Level assessFluxLinkage(double lambda, double openLoopLambda) {
        // 磁链闭环/开环比率应接近 1.0
        double ratio = lambda / openLoopLambda;
        if (ratio > 0.90 && ratio < 1.10) return EXCELLENT;
        if (ratio > 0.80 && ratio < 1.20) return GOOD;
        if (ratio > 0.60 && ratio < 1.40) return ACCEPTABLE;
        return POOR;
    }
};
```

### 8.2 常见检测异常

| 异常 | 可能原因 | 解决方案 |
|------|----------|----------|
| R 检测值过高 | 连接不良、细线、额外的接触电阻 | 检查接线、重新插拔连接器 |
| L 检测值为 0 | 短路或检测失败 | 检查相间绝缘 |
| λ 为负值 | 相位滤波器干扰 | 禁用相位滤波器后重新检测 |
| λ 检测值过低 | 电机转速不够 | 降低负载、增大检测电流 |
| Observer Gain > 1.0 | 正常运行（某些电机设计） | 手动减半 |
| 检测电流不足 | 大电机需要更大的检测电流 | 增大到 10A（不超过） |
| 电机振动/噪声 | 检测电流过大 | 降低检测电流 |
| 电阻检测不收敛 | 电机未锁定 | 增大 Id、检查编码器（如有） |

---

## 9. 故障排查指南

### 9.1 检测失败诊断流程

```
检测失败
    │
    ├── 电机不旋转？
    │   ├── 检查电池连接和电压
    │   ├── 检查相线连接（3 根线连接到正确端子）
    │   ├── 检查固件版本是否匹配硬件
    │   └── 检查故障码（是否有 DRV_FAULT？）
    │
    ├── 检测结果异常？
    │   ├── R 异常 → 检查接线、相线是否松动
    │   ├── L 异常 → 检查是否有匝间短路
    │   └── λ 异常 → 检查是否带负载旋转
    │
    ├── 霍尔/编码器检测失败？
    │   ├── 检查传感器供电（3.3V/5V）
    │   ├── 用示波器检查信号
    │   ├── 检查上拉/下拉电阻配置
    │   └── 检查 SPI 引脚上的滤波电容（可能需要移除）
    │
    └── 检测超时？
        ├── 增大检测电流（最大 10A）
        ├── 增大超时时间
        └── 检查通信是否正常（COMM_ALIVE 是否响应？）
```

### 9.2 传感器故障排查

#### 霍尔传感器

```cpp
// 手动测试霍尔传感器
void testHallSensors() {
    // 读取霍尔端口状态（通过 COMM_GET_VALUES 或专用命令）
    // 手动旋转电机
    // 验证 3 位输出在 1-6 之间循环
    // 如果某位始终为 0 或 1：该传感器损坏或接线错误
}
```

#### SPI 编码器

```cpp
// SPI 编码器诊断
void diagnoseSpiEncoder() {
    // 1. 检查电源：3.3V 或 5V（取决于编码器规格）
    // 2. 检查 SPI 信号完整性（示波器）
    //    - SCK: 期望频率 > 1 MHz
    //    - MISO: 在 SCK 沿后有效数据
    //    - CS: 低有效，帧周期的宽度
    // 3. 读取原始 SPI 数据
    //    - AS5047P: 读取 0x3FFF 地址（角度寄存器）
    //    - 验证奇偶校验位
    // 4. 手动旋转电机，验证角度在 0-360°之间完整变化
}
```

---

## 10. STM32G4 项目实现指南

### 10.1 检测架构设计

为 STM32G4_FOC_template 设计的电机检测架构：

```cpp
// ===== stm32g4_detection.h =====

// 检测参数配置
struct DetectionConfig {
    float detect_current = 2.0f;        // 检测电流 [A]
    float detect_duty = 0.05f;         // 检测占空比
    float erpm_min = 600.0f;           // 磁链检测最低转速
    float erpm_max = 2000.0f;          // 磁链检测最高转速
    uint32_t timeout_ms = 10000;       // 超时 [ms]
    uint32_t settle_ms = 2000;         // 稳定时间 [ms]
};

// 检测结果
struct DetectionResult {
    // R/L 结果
    float phase_resistance;            // 相电阻 [Ω]
    float phase_inductance;            // 相电感 [H]

    // 磁链结果
    float flux_linkage;                // 磁链 [Wb]

    // 推导参数
    float current_kp;                  // 电流环 Kp
    float current_ki;                  // 电流环 Ki
    float observer_gain;               // 观测器增益

    // 编码器结果
    float encoder_offset;              // 编码器偏移 [度]
    int encoder_direction;             // 方向 (+1 / -1)
    bool encoder_valid;

    // 霍尔结果
    uint8_t hall_table[8];            // 霍尔表
    bool hall_valid;

    // 质量评估
    DetectionQuality quality;
};

// 检测引擎
class DetectionEngine {
public:
    // 启动各类型检测
    void startResistanceDetection(float current);
    void startInductanceDetection(float current);
    void startFluxLinkageDetection(float current, float erpm_min, float erpm_max);
    void startEncoderDetection(float current);
    void startHallDetection(float current);

    // 全自动检测序列
    void startFullAutoDetection(const DetectionConfig &config);

    // 质量评估
    DetectionQuality assessResults(const DetectionResult &result);

signals:
    void detectionProgress(int step, int total, const QString &status);
    void detectionStepComplete(int step, const QVariant &data);
    void detectionComplete(const DetectionResult &result);
    void detectionFailed(int step, const QString &error);

private:
    DetectionState mState = IDLE;
    DetectionConfig mConfig;
    DetectionResult mResult;
};
```

### 10.2 STM32G4 固件端检测实现要点

```c
// STM32G4 固件端：FOC 参数检测函数框架
// file: detection.c

#include "detection.h"
#include "foc.h"
#include "current_sense.h"

// ===== 电阻检测 =====
float detect_phase_resistance(float current_ref, uint32_t settle_ms) {
    float vd_sum = 0.0f;
    float id_sum = 0.0f;
    int samples = 0;

    // 注入固定 Id 电流
    foc_set_current(current_ref, 0.0f);  // Id = current_ref, Iq = 0

    // 等待电流稳定
    HAL_Delay(settle_ms);

    // 采样 100 次求平均
    for (int i = 0; i < 100; i++) {
        vd_sum += foc_get_vd();
        id_sum += foc_get_id();
        samples++;
        HAL_Delay(1);  // 1ms 采样间隔
    }

    // 恢复零电流
    foc_set_current(0.0f, 0.0f);

    float vd_avg = vd_sum / samples;
    float id_avg = id_sum / samples;

    // R = Vd / Id
    return (id_avg > 0.001f) ? (vd_avg / id_avg) : 0.0f;
}

// ===== 电感检测 =====
float detect_phase_inductance(float voltage_amp, uint32_t cycles) {
    // 使用高频方波注入
    float L_sum = 0.0f;

    for (int i = 0; i < cycles; i++) {
        // 正向脉冲
        foc_set_voltage(voltage_amp, 0.0f);
        HAL_Delay(1);  // 1ms
        float di_pos = foc_get_id() - id_prev;
        float dt = 1e-3;  // 1ms
        float L_pos = voltage_amp * dt / di_pos;

        // 负向脉冲
        foc_set_voltage(-voltage_amp, 0.0f);
        HAL_Delay(1);
        float di_neg = foc_get_id() - id_prev;
        float L_neg = -voltage_amp * dt / di_neg;

        L_sum += (L_pos + L_neg) / 2.0f;
    }

    return L_sum / cycles;
}

// ===== 磁链检测 =====
float detect_flux_linkage(float current, float target_erpm) {
    // 使用速度环驱动电机到目标 ERPM
    foc_set_speed(target_erpm);

    // 等待速度稳定
    HAL_Delay(3000);

    // 测量 Vq
    float vq = foc_get_vq();
    float speed_rad_s = target_erpm * (2.0f * M_PI / 60.0f)
                        * (motor_poles / 2.0f);

    // 停止电机
    foc_set_current(0.0f, 0.0f);

    // λ = Vq / ω (忽略电阻压降，空载情况下近似)
    return vq / speed_rad_s;
}

// ===== 编码器偏移检测 =====
float detect_encoder_offset(float current) {
    // 锁定转子
    foc_set_current(current, 0.0f);  // 注入 Id, Iq=0 → 转子锁定到 0°

    // 等待稳定
    HAL_Delay(2000);

    // 多次读取编码器角度
    float angle_sum = 0.0f;
    int samples = 100;
    for (int i = 0; i < samples; i++) {
        angle_sum += encoder_read_angle();
        HAL_Delay(10);
    }

    // 恢复零电流
    foc_set_current(0.0f, 0.0f);

    return angle_sum / samples;  // 偏移 = 当前编码器角度
}

// ===== 霍尔表检测 =====
void detect_hall_table(float current, uint8_t *hall_table) {
    // 初始化霍尔表为 255 (无效)
    for (int i = 0; i < 8; i++) {
        hall_table[i] = 255;
    }

    // 使用 Id 电流缓慢旋转转子
    float angle_samples[8] = {0};
    int angle_counts[8] = {0};

    for (int step = 0; step < 3600; step++) {  // 360° / 0.1° = 3600 步
        float electrical_angle = step * 0.1f;  // 0.1° 步进

        // 设置电流矢量角度
        foc_set_current_vector(current, electrical_angle * M_PI / 180.0f);

        HAL_Delay(2);  // 等待转子跟随

        // 读取霍尔状态
        uint8_t hall = read_hall_sensors();  // 3-bit: 0-7

        if (hall > 0 && hall < 7) {  // 有效霍尔码
            angle_samples[hall] += electrical_angle;
            angle_counts[hall]++;
        }
    }

    // 计算平均角度并填充霍尔表
    for (int i = 1; i < 7; i++) {
        if (angle_counts[i] > 10) {  // 采样数足够
            float avg_angle = angle_samples[i] / angle_counts[i];
            hall_table[i] = (uint8_t)(avg_angle * 200.0f / 360.0f);
        }
    }

    foc_set_current(0.0f, 0.0f);  // 停止
}
```

### 10.3 上位机与固件的检测协议

为 STM32G4 项目设计自定义检测协议：

```
请求帧 (PC → MCU):
┌─────┬─────────┬───────────┬──────────┬──────────┐
│ CMD │ DET_MODE│ CURRENT_F │ ERPM_MIN │ ERPM_MAX │
│ u8  │   u8    │   float   │  float   │  float   │
└─────┴─────────┴───────────┴──────────┴──────────┘
  0x20   0=R       [A]         RPM        RPM
         1=L
         2=RL
         3=FLUX
         4=ENCODER
         5=HALL
         6=FULL

响应帧 (MCU → PC):
┌─────┬─────────┬──────────┬──────────┬──────────┬──────┐
│ CMD │ STATUS  │ R_VAL_F  │ L_VAL_F  │ λ_VAL_F  │ ...  │
│ u8  │   u8    │  float   │  float   │  float   │      │
└─────┴─────────┴──────────┴──────────┴──────────┴──────┘
  0x20  0=OK                               更多字段
        1=FAIL
        2=IN_PROGRESS
```

### 10.4 检测 UI 设计建议

对于 STM32G4 上位机，建议实现以下检测界面：

```
┌──────────────────────────────────────────────────────┐
│          STM32G4 Motor Setup Wizard                   │
├──────────────────────────────────────────────────────┤
│                                                      │
│  ╔══════════════════════════════════════════════╗    │
│  ║  Step 1: FOC Parameter Detection            ║    │
│  ║                                              ║    │
│  ║  Detection Current: [2.0] A                  ║    │
│  ║  Target ERPM:      [600] - [2000]           ║    │
│  ║                                              ║    │
│  ║  ┌─ R & L ──────────────────────────┐        ║    │
│  ║  │ Status: [Ready]                  │        ║    │
│  ║  │ R = --- Ω    L = --- H           │        ║    │
│  ║  │                        [Detect ▶]│        ║    │
│  ║  └──────────────────────────────────┘        ║    │
│  ║                                              ║    │
│  ║  ┌─ Flux Linkage ────────────────────┐        ║    │
│  ║  │ Status: [Ready]                  │        ║    │
│  ║  │ λ = --- Wb                       │        ║    │
│  ║  │                        [Detect ▶]│        ║    │
│  ║  └──────────────────────────────────┘        ║    │
│  ║                                              ║    │
│  ║  Derived Parameters:                         ║    │
│  ║  Kp = ---    Ki = ---    ObsGain = ---       ║    │
│  ║                                              ║    │
│  ║  [◀ Back]              [Apply] [Write]       ║    │
│  ╚══════════════════════════════════════════════╝    │
│                                                      │
└──────────────────────────────────────────────────────┘
```

---

## 附录 A: 检测数据结构速查表

| 数据结构 | 命令 ID | 关键字段 | 字节大小 |
|----------|---------|----------|----------|
| DETECT_MOTOR_PARAM | 24 | cycle_int_limit, hall_table[8], hall_res | ~40 |
| DETECT_MOTOR_R_L | 25 | resistance (float32×1e6), inductance (float32×1e6) | ~24 |
| DETECT_MOTOR_FLUX_LINKAGE | 26 | flux_linkage (float32×1e6), flux_linkage_openloop | ~28 |
| DETECT_ENCODER | 27 | offsets[2] (float32×1e6), offsets_ok[2], enc_signal_ok | ~36 |
| DETECT_HALL_FOC | 28 | hall_table[8] (uint8×8), hall_res | ~36 |

## 附录 B: 固件端检测配置

```c
// VESC 固件中的检测配置（conf_general.h）
typedef struct {
    float detect_current;           // 检测电流 [A]
    float detect_min_erpm;          // 磁链检测最低转速
    float detect_max_erpm;          // 磁链检测最高转速
    float detect_max_duty;          // 磁链检测最高占空比
    float detect_low_duty;          // R/L 检测低占空比
    float detect_timeout_r;         // 电阻超时 [s]
    float detect_timeout_l;         // 电感超时 [s]
    float detect_timeout_flux_linkage; // 磁链超时 [s]
    float detect_timeout_encoder;   // 编码器超时 [s]
    float detect_timeout_hall;      // 霍尔超时 [s]
} detect_config_t;
```

---

> **下一文档**：[10_VESC_Firmware_Update_and_Bootloader.md](10_VESC_Firmware_Update_and_Bootloader.md) — 固件更新与 Bootloader 协议

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*
