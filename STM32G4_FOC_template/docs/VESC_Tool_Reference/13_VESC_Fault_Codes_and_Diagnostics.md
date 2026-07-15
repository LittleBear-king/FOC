# VESC 故障码与诊断系统参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 13 |
| **文档主题** | VESC 故障码与诊断系统 |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **日期** | 2026-07-15 |

---

## 目录

1. [故障诊断体系概述](#1-故障诊断体系概述)
2. [完整故障码枚举](#2-完整故障码枚举)
3. [故障码详细说明](#3-故障码详细说明)
4. [实时故障检测机制](#4-实时故障检测机制)
5. [故障响应与恢复策略](#5-故障响应与恢复策略)
6. [终端诊断命令](#6-终端诊断命令)
7. [DRV8302/DRV8301 驱动芯片故障](#7-drv8302drv8301-驱动芯片故障)
8. [故障数据记录与分析](#8-故障数据记录与分析)
9. [上位机故障诊断 UI 设计](#9-上位机故障诊断-ui-设计)
10. [STM32G4 项目故障诊断实现](#10-stm32g4-项目故障诊断实现)

---

## 1. 故障诊断体系概述

### 1.1 故障检测层次

VESC 的故障检测系统分为多个层次：

```
┌──────────────────────────────────────────────────────┐
│                VESC 故障检测层次                       │
├──────────────────────────────────────────────────────┤
│                                                      │
│  Layer 5: 应用层故障                                  │
│  - 用户自定义故障 (LispBM)                            │
│  - 应用程序超时/异常                                  │
│                                                      │
│  Layer 4: 系统级故障                                  │
│  - Flash 数据损坏 (MC 配置, APP 配置)                  │
│  - 看门狗复位                                         │
│  - MCU 欠压                                          │
│                                                      │
│  Layer 3: 传感器故障                                  │
│  - 编码器 SPI 通信故障                                │
│  - 编码器信号异常 (Sin/Cos, 磁铁)                     │
│  - 电流传感器偏移过大                                 │
│  - Resolver 故障 (LOT, DOS, LOS)                      │
│                                                      │
│  Layer 2: 驱动器故障                                  │
│  - DRV8302/DRV8301 芯片故障                          │
│  - 栅极驱动器过压/欠压                                │
│                                                      │
│  Layer 1: 功率级故障                                  │
│  - 过压 (电池/再生制动)                               │
│  - 欠压 (电池耗尽/断线)                               │
│  - 绝对过流 (瞬时大电流)                              │
│  - 过温 FET / 电机                                    │
│  - 相电流不平衡                                       │
│                                                      │
└──────────────────────────────────────────────────────┘
```

### 1.2 故障优先级

| 优先级 | 故障类型 | 响应方式 |
|--------|----------|----------|
| **Critical** | 绝对过流, DRV 故障, 栅极过压 | 立即禁用 PWM，锁定 |
| **High** | 过压, 欠压, 过温 FET | 限制输出，逐步降低功率 |
| **Medium** | 过温电机, 电流传感器故障 | 限制最大电流，告警 |
| **Warning** | Flash 数据损坏, 编码器信号弱 | 告警但允许继续运行 |

---

## 2. 完整故障码枚举

### 2.1 FAULT_CODE 枚举

```c
// datatypes.h - 完整故障码定义
typedef enum {
    FAULT_CODE_NONE = 0,                                    // 无故障
    FAULT_CODE_OVER_VOLTAGE = 1,                            // 过压
    FAULT_CODE_UNDER_VOLTAGE = 2,                           // 欠压
    FAULT_CODE_DRV = 3,                                     // 驱动芯片故障
    FAULT_CODE_ABS_OVER_CURRENT = 4,                        // 绝对过流
    FAULT_CODE_OVER_TEMP_FET = 5,                           // FET 过温
    FAULT_CODE_OVER_TEMP_MOTOR = 6,                         // 电机过温
    FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE = 7,                // 栅极驱动过压
    FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE = 8,               // 栅极驱动欠压
    FAULT_CODE_MCU_UNDER_VOLTAGE = 9,                       // MCU 欠压
    FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET = 10,            // 看门狗复位启动
    FAULT_CODE_ENCODER_SPI = 11,                            // 编码器 SPI 故障
    FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE = 12,     // Sin/Cos 幅值过低
    FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE = 13,     // Sin/Cos 幅值过高
    FAULT_CODE_FLASH_CORRUPTION = 14,                       // Flash 数据损坏
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1 = 15,           // 电流传感器1 偏移过大
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2 = 16,           // 电流传感器2 偏移过大
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3 = 17,           // 电流传感器3 偏移过大
    FAULT_CODE_UNBALANCED_CURRENTS = 18,                    // 相电流不平衡
    FAULT_CODE_BRK = 19,                                    // 制动相关故障
    FAULT_CODE_RESOLVER_LOT = 20,                           // Resolver 跟踪丢失
    FAULT_CODE_RESOLVER_DOS = 21,                           // Resolver 信号退化
    FAULT_CODE_RESOLVER_LOS = 22,                           // Resolver 信号丢失
    FAULT_CODE_FLASH_CORRUPTION_APP_CFG = 23,               // APP 配置损坏
    FAULT_CODE_FLASH_CORRUPTION_MC_CFG = 24,                // MC 配置损坏
    FAULT_CODE_ENCODER_NO_MAGNET = 25,                      // 编码器磁铁未检测到
    FAULT_CODE_ENCODER_MAGNET_TOO_STRONG = 26,              // 编码器磁场过强
    FAULT_CODE_PHASE_FILTER = 27,                           // 相位滤波故障
    FAULT_CODE_ENCODER_FAULT = 28,                          // 通用编码器故障
    FAULT_CODE_LV_OUTPUT_FAULT = 29,                        // 低压输出故障
} mc_fault_code;
```

### 2.2 故障码字符串映射

```cpp
// VESC Tool 中的故障码显示名称
static const QMap<mc_fault_code, QString> faultCodeNames = {
    {FAULT_CODE_NONE,                              "No Fault"},
    {FAULT_CODE_OVER_VOLTAGE,                      "Over Voltage"},
    {FAULT_CODE_UNDER_VOLTAGE,                     "Under Voltage"},
    {FAULT_CODE_DRV,                               "DRV Fault"},
    {FAULT_CODE_ABS_OVER_CURRENT,                  "Absolute Over Current"},
    {FAULT_CODE_OVER_TEMP_FET,                     "FET Over Temperature"},
    {FAULT_CODE_OVER_TEMP_MOTOR,                   "Motor Over Temperature"},
    {FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE,          "Gate Driver Over Voltage"},
    {FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE,         "Gate Driver Under Voltage"},
    {FAULT_CODE_MCU_UNDER_VOLTAGE,                 "MCU Under Voltage"},
    {FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET,       "Watchdog Reset"},
    {FAULT_CODE_ENCODER_SPI,                       "Encoder SPI Error"},
    {FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE,"Encoder Sin/Cos Amplitude Too Low"},
    {FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE,"Encoder Sin/Cos Amplitude Too High"},
    {FAULT_CODE_FLASH_CORRUPTION,                  "Flash Corruption"},
    {FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1,      "Current Sensor 1 High Offset"},
    {FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2,      "Current Sensor 2 High Offset"},
    {FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3,      "Current Sensor 3 High Offset"},
    {FAULT_CODE_UNBALANCED_CURRENTS,               "Unbalanced Phase Currents"},
    {FAULT_CODE_BRK,                               "Brake Fault"},
    {FAULT_CODE_RESOLVER_LOT,                      "Resolver Loss of Tracking"},
    {FAULT_CODE_RESOLVER_DOS,                      "Resolver Degradation of Signal"},
    {FAULT_CODE_RESOLVER_LOS,                      "Resolver Loss of Signal"},
    {FAULT_CODE_FLASH_CORRUPTION_APP_CFG,          "App Config Corruption"},
    {FAULT_CODE_FLASH_CORRUPTION_MC_CFG,           "MC Config Corruption"},
    {FAULT_CODE_ENCODER_NO_MAGNET,                 "Encoder No Magnet"},
    {FAULT_CODE_ENCODER_MAGNET_TOO_STRONG,         "Encoder Magnet Too Strong"},
    {FAULT_CODE_PHASE_FILTER,                      "Phase Filter Fault"},
    {FAULT_CODE_ENCODER_FAULT,                     "Encoder Fault"},
    {FAULT_CODE_LV_OUTPUT_FAULT,                   "Low Voltage Output Fault"},
};
```

---

## 3. 故障码详细说明

### 3.1 FAULT_CODE_OVER_VOLTAGE (1)

```
触发条件: 输入电压 > mcconf.l_max_vin (默认 57V)
严重程度: ⚠ High
常见原因:
  1. 再生制动时电池断开（BMS 保护断开）
  2. 电池电压超过控制器额定值
  3. 外部电源电压过高

检测方式: 硬件 ADC 读取 V_in，软件比较阈值
响应: 停止电机输出，等待电压恢复正常
恢复: 自动恢复（电压降至安全范围后）

固件端检查代码:
  if (v_in > mcconf.l_max_vin) {
      mc_interface_fault_stop(FAULT_CODE_OVER_VOLTAGE);
  }
```

### 3.2 FAULT_CODE_UNDER_VOLTAGE (2)

```
触发条件: 输入电压 < mcconf.l_min_vin (默认 8V)
严重程度: ⚠ High
常见原因:
  1. 电池耗尽
  2. 电池连接松动或断开
  3. 电源电压过低

响应: 停止电机，等待电压恢复
恢复: 自动恢复

固件端检查代码:
  if (v_in < mcconf.l_min_vin && v_in > 0.1) {
      mc_interface_fault_stop(FAULT_CODE_UNDER_VOLTAGE);
  }
```

### 3.3 FAULT_CODE_DRV (3)

```
触发条件: DRV8302/DRV8301 芯片 FAULT 引脚拉低
严重程度: 🔴 Critical
常见原因:
  1. MOSFET 击穿短路
  2. 栅极驱动过流
  3. DRV 芯片 PVDD 或 GVDD 异常
  4. 过温保护 (DRV 芯片内部)
  5. 自举电容故障
  6. 电机相线短路

诊断步骤:
  1. 检查 MOSFET 是否短路（万用表二极管档）
  2. 检查 DRV 芯片供电 (PVDD, GVDD)
  3. 检查自举电容是否完好
  4. 检查相间绝缘
  5. 读取 DRV 故障寄存器（如果有）

DRV8301 故障寄存器位:
  Bit 0: FETLC_OC    - FET 低侧过流
  Bit 1: FETHC_OC    - FET 高侧过流
  Bit 2: FETLB_OC    - FET 低侧 B 过流
  Bit 3: FETHB_OC    - FET 高侧 B 过流
  Bit 4: FETLA_OC    - FET 低侧 A 过流
  Bit 5: FETHA_OC    - FET 高侧 A 过流
  Bit 6: OTW         - 过温警告
  Bit 7: OTSD        - 过温关断
  Bit 8: PVDD_UV     - PVDD 欠压
  Bit 9: GVDD_UV     - GVDD 欠压
  Bit 10: GVDD_OV    - GVDD 过压
  Bit 11: FAULT      - 综合故障

恢复: 需要断电重启或发送 COMM_REBOOT
```

### 3.4 FAULT_CODE_ABS_OVER_CURRENT (4)

```
触发条件: 瞬时相电流 > mcconf.l_abs_current_max
严重程度: 🔴 Critical
常见原因:
  1. 电机堵转
  2. 相线短路
  3. 电流传感器故障
  4. 控制环振荡
  5. 负载突变

故障数据记录:
  - 触发时的电机电流
  - 触发时的滤波电流
  - 触发时的电压
  - 触发时的占空比
  - 触发时的 RPM
  - 触发时的温度

恢复: 锁定，需要发送清除故障命令或重启
```

### 3.5 FAULT_CODE_OVER_TEMP_FET (5) / FAULT_CODE_OVER_TEMP_MOTOR (6)

```
触发条件: FET 温度 > mcconf.l_temp_fet_max (默认 100°C)
         电机温度 > mcconf.l_temp_motor_max (默认 100°C)
严重程度: ⚠ High (FET) / ⚡ Medium (Motor)
常见原因:
  1. 长时间大电流运行
  2. 散热不良
  3. 环境温度过高
  4. MOSFET Rds(on)过高

温度控制策略:
  - 超过阈值: 线性降低最大电流
  - 超过阈值 + 5°C: 停止电机
  - 降低到阈值以下: 逐步恢复

固件端温度限制:
  float temp_fet = get_temp_fet();
  if (temp_fet > mcconf.l_temp_fet_max) {
      float reduction = 1.0 - (temp_fet - mcconf.l_temp_fet_max) / 20.0;
      if (reduction < 0.0) reduction = 0.0;
      current_limit *= reduction;
  }
```

### 3.6 传感器故障码 (11-13, 15-17, 25-28)

```
编码器 SPI 故障 (11):
  - SPI 通信失败（MISO 无响应, CS 不工作）
  - 检查: 接线, 供电, SPI 引脚配置

Sin/Cos 编码器幅值异常 (12-13):
  - Sin²+Cos² 不应随角度变化（理想情况下为常数）
  - 检查: 磁铁距离, 对齐, 安装精度

电流传感器偏移 (15-17):
  - 电流传感器零点偏移过大（上电校准失败）
  - 检查: ADC 参考电压, 传感器供电, 放大器电路

相位不平衡 (18):
  - Ia + Ib + Ic ≠ 0 (超出允许范围)
  - 检查: 相线连接, 电流传感器校准

编码器磁铁问题 (25-26):
  - 无磁铁 (25): 编码器安装不正确或磁铁脱落
  - 磁场过强 (26): 磁铁太靠近芯片, 或使用了更强的磁铁
```

---

## 4. 实时故障检测机制

### 4.1 故障检测函数

```c
// 固件端：主故障检测循环（在 mc_interface 的定时任务中调用）
void mc_interface_fault_detect(void) {
    mc_values *val = &mc_interface_get_values();

    // === 电压检查 ===
    if (val->v_in > mcconf.l_max_vin) {
        mc_interface_fault_stop(FAULT_CODE_OVER_VOLTAGE, false, false);
        return;
    }

    if (val->v_in < mcconf.l_min_vin && val->v_in > 0.1) {
        mc_interface_fault_stop(FAULT_CODE_UNDER_VOLTAGE, false, false);
        return;
    }

    // === 温度检查 ===
    if (val->temp_mos > mcconf.l_temp_fet_max) {
        mc_interface_fault_stop(FAULT_CODE_OVER_TEMP_FET, false, false);
        return;
    }

    if (val->temp_motor > mcconf.l_temp_motor_max) {
        // 电机过温通常只限制输出，不立即停止
        mc_interface_fault_stop(FAULT_CODE_OVER_TEMP_MOTOR, true, false);
    }

    // === 电流检查 ===
    float i_motor_abs = fabsf(val->current_motor);
    if (i_motor_abs > mcconf.l_abs_current_max) {
        mc_interface_fault_stop(FAULT_CODE_ABS_OVER_CURRENT, true, true);
        return;
    }

    // === DRV 检查 ===
    if (drv8301_is_fault()) {
        mc_interface_fault_stop(FAULT_CODE_DRV, true, true);
        return;
    }

    // === 编码器检查 ===
    if (mcconf.foc_sensor_mode == FOC_SENSOR_MODE_ENCODER) {
        if (!encoder_is_healthy()) {
            mc_interface_fault_stop(FAULT_CODE_ENCODER_FAULT, true, false);
        }
    }
}

// 故障停止函数
void mc_interface_fault_stop(mc_fault_code fault, bool delay_lock, bool permanent) {
    // 设置故障码
    m_fault_code = fault;

    // 停止 PWM 输出
    if (!delay_lock) {
        mc_interface_lock();
        mcpwm_foc_stop_pwm();
    }

    // 永久故障：记录并禁止自动恢复
    if (permanent) {
        m_fault_permanent = true;
    }

    // 触发故障回调（通知上位机）
    commands_send_fault(fault);
}
```

### 4.2 上位机端故障接收

```cpp
// VESC Tool 端故障处理
void Commands::processFault(VByteArray &vb) {
    mc_fault_code fault = (mc_fault_code)vb.vbPopFrontInt8();

    // 记录故障时间
    QDateTime faultTime = QDateTime::currentDateTime();

    // 获取当前电机值（故障上下文）
    MC_VALUES context;
    if (mLastValues.vesc_id == mCurrentVescId) {
        context = mLastValues;
    }

    // 添加到故障历史
    mFaultHistory.append({faultTime, fault, context});

    // 触发 UI 告警
    emit faultReceived(fault, context);

    // 严重故障：弹窗告警
    if (isCriticalFault(fault)) {
        emit criticalFault(fault, faultCodeNames[fault]);
    }
}

bool Commands::isCriticalFault(mc_fault_code fault) {
    return fault == FAULT_CODE_ABS_OVER_CURRENT ||
           fault == FAULT_CODE_DRV ||
           fault == FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE;
}
```

---

## 5. 故障响应与恢复策略

### 5.1 恢复策略表

| 故障 | 立即动作 | 恢复条件 | 是否需要重启 |
|------|----------|----------|-------------|
| OVER_VOLTAGE | 停止 PWM | V_in < l_max_vin - 滞后 | 否 |
| UNDER_VOLTAGE | 停止 PWM | V_in > l_min_vin + 滞后 | 否 |
| DRV | 锁定 | N/A | 是 (断电或 COMM_REBOOT) |
| ABS_OVER_CURRENT | 锁定 | N/A | 是 |
| OVER_TEMP_FET | 限制电流 | Temp < l_temp_fet_max - 5°C | 否 |
| OVER_TEMP_MOTOR | 限制电流 | Temp < l_temp_motor_max - 5°C | 否 |
| ENCODER_SPI | 切换到无感模式 | SPI 通信恢复 | 否 |
| FLASH_CORRUPTION | 加载默认配置 | 手动重新写入配置 | 否 (配置层面) |

### 5.2 故障恢复实现

```cpp
// 上位机端：故障恢复逻辑
class FaultRecoveryManager : public QObject {
    Q_OBJECT

public:
    void onFaultReceived(mc_fault_code fault) {
        mActiveFault = fault;
        mFaultTimestamp = QDateTime::currentDateTime();

        switch (fault) {
        case FAULT_CODE_OVER_VOLTAGE:
            // 等待电压下降
            mRecoveryTimer->start(AUTO_RECOVERY_INTERVAL);
            break;

        case FAULT_CODE_OVER_TEMP_FET:
        case FAULT_CODE_OVER_TEMP_MOTOR:
            // 等待温度下降（需要风扇散热）
            mRecoveryTimer->start(TEMP_CHECK_INTERVAL);
            break;

        case FAULT_CODE_DRV:
        case FAULT_CODE_ABS_OVER_CURRENT:
            // 严重故障：需要用户手动干预
            emit criticalFaultRequiresUserAction(fault);
            break;

        case FAULT_CODE_UNDER_VOLTAGE:
            // 等待电压恢复
            mRecoveryTimer->start(AUTO_RECOVERY_INTERVAL);
            break;

        default:
            // 通用恢复尝试
            attemptClearFault();
            break;
        }
    }

private slots:
    void checkRecovery() {
        // 轮询 MC_VALUES 判断恢复条件
        switch (mActiveFault) {
        case FAULT_CODE_OVER_VOLTAGE:
            if (mLastValues.v_in < mMaxVoltage - 2.0) {
                clearFault();
            }
            break;
        case FAULT_CODE_OVER_TEMP_FET:
            if (mLastValues.temp_mos < mMaxTempFet - 5.0) {
                clearFault();
            }
            break;
        // ... 更多恢复条件
        }
    }

    void clearFault() {
        mCommands->sendTerminalCommand("fault_clear");
        mActiveFault = FAULT_CODE_NONE;
        emit faultCleared();
    }
};
```

---

## 6. 终端诊断命令

### 6.1 VESC 终端协议

VESC 固件内置了一个命令行终端，用于调试和诊断。通信通过 `COMM_TERMINAL_CMD`：

```cpp
// 发送终端命令
void Commands::sendTerminalCommand(const QString &cmd) {
    VByteArray vb;
    vb.vbAppendInt8(COMM_TERMINAL_CMD);
    vb.append(cmd.toUtf8());
    vb.append('\0');  // 空终止符
    emit sendPacket(vb);
}

// 接收终端输出（通过 COMM_PRINT）
void Commands::processPrint(VByteArray &vb) {
    QString output = vb.popFrontNullTerminatedString();
    emit printReceived(output);
}
```

### 6.2 常用诊断命令

| 命令 | 说明 | 输出示例 |
|------|------|----------|
| `fault` | 显示当前故障码 | `FAULT_CODE_NONE` |
| `faults` | 显示故障历史 | 列出最近 N 个故障 |
| `fault_clear` | 清除可恢复的故障 | `Fault cleared` |
| `status` | 显示系统状态 | `RPM: 0, Duty: 0.0, V: 48.2, A: 0.0` |
| `temps` | 显示所有温度 | `FET: 35.2°C, Motor: 28.4°C` |
| `adc` | 显示 ADC 原始值 | `ADC1: 2048, ADC2: 2047, ADC3: 2050` |
| `encoder` | 显示编码器状态 | `Position: 180.5°, Offset: 15.2°, OK` |
| `hall` | 显示霍尔传感器 | `H1:1 H2:0 H3:1 = Sector 5` |
| `drv_fault` | 显示 DRV 故障寄存器 | `DRV8301 Fault: 0x0000 (None)` |
| `mem_info` | 显示内存使用 | `Heap: 32KB free, Stack: 8KB` |
| `uptime` | 系统运行时间 | `Uptime: 1h 23m 45s` |
| `conf_read` | 显示当前配置摘要 | 列出所有非默认的配置值 |
| `conf_check` | 验证配置完整性 | `MCCONF: OK, APPCONF: OK` |

---

## 7. DRV8302/DRV8301 驱动芯片故障

### 7.1 DRV8301 详细故障分析

DRV8301 是 VESC 6.x 系列使用的三相栅极驱动芯片，内部包含完善的故障检测：

```
DRV8301 故障检测框图:
┌────────────────────────────────────────┐
│              DRV8301                    │
│  ┌──────────────────────────────┐     │
│  │  Vds 监测 (每个 MOSFET)       │     │
│  │  - 过流检测 (> 设定阈值)      │     │
│  │  - 6 个独立比较器            │     │
│  └──────────────────────────────┘     │
│  ┌──────────────────────────────┐     │
│  │  电源监测                     │     │
│  │  - PVDD: 6-60V 正常          │     │
│  │  - GVDD: 10.5-12.5V 正常     │     │
│  │  - AVDD: 6.5V                │     │
│  │  - DVDD: 3.3V                │     │
│  └──────────────────────────────┘     │
│  ┌──────────────────────────────┐     │
│  │  温度监测                     │     │
│  │  - OTW: 125°C 警告           │     │
│  │  - OTSD: 150°C 关断          │     │
│  └──────────────────────────────┘     │
│  ┌──────────────────────────────┐     │
│  │  Watchdog                     │     │
│  │  - 通信超时自动关闭输出       │     │
│  └──────────────────────────────┘     │
└────────────────────────────────────────┘
```

### 7.2 DRV 故障排查流程

```
DRV 故障 (FAULT_CODE_DRV)
    │
    ├── 1. 读取 DRV 故障寄存器
    │   └── 终端命令: drv_fault
    │
    ├── 2. 分类处理
    │   ├── FET*_OC (过流)
    │   │   ├── 断电检查 MOSFET 是否短路
    │   │   ├── 检查相间/相对电源是否短路
    │   │   └── 如果 MOSFET 完好: 可能是噪声触发
    │   │
    │   ├── PVDD_UV (PVDD 欠压)
    │   │   ├── 检查电池电压
    │   │   ├── 检查电源电容是否完好
    │   │   └── 检查 PVDD 引脚连接
    │   │
    │   ├── GVDD_UV (GVDD 欠压)
    │   │   ├── 检查 GVDD 电容 (22µF MLCC)
    │   │   ├── 检查电荷泵电路
    │   │   └── 可能是芯片损坏
    │   │
    │   ├── GVDD_OV (GVDD 过压)
    │   │   └── 芯片可能损坏（少见）
    │   │
    │   ├── OTW/OTSD (过温)
    │   │   ├── 检查散热
    │   │   ├── 降低开关频率
    │   │   └── 降低电流限制
    │   │
    │   └── FAULT (综合)
    │       └── 检查上述所有可能
    │
    └── 3. 如果持续故障 → 更换 DRV 芯片
```

---

## 8. 故障数据记录与分析

### 8.1 故障日志系统

```cpp
// 故障日志记录
struct FaultLogEntry {
    QDateTime timestamp;           // 故障时间
    mc_fault_code fault_code;      // 故障码
    MC_VALUES context;             // 故障时的电机状态

    // 用于序列化
    QByteArray serialize() const {
        QByteArray data;
        QDataStream stream(&data, QIODevice::WriteOnly);
        stream << timestamp << (int)fault_code
               << context.v_in << context.current_motor
               << context.rpm << context.temp_mos
               << context.temp_motor << context.duty_now;
        return data;
    }

    static FaultLogEntry deserialize(const QByteArray &data) {
        QDataStream stream(data);
        FaultLogEntry entry;
        int fc;
        stream >> entry.timestamp >> fc
               >> entry.context.v_in >> entry.context.current_motor
               >> entry.context.rpm >> entry.context.temp_mos
               >> entry.context.temp_motor >> entry.context.duty_now;
        entry.fault_code = (mc_fault_code)fc;
        return entry;
    }
};

class FaultLogger {
public:
    void recordFault(mc_fault_code fault, const MC_VALUES &context) {
        FaultLogEntry entry;
        entry.timestamp = QDateTime::currentDateTime();
        entry.fault_code = fault;
        entry.context = context;

        mLog.append(entry);

        // 限制日志大小
        while (mLog.size() > MAX_LOG_ENTRIES) {
            mLog.removeFirst();
        }

        // 自动保存到文件
        saveToFile();
    }

    QVector<FaultLogEntry> getFaultHistory(mc_fault_code filter = FAULT_CODE_NONE) const {
        if (filter == FAULT_CODE_NONE) return mLog;

        QVector<FaultLogEntry> filtered;
        for (const auto &entry : mLog) {
            if (entry.fault_code == filter) {
                filtered.append(entry);
            }
        }
        return filtered;
    }

    bool saveToFile(const QString &filename = "fault_log.dat") {
        QFile file(filename);
        if (!file.open(QIODevice::WriteOnly)) return false;

        QDataStream stream(&file);
        stream << (quint32)mLog.size();
        for (const auto &entry : mLog) {
            stream << entry.serialize();
        }
        return true;
    }

private:
    QVector<FaultLogEntry> mLog;
    static const int MAX_LOG_ENTRIES = 1000;
};
```

### 8.2 故障模式分析

```cpp
// 故障趋势分析
class FaultAnalyzer {
public:
    struct FaultStatistics {
        int total_faults;
        QMap<mc_fault_code, int> fault_counts;
        QMap<mc_fault_code, QPair<double, double>> fault_conditions;  // avg temp, avg current
        double mtbf;  // Mean Time Between Faults (小时)
        QVector<QPair<QDateTime, int>> fault_timeline;
    };

    FaultStatistics analyze(const QVector<FaultLogEntry> &history) {
        FaultStatistics stats;
        stats.total_faults = history.size();

        for (const auto &entry : history) {
            stats.fault_counts[entry.fault_code]++;
        }

        // 计算平均无故障时间
        if (history.size() >= 2) {
            qint64 totalMs = history.first().timestamp.msecsTo(history.last().timestamp);
            stats.mtbf = totalMs / (history.size() - 1) / 3600000.0;
        }

        return stats;
    }
};
```

---

## 9. 上位机故障诊断 UI 设计

### 9.1 故障显示面板

```
┌──────────────────────────────────────────────────────┐
│          Fault Diagnostics                             │
├──────────────────────────────────────────────────────┤
│                                                      │
│  Current Status: ● FAULT_CODE_NONE (No Fault)         │
│  ┌──────────────────────────────────────────────┐    │
│  │ ▲ FAULT_CODE_DRV                     12:34:56│    │
│  │   MOSFET overcurrent detected               │    │
│  │   Context: V_in=48.2V, I=85.3A, RPM=3200   │    │
│  │   Recovery: Power cycle required            │    │
│  ├──────────────────────────────────────────────┤    │
│  │ ⚠ FAULT_CODE_OVER_VOLTAGE            11:15:30│    │
│  │   Regenerative braking overvoltage          │    │
│  │   Context: V_in=60.1V, I=-12.3A, RPM=5800   │    │
│  │   Recovery: Auto-recovered at 11:15:32      │    │
│  ├──────────────────────────────────────────────┤    │
│  │ ⚡ FAULT_CODE_OVER_TEMP_FET           10:45:12│    │
│  │   MOSFET temperature exceeded limit         │    │
│  │   Context: Temp=102.3°C, I=45.2A           │    │
│  │   Recovery: Auto-recovered at 10:47:30      │    │
│  └──────────────────────────────────────────────┘    │
│                                                      │
│  Statistics:                                          │
│  ┌──────────────────────────────────────────────┐    │
│  │ Total Faults:    12                           │    │
│  │ Uptime:          3h 45m                       │    │
│  │ MTBF:            18.75 min                    │    │
│  │ Most Common:     OVER_TEMP_FET (5 times)      │    │
│  └──────────────────────────────────────────────┘    │
│                                                      │
│  [Clear Faults] [Export Log] [Clear History]         │
│                                                      │
└──────────────────────────────────────────────────────┘
```

### 9.2 故障通知组件

```cpp
class FaultNotificationWidget : public QWidget {
    Q_OBJECT

public:
    void showFaultNotification(mc_fault_code fault, const QString &description) {
        // 创建浮动通知窗口
        QLabel *icon = new QLabel(getFaultIcon(fault));
        QLabel *title = new QLabel(getFaultTitle(fault));
        QLabel *desc = new QLabel(description);

        // 颜色编码
        QString color;
        switch (getFaultSeverity(fault)) {
        case SEVERITY_CRITICAL: color = "#F44336"; break;  // 红色
        case SEVERITY_HIGH:     color = "#FF9800"; break;  // 橙色
        case SEVERITY_MEDIUM:   color = "#FFEB3B"; break;  // 黄色
        case SEVERITY_WARNING:  color = "#2196F3"; break;  // 蓝色
        }

        setStyleSheet(QString("background-color: %1; border-radius: 8px;").arg(color));
        // 显示动画
        // 5 秒后自动隐藏（非 Critical 故障）
    }

private:
    QString getFaultIcon(mc_fault_code fault) {
        switch (fault) {
        case FAULT_CODE_NONE: return "✅";
        case FAULT_CODE_DRV: case FAULT_CODE_ABS_OVER_CURRENT:
            return "🔴";
        case FAULT_CODE_OVER_VOLTAGE: case FAULT_CODE_UNDER_VOLTAGE:
        case FAULT_CODE_OVER_TEMP_FET: case FAULT_CODE_OVER_TEMP_MOTOR:
            return "⚠️";
        default: return "⚡";
        }
    }
};
```

---

## 10. STM32G4 项目故障诊断实现

### 10.1 固件端故障检测

```c
// STM32G4 FOC 故障检测框架
// file: fault_detect.c

#include "fault_detect.h"
#include "adc.h"
#include "temperature.h"
#include "gate_driver.h"

typedef enum {
    FAULT_G4_NONE = 0,
    FAULT_G4_OVERVOLTAGE = 1,
    FAULT_G4_UNDERVOLTAGE = 2,
    FAULT_G4_OVERCURRENT = 3,
    FAULT_G4_OVERTEMP_FET = 4,
    FAULT_G4_OVERTEMP_MOTOR = 5,
    FAULT_G4_GATE_DRIVER = 6,
    FAULT_G4_CURRENT_SENSOR = 7,
    FAULT_G4_ENCODER = 8,
    FAULT_G4_CAN_COMM = 9,
    FAULT_G4_FLASH_ERROR = 10,
    FAULT_G4_WATCHDOG = 11,
} fault_g4_t;

typedef struct {
    fault_g4_t current_fault;
    uint32_t fault_timestamp;
    float fault_voltage;
    float fault_current;
    float fault_temp_fet;
    float fault_temp_motor;
    float fault_rpm;
} fault_context_t;

static fault_context_t g_fault_ctx;

void fault_detect_init(void) {
    g_fault_ctx.current_fault = FAULT_G4_NONE;
}

fault_g4_t fault_detect_run(float v_bus, float i_motor, float temp_fet,
                             float temp_motor, float rpm) {
    // 电压检查
    if (v_bus > CONFIG_MAX_VOLTAGE) {
        g_fault_ctx.current_fault = FAULT_G4_OVERVOLTAGE;
        goto fault;
    }
    if (v_bus < CONFIG_MIN_VOLTAGE && v_bus > 1.0f) {
        g_fault_ctx.current_fault = FAULT_G4_UNDERVOLTAGE;
        goto fault;
    }

    // 电流检查
    if (fabsf(i_motor) > CONFIG_ABS_MAX_CURRENT) {
        g_fault_ctx.current_fault = FAULT_G4_OVERCURRENT;
        goto fault;
    }

    // 温度检查
    if (temp_fet > CONFIG_MAX_TEMP_FET) {
        g_fault_ctx.current_fault = FAULT_G4_OVERTEMP_FET;
        goto fault;
    }
    if (temp_motor > CONFIG_MAX_TEMP_MOTOR) {
        g_fault_ctx.current_fault = FAULT_G4_OVERTEMP_MOTOR;
        goto fault;
    }

    // 栅极驱动检查
    if (gate_driver_is_fault()) {
        g_fault_ctx.current_fault = FAULT_G4_GATE_DRIVER;
        goto fault;
    }

    return FAULT_G4_NONE;

fault:
    // 记录故障上下文
    g_fault_ctx.fault_timestamp = HAL_GetTick();
    g_fault_ctx.fault_voltage = v_bus;
    g_fault_ctx.fault_current = i_motor;
    g_fault_ctx.fault_temp_fet = temp_fet;
    g_fault_ctx.fault_temp_motor = temp_motor;
    g_fault_ctx.fault_rpm = rpm;

    // 停止 PWM
    motor_stop();

    // 发送故障通知到上位机
    comm_send_fault(g_fault_ctx.current_fault, &g_fault_ctx);

    return g_fault_ctx.current_fault;
}
```

### 10.2 上位机端故障协议

```
// 自定义故障协议（上位机 ↔ STM32G4）
//
// 故障通知帧 (STM32 → PC):
// ┌─────┬──────┬────────────┬─────────────┬──────────┬─────────────┬──────┐
// │ CMD │ FAULT│ VOLTAGE_F  │ CURRENT_F   │ TEMP_FET │ TEMP_MOTOR  │ RPM  │
// │ u8  │  u8  │  float     │   float     │  float   │   float     │float │
// │0x30 │ code │  [V]       │    [A]      │   [°C]   │    [°C]     │[ERPM]│
// └─────┴──────┴────────────┴─────────────┴──────────┴─────────────┴──────┘

// 清除故障帧 (PC → STM32):
// ┌─────┬──────┐
// │ CMD │ CMD  │
// │ u8  │  u8  │
// │0x31 │ 0x00 │
// └─────┴──────┘
```

### 10.3 上位机故障处理类

```cpp
class G4FaultManager : public QObject {
    Q_OBJECT

public:
    struct G4FaultInfo {
        uint8_t code;
        QString name;
        QString description;
        FaultSeverity severity;
        bool requiresRestart;
    };

    static const QVector<G4FaultInfo>& faultTable() {
        static QVector<G4FaultInfo> table = {
            {0,  "NONE",            "No fault",                           SEV_NONE,    false},
            {1,  "OVERVOLTAGE",     "Bus voltage too high",              SEV_HIGH,    false},
            {2,  "UNDERVOLTAGE",    "Bus voltage too low",               SEV_HIGH,    false},
            {3,  "OVERCURRENT",     "Absolute overcurrent detected",     SEV_CRITICAL, true},
            {4,  "OVERTEMP_FET",    "MOSFET over temperature",           SEV_HIGH,    false},
            {5,  "OVERTEMP_MOTOR",  "Motor over temperature",            SEV_MEDIUM,  false},
            {6,  "GATE_DRIVER",     "Gate driver chip fault",            SEV_CRITICAL, true},
            {7,  "CURRENT_SENSOR",  "Current sensor offset too high",    SEV_MEDIUM,  true},
            {8,  "ENCODER",         "Encoder communication error",       SEV_MEDIUM,  false},
            {9,  "CAN_COMM",        "CAN bus communication lost",        SEV_WARNING, false},
            {10, "FLASH_ERROR",     "Flash storage corrupted",           SEV_WARNING, true},
            {11, "WATCHDOG",        "System watchdog reset occurred",    SEV_WARNING, false},
        };
        return table;
    }

    void processFaultPacket(const QByteArray &data) {
        // 解析故障数据包
        struct {
            uint8_t cmd_id;
            uint8_t fault_code;
            float voltage;
            float current;
            float temp_fet;
            float temp_motor;
            float rpm;
        } fault_pkt;

        memcpy(&fault_pkt, data.constData(), sizeof(fault_pkt));

        auto info = faultTable()[fault_pkt.fault_code];

        // 通知 UI
        emit faultOccurred(fault_pkt.fault_code, info.name, info.severity);

        // 严重故障自动记录
        if (info.severity == SEV_CRITICAL) {
            mFaultLogger.recordFault(fault_pkt.fault_code, fault_pkt.voltage,
                                     fault_pkt.current, fault_pkt.temp_fet);
        }
    }

    void clearFault() {
        QByteArray cmd;
        cmd.append((char)0x31);  // CMD_CLEAR_FAULT
        cmd.append((char)0x00);
        emit sendCommand(cmd);
    }

signals:
    void faultOccurred(uint8_t code, const QString &name, FaultSeverity severity);
    void sendCommand(const QByteArray &cmd);

private:
    FaultLogger mFaultLogger;
};
```

---

## 附录 A: 故障码速查卡

| Code | 名称 | 严重程度 | 自动恢复 | 需要重启 |
|------|------|---------|----------|---------|
| 0 | NONE | - | - | - |
| 1 | OVER_VOLTAGE | ⚠ High | ✅ | ❌ |
| 2 | UNDER_VOLTAGE | ⚠ High | ✅ | ❌ |
| 3 | DRV | 🔴 Critical | ❌ | ✅ |
| 4 | ABS_OVER_CURRENT | 🔴 Critical | ❌ | ✅ |
| 5 | OVER_TEMP_FET | ⚠ High | ✅ | ❌ |
| 6 | OVER_TEMP_MOTOR | ⚡ Medium | ✅ | ❌ |
| 7 | GATE_DRIVER_OVER_VOLTAGE | 🔴 Critical | ❌ | ✅ |
| 8 | GATE_DRIVER_UNDER_VOLTAGE | 🔴 Critical | ❌ | ✅ |
| 9 | MCU_UNDER_VOLTAGE | ⚠ High | ✅ | ❌ |
| 10 | WATCHDOG_RESET | 🔵 Warning | ✅ | ❌ |
| 11 | ENCODER_SPI | ⚡ Medium | ✅ | ❌ |
| 12 | ENCODER_SINCOS_LOW | ⚡ Medium | ❌ | ❌ |
| 13 | ENCODER_SINCOS_HIGH | ⚡ Medium | ❌ | ❌ |
| 14 | FLASH_CORRUPTION | 🔵 Warning | ❌ | ❌ |
| 15-17 | CURRENT_SENSOR_X | ⚡ Medium | ❌ | ✅ |
| 18 | UNBALANCED_CURRENTS | ⚠ High | ❌ | ❌ |
| 20-22 | RESOLVER_* | ⚡ Medium | ❌ | ❌ |
| 23-24 | FLASH_CORRUPTION_* | 🔵 Warning | ❌ | ❌ |
| 25-26 | ENCODER_MAGNET_* | 🔵 Warning | ❌ | ❌ |
| 27 | PHASE_FILTER | ⚠ High | ❌ | ❌ |
| 28 | ENCODER_FAULT | ⚡ Medium | ✅ | ❌ |
| 29 | LV_OUTPUT_FAULT | ⚠ High | ❌ | ❌ |

---

> **下一文档**: [14_Building_Upper_Computer_for_STM32G4.md](14_Building_Upper_Computer_for_STM32G4.md) — STM32G4 上位机完整设计指南

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*
