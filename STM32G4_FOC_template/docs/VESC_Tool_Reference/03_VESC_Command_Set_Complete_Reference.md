# VESC 命令集完全参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 03 |
| **文档主题** | VESC COMM_PACKET_ID 命令集完全参考 |
| **适用版本** | VESC Firmware 6.06 / datatypes.h / commands.h |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **作者** | BearKing |
| **日期** | 2026-07-15 |

---

## 目录

1. [命令系统概述](#1-命令系统概述)
2. [VByteArray 序列化格式参考](#2-vbytearray-序列化格式参考)
3. [浮点缩放参考表](#3-浮点缩放参考表)
4. [系统命令详解](#4-系统命令详解)
5. [控制命令详解](#5-控制命令详解)
6. [配置命令详解](#6-配置命令详解)
7. [数据获取命令详解](#7-数据获取命令详解)
8. [检测/标定命令详解](#8-检测标定命令详解)
9. [CAN 总线命令详解](#9-can-总线命令详解)
10. [自定义/扩展命令详解](#10-自定义扩展命令详解)
11. [C 数据结构定义参考](#11-c-数据结构定义参考)
12. [Python 实现示例](#12-python-实现示例)
13. [Qt/C++ 实现示例](#13-qtc-实现示例)

---

## 1. 命令系统概述

### 1.1 协议层次

VESC 通信协议的命令层（Command Layer）是位于帧层（Packet Layer）之上的应用协议层。每个命令都对应一个 `COMM_PACKET_ID` 枚举值（单字节），在请求/响应数据包中作为第一个字节传输。

```
帧格式 (Packet Layer):
┌─────┬──────────┬──────────┬──────────┐
│ 0x02│  长度    │  载荷     │ CRC16   │
│     │ (1-2字节)│ (N字节)  │ (2字节) │
└─────┴──────────┴──────────┴──────────┘

其中 载荷 的第一个字节就是 COMM_PACKET_ID
```

### 1.2 命令分类

VESC 命令按功能分为以下类别：

| 类别 | ID 范围 | 说明 |
|------|---------|------|
| **系统命令** | 0-4, 29-34 | 固件管理、心跳、版本查询、终端、转发 |
| **控制命令** | 5-12 | 电机实时控制（占空比、电流、转速、位置、刹车、舵机）|
| **配置命令** | 13-18 | 读写电机和应用配置参数 |
| **数据获取** | 4, 19-23, 31-33, 49 | 实时遥测、采样数据、输入状态、IMU 数据 |
| **检测/标定** | 11, 24-28 | 电机参数自动检测、编码器/霍尔标定 |
| **CAN 命令** | 34, 53, 57 | CAN 总线转发、PING、BMS 配置 |
| **自定义/扩展** | 36-48, 50-52, 54-56 | 应用自定义数据、统计、LispBM 脚本、QML 管理 |

### 1.3 通信模式

VESC 命令使用三种通信模式：

**模式一：请求-响应（Request-Response）**
```
PC → VESC: [COMMAND_ID] [参数...]
VESC → PC: [COMMAND_ID] [数据...]
```
客户端发送命令 ID 和参数，固件处理后返回响应。如 COMM_FW_VERSION, COMM_GET_VALUES。

**模式二：单向指令（Command Only）**
```
PC → VESC: [COMMAND_ID] [参数...]
VESC → PC: (无响应，或只有错误时回复)
```
固件执行命令但不返回数据。如 COMM_SET_DUTY, COMM_SET_CURRENT。

**模式三：主动推送（Unsolicited）**
```
VESC → PC: [COMMAND_ID] [数据...]
```
固件主动发送数据，无需 PC 请求。如 COMM_PRINT, COMM_ROTOR_POSITION。

### 1.4 命令生命周期

```
PC 端发送:
  1. 构造 VByteArray
  2. vbAppendInt8(COMMAND_ID)
  3. 根据命令需求添加参数
  4. 发送到 Packet 层封装为帧
  5. 传输到 VESC

VESC 端处理:
  1. 从帧中提取载荷
  2. 读取第一个字节作为命令 ID
  3. switch 分发到对应处理函数
  4. 解析参数
  5. 执行操作
  6. 如需要构造响应并发送回 PC
```

### 1.5 COMM_PACKET_ID 完整枚举

```c
typedef enum {
    // === 系统命令 (0-4, 29-34) ===
    COMM_FW_VERSION                 = 0,
    COMM_JUMP_TO_BOOTLOADER         = 1,
    COMM_ERASE_NEW_APP              = 2,
    COMM_WRITE_NEW_APP_DATA         = 3,
    COMM_GET_VALUES                 = 4,
    COMM_SET_DUTY                   = 5,
    COMM_SET_CURRENT                = 6,
    COMM_SET_CURRENT_BRAKE          = 7,
    COMM_SET_RPM                    = 8,
    COMM_SET_POS                    = 9,
    COMM_SET_HANDBRAKE              = 10,
    COMM_SET_DETECT                 = 11,
    COMM_SET_SERVO_POS              = 12,
    COMM_SET_MCCONF                 = 13,
    COMM_GET_MCCONF                 = 14,
    COMM_GET_MCCONF_DEFAULT         = 15,
    COMM_SET_APPCONF                = 16,
    COMM_GET_APPCONF                = 17,
    COMM_GET_APPCONF_DEFAULT        = 18,
    COMM_SAMPLE_PRINT               = 19,
    COMM_TERMINAL_CMD               = 20,
    COMM_PRINT                      = 21,
    COMM_ROTOR_POSITION             = 22,
    COMM_EXPERIMENT_SAMPLE          = 23,
    COMM_DETECT_MOTOR_PARAM         = 24,
    COMM_DETECT_MOTOR_R_L           = 25,
    COMM_DETECT_MOTOR_FLUX_LINKAGE  = 26,
    COMM_DETECT_ENCODER             = 27,
    COMM_DETECT_HALL_FOC            = 28,
    COMM_REBOOT                     = 29,
    COMM_ALIVE                      = 30,
    COMM_GET_DECODED_PPM            = 31,
    COMM_GET_DECODED_ADC            = 32,
    COMM_GET_DECODED_CHUK           = 33,
    COMM_FORWARD_CAN                = 34,
    COMM_SET_CHUCK_DATA             = 35,
    COMM_CUSTOM_APP_DATA            = 36,
    COMM_GET_STATS                  = 37,
    COMM_LISP_READ_CODE            = 38,
    COMM_LISP_WRITE_CODE           = 39,
    COMM_LISP_ERASE_CODE           = 40,
    COMM_LISP_SET_RUNNING          = 41,
    COMM_LISP_GET_STATS            = 42,
    COMM_LISP_PUBLIC               = 43,
    COMM_GET_IMU_DATA              = 49,
    COMM_BMS_SET                   = 50,
    COMM_BMS_GET                   = 51,
    COMM_BMS_SET_BMS               = 52,
    COMM_PING_CAN                  = 53,
    COMM_QML_ERASE                 = 54,
    COMM_QML_WRITE                 = 55,
    COMM_QML_READ                  = 56,
    COMM_SET_BMS                   = 57,
} COMM_PACKET_ID;
```


---

## 2. VByteArray 序列化格式参考

VByteArray 是 VESC 通信协议的核心序列化工具，它扩展了 QByteArray，提供了类型安全的数据追加/弹出方法。所有整数都以**小端序（Little-Endian）**传输。

### 2.1 追加方法（序列化/编码）

```cpp
// --- 整型追加 ---
void vbAppendInt8(qint8 value);      // 1 byte, 有符号 8-bit
void vbAppendUint8(quint8 value);    // 1 byte, 无符号 8-bit
void vbAppendInt16(qint16 value);    // 2 bytes, 有符号 16-bit 小端
void vbAppendUint16(quint16 value);  // 2 bytes, 无符号 16-bit 小端
void vbAppendInt32(qint32 value);    // 4 bytes, 有符号 32-bit 小端
void vbAppendUint32(quint32 value);  // 4 bytes, 无符号 32-bit 小端
void vbAppendInt64(qint64 value);    // 8 bytes, 有符号 64-bit 小端
void vbAppendUint64(quint64 value);  // 8 bytes, 无符号 64-bit 小端

// --- 浮点追加（以定标整数格式传输）---
void vbAppendDouble16(double value, double scale);
    // 将浮点乘以 scale，四舍五入为 int16，追加 2 字节
    // 示例: value=36.5, scale=10.0 -> 365 -> [0x6D, 0x01]

void vbAppendDouble32(double value, double scale);
    // 将浮点乘以 scale，四舍五入为 int32，追加 4 字节
    // 示例: value=15.235, scale=1000.0 -> 15235 -> [0x83, 0x3B, 0x00, 0x00]

void vbAppendDouble64(double value, double scale);
    // 将浮点乘以 scale，四舍五入为 int64，追加 8 字节

// --- 数据块追加 ---
void vbAppendData(const QByteArray &data);
    // 追加: [2字节长度][数据...]
    // 数据长度最大 65535 字节

void vbAppendData(const unsigned char *data, int len);
    // 同上，但使用 C 指针

void vbAppendString(const QString &str);
    // 追加: [2字节长度][UTF-8 字符串数据]
    // 等同于 vbAppendData(str.toUtf8())

// --- 前导追加（偏移数据）---
void vbAppendOffsetFront32(quint32 offset);
    // 将当前数组长度作为 32-bit 值插入到数组最前面
```

### 2.2 弹出方法（反序列化/解码）

```cpp
// --- 整型弹出 ---
qint8  vbPopFrontInt8();
quint8 vbPopFrontUint8();
qint16 vbPopFrontInt16();
quint16 vbPopFrontUint16();
qint32 vbPopFrontInt32();
quint32 vbPopFrontUint32();
qint64 vbPopFrontInt64();
quint64 vbPopFrontUint64();

// --- 浮点弹出（从定标整数还原）---
double vbPopFrontDouble16(double scale);
    // 弹出 2 字节 int16 除以 scale 还原为浮点
    // 示例: 弹出 [0x6D, 0x01], scale=10.0 -> 365 / 10.0 -> 36.5

double vbPopFrontDouble32(double scale);
    // 弹出 4 字节 int32 除以 scale

double vbPopFrontDouble64(double scale);
    // 弹出 8 字节 int64 除以 scale

// --- 数据块弹出 ---
QByteArray vbPopFrontData();
    // 弹出: [2字节长度][数据...] 返回数据部分

QByteArray vbPopFrontDataRemainingBytes();
    // 返回剩余所有字节（不包含长度前缀）

QString vbPopFrontString();
    // 弹出: [2字节长度][UTF-8 字符串]
```

### 2.3 序列化格式速查表

| VByteArray 方法 | 写入字节数 | 字节布局（小端序） |
|----------------|-----------|-------------------|
| vbAppendInt8(v) | 1 | [v] |
| vbAppendUint8(v) | 1 | [v] |
| vbAppendInt16(v) | 2 | [v_lo][v_hi] |
| vbAppendUint16(v) | 2 | [v_lo][v_hi] |
| vbAppendInt32(v) | 4 | [v_lo][v][v][v_hi] |
| vbAppendDouble16(v, s) | 2 | [round(v*s)_lo][round(v*s)_hi] |
| vbAppendDouble32(v, s) | 4 | [round(v*s)_lo][...][...][_hi] |
| vbAppendData(arr) | 2+N | [len_lo][len_hi][data_0][data_1]...[data_N-1] |
| vbAppendString(s) | 2+N | [len_lo][len_hi][UTF-8 bytes...] |

---

## 3. 浮点缩放参考表

VESC 协议使用定标整数来传输浮点数，这种设计节省带宽并避免了浮点精度问题。

### 3.1 标准缩放因子

| 物理量 | 传输类型 | 缩放因子 | 精度 | 范围示例 |
|--------|---------|---------|------|---------|
| 电压 (V) | int16 | x10 (1e1) | 0.1V | 0.0V ~ 3276.7V |
| 温度 (C) | int16 | x10 (1e1) | 0.1C | -3276.8C ~ 3276.7C |
| 占空比 | int16 | x1000 (1e3) | 0.001 | -1.000 ~ 1.000 |
| 电流 (A) | int32 | x1000 (1e3) | 0.001A | -2,147,483.648A ~ 2,147,483.647A |
| 转速 (ERPM) | int32 | x1 | 1 ERPM | -2,147,483,648 ~ 2,147,483,647 |
| 位置 (deg) | int32 | x1000000 (1e6) | 0.000001 deg | 可表示完整多圈旋转 |
| 位置 (rad) | int32 | x1000000 (1e6) | 0.000001 rad | 同上 |
| 角度 (deg) | int16 | x10 (1e1) | 0.1 deg | -3276.8 ~ 3276.7 |
| 安时计 (Ah) | int32 | x10000 (1e4) | 0.0001Ah | -214,748.3648 ~ 214,748.3647 |
| 瓦时计 (Wh) | int32 | x10000 (1e4) | 0.0001Wh | -214,748.3648 ~ 214,748.3647 |
| 时间 (s) | int32 | x1000 (1e3) | 0.001s | -2,147,483.648s ~ 2,147,483.647s |
| duty 控制 | int32 | x100000 (1e5) | 0.00001 | -100000 ~ 100000 (对应 -1.0 ~ 1.0) |
| current 控制 | int32 | x1000 (1e3) | 0.001A | 控制电流值 |
| pos 控制 | int32 | x1000000 (1e6) | 0.000001 deg | 控制位置值 |

### 3.2 编码/解码数学关系

```python
# 编码 (PC -> VESC): float -> scaled integer
scaled_int = round(float_value * scale_factor)

# 解码 (VESC -> PC): scaled integer -> float
float_value = scaled_int / scale_factor

# 示例:
# 电压 36.5V x 10 = 365 -> int16 -> [0x6D, 0x01]
# 电流 15.235A x 1000 = 15235 -> int32 -> [0x83, 0x3B, 0x00, 0x00]
# 占空比 0.75 x 100000 = 75000 -> int32 -> [0xB8, 0x24, 0x01, 0x00]
# 位置 180.5 deg x 1000000 = 180500000 -> int32 -> [0x20, 0xBF, 0x02, 0x0B]
```

### 3.3 缩放因子速查表（按 CMD 分组）

| 命令 | 字段 | 缩放因子 |
|------|------|---------|
| COMM_GET_VALUES | v_in, v_out | 1e1 (x10) |
| COMM_GET_VALUES | temp_mos, temp_motor | 1e1 (x10) |
| COMM_GET_VALUES | current_motor, current_in | 1e2 (x100) |
| COMM_GET_VALUES | duty_now | 1e3 (x1000) |
| COMM_GET_VALUES | rpm | 1 (x1) |
| COMM_GET_VALUES | ah_used, wh_used | 1e4 (x10000) |
| COMM_GET_VALUES | tachometer, tachometer_abs | 1 (x1) |
| COMM_SET_DUTY | duty_cycle | 1e5 (x100000) |
| COMM_SET_CURRENT | current | 1e3 (x1000) |
| COMM_SET_CURRENT_BRAKE | current | 1e3 (x1000) |
| COMM_SET_RPM | rpm | 1 (x1) |
| COMM_SET_POS | position | 1e6 (x1000000) |
| COMM_SET_HANDBRAKE | current | 1e3 (x1000) |
| COMM_SET_SERVO_POS | position | 1e6 (x1000000) |
| COMM_GET_IMU_DATA | roll, pitch, yaw | 1e3 (x1000) |
| COMM_GET_IMU_DATA | accel, gyro | 1e3 (x1000) |



---

## 4. 系统命令详解

### 4.1 COMM_FW_VERSION (0) -- 获取固件版本

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取固件版本号和硬件名称。这是连接后第一个发送的命令，用于协商协议版本。

#### 请求格式

| 字节偏移 | 类型 | 值 | 说明 |
|----------|------|----|------|
| 0 | uint8 | 0x00 (COMM_FW_VERSION) | 命令 ID |

请求总长度: 1 字节（不含帧头尾）

**请求 Hex 示例**:
```
02 01 00 4F 37 03
|  |  |  |   |  +-- 结束字节 (0x03)
|  |  |  |   +----- CRC16 高位 (0x37)
|  |  |  +--------- CRC16 低位 (0x4F)
|  |  +------------ COMM_FW_VERSION (0x00)
|  +--------------- 载荷长度 (1)
+------------------ 起始字节 (0x02)
```

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | COMM_FW_VERSION (0x00) |
| 1 | int32 | 固件版本号 (如 70000 = v7.00) |
| 5 | var | 硬件名称字符串 (可选) |

**响应 Hex 示例** (firmware 7.00 "VESC 100/250"):
```
02 0A 00 10 01 00 00 56 45 53 43 20
31 30 30 2F 32 35 30 25 86 03
```

#### 处理逻辑 (C++)

```cpp
void Commands::processFwVersion(VByteArray &vb) {
    int version = vb.vbPopFrontInt32();
    int major = version / 10000;
    int minor = (version / 100) % 100;
    int patch = version % 100;
    QString hwName;
    if (vb.size() > 0) {
        hwName = vb.vbPopFrontString();
    }
    emit fwVersionReceived(major, minor);
}
```

### 4.2 COMM_JUMP_TO_BOOTLOADER (1) -- 进入 Bootloader

**方向**: 单向指令 (PC -> VESC)
**说明**: 命令固件跳转到 bootloader 模式，用于固件升级。

#### 请求格式

| 字节偏移 | 类型 | 值 | 说明 |
|----------|------|----|------|
| 0 | uint8 | 0x01 | 命令 ID |

请求总长度: 1 字节。无响应。

### 4.3 COMM_ERASE_NEW_APP (2) -- 擦除新应用区

**方向**: 单向指令 (PC -> VESC)
**说明**: 擦除固件升级用的应用存储区域。

#### 请求格式

| 字节偏移 | 类型 | 值 | 说明 |
|----------|------|----|------|
| 0 | uint8 | 0x02 | 命令 ID |

请求总长度: 1 字节。

### 4.4 COMM_WRITE_NEW_APP_DATA (3) -- 写入固件数据块

**方向**: 单向指令 (PC -> VESC)
**说明**: 写入新固件的一个数据块。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x03 (COMM_WRITE_NEW_APP_DATA) |
| 1 | uint32 | 数据偏移地址 |
| 5 | uint16 | 数据长度 |
| 7 | uint8[] | 固件二进制数据 |

### 4.5 COMM_REBOOT (29) -- 重启控制器

**方向**: 单向指令 (PC -> VESC)
**说明**: 重启 VESC 控制器。

#### 请求格式

| 字节偏移 | 类型 | 值 | 说明 |
|----------|------|----|------|
| 0 | uint8 | 0x1D (COMM_REBOOT) | 命令 ID |

### 4.6 COMM_ALIVE (30) -- 心跳/保活

**方向**: 双向 (PC <-> VESC)
**说明**: 心跳命令。PC 定期发送此命令维持连接，VESC 回复以确认存活。

#### 请求格式

| 字节偏移 | 类型 | 值 | 说明 |
|----------|------|----|------|
| 0 | uint8 | 0x1E (COMM_ALIVE) | 命令 ID |

### 4.7 COMM_FORWARD_CAN (34) -- CAN 转发

**方向**: 单向指令 (PC -> VESC)
**说明**: 将命令通过 VESC 转发到 CAN 总线上的其他设备。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x22 (COMM_FORWARD_CAN) |
| 1 | uint32 | CAN ID (目标设备 ID) |
| 5 | uint8[] | CAN 帧数据 |

### 4.8 COMM_PING_CAN (53) -- CAN Ping

**方向**: 请求-响应 (PC -> VESC -> CAN -> VESC -> PC)
**说明**: 检测 CAN 总线上的设备是否在线。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x35 (COMM_PING_CAN) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x35 (COMM_PING_CAN) |
| 1 | uint32 | CAN ID 数量 |
| 5 | uint32[] | 检测到的 CAN ID 列表 |

### 4.9 COMM_SET_BMS (57) -- BMS 设置

**方向**: 单向指令 (PC -> VESC)
**说明**: 配置电池管理系统参数。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x39 (COMM_SET_BMS) |
| 1 | 变长 | BMS 配置数据 |

### 4.10 COMM_PRINT (21) -- 诊断输出

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件主动发送诊断文本。

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x15 (COMM_PRINT) |
| 1 | uint16 | 字符串长度 |
| 3 | char[] | UTF-8 文本字符串 |

**示例** (固件发送 "Hello from VESC"):
```
02 0F 15 00 10 48 65 6C 6C 6F 20 66 72 6F 6D 20 56 45 53 43 D4 5C 03
```

### 4.11 COMM_TERMINAL_CMD (20) -- 终端命令

**方向**: 单向指令 (PC -> VESC)
**说明**: 向 VESC 发送终端命令行。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x14 (COMM_TERMINAL_CMD) |
| 1 | uint16 | 命令字符串长度 |
| 3 | char[] | UTF-8 命令字符串 |

**请求示例** ("help" 命令):
```
02 06 14 00 04 68 65 6C 70 D4 7F 03
```

---

## 5. 控制命令详解

### 5.1 COMM_SET_DUTY (5) -- 设置占空比

**方向**: 单向指令 (PC -> VESC)
**说明**: 设置电机占空比。范围从 -1.0 到 1.0。

#### 请求格式

| 字节偏移 | 类型 | 值/缩放 | 说明 |
|----------|------|---------|------|
| 0 | uint8 | 0x05 (COMM_SET_DUTY) | 命令 ID |
| 1 | int32 | x100000 | 占空比 (-100000 ~ 100000) |

**请求 Hex 示例** (占空比 0.75):
```
02 05 05 B8 24 01 00 B4 F9 03
```

**请求 Hex 示例** (占空比 -0.5):
```
02 05 05 E0 FB FF FF 45 1A 03
```
(-0.5 x 100000 = -50000 = 0xFFFF3CE0, 小端: [0xE0, 0x3C, 0xFF, 0xFF])

### 5.2 COMM_SET_CURRENT (6) -- 设置电流

**方向**: 单向指令 (PC -> VESC)
**说明**: 设置电机电流（安培）。

#### 请求格式

| 字节偏移 | 类型 | 值/缩放 | 说明 |
|----------|------|---------|------|
| 0 | uint8 | 0x06 (COMM_SET_CURRENT) | 命令 ID |
| 1 | int32 | x1000 | 电流值 (A) |

**请求 Hex 示例** (电流 15.0A):
```
02 05 06 98 3A 00 00 F6 25 03
```
(15.0 x 1000 = 15000 = 0x00003A98, 小端: [0x98, 0x3A, 0x00, 0x00])

### 5.3 COMM_SET_CURRENT_BRAKE (7) -- 设置刹车电流

**方向**: 单向指令 (PC -> VESC)
**说明**: 设置刹车电流（安培）。

#### 请求格式

| 字节偏移 | 类型 | 值/缩放 | 说明 |
|----------|------|---------|------|
| 0 | uint8 | 0x07 (COMM_SET_CURRENT_BRAKE) | 命令 ID |
| 1 | int32 | x1000 | 刹车电流值 (A) |

**请求 Hex 示例** (刹车电流 10.0A):
```
02 05 07 10 27 00 00 BA B8 03
```
(10.0 x 1000 = 10000 = 0x00002710, 小端: [0x10, 0x27, 0x00, 0x00])

### 5.4 COMM_SET_RPM (8) -- 设置转速

**方向**: 单向指令 (PC -> VESC)
**说明**: 设置目标电机转速（ERPM）。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x08 (COMM_SET_RPM) |
| 1 | int32 | 目标 ERPM (x1, 无缩放) |

**请求 Hex 示例** (12000 ERPM):
```
02 05 08 E0 2E 00 00 3A 60 03
```
(12000 = 0x00002EE0, 小端: [0xE0, 0x2E, 0x00, 0x00])

### 5.5 COMM_SET_POS (9) -- 设置位置

**方向**: 单向指令 (PC -> VESC)
**说明**: 设置目标位置（度）。

#### 请求格式

| 字节偏移 | 类型 | 值/缩放 | 说明 |
|----------|------|---------|------|
| 0 | uint8 | 0x09 (COMM_SET_POS) | 命令 ID |
| 1 | int32 | x1000000 | 目标位置 (度) |

**请求 Hex 示例** (位置 180.5 度):
```
02 05 09 20 BF 02 0B A1 6B 03
```
(180.5 x 1000000 = 180500000 = 0x0B02BF20, 小端: [0x20, 0xBF, 0x02, 0x0B])

### 5.6 COMM_SET_HANDBRAKE (10) -- 设置手刹电流

**方向**: 单向指令 (PC -> VESC)
**说明**: 设置手刹电流。用于停车制动。

#### 请求格式

| 字节偏移 | 类型 | 值/缩放 | 说明 |
|----------|------|---------|------|
| 0 | uint8 | 0x0A (COMM_SET_HANDBRAKE) | 命令 ID |
| 1 | int32 | x1000 | 手刹电流值 (A) |

### 5.7 COMM_SET_DETECT (11) -- 运行电机检测

**方向**: 单向指令 (PC -> VESC)
**说明**: 启动电机参数自动检测程序。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x0B (COMM_SET_DETECT) |
| 1 | int32 | 检测类型枚举值 |
| 5 | float | 检测参数（可选）|

**检测类型枚举** (mc_detect_type):
```c
typedef enum {
    MCDETECT_TYPE_R_L = 0,
    MCDETECT_TYPE_FLUX_LINKAGE = 1,
    MCDETECT_TYPE_ENCODER = 2,
    MCDETECT_TYPE_ENCODER_HFI = 3,
    MCDETECT_TYPE_HALL = 4,
    MCDETECT_TYPE_HALL_FOC = 5,
    MCDETECT_TYPE_MOTOR_PARAM = 6,
    MCDETECT_TYPE_MOTOR_PARAM_NO_ENCODER = 7,
} mc_detect_type;
```

### 5.8 COMM_SET_SERVO_POS (12) -- 设置舵机位置

**方向**: 单向指令 (PC -> VESC)
**说明**: 控制舵机输出位置。

#### 请求格式

| 字节偏移 | 类型 | 值/缩放 | 说明 |
|----------|------|---------|------|
| 0 | uint8 | 0x0C (COMM_SET_SERVO_POS) | 命令 ID |
| 1 | int16 | x1000000 | 舵机位置 |



---

## 6. 配置命令详解

配置命令用于读写电机控制器配置（MCCONF）和应用配置（APPCONF）。配置数据以 XML 参数格式序列化并添加签名。

### 6.1 COMM_SET_MCCONF (13) -- 写入电机配置

**方向**: 单向指令 (PC -> VESC)
**说明**: 将完整的电机配置参数写入 VESC。配置数据是 XML 参数的二进制序列化结果。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x0D (COMM_SET_MCCONF) |
| 1 | uint32 | 配置数据长度 |
| 5 | uint8[] | 配置数据主体 |
| N+5 | uint16 | CRC16 校验和 |
| N+7 | uint8 | 签名标志 |

配置数据是经 ConfigParams 序列化的二进制参数，每个参数按以下格式编码：
```
参数序列化格式:
[1字节 参数索引][N字节 参数值(根据类型)]
```

**序列化示例** (设置电流限幅 60A):
```
参数 "l_current_max" (索引=42), 类型 double, 值=60.0, scale=1000:
[0x2A] [0xEA, 0x60, 0x00, 0x00]  (60000 = 60.0 x 1000)
```

### 6.2 COMM_GET_MCCONF (14) -- 读取电机配置

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 从 VESC 读取当前电机配置参数。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x0E (COMM_GET_MCCONF) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x0E (COMM_GET_MCCONF) |
| 1 | uint32 | 配置数据长度 |
| 5 | uint8[] | 配置数据 |
| N+5 | uint16 | CRC16 |
| N+7 | uint8 | 签名标志 |

响应载荷通常几千字节（包含数十到上百个参数）。

### 6.3 COMM_GET_MCCONF_DEFAULT (15) -- 读取默认电机配置

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 读取固件内置的默认电机配置参数。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x0F (COMM_GET_MCCONF_DEFAULT) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x0F (COMM_GET_MCCONF_DEFAULT) |
| 1+ | 同 COMM_GET_MCCONF 响应格式 |

### 6.4 COMM_SET_APPCONF (16) -- 写入应用配置

**方向**: 单向指令 (PC -> VESC)
**说明**: 将完整的应用配置参数写入 VESC。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x10 (COMM_SET_APPCONF) |
| 1 | uint32 | 配置数据长度 |
| 5 | uint8[] | 配置数据主体 |
| N+5 | uint16 | CRC16 |
| N+7 | uint8 | 签名标志 |

### 6.5 COMM_GET_APPCONF (17) -- 读取应用配置

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 从 VESC 读取当前应用配置参数。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x11 (COMM_GET_APPCONF) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x11 (COMM_GET_APPCONF) |
| 1+ | 同 COMM_GET_MCCONF 响应格式 |

### 6.6 COMM_GET_APPCONF_DEFAULT (18) -- 读取默认应用配置

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 读取固件内置的默认应用配置。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x12 (COMM_GET_APPCONF_DEFAULT) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x12 (COMM_GET_APPCONF_DEFAULT) |
| 1+ | 同 COMM_GET_APPCONF 响应格式 |

### 6.7 配置序列化/反序列化流程

```
写入 (PC -> VESC):
  ConfigParams::serialize() -> VByteArray:
    for each parameter:
      [1 byte param index]
      [N bytes param value (type-dependent)]
  + [4 bytes CRC]
  + [1 byte signature]
  -> COMM_SET_MCCONF / COMM_SET_APPCONF

读取 (VESC -> PC):
  COMM_GET_MCCONF -> 响应:
    [command_id]
    + ConfigParams::serialize() 数据
    + CRC16
    + 签名

  PC 端: ConfigParams::deserialize()
    -> 按索引匹配参数
    -> 按类型解析值
    -> 验证 CRC 和签名
```

---

## 7. 数据获取命令详解

### 7.1 COMM_GET_VALUES (4) -- 获取实时电机值

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取电机的实时遥测数据，包括电压、电流、转速、温度、占空比、功耗等关键指标。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x04 (COMM_GET_VALUES) |

#### 响应格式 (MC_VALUES)

| 字节偏移 | 类型 | 缩放 | 字段 | 说明 |
|----------|------|------|------|------|
| 0 | uint8 | - | COMM_GET_VALUES (0x04) | 命令 ID |
| 1 | int16 | 1e1 | v_in | 输入电压 (V) |
| 3 | int16 | 1e1 | temp_mos | MOSFET 温度 (degC) |
| 5 | int16 | 1e1 | temp_motor | 电机温度 (degC) |
| 7 | int32 | 1e2 | current_motor | 电机电流 (A) |
| 11 | int32 | 1e2 | current_in | 输入电流 (A) |
| 15 | int16 | 1e3 | duty_now | 当前占空比 |
| 17 | int32 | 1 | rpm | 当前转速 (ERPM) |
| 21 | int16 | 1e1 | v_out | 输出电压 (V) |
| 23 | int16 | 1e3 | amp_hours | 安时计 (Ah) |
| 25 | int16 | 1e3 | amp_hours_charged | 充电安时 (Ah) |
| 27 | int32 | 1e4 | watt_hours | 瓦时计 (Wh) |
| 31 | int32 | 1e4 | watt_hours_charged | 充电瓦时 (Wh) |
| 35 | int32 | 1 | tachometer | 里程计脉冲 |
| 39 | int32 | 1 | tachometer_abs | 绝对里程计 |
| 43 | int8 | - | fault_code | 故障码 (mc_fault_code) |
| 44 | int32 | 1e3 | pid_pos_now | 当前 PID 位置 (度) |
| 48 | int8 | - | controller_id | 控制器 ID |

总响应长度: 49 字节（不含帧头尾）。

**响应 Hex 示例**:
```
02 31 04 AE 14 EE 01 14 03 9C 21
00 00 B0 04 00 00 C2 01 80 1E 00
00 AE 14 08 00 08 00 1C 0F 00 00
38 05 00 00 0B 00 00 00 0B 00 00
00 00 00 00 00 00 00 00 BA 4B 03
```

**解码示例** (使用 Python):
```python
def decode_mc_values(data):
    v_in = struct.unpack('<h', data[1:3])[0] / 10.0
    temp_mos = struct.unpack('<h', data[3:5])[0] / 10.0
    temp_motor = struct.unpack('<h', data[5:7])[0] / 10.0
    current_motor = struct.unpack('<i', data[7:11])[0] / 100.0
    current_in = struct.unpack('<i', data[11:15])[0] / 100.0
    duty_now = struct.unpack('<h', data[15:17])[0] / 1000.0
    rpm = struct.unpack('<i', data[17:21])[0]
    v_out = struct.unpack('<h', data[21:23])[0] / 10.0
    amp_hours = struct.unpack('<h', data[23:25])[0] / 1000.0
    amp_hours_charged = struct.unpack('<h', data[25:27])[0] / 1000.0
    watt_hours = struct.unpack('<i', data[27:31])[0] / 10000.0
    watt_hours_charged = struct.unpack('<i', data[31:35])[0] / 10000.0
    tachometer = struct.unpack('<i', data[35:39])[0]
    tachometer_abs = struct.unpack('<i', data[39:43])[0]
    fault_code = data[43]
    pid_pos_now = struct.unpack('<i', data[44:48])[0] / 1000.0
    controller_id = data[48]
    return locals()
```

### 7.2 COMM_GET_VALUES_SELECTIVE (50+) -- 选择性获取实时值 (Firmware 6.x)

较新的固件版本添加了选择性获取命令，允许指定要获取哪些字段，减少不必要的数据传输。

**请求格式** (VESC >= 6.00):
| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 选择性 GET_VALUES 命令 ID |
| 1 | uint64 | 位掩码，选择要获取的字段 |

### 7.3 COMM_SAMPLE_PRINT (19) -- 获取采样数据

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取高速采样数据。用于示波器功能。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x13 (COMM_SAMPLE_PRINT) |
| 1 | uint16 | 采样率 |
| 3 | uint16 | 采样点数 |
| 5 | uint8 | 采样通道 |
| 6 | uint8 | 采样间隔时间 |
| 7 | uint8 | 触发模式 |
| 8 | int32 | 触发电平 (x1000) |
| 12 | uint8 | 触发边沿 |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x13 (COMM_SAMPLE_PRINT) |
| 1 | uint32 | 实际采样点数 |
| 5 | float[] | 采样数据数组 |

### 7.4 COMM_ROTOR_POSITION (22) -- 转子位置更新

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件主动推送当前转子位置信息。

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x16 (COMM_ROTOR_POSITION) |
| 1 | float | - | 转子位置 (度) |

### 7.5 COMM_EXPERIMENT_SAMPLE (23) -- 实验采样数据

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件推送实验/调试采样数据。

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x17 (COMM_EXPERIMENT_SAMPLE) |
| 1 | uint32 | 采样计数 |
| 5 | float[] | 采样数据 |
| 5+4*N | uint8[] | 通道标签 |

### 7.6 COMM_GET_DECODED_PPM (31) -- PPM 解码值

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取解码后的 PPM（脉冲位置调制）输入信号值。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x1F (COMM_GET_DECODED_PPM) |

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x1F (COMM_GET_DECODED_PPM) |
| 1 | int32 | 1e6 | 解码后的 PPM 值 (度) |
| 5 | int32 | 1e6 | 解码后的 PPM 值 2 |

### 7.7 COMM_GET_DECODED_ADC (32) -- ADC 解码值

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取解码后的 ADC 输入值。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x20 (COMM_GET_DECODED_ADC) |

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x20 (COMM_GET_DECODED_ADC) |
| 1 | int32 | 1e6 | 解码后的 ADC 值 1 |
| 5 | int32 | 1e6 | 解码后的 ADC 值 2 |

### 7.8 COMM_GET_DECODED_CHUK (33) -- CHUK 输入值

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取 CHUK 输入解码值。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x21 (COMM_GET_DECODED_CHUK) |

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x21 (COMM_GET_DECODED_CHUK) |
| 1 | int32 | 1e6 | 解码后的 CHUK 值 |

### 7.9 COMM_GET_IMU_DATA (49) -- IMU 数据

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取 IMU（惯性测量单元）的姿态角、加速度和陀螺仪数据。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x31 (COMM_GET_IMU_DATA) |

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x31 (COMM_GET_IMU_DATA) |
| 1 | float | 1e3 | roll (横滚角, 度) |
| 5 | float | 1e3 | pitch (俯仰角, 度) |
| 9 | float | 1e3 | yaw (偏航角, 度) |
| 13 | float | 1e3 | accel_x (m/s2) |
| 17 | float | 1e3 | accel_y (m/s2) |
| 21 | float | 1e3 | accel_z (m/s2) |
| 25 | float | 1e3 | gyro_x (deg/s) |
| 29 | float | 1e3 | gyro_y (deg/s) |
| 33 | float | 1e3 | gyro_z (deg/s) |
| 37 | float | 1e3 | quat_0 (四元数) |
| 41 | float | 1e3 | quat_1 (四元数) |
| 45 | float | 1e3 | quat_2 (四元数) |
| 49 | float | 1e3 | quat_3 (四元数) |

总响应长度: 53 字节。

#### 处理逻辑 (C++)

```cpp
void Commands::processImuData(VByteArray &vb) {
    IMU_VALUES imu;
    imu.roll = vb.vbPopFrontDouble32(1e3);
    imu.pitch = vb.vbPopFrontDouble32(1e3);
    imu.yaw = vb.vbPopFrontDouble32(1e3);
    imu.accel_x = vb.vbPopFrontDouble32(1e3);
    imu.accel_y = vb.vbPopFrontDouble32(1e3);
    imu.accel_z = vb.vbPopFrontDouble32(1e3);
    imu.gyro_x = vb.vbPopFrontDouble32(1e3);
    imu.gyro_y = vb.vbPopFrontDouble32(1e3);
    imu.gyro_z = vb.vbPopFrontDouble32(1e3);
    imu.quat0 = vb.vbPopFrontDouble32(1e3);
    imu.quat1 = vb.vbPopFrontDouble32(1e3);
    imu.quat2 = vb.vbPopFrontDouble32(1e3);
    imu.quat3 = vb.vbPopFrontDouble32(1e3);
    emit imuDataReceived(imu);
}
```



---

## 8. 检测/标定命令详解

### 8.1 COMM_DETECT_MOTOR_PARAM (24) -- 电机参数检测结果

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件完成电机参数检测后发送结果。

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x18 (COMM_DETECT_MOTOR_PARAM) |
| 1 | float | - | R (电阻, Ohm) |
| 5 | float | - | L (电感, H) |
| 9 | float | - | Flux Linkage (磁链, Wb) |

### 8.2 COMM_DETECT_MOTOR_R_L (25) -- R/L 检测结果

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件完成电阻/电感检测后发送结果。

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x19 (COMM_DETECT_MOTOR_R_L) |
| 1 | float | R (电阻, Ohm) |
| 5 | float | L (电感, H) |

### 8.3 COMM_DETECT_MOTOR_FLUX_LINKAGE (26) -- 磁链检测结果

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件完成磁链检测后发送结果。

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x1A (COMM_DETECT_MOTOR_FLUX_LINKAGE) |
| 1 | float | Flux Linkage (磁链, Wb) |

### 8.4 COMM_DETECT_ENCODER (27) -- 编码器检测结果

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件完成编码器标定后发送结果。

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x1B (COMM_DETECT_ENCODER) |
| 1 | float | - | 编码器偏移 (rad) |
| 5 | uint8 | - | 检测状态 |

### 8.5 COMM_DETECT_HALL_FOC (28) -- 霍尔 FOC 检测结果

**方向**: 主动推送 (VESC -> PC)
**说明**: 固件完成霍尔传感器 FOC 标定后发送结果。

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x1C (COMM_DETECT_HALL_FOC) |
| 1 | float[] | 霍尔表数据 (6 个 float) |

### 8.6 检测流程时序图

```
PC                              VESC
 |                                |
 |-- COMM_SET_DETECT (RL) ------>|  (启动 R/L 检测)
 |                                |-- 电机发出高频信号
 |                                |-- 测量电流响应
 |                                |-- 计算 R 和 L
 |<-- COMM_DETECT_MOTOR_R_L -----|  (返回 R/L 结果)
 |                                |
 |-- COMM_SET_DETECT (FLUX) ---->|  (启动磁链检测)
 |                                |-- 旋转电机
 |                                |-- 测量反电动势
 |                                |-- 计算 flux linkage
 |<-- COMM_DETECT_MOTOR_FLUX ----|  (返回磁链结果)
 |                                |
 |-- COMM_SET_DETECT (ENCODER) ->|  (启动编码器检测)
 |                                |-- 施加电流向量
 |                                |-- 测量编码器响应
 |<-- COMM_DETECT_ENCODER -------|  (返回偏移)
 |                                |
 |-- COMM_SET_DETECT (HALL) ---->|  (启动霍尔检测)
 |                                |-- 慢速旋转
 |                                |-- 记录霍尔状态
 |<-- COMM_DETECT_HALL_FOC ------|  (返回霍尔表)
```

---

## 9. CAN 总线命令详解

### 9.1 VESC CAN 协议概述

VESC 的 CAN 总线使用 29-bit 扩展标识符。CAN 报文 ID 的编码格式为：

```
29-bit CAN ID 编码:
[Bit 28-24: 命令 ID (5 bits)] [Bit 23-8: 保留] [Bit 7-0: 源/目标 ID (8 bits)]
```

标准 CAN 数据帧包含 8 字节数据。VESC 的 CAN 命令分为标准帧和扩展帧两种。

### 9.2 CAN 包 ID 枚举

```c
typedef enum {
    // --- 控制命令 (0-8) ---
    CAN_PACKET_SET_DUTY              = 0,
    CAN_PACKET_SET_CURRENT           = 1,
    CAN_PACKET_SET_CURRENT_BRAKE     = 2,
    CAN_PACKET_SET_RPM               = 3,
    CAN_PACKET_SET_POS               = 4,
    CAN_PACKET_FILL_RX_BUFFER        = 5,
    CAN_PACKET_FILL_RX_BUFFER_LONG   = 6,
    CAN_PACKET_PROCESS_RX_BUFFER     = 7,
    CAN_PACKET_PROCESS_SHORT_BUFFER  = 8,

    // --- 状态反馈 (9, 16-20) ---
    CAN_PACKET_STATUS                = 9,
    CAN_PACKET_SET_CURRENT_REL       = 10,
    CAN_PACKET_SET_CURRENT_BRAKE_REL = 11,
    CAN_PACKET_STATUS_2              = 16,
    CAN_PACKET_STATUS_3              = 17,
    CAN_PACKET_STATUS_4              = 18,
    CAN_PACKET_STATUS_5              = 19,
    CAN_PACKET_STATUS_6              = 20,
} CAN_PACKET_ID;
```

### 9.3 CAN 控制命令 (CAN_PACKET_SET_*)

所有 CAN 控制命令遵循相同结构：

```
CAN 数据帧 (8 字节):
[Byte 0]     [Byte 1-4]       [Byte 5-7]
CAN_PACKET_ID   32-bit 值        保留/填充
```

#### 9.3.1 CAN_PACKET_SET_DUTY (0) -- CAN 占空比设置

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x00 (CAN_PACKET_SET_DUTY) |
| 1-4 | int32 | 100000 | 占空比 |

#### 9.3.2 CAN_PACKET_SET_CURRENT (1) -- CAN 电流设置

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x01 (CAN_PACKET_SET_CURRENT) |
| 1-4 | int32 | 1000 | 电流 (A) |

#### 9.3.3 CAN_PACKET_SET_CURRENT_BRAKE (2) -- CAN 刹车电流

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x02 (CAN_PACKET_SET_CURRENT_BRAKE) |
| 1-4 | int32 | 1000 | 刹车电流 (A) |

#### 9.3.4 CAN_PACKET_SET_RPM (3) -- CAN 转速设置

| 字节 | 类型 | 说明 |
|------|------|------|
| 0 | uint8 | 0x03 (CAN_PACKET_SET_RPM) |
| 1-4 | int32 | 目标 RPM |

#### 9.3.5 CAN_PACKET_SET_POS (4) -- CAN 位置设置

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x04 (CAN_PACKET_SET_POS) |
| 1-4 | int32 | 1000000 | 目标位置 (度) |

#### 9.3.6 CAN_PACKET_SET_CURRENT_REL (10) -- CAN 相对电流

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x0A (CAN_PACKET_SET_CURRENT_REL) |
| 1-4 | int32 | 1000 | 相对电流 (A, 占电机最大电流的百分比) |

### 9.4 CAN 状态反馈命令

#### 9.4.1 CAN_PACKET_STATUS (9) -- CAN 状态反馈 v1

**方向**: 主动推送 (VESC -> CAN 总线)

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x09 (CAN_PACKET_STATUS) |
| 1-4 | int32 | 1 | RPM |
| 5-6 | int16 | 10 | 输入电压 (V) |
| 7 | uint8 | - | 保留 |

#### 9.4.2 CAN_PACKET_STATUS_2 (16) -- CAN 状态反馈 v2

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x10 (CAN_PACKET_STATUS_2) |
| 1-4 | int32 | 100 | 电机电流 (A) |
| 5-6 | int16 | 1000 | 占空比 |
| 7 | uint8 | - | 保留 |

#### 9.4.3 CAN_PACKET_STATUS_3 (17) -- CAN 状态反馈 v3

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x11 (CAN_PACKET_STATUS_3) |
| 1-4 | int32 | 1 | 里程计脉冲 |
| 5-6 | int16 | 10 | 温度 MOSFET (degC) |
| 7 | uint8 | - | 保留 |

#### 9.4.4 CAN_PACKET_STATUS_4 (18) -- CAN 状态反馈 v4

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x12 (CAN_PACKET_STATUS_4) |
| 1-4 | int32 | 10000 | 安时计 (Ah) |
| 5-6 | int16 | 10 | 输入电压 (V) |
| 7 | uint8 | - | 保留 |

#### 9.4.5 CAN_PACKET_STATUS_5 (19) -- CAN 状态反馈 v5

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x13 (CAN_PACKET_STATUS_5) |
| 1-4 | int32 | 10000 | 瓦时计 (Wh) |
| 5-6 | int16 | 10 | 温度电机 (degC) |
| 7 | uint8 | - | 保留 |

#### 9.4.6 CAN_PACKET_STATUS_6 (20) -- CAN 状态反馈 v6

| 字节 | 类型 | 缩放 | 说明 |
|------|------|------|------|
| 0 | uint8 | - | 0x14 (CAN_PACKET_STATUS_6) |
| 1-4 | int32 | 1 | 当前位置 |
| 5-6 | int16 | 10 | 保留 |
| 7 | uint8 | - | 保留 |

### 9.5 CAN 缓冲区命令

CAN_PACKET_FILL_RX_BUFFER (5) 和 CAN_PACKET_FILL_RX_BUFFER_LONG (6) 用于通过 CAN 传输大块数据（如配置参数）。

#### CAN_PACKET_FILL_RX_BUFFER (5) -- 填充接收缓冲区

| 字节 | 类型 | 说明 |
|------|------|------|
| 0 | uint8 | 0x05 (CAN_PACKET_FILL_RX_BUFFER) |
| 1 | uint8 | 缓冲区索引 |
| 2-7 | uint8[6] | 数据（最多 6 字节）|

#### CAN_PACKET_FILL_RX_BUFFER_LONG (6) -- 填充长缓冲区

| 字节 | 类型 | 说明 |
|------|------|------|
| 0 | uint8 | 0x06 (CAN_PACKET_FILL_RX_BUFFER_LONG) |
| 1 | uint8 | 缓冲区索引 |
| 2-7 | uint8[6] | 数据（最多 6 字节，跨多帧传输）|

#### CAN_PACKET_PROCESS_RX_BUFFER (7) -- 处理缓冲区

| 字节 | 类型 | 说明 |
|------|------|------|
| 0 | uint8 | 0x07 (CAN_PACKET_PROCESS_RX_BUFFER) |
| 1 | uint8 | 缓冲区索引 |
| 2-7 | 变长 | 命令 ID 和参数 |

### 9.6 CAN 通信配置

```c
// CAN 总线配置参数 (在 app_config 中)
#define CAN_BAUD_RATE_125K   125000
#define CAN_BAUD_RATE_250K   250000
#define CAN_BAUD_RATE_500K   500000  // 默认
#define CAN_BAUD_RATE_1M     1000000

// CAN 状态消息发送间隔 (appconf)
#define CAN_STATUS_RATE_10HZ   100
#define CAN_STATUS_RATE_50HZ   20     // 默认
#define CAN_STATUS_RATE_100HZ  10

// CAN 转发模式
typedef enum {
    CAN_FORWARD_MODE_DISABLED = 0,  // 禁用 CAN 转发
    CAN_FORWARD_MODE_USB = 1,       // 通过 USB 转发
    CAN_FORWARD_MODE_UART = 2       // 通过 UART 转发
} can_forward_mode;
```

---

## 10. 自定义/扩展命令详解

### 10.1 COMM_CUSTOM_APP_DATA (36) -- 自定义应用数据

**方向**: 双向 (PC <-> VESC)
**说明**: 用于传输应用特定的自定义数据。可用于实现专有协议。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x24 (COMM_CUSTOM_APP_DATA) |
| 1 | uint32 | 数据类型标识符 |
| 5 | uint8[] | 自定义数据 |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x24 (COMM_CUSTOM_APP_DATA) |
| 1 | uint32 | 数据类型标识符 |
| 5 | uint8[] | 自定义数据 |

### 10.2 COMM_GET_STATS (37) -- 获取统计数据

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取控制器运行统计信息，如运行时间、错误计数等。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x25 (COMM_GET_STATS) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x25 (COMM_GET_STATS) |
| 1 | uint64 | 总运行时间 (秒) |
| 9 | uint32 | 总错误计数 |
| 13 | uint32 | 总复位计数 |
| 17 | uint32 | 最高温度 (degC x10) |
| 21 | uint32 | 最高电流 (A x1000) |

### 10.3 LispBM 脚本命令 (38-43)

LispBM 是 VESC 固件内置的脚本引擎。通过以下命令管理脚本：

#### 10.3.1 COMM_LISP_READ_CODE (38) -- 读取 Lisp 代码

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 从 VESC 读取 Lisp 脚本源代码。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x26 (COMM_LISP_READ_CODE) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x26 (COMM_LISP_READ_CODE) |
| 1 | uint16 | 代码长度 |
| 3 | char[] | Lisp 源代码 |

#### 10.3.2 COMM_LISP_WRITE_CODE (39) -- 写入 Lisp 代码

**方向**: 单向指令 (PC -> VESC)
**说明**: 将 Lisp 脚本源代码写入 VESC。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x27 (COMM_LISP_WRITE_CODE) |
| 1 | uint16 | 代码长度 |
| 3 | char[] | Lisp 源代码 |

#### 10.3.3 COMM_LISP_ERASE_CODE (40) -- 擦除 Lisp 代码

**方向**: 单向指令 (PC -> VESC)
**说明**: 擦除 VESC 中存储的 Lisp 脚本。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x28 (COMM_LISP_ERASE_CODE) |

#### 10.3.4 COMM_LISP_SET_RUNNING (41) -- 设置 Lisp 运行状态

**方向**: 单向指令 (PC -> VESC)
**说明**: 启动/停止 Lisp 脚本的执行。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x29 (COMM_LISP_SET_RUNNING) |
| 1 | uint8 | 0=停止, 1=启动 |

#### 10.3.5 COMM_LISP_GET_STATS (42) -- 获取 Lisp 统计

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取 Lisp 脚本引擎的运行统计。

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x2A (COMM_LISP_GET_STATS) |
| 1 | uint32 | 运行时间 (ms) |
| 5 | uint32 | 内存使用 (bytes) |
| 9 | uint32 | 已用堆单元数 |
| 13 | uint32 | 总堆单元数 |

#### 10.3.6 COMM_LISP_PUBLIC (43) -- Lisp 公有变量

**方向**: 双向 (PC <-> VESC)
**说明**: 读写 Lisp 脚本中的公有变量。

### 10.4 QML 管理命令 (54-56)

QML 命令用于管理 VESC 中的 QML 自定义界面。

#### 10.4.1 COMM_QML_ERASE (54) -- 擦除 QML

**方向**: 单向指令 (PC -> VESC)
**说明**: 擦除 VESC 中存储的 QML 界面代码。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x36 (COMM_QML_ERASE) |

#### 10.4.2 COMM_QML_WRITE (55) -- 写入 QML

**方向**: 单向指令 (PC -> VESC)
**说明**: 写入 QML 界面代码到 VESC 闪存。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x37 (COMM_QML_WRITE) |
| 1 | uint32 | 偏移地址 |
| 5 | uint16 | 数据长度 |
| 7 | uint8[] | QML 数据 (压缩) |

QML 数据使用 Heatshrink 压缩算法以减小传输数据量。

#### 10.4.3 COMM_QML_READ (56) -- 读取 QML

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 读取 VESC 中存储的 QML 界面代码。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x38 (COMM_QML_READ) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x38 (COMM_QML_READ) |
| 1 | uint32 | QML 数据长度 |
| 5 | uint8[] | QML 数据 (压缩) |

### 10.5 COMM_GET_STATS (37) -- 获取设备统计

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取控制器详细统计信息。

#### 请求格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x25 (COMM_GET_STATS) |

#### 响应格式

| 字节偏移 | 类型 | 说明 |
|----------|------|------|
| 0 | uint8 | 0x25 (COMM_GET_STATS) |
| 1 | uint32 | 复位原因 |
| 5 | uint32 | 启动次数 |
| 9 | uint32 | 运行秒数 |
| 13 | uint32 | 最高温度 |
| 17 | uint32 | 最高电流 |
| 21 | uint32 | 最高电压 |
| 25 | uint32 | 最低电压 |
| 29 | uint32 | 总功率 |
| 33 | uint32 | 总安时 |
| 37 | uint32 | 错误码计数 |

### 10.6 BMS 命令 (50-52)

#### 10.6.1 COMM_BMS_SET (50) -- BMS 设置

**方向**: 单向指令 (PC -> VESC)
**说明**: 设置 BMS 参数。

#### 10.6.2 COMM_BMS_GET (51) -- BMS 获取

**方向**: 请求-响应 (PC -> VESC -> PC)
**说明**: 获取 BMS 状态。

#### 响应格式

| 字节偏移 | 类型 | 缩放 | 说明 |
|----------|------|------|------|
| 0 | uint8 | - | 0x33 (COMM_BMS_GET) |
| 1 | int16 | 1e1 | 电压 (V) |
| 3 | int16 | 1e1 | 电流 (A) |
| 5 | int16 | 1e1 | 温度 (degC) |
| 7 | uint32 | - | 剩余容量 (mAh) |
| 11 | uint32 | - | 总容量 (mAh) |
| 15 | uint8 | - | 充电状态 |
| 16 | uint8 | - | 健康状态 (SOH %) |
| 17 | uint8 | - | 电池节数 |

#### 10.6.3 COMM_BMS_SET_BMS (52) -- BMS 配置

**方向**: 单向指令 (PC -> VESC)
**说明**: 配置 BMS 的完整参数列表。



---

## 11. C 数据结构定义参考

以下结构体定义摘自 VESC 固件的 `datatypes.h` 和 `commands.h` 文件。

### 11.1 主要枚举类型

```c
// 命令 ID 枚举 (完整)
typedef enum {
    COMM_FW_VERSION                 = 0,
    COMM_JUMP_TO_BOOTLOADER         = 1,
    COMM_ERASE_NEW_APP              = 2,
    COMM_WRITE_NEW_APP_DATA         = 3,
    COMM_GET_VALUES                 = 4,
    COMM_SET_DUTY                   = 5,
    COMM_SET_CURRENT                = 6,
    COMM_SET_CURRENT_BRAKE          = 7,
    COMM_SET_RPM                    = 8,
    COMM_SET_POS                    = 9,
    COMM_SET_HANDBRAKE              = 10,
    COMM_SET_DETECT                 = 11,
    COMM_SET_SERVO_POS              = 12,
    COMM_SET_MCCONF                 = 13,
    COMM_GET_MCCONF                 = 14,
    COMM_GET_MCCONF_DEFAULT         = 15,
    COMM_SET_APPCONF                = 16,
    COMM_GET_APPCONF                = 17,
    COMM_GET_APPCONF_DEFAULT        = 18,
    COMM_SAMPLE_PRINT               = 19,
    COMM_TERMINAL_CMD               = 20,
    COMM_PRINT                      = 21,
    COMM_ROTOR_POSITION             = 22,
    COMM_EXPERIMENT_SAMPLE          = 23,
    COMM_DETECT_MOTOR_PARAM         = 24,
    COMM_DETECT_MOTOR_R_L           = 25,
    COMM_DETECT_MOTOR_FLUX_LINKAGE  = 26,
    COMM_DETECT_ENCODER             = 27,
    COMM_DETECT_HALL_FOC            = 28,
    COMM_REBOOT                     = 29,
    COMM_ALIVE                      = 30,
    COMM_GET_DECODED_PPM            = 31,
    COMM_GET_DECODED_ADC            = 32,
    COMM_GET_DECODED_CHUK           = 33,
    COMM_FORWARD_CAN                = 34,
    COMM_SET_CHUCK_DATA             = 35,
    COMM_CUSTOM_APP_DATA            = 36,
    COMM_GET_STATS                  = 37,
    COMM_LISP_READ_CODE            = 38,
    COMM_LISP_WRITE_CODE           = 39,
    COMM_LISP_ERASE_CODE           = 40,
    COMM_LISP_SET_RUNNING          = 41,
    COMM_LISP_GET_STATS            = 42,
    COMM_LISP_PUBLIC               = 43,
    COMM_GET_IMU_DATA              = 49,
    COMM_BMS_SET                   = 50,
    COMM_BMS_GET                   = 51,
    COMM_BMS_SET_BMS               = 52,
    COMM_PING_CAN                  = 53,
    COMM_QML_ERASE                 = 54,
    COMM_QML_WRITE                 = 55,
    COMM_QML_READ                  = 56,
    COMM_SET_BMS                   = 57,
} COMM_PACKET_ID;
```

### 11.2 CAN 包 ID 枚举

```c
typedef enum {
    CAN_PACKET_SET_DUTY              = 0,
    CAN_PACKET_SET_CURRENT           = 1,
    CAN_PACKET_SET_CURRENT_BRAKE     = 2,
    CAN_PACKET_SET_RPM               = 3,
    CAN_PACKET_SET_POS               = 4,
    CAN_PACKET_FILL_RX_BUFFER        = 5,
    CAN_PACKET_FILL_RX_BUFFER_LONG   = 6,
    CAN_PACKET_PROCESS_RX_BUFFER     = 7,
    CAN_PACKET_PROCESS_SHORT_BUFFER  = 8,
    CAN_PACKET_STATUS                = 9,
    CAN_PACKET_SET_CURRENT_REL       = 10,
    CAN_PACKET_SET_CURRENT_BRAKE_REL = 11,
    CAN_PACKET_STATUS_2              = 16,
    CAN_PACKET_STATUS_3              = 17,
    CAN_PACKET_STATUS_4              = 18,
    CAN_PACKET_STATUS_5              = 19,
    CAN_PACKET_STATUS_6              = 20,
} CAN_PACKET_ID;
```

### 11.3 故障码枚举

```c
typedef enum {
    FAULT_CODE_NONE                 = 0,  // 无故障
    FAULT_CODE_OVER_VOLTAGE         = 1,  // 过压
    FAULT_CODE_UNDER_VOLTAGE        = 2,  // 欠压
    FAULT_CODE_DRV                  = 3,  // 驱动器故障 (DRV8301)
    FAULT_CODE_ABS_OVER_CURRENT     = 4,  // 绝对过流
    FAULT_CODE_OVER_TEMP_FET        = 5,  // MOSFET 过温
    FAULT_CODE_OVER_TEMP_MOTOR      = 6,  // 电机过温
    FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE = 7,  // 栅极驱动过压
    FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE = 8,  // 栅极驱动欠压
    FAULT_CODE_MCU_UNDER_VOLTAGE    = 9,  // MCU 欠压
    FAULT_CODE_BOOTING_DRV          = 10, // DRV 启动中
    FAULT_CODE_MISSING_DRV          = 11, // DRV 丢失
    FAULT_CODE_ENCODER_ERROR        = 12, // 编码器错误
    FAULT_CODE_HALL_ERROR           = 13, // 霍尔错误
} mc_fault_code;
```

### 11.4 电机控制模式枚举

```c
typedef enum {
    MC_CONTROL_MODE_DUTY            = 0,  // 占空比控制
    MC_CONTROL_MODE_CURRENT         = 1,  // 电流控制
    MC_CONTROL_MODE_CURRENT_BRAKE   = 2,  // 刹车电流控制
    MC_CONTROL_MODE_RPM             = 3,  // 转速控制
    MC_CONTROL_MODE_POS             = 4,  // 位置控制
    MC_CONTROL_MODE_HANDBRAKE       = 5,  // 手刹控制
    MC_CONTROL_MODE_OPENLOOP        = 6,  // 开环控制
} mc_control_mode;
```

### 11.5 电机类型枚举

```c
typedef enum {
    MOTOR_TYPE_BLDC  = 0,  // 无刷直流电机 (梯形波)
    MOTOR_TYPE_DC    = 1,  // 有刷直流电机
    MOTOR_TYPE_FOC   = 2,  // FOC 控制
} mc_motor_type;
```

### 11.6 传感器类型枚举

```c
typedef enum {
    SENSOR_TYPE_NONE          = 0,  // 无传感器
    SENSOR_TYPE_ENCODER_ABI   = 1,  // 增量编码器 ABI
    SENSOR_TYPE_ENCODER_AS504X = 2, // AS504x SPI 编码器
    SENSOR_TYPE_ENCODER_MT681X = 3, // MT681x SPI 编码器
    SENSOR_TYPE_ENCODER_MT6835 = 4, // MT6835 SPI 编码器
    SENSOR_TYPE_ENCODER_MA702  = 5, // MA702 SPI 编码器
    SENSOR_TYPE_ENCODER_SI7210 = 6, // Si7210 I2C 编码器
    SENSOR_TYPE_HALL           = 7, // 霍尔传感器
    SENSOR_TYPE_HFI_STARTUP    = 8, // 高频注入启动
    SENSOR_TYPE_OBSERVER       = 9, // 观测器
    SENSOR_TYPE_RESOLVER       = 10, // Resolver
} mc_sensor_type;
```

### 11.7 MC_VALUES 结构体

```c
// COMM_GET_VALUES 的响应数据结构
typedef struct {
    float v_in;                 // 输入电压 (V)
    float temp_mos;             // MOSFET 温度 (degC)
    float temp_motor;           // 电机温度 (degC)
    float current_motor;        // 电机电流 (A)
    float current_in;           // 输入电流 (A)
    float duty_now;             // 当前占空比
    float rpm;                  // 当前转速 (ERPM)
    float v_out;                // 输出电压 (V)
    float amp_hours;            // 安时计 (Ah)
    float amp_hours_charged;    // 充电安时 (Ah)
    float watt_hours;           // 瓦时计 (Wh)
    float watt_hours_charged;   // 充电瓦时 (Wh)
    int32_t tachometer;         // 里程计脉冲数
    int32_t tachometer_abs;     // 绝对里程计脉冲数
    mc_fault_code fault_code;   // 故障码
    float pid_pos_now;          // PID 当前位置 (度)
    uint8_t controller_id;      // 控制器 ID
} MC_VALUES;
```

### 11.8 IMU_VALUES 结构体

```c
// COMM_GET_IMU_DATA 的响应数据结构
typedef struct {
    float roll;     // 横滚角 (度)
    float pitch;    // 俯仰角 (度)
    float yaw;      // 偏航角 (度)
    float accel_x;  // X 轴加速度 (m/s2)
    float accel_y;  // Y 轴加速度 (m/s2)
    float accel_z;  // Z 轴加速度 (m/s2)
    float gyro_x;   // X 轴角速度 (deg/s)
    float gyro_y;   // Y 轴角速度 (deg/s)
    float gyro_z;   // Z 轴角速度 (deg/s)
    float quat0;    // 四元数 w
    float quat1;    // 四元数 x
    float quat2;    // 四元数 y
    float quat3;    // 四元数 z
} IMU_VALUES;
```

### 11.9 MCCONF 配置结构体 (关键字段)

```c
// 电机控制器配置 (简化, 实际包含 100+ 个字段)
typedef struct {
    // --- 电机基本参数 ---
    float l_current_max;                // 最大电机电流 (A)
    float l_current_min;                // 最小电机电流 (A)
    float l_in_current_max;             // 最大输入电流 (A)
    float l_in_current_min;             // 最小输入电流 (A)
    float l_abs_current_max;            // 绝对最大电流 (A)
    float l_min_erpm;                   // 最小 ERPM
    float l_max_erpm;                   // 最大 ERPM
    float l_max_erpm_fbrake;            // 最大刹车 ERPM
    float l_max_erpm_fbrake_cc;         // 最大恒流刹车 ERPM
    float l_min_vin;                    // 最小输入电压 (V)
    float l_max_vin;                    // 最大输入电压 (V)
    float l_battery_cut_start;          // 低电保护开始电压 (V)
    float l_battery_cut_end;            // 低电保护结束电压 (V)
    bool l_slow_abs_current;            // 慢速绝对电流限制

    // --- 电机类型和传感器 ---
    mc_motor_type motor_type;           // 电机类型
    mc_sensor_type sensor_type;         // 传感器类型

    // --- FOC 参数 ---
    float foc_motor_r;                  // 绕组电阻 (Ohm)
    float foc_motor_l;                  // 绕组电感 (H)
    float foc_motor_flux_linkage;       // 磁链 (Wb)
    float foc_observer_gain;            // 观测器增益
    float foc_observer_gain_slow;       // 慢速观测器增益
    float foc_duty_dowmramp_kp;         // 电流环 KP
    float foc_duty_dowmramp_ki;         // 电流环 KI
    float foc_current_kp;               // 电流环 KP (新)
    float foc_current_ki;               // 电流环 KI (新)

    // --- 位置控制 PID ---
    float pid_pos_kp;                   // 位置环 KP
    float pid_pos_ki;                   // 位置环 KI
    float pid_pos_kd;                   // 位置环 KD
    float pid_pos_kd_filter;            // 微分滤波
    float pid_pos_ang_div;              // 角度除数 (多圈)

    // --- 速度控制 PID ---
    float pid_speed_kp;                 // 速度环 KP
    float pid_speed_ki;                 // 速度环 KI
    float pid_speed_kd;                 // 速度环 KD
    float pid_speed_kd_filter;          // 微分滤波

    // --- 编码器参数 ---
    float encoder_offsets;              // 编码器偏移
    float encoder_counts;               // 编码器每转计数
    float encoder_use_index;            // 使用索引脉冲

    // --- 霍尔参数 ---
    float hall_table[8];                // 霍尔表
    float hall_slider;                  // 霍尔插值
    float hall_res_angle;               // 霍尔分辨率角度

    // --- 安全参数 ---
    float l_timeout_motor;              // 电机超时 (s)
    float l_timeout_brake_current;      // 刹车超时电流 (A)
    float l_oc_current;                 // 过流阈值
    uint16_t l_oc_current_ms;           // 过流持续时间 (ms)
} mc_configuration;
```

### 11.10 APPCONF 配置结构体 (关键字段)

```c
// 应用配置 (简化)
typedef struct {
    // --- 控制模式 ---
    mc_control_mode app_control_mode;   // 控制模式
    float app_start_duty;               // 启动占空比
    float app_start_current;            // 启动电流
    float app_start_rpm;                // 启动转速
    float app_start_pos;                // 启动位置

    // --- PPM 输入 ---
    float app_ppm_min;                  // PPM 最小脉冲 (us)
    float app_ppm_max;                  // PPM 最大脉冲 (us)
    float app_ppm_center;               // PPM 中位 (us)
    float app_ppm_ramp_time;            // 上升时间 (s)
    float app_ppm_hyst;                 // 死区
    bool app_ppm_tc;                    // 温度补偿

    // --- ADC 输入 ---
    float app_adc_min;                  // ADC 最小值 (V)
    float app_adc_max;                  // ADC 最大值 (V)
    float app_adc_ramp_time;            // 上升时间 (s)
    float app_adc_hyst;                 // 死区
    bool app_adc_tc;                    // 温度补偿
    bool app_adc_reverse;               // 反向

    // --- CAN 配置 ---
    uint16_t can_baud_rate;             // CAN 波特率
    uint8_t can_status_rate;            // CAN 状态发送间隔 (ms)
    uint8_t can_auto_restart;           // 自动重启

    // --- BMS 配置 ---
    bool bms_enable;                    // BMS 启用
    float bms_cell_max_v;               // 单节最大电压 (V)
    float bms_cell_min_v;               // 单节最小电压 (V)
    uint16_t bms_cell_count;            // 电池节数

    // --- NRF 配置 ---
    uint32_t nrf_controller_id;         // NRF 控制器 ID
} app_configuration;
```



---

## 12. Python 实现示例

### 12.1 VByteArray Python 实现

```python
import struct
from typing import List, Optional

class VByteArray:
    """VESC VByteArray 的 Python 实现"""

    def __init__(self, data: bytes = b''):
        self._data = bytearray(data)

    def __len__(self) -> int:
        return len(self._data)

    def __bytes__(self) -> bytes:
        return bytes(self._data)

    def __repr__(self) -> str:
        return ' '.join(f'{b:02X}' for b in self._data)

    # --- 追加方法 ---

    def append_int8(self, value: int):
        self._data += struct.pack('<b', value)

    def append_uint8(self, value: int):
        self._data += struct.pack('<B', value)

    def append_int16(self, value: int):
        self._data += struct.pack('<h', value)

    def append_uint16(self, value: int):
        self._data += struct.pack('<H', value)

    def append_int32(self, value: int):
        self._data += struct.pack('<i', value)

    def append_uint32(self, value: int):
        self._data += struct.pack('<I', value)

    def append_int64(self, value: int):
        self._data += struct.pack('<q', value)

    def append_uint64(self, value: int):
        self._data += struct.pack('<Q', value)

    def append_double16(self, value: float, scale: float):
        """浮点数 -> 缩放 -> int16 追加"""
        self.append_int16(round(value * scale))

    def append_double32(self, value: float, scale: float):
        """浮点数 -> 缩放 -> int32 追加"""
        self.append_int32(round(value * scale))

    def append_double64(self, value: float, scale: float):
        """浮点数 -> 缩放 -> int64 追加"""
        self.append_int64(round(value * scale))

    def append_data(self, data: bytes):
        """追加数据块: [2字节长度][数据]"""
        self.append_uint16(len(data))
        self._data += data

    def append_string(self, s: str):
        """追加字符串: [2字节长度][UTF-8 编码]"""
        self.append_data(s.encode('utf-8'))

    # --- 弹出方法 ---

    def pop_front_int8(self) -> int:
        val = struct.unpack_from('<b', self._data, 0)[0]
        self._data = self._data[1:]
        return val

    def pop_front_uint8(self) -> int:
        val = struct.unpack_from('<B', self._data, 0)[0]
        self._data = self._data[1:]
        return val

    def pop_front_int16(self) -> int:
        val = struct.unpack_from('<h', self._data, 0)[0]
        self._data = self._data[2:]
        return val

    def pop_front_uint16(self) -> int:
        val = struct.unpack_from('<H', self._data, 0)[0]
        self._data = self._data[2:]
        return val

    def pop_front_int32(self) -> int:
        val = struct.unpack_from('<i', self._data, 0)[0]
        self._data = self._data[4:]
        return val

    def pop_front_uint32(self) -> int:
        val = struct.unpack_from('<I', self._data, 0)[0]
        self._data = self._data[4:]
        return val

    def pop_front_int64(self) -> int:
        val = struct.unpack_from('<q', self._data, 0)[0]
        self._data = self._data[8:]
        return val

    def pop_front_uint64(self) -> int:
        val = struct.unpack_from('<Q', self._data, 0)[0]
        self._data = self._data[8:]
        return val

    def pop_front_double16(self, scale: float) -> float:
        return self.pop_front_int16() / scale

    def pop_front_double32(self, scale: float) -> float:
        return self.pop_front_int32() / scale

    def pop_front_double64(self, scale: float) -> float:
        return self.pop_front_int64() / scale

    def pop_front_data(self) -> bytes:
        length = self.pop_front_uint16()
        data = bytes(self._data[:length])
        self._data = self._data[length:]
        return data

    def pop_front_string(self) -> str:
        return self.pop_front_data().decode('utf-8')

    @property
    def remaining(self) -> bytes:
        return bytes(self._data)
```

### 12.2 CRC16 Python 实现

```python
# VESC CRC16 使用 CRC-16-CCITT 多项式 0x1021
CRC16_POLY = 0x1021

def crc16(data: bytes) -> int:
    """计算 VESC CRC16 校验和"""
    crc = 0
    for byte in data:
        crc ^= (byte << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ CRC16_POLY
            else:
                crc = (crc << 1)
            crc &= 0xFFFF
    return crc
```

### 12.3 帧封装/解析 Python 实现

```python
SEND_START_BYTE = 0x02
SEND_END_BYTE = 0x03

def create_packet(payload: bytes) -> bytes:
    """创建 VESC 帧: [0x02][length][payload][CRC16][0x03]"""
    length = len(payload)
    crc = crc16(payload)

    packet = bytearray()
    packet.append(SEND_START_BYTE)

    if length <= 255:
        # 短帧: 1 字节长度
        packet.append(length)
    else:
        # 长帧: 2 字节长度 (高位在前)
        packet.append((length >> 8) | 0x80)
        packet.append(length & 0xFF)

    packet += payload
    packet += struct.pack('<H', crc)
    packet.append(SEND_END_BYTE)

    return bytes(packet)

def parse_packet(data: bytes) -> Optional[bytes]:
    """解析 VESC 帧，返回载荷数据"""
    if len(data) < 4:
        return None

    idx = 0
    if data[idx] != SEND_START_BYTE:
        return None
    idx += 1

    # 解析长度
    if data[idx] & 0x80:
        # 长帧
        length = ((data[idx] & 0x7F) << 8) | data[idx + 1]
        idx += 2
    else:
        length = data[idx]
        idx += 1

    payload = data[idx:idx + length]
    idx += length

    # 验证 CRC
    received_crc = struct.unpack_from('<H', data, idx)[0]
    idx += 2

    calculated_crc = crc16(payload)
    if received_crc != calculated_crc:
        raise ValueError(f'CRC mismatch: received {received_crc:04X}, calculated {calculated_crc:04X}')

    # 验证结束字节
    if data[idx] != SEND_END_BYTE:
        raise ValueError('Invalid end byte')

    return payload
```

### 12.4 命令编码 Python 实现

```python
from enum import IntEnum

class COMM_PACKET_ID(IntEnum):
    FW_VERSION = 0
    JUMP_TO_BOOTLOADER = 1
    ERASE_NEW_APP = 2
    WRITE_NEW_APP_DATA = 3
    GET_VALUES = 4
    SET_DUTY = 5
    SET_CURRENT = 6
    SET_CURRENT_BRAKE = 7
    SET_RPM = 8
    SET_POS = 9
    SET_HANDBRAKE = 10
    SET_DETECT = 11
    SET_SERVO_POS = 12
    SET_MCCONF = 13
    GET_MCCONF = 14
    GET_MCCONF_DEFAULT = 15
    SET_APPCONF = 16
    GET_APPCONF = 17
    GET_APPCONF_DEFAULT = 18
    SAMPLE_PRINT = 19
    TERMINAL_CMD = 20
    PRINT = 21
    ROTOR_POSITION = 22
    EXPERIMENT_SAMPLE = 23
    DETECT_MOTOR_PARAM = 24
    DETECT_MOTOR_R_L = 25
    DETECT_MOTOR_FLUX_LINKAGE = 26
    DETECT_ENCODER = 27
    DETECT_HALL_FOC = 28
    REBOOT = 29
    ALIVE = 30
    GET_DECODED_PPM = 31
    GET_DECODED_ADC = 32
    GET_DECODED_CHUK = 33
    FORWARD_CAN = 34
    GET_IMU_DATA = 49
    PING_CAN = 53
    SET_BMS = 57

# --- 控制命令编码 ---

def encode_set_duty(duty: float) -> bytes:
    """编码 COMM_SET_DUTY 请求
    Args:
        duty: 占空比 (-1.0 ~ 1.0)
    Returns:
        VESC 帧数据
    """
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.SET_DUTY)
    vb.append_double32(duty, 100000.0)
    return create_packet(bytes(vb))

def encode_set_current(current: float) -> bytes:
    """编码 COMM_SET_CURRENT 请求
    Args:
        current: 电流值 (A)
    Returns:
        VESC 帧数据
    """
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.SET_CURRENT)
    vb.append_double32(current, 1000.0)
    return create_packet(bytes(vb))

def encode_set_rpm(rpm: int) -> bytes:
    """编码 COMM_SET_RPM 请求
    Args:
        rpm: 目标转速 (ERPM)
    Returns:
        VESC 帧数据
    """
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.SET_RPM)
    vb.append_int32(rpm)
    return create_packet(bytes(vb))

def encode_set_pos(pos: float) -> bytes:
    """编码 COMM_SET_POS 请求
    Args:
        pos: 目标位置 (度)
    Returns:
        VESC 帧数据
    """
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.SET_POS)
    vb.append_double32(pos, 1000000.0)
    return create_packet(bytes(vb))

def encode_get_values() -> bytes:
    """编码 COMM_GET_VALUES 请求"""
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.GET_VALUES)
    return create_packet(bytes(vb))

def encode_fw_version() -> bytes:
    """编码 COMM_FW_VERSION 请求"""
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.FW_VERSION)
    return create_packet(bytes(vb))

def encode_terminal_cmd(command: str) -> bytes:
    """编码 COMM_TERMINAL_CMD 请求"""
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.TERMINAL_CMD)
    vb.append_string(command)
    return create_packet(bytes(vb))

def encode_alive() -> bytes:
    """编码 COMM_ALIVE 心跳请求"""
    vb = VByteArray()
    vb.append_uint8(COMM_PACKET_ID.ALIVE)
    return create_packet(bytes(vb))
```

### 12.5 命令解码 Python 实现

```python
from dataclasses import dataclass
from typing import Dict, Any

@dataclass
class MCValues:
    """COMM_GET_VALUES 响应数据"""
    v_in: float = 0.0
    temp_mos: float = 0.0
    temp_motor: float = 0.0
    current_motor: float = 0.0
    current_in: float = 0.0
    duty_now: float = 0.0
    rpm: int = 0
    v_out: float = 0.0
    amp_hours: float = 0.0
    amp_hours_charged: float = 0.0
    watt_hours: float = 0.0
    watt_hours_charged: float = 0.0
    tachometer: int = 0
    tachometer_abs: int = 0
    fault_code: int = 0
    pid_pos_now: float = 0.0
    controller_id: int = 0

def decode_mc_values(payload: bytes) -> MCValues:
    """解码 COMM_GET_VALUES 响应"""
    vb = VByteArray(payload)

    cmd = vb.pop_front_uint8()
    if cmd != COMM_PACKET_ID.GET_VALUES:
        raise ValueError(f'Unexpected command ID: {cmd}')

    values = MCValues()
    values.v_in = vb.pop_front_double16(10.0)
    values.temp_mos = vb.pop_front_double16(10.0)
    values.temp_motor = vb.pop_front_double16(10.0)
    values.current_motor = vb.pop_front_double32(100.0)
    values.current_in = vb.pop_front_double32(100.0)
    values.duty_now = vb.pop_front_double16(1000.0)
    values.rpm = vb.pop_front_int32()
    values.v_out = vb.pop_front_double16(10.0)
    values.amp_hours = vb.pop_front_double16(1000.0)
    values.amp_hours_charged = vb.pop_front_double16(1000.0)
    values.watt_hours = vb.pop_front_double32(10000.0)
    values.watt_hours_charged = vb.pop_front_double32(10000.0)
    values.tachometer = vb.pop_front_int32()
    values.tachometer_abs = vb.pop_front_int32()
    values.fault_code = vb.pop_front_uint8()
    values.pid_pos_now = vb.pop_front_double32(1000.0)
    if vb.remaining:
        values.controller_id = vb.pop_front_uint8()

    return values

def decode_fw_version(payload: bytes) -> Dict[str, Any]:
    """解码 COMM_FW_VERSION 响应"""
    vb = VByteArray(payload)
    cmd = vb.pop_front_uint8()
    version = vb.pop_front_int32()
    major = version // 10000
    minor = (version // 100) % 100
    patch = version % 100
    hw_name = ''
    if vb.remaining:
        hw_name = vb.pop_front_string()

    return {
        'major': major,
        'minor': minor,
        'patch': patch,
        'version_str': f'{major}.{minor:02d}.{patch:02d}',
        'hw_name': hw_name
    }
```

### 12.6 完整通信示例 Python

```python
import serial
import threading
import time
from queue import Queue

class VescSerial:
    """VESC 串口通信类"""

    def __init__(self, port: str, baudrate: int = 115200):
        self.serial = serial.Serial(port, baudrate, timeout=0.01)
        self.rx_buffer = bytearray()
        self.response_queue = Queue()
        self.running = True
        self.reader_thread = threading.Thread(target=self._reader, daemon=True)
        self.reader_thread.start()

    def _reader(self):
        """后台线程读取串口数据"""
        while self.running:
            if self.serial.in_waiting:
                data = self.serial.read(self.serial.in_waiting)
                self.rx_buffer.extend(data)
                self._process_buffer()
            else:
                time.sleep(0.001)

    def _process_buffer(self):
        """处理接收缓冲区，提取完整帧"""
        while True:
            # 查找起始字节
            start_idx = -1
            for i, b in enumerate(self.rx_buffer):
                if b == SEND_START_BYTE:
                    start_idx = i
                    break

            if start_idx < 0:
                self.rx_buffer.clear()
                break

            if start_idx > 0:
                # 丢弃起始字节前的垃圾数据
                self.rx_buffer = self.rx_buffer[start_idx:]

            if len(self.rx_buffer) < 3:
                break  # 等待更多数据

            # 解析长度
            idx = 1
            if self.rx_buffer[idx] & 0x80:
                if len(self.rx_buffer) < 4:
                    break
                length = ((self.rx_buffer[idx] & 0x7F) << 8) | self.rx_buffer[idx + 1]
                idx += 2
            else:
                length = self.rx_buffer[idx]
                idx += 1

            # 检查帧是否完整
            frame_len = idx + length + 2 + 1  # header + payload + CRC + endbyte
            if len(self.rx_buffer) < frame_len:
                break

            frame = bytes(self.rx_buffer[:frame_len])
            self.rx_buffer = self.rx_buffer[frame_len:]

            try:
                payload = parse_packet(frame)
                if payload is not None:
                    self.response_queue.put(payload)
            except ValueError as e:
                print(f'Frame error: {e}')

    def send_command(self, payload: bytes) -> None:
        """发送命令帧"""
        packet = create_packet(payload)
        self.serial.write(packet)

    def wait_response(self, timeout: float = 1.0) -> Optional[bytes]:
        """等待响应"""
        try:
            return self.response_queue.get(timeout=timeout)
        except Queue.Empty:
            return None

    def close(self):
        self.running = False
        self.serial.close()

# 使用示例
def main():
    vesc = VescSerial('COM3', 115200)

    # 1. 获取固件版本
    vesc.send_command(encode_fw_version())
    response = vesc.wait_response()
    if response:
        fw = decode_fw_version(response)
        print(f'Firmware: {fw["version_str"]}, HW: {fw["hw_name"]}')

    # 2. 获取实时数据 (轮询模式)
    for _ in range(10):
        vesc.send_command(encode_get_values())
        response = vesc.wait_response()
        if response:
            values = decode_mc_values(response)
            print(f'V_in: {values.v_in:.1f}V, RPM: {values.rpm}, '
                  f'Current: {values.current_motor:.2f}A, '
                  f'Duty: {values.duty_now:.3f}')
        time.sleep(0.02)  # 50Hz

    # 3. 控制电机
    print('Setting RPM to 5000...')
    vesc.send_command(encode_set_rpm(5000))
    time.sleep(2)

    print('Stopping...')
    vesc.send_command(encode_set_duty(0.0))
    time.sleep(1)

    vesc.close()

if __name__ == '__main__':
    main()
```

### 12.7 CAN 命令编码 Python 实现

```python
class CAN_PACKET_ID(IntEnum):
    SET_DUTY = 0
    SET_CURRENT = 1
    SET_CURRENT_BRAKE = 2
    SET_RPM = 3
    SET_POS = 4
    FILL_RX_BUFFER = 5
    FILL_RX_BUFFER_LONG = 6
    PROCESS_RX_BUFFER = 7
    PROCESS_SHORT_BUFFER = 8
    STATUS = 9
    SET_CURRENT_REL = 10
    SET_CURRENT_BRAKE_REL = 11
    STATUS_2 = 16
    STATUS_3 = 17
    STATUS_4 = 18
    STATUS_5 = 19
    STATUS_6 = 20

def build_can_frame(can_id: int, pkt_id: int, data: bytes) -> bytes:
    """构建 CAN 数据帧 (8 字节)"""
    frame = bytearray(8)
    frame[0] = pkt_id
    frame[1:min(1 + len(data), 8)] = data[:7]
    return bytes(frame)

def encode_can_set_duty(duty: float) -> bytes:
    """构建 CAN_SET_DUTY 帧 (8 字节)"""
    value = round(duty * 100000)
    return struct.pack('<Bi3x', CAN_PACKET_ID.SET_DUTY, value)

def encode_can_set_current(current: float) -> bytes:
    """构建 CAN_SET_CURRENT 帧 (8 字节)"""
    value = round(current * 1000)
    return struct.pack('<Bi3x', CAN_PACKET_ID.SET_CURRENT, value)

def decode_can_status(payload: bytes) -> Dict[str, Any]:
    """解码 CAN_PACKET_STATUS (9)"""
    pkt_id = payload[0]
    if pkt_id != CAN_PACKET_ID.STATUS:
        raise ValueError(f'Unexpected CAN packet ID: {pkt_id}')

    rpm = struct.unpack_from('<i', payload, 1)[0]
    v_in = struct.unpack_from('<H', payload, 5)[0] / 10.0
    return {'rpm': rpm, 'v_in': v_in}
```



---

## 13. Qt/C++ 实现示例

### 13.1 Commands 类头文件 (commands.h)

```cpp
#ifndef COMMANDS_H
#define COMMANDS_H

#include <QObject>
#include <QByteArray>
#include "vbytearray.h"
#include "datatypes.h"

class Commands : public QObject {
    Q_OBJECT

public:
    explicit Commands(QObject *parent = nullptr);
    ~Commands();

    // === 系统命令 ===
    void getFwVersion();
    void jumpToBootloader();
    void eraseNewApp();
    void writeNewAppData(uint32_t offset, const QByteArray &data);
    void reboot();
    void alive();

    // === 控制命令 ===
    void setDuty(double duty);
    void setCurrent(double current);
    void setCurrentBrake(double current);
    void setRpm(int32_t rpm);
    void setPos(double pos);
    void setHandbrake(double current);
    void setDetect(int32_t detectType);
    void setServoPos(double pos);

    // === 配置命令 ===
    void setMcConf(const QByteArray &conf);
    void getMcConf();
    void getMcConfDefault();
    void setAppConf(const QByteArray &conf);
    void getAppConf();
    void getAppConfDefault();

    // === 数据获取 ===
    void getValues();
    void getDecodedPpm();
    void getDecodedAdc();
    void getDecodedChuk();
    void getImuData();
    void getStats();

    // === 检测命令 ===
    void detectMotorParam();
    void detectMotorRL();
    void detectMotorFluxLinkage();
    void detectEncoder();
    void detectHallFoc();

    // === 终端 ===
    void terminalCmd(const QString &cmd);

    // === CAN 转发 ===
    void forwardCan(uint32_t canId, const QByteArray &data);
    void pingCan();

    // === LispBM ===
    void lispReadCode();
    void lispWriteCode(const QByteArray &code);
    void lispEraseCode();
    void lispSetRunning(bool running);
    void lispGetStats();

    // === QML ===
    void qmlErase();
    void qmlWrite(uint32_t offset, const QByteArray &data);
    void qmlRead();

signals:
    // === 响应信号 ===
    void fwVersionReceived(int major, int minor, const QString &hwName);
    void valuesReceived(const MC_VALUES &values);
    void mcconfReceived(const QByteArray &conf);
    void mcconfDefaultReceived(const QByteArray &conf);
    void appconfReceived(const QByteArray &conf);
    void appconfDefaultReceived(const QByteArray &conf);
    void imuDataReceived(const IMU_VALUES &values);
    void decodedPpmReceived(double val1, double val2);
    void decodedAdcReceived(double val1, double val2);
    void decodedChukReceived(double val);
    void rotorPosReceived(double pos);
    void experimentSamplesReceived(const QByteArray &data);
    void printReceived(const QString &text);
    void samplePrintReceived(const QByteArray &data);
    void pingCanReceived(const QVector<uint32_t> &canIds);
    void detectResultReceived(int type, const QByteArray &data);
    void lispReadReceived(const QByteArray &code);
    void lispStatsReceived(uint32_t runtime, uint32_t memUsage,
                           uint32_t heapUsed, uint32_t heapTotal);
    void qmlReadReceived(const QByteArray &data);
    void customAppDataReceived(uint32_t type, const QByteArray &data);
    void faultReceived(mc_fault_code fault);

    // === 发送信号 (连接到 Packet 层) ===
    void sendPacket(const QByteArray &payload);

public slots:
    void processPacket(const QByteArray &data);

private:
    // 内部处理方法
    void processFwVersion(VByteArray &vb);
    void processMcValues(VByteArray &vb);
    void processImuData(VByteArray &vb);
    void processDecoded(VByteArray &vb, int cmd);
    void processPrint(VByteArray &vb);
    void processRotorPos(VByteArray &vb);
    void processDetectResult(VByteArray &vb, int cmd);
};

#endif // COMMANDS_H
```

### 13.2 Commands 类实现 (commands.cpp 节选)

```cpp
#include "commands.h"
#include <QDateTime>

Commands::Commands(QObject *parent) : QObject(parent) {}
Commands::~Commands() {}

// ==================== 系统命令 ====================

void Commands::getFwVersion() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_FW_VERSION);
    emit sendPacket(vb);
}

void Commands::jumpToBootloader() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_JUMP_TO_BOOTLOADER);
    emit sendPacket(vb);
}

void Commands::eraseNewApp() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_ERASE_NEW_APP);
    emit sendPacket(vb);
}

void Commands::writeNewAppData(uint32_t offset, const QByteArray &data) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_WRITE_NEW_APP_DATA);
    vb.vbAppendUint32(offset);
    vb.vbAppendUint16(data.size());
    vb.append(data);
    emit sendPacket(vb);
}

void Commands::reboot() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_REBOOT);
    emit sendPacket(vb);
}

void Commands::alive() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_ALIVE);
    emit sendPacket(vb);
}

// ==================== 控制命令 ====================

void Commands::setDuty(double duty) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_DUTY);
    vb.vbAppendDouble32(duty, 100000.0);
    emit sendPacket(vb);
}

void Commands::setCurrent(double current) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_CURRENT);
    vb.vbAppendDouble32(current, 1000.0);
    emit sendPacket(vb);
}

void Commands::setCurrentBrake(double current) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_CURRENT_BRAKE);
    vb.vbAppendDouble32(current, 1000.0);
    emit sendPacket(vb);
}

void Commands::setRpm(int32_t rpm) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_RPM);
    vb.vbAppendInt32(rpm);
    emit sendPacket(vb);
}

void Commands::setPos(double pos) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_POS);
    vb.vbAppendDouble32(pos, 1000000.0);
    emit sendPacket(vb);
}

void Commands::setHandbrake(double current) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_HANDBRAKE);
    vb.vbAppendDouble32(current, 1000.0);
    emit sendPacket(vb);
}

void Commands::setDetect(int32_t detectType) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_DETECT);
    vb.vbAppendInt32(detectType);
    emit sendPacket(vb);
}

void Commands::setServoPos(double pos) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_SERVO_POS);
    vb.vbAppendDouble16(pos, 1000000.0);
    emit sendPacket(vb);
}

// ==================== 配置命令 ====================

void Commands::setMcConf(const QByteArray &conf) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_MCCONF);
    vb.vbAppendUint32(conf.size());
    vb.append(conf);
    vb.vbAppendUint16(crc16((const unsigned char*)conf.constData(), conf.size()));
    vb.vbAppendUint8(0); // 签名标志
    emit sendPacket(vb);
}

void Commands::getMcConf() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_MCCONF);
    emit sendPacket(vb);
}

void Commands::getMcConfDefault() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_MCCONF_DEFAULT);
    emit sendPacket(vb);
}

void Commands::setAppConf(const QByteArray &conf) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_SET_APPCONF);
    vb.vbAppendUint32(conf.size());
    vb.append(conf);
    vb.vbAppendUint16(crc16((const unsigned char*)conf.constData(), conf.size()));
    vb.vbAppendUint8(0);
    emit sendPacket(vb);
}

void Commands::getAppConf() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_APPCONF);
    emit sendPacket(vb);
}

void Commands::getAppConfDefault() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_APPCONF_DEFAULT);
    emit sendPacket(vb);
}

// ==================== 数据获取 ====================

void Commands::getValues() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_VALUES);
    emit sendPacket(vb);
}

void Commands::getImuData() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_IMU_DATA);
    emit sendPacket(vb);
}

void Commands::getDecodedPpm() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_DECODED_PPM);
    emit sendPacket(vb);
}

void Commands::getDecodedAdc() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_DECODED_ADC);
    emit sendPacket(vb);
}

void Commands::getDecodedChuk() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_DECODED_CHUK);
    emit sendPacket(vb);
}

void Commands::getStats() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_GET_STATS);
    emit sendPacket(vb);
}

// ==================== 终端 ====================

void Commands::terminalCmd(const QString &cmd) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_TERMINAL_CMD);
    vb.vbAppendString(cmd);
    emit sendPacket(vb);
}

// ==================== CAN 转发 ====================

void Commands::forwardCan(uint32_t canId, const QByteArray &data) {
    VByteArray vb;
    vb.vbAppendUint8(COMM_FORWARD_CAN);
    vb.vbAppendUint32(canId);
    vb.append(data);
    emit sendPacket(vb);
}

void Commands::pingCan() {
    VByteArray vb;
    vb.vbAppendUint8(COMM_PING_CAN);
    emit sendPacket(vb);
}
```

### 13.3 命令处理实现

```cpp
void Commands::processPacket(const QByteArray &data) {
    VByteArray vb(data);
    uint8_t cmd = vb.vbPopFrontUint8();

    switch (cmd) {
    // --- 系统命令 ---
    case COMM_FW_VERSION:
        processFwVersion(vb);
        break;

    case COMM_PRINT:
        processPrint(vb);
        break;

    // --- 实时数据 ---
    case COMM_GET_VALUES:
        processMcValues(vb);
        break;

    case COMM_GET_IMU_DATA:
        processImuData(vb);
        break;

    case COMM_ROTOR_POSITION:
        processRotorPos(vb);
        break;

    // --- 解码输入 ---
    case COMM_GET_DECODED_PPM:
    case COMM_GET_DECODED_ADC:
    case COMM_GET_DECODED_CHUK:
        processDecoded(vb, cmd);
        break;

    // --- 配置 ---
    case COMM_GET_MCCONF:
        emit mcconfReceived(vb.vbPopFrontDataRemainingBytes());
        break;

    case COMM_GET_MCCONF_DEFAULT:
        emit mcconfDefaultReceived(vb.vbPopFrontDataRemainingBytes());
        break;

    case COMM_GET_APPCONF:
        emit appconfReceived(vb.vbPopFrontDataRemainingBytes());
        break;

    case COMM_GET_APPCONF_DEFAULT:
        emit appconfDefaultReceived(vb.vbPopFrontDataRemainingBytes());
        break;

    // --- 检测结果 ---
    case COMM_DETECT_MOTOR_PARAM:
    case COMM_DETECT_MOTOR_R_L:
    case COMM_DETECT_MOTOR_FLUX_LINKAGE:
    case COMM_DETECT_ENCODER:
    case COMM_DETECT_HALL_FOC:
        processDetectResult(vb, cmd);
        break;

    // --- 采样 ---
    case COMM_SAMPLE_PRINT:
        emit samplePrintReceived(vb.vbPopFrontDataRemainingBytes());
        break;

    case COMM_EXPERIMENT_SAMPLE:
        emit experimentSamplesReceived(vb.vbPopFrontDataRemainingBytes());
        break;

    // --- CAN ---
    case COMM_PING_CAN: {
        QVector<uint32_t> ids;
        uint32_t count = vb.vbPopFrontUint32();
        for (uint32_t i = 0; i < count; i++) {
            ids.append(vb.vbPopFrontUint32());
        }
        emit pingCanReceived(ids);
        break;
    }

    // --- 自定义 ---
    case COMM_CUSTOM_APP_DATA: {
        uint32_t type = vb.vbPopFrontUint32();
        emit customAppDataReceived(type, vb.vbPopFrontDataRemainingBytes());
        break;
    }

    default:
        qWarning() << "Unknown command:" << cmd;
        break;
    }
}

void Commands::processFwVersion(VByteArray &vb) {
    int32_t version = vb.vbPopFrontInt32();
    int major = version / 10000;
    int minor = (version / 100) % 100;
    QString hwName;
    if (vb.size() > 0) {
        hwName = vb.vbPopFrontString();
    }
    emit fwVersionReceived(major, minor, hwName);
}

void Commands::processMcValues(VByteArray &vb) {
    MC_VALUES values;
    memset(&values, 0, sizeof(MC_VALUES));

    values.v_in = vb.vbPopFrontDouble16(1e1);
    values.temp_mos = vb.vbPopFrontDouble16(1e1);
    values.temp_motor = vb.vbPopFrontDouble16(1e1);
    values.current_motor = vb.vbPopFrontDouble32(1e2);
    values.current_in = vb.vbPopFrontDouble32(1e2);
    values.duty_now = vb.vbPopFrontDouble16(1e3);
    values.rpm = (double)vb.vbPopFrontInt32();
    values.v_out = vb.vbPopFrontDouble16(1e1);
    values.amp_hours = vb.vbPopFrontDouble16(1e3);
    values.amp_hours_charged = vb.vbPopFrontDouble16(1e3);
    values.watt_hours = vb.vbPopFrontDouble32(1e4);
    values.watt_hours_charged = vb.vbPopFrontDouble32(1e4);
    values.tachometer = vb.vbPopFrontInt32();
    values.tachometer_abs = vb.vbPopFrontInt32();
    values.fault_code = (mc_fault_code)vb.vbPopFrontUint8();
    values.pid_pos_now = vb.vbPopFrontDouble32(1e3);

    if (vb.size() > 0) {
        values.controller_id = vb.vbPopFrontUint8();
    }

    emit valuesReceived(values);
}

void Commands::processImuData(VByteArray &vb) {
    IMU_VALUES imu;
    imu.roll = vb.vbPopFrontDouble32(1e3);
    imu.pitch = vb.vbPopFrontDouble32(1e3);
    imu.yaw = vb.vbPopFrontDouble32(1e3);
    imu.accel_x = vb.vbPopFrontDouble32(1e3);
    imu.accel_y = vb.vbPopFrontDouble32(1e3);
    imu.accel_z = vb.vbPopFrontDouble32(1e3);
    imu.gyro_x = vb.vbPopFrontDouble32(1e3);
    imu.gyro_y = vb.vbPopFrontDouble32(1e3);
    imu.gyro_z = vb.vbPopFrontDouble32(1e3);
    imu.quat0 = vb.vbPopFrontDouble32(1e3);
    imu.quat1 = vb.vbPopFrontDouble32(1e3);
    imu.quat2 = vb.vbPopFrontDouble32(1e3);
    imu.quat3 = vb.vbPopFrontDouble32(1e3);
    emit imuDataReceived(imu);
}

void Commands::processPrint(VByteArray &vb) {
    QString text = vb.vbPopFrontString();
    emit printReceived(text);
}

void Commands::processRotorPos(VByteArray &vb) {
    double pos = vb.vbPopFrontDouble32(1e6);
    emit rotorPosReceived(pos);
}

void Commands::processDecoded(VByteArray &vb, int cmd) {
    double val1 = vb.vbPopFrontDouble32(1e6);
    double val2 = 0.0;
    if (vb.size() > 0) {
        val2 = vb.vbPopFrontDouble32(1e6);
    }

    switch (cmd) {
    case COMM_GET_DECODED_PPM:
        emit decodedPpmReceived(val1, val2);
        break;
    case COMM_GET_DECODED_ADC:
        emit decodedAdcReceived(val1, val2);
        break;
    case COMM_GET_DECODED_CHUK:
        emit decodedChukReceived(val1);
        break;
    }
}

void Commands::processDetectResult(VByteArray &vb, int cmd) {
    emit detectResultReceived(cmd, vb.vbPopFrontDataRemainingBytes());
}
```

### 13.4 Packet 类实现 (packet.cpp)

```cpp
#include "packet.h"
#include "crc.h"
#include <QDebug>

Packet::Packet(QObject *parent) : QObject(parent),
    mExpectedLength(-1), mInFrame(false) {}

void Packet::sendPacket(const QByteArray &payload) {
    QByteArray frame;
    int len = payload.size();

    // 起始字节
    frame.append((char)0x02);

    // 长度编码
    if (len <= 255) {
        frame.append((char)len);
    } else {
        frame.append((char)((len >> 8) | 0x80));
        frame.append((char)(len & 0xFF));
    }

    // 载荷
    frame.append(payload);

    // CRC16
    uint16_t crc = crc16((const unsigned char*)payload.constData(), len);
    frame.append((char)(crc & 0xFF));
    frame.append((char)((crc >> 8) & 0xFF));

    // 结束字节
    frame.append((char)0x03);

    emit dataToSend(frame);
}

void Packet::processData(const QByteArray &data) {
    mRxBuffer.append(data);

    while (mRxBuffer.size() > 0) {
        if (!mInFrame) {
            // 查找起始字节
            int startIdx = mRxBuffer.indexOf((char)0x02);
            if (startIdx < 0) {
                mRxBuffer.clear();
                return;
            }
            if (startIdx > 0) {
                mRxBuffer.remove(0, startIdx);
            }

            if (mRxBuffer.size() < 2) {
                return; // 等待更多数据
            }

            // 解析长度
            unsigned char lenByte = (unsigned char)mRxBuffer[1];
            if (lenByte & 0x80) {
                // 长帧: 2 字节长度
                if (mRxBuffer.size() < 3) {
                    return;
                }
                mExpectedLength = ((lenByte & 0x7F) << 8) | (unsigned char)mRxBuffer[2];
                mRxBuffer.remove(0, 3);
            } else {
                mExpectedLength = lenByte;
                mRxBuffer.remove(0, 2);
            }
            mInFrame = true;
        }

        // 等待完整帧: payload + CRC(2) + end(1)
        if (mRxBuffer.size() < mExpectedLength + 3) {
            return;
        }

        // 提取载荷
        QByteArray payload = mRxBuffer.left(mExpectedLength);

        // 验证 CRC
        uint16_t crcReceived = (unsigned char)mRxBuffer[mExpectedLength]
                            | ((unsigned char)mRxBuffer[mExpectedLength + 1] << 8);
        uint16_t crcCalculated = crc16((const unsigned char*)payload.constData(),
                                       payload.size());

        if (crcReceived != crcCalculated) {
            emit crcError();
            emit frameError("CRC mismatch");
            resetFrame();
            return;
        }

        // 验证结束字节
        if ((unsigned char)mRxBuffer[mExpectedLength + 2] != 0x03) {
            emit frameError("Invalid end byte");
            resetFrame();
            return;
        }

        // 移除已处理的字节
        mRxBuffer.remove(0, mExpectedLength + 3);

        // 发射信号
        emit packetReceived(payload);

        resetFrame();
    }
}

void Packet::resetFrame() {
    mInFrame = false;
    mExpectedLength = -1;
}
```

### 13.5 使用示例 (上位机集成)

```cpp
// 主窗口连接 VESC 示例
#include "vescinterface.h"
#include "commands.h"

class MotorControlWidget : public QWidget {
    Q_OBJECT

public:
    MotorControlWidget(QWidget *parent = nullptr)
        : QWidget(parent) {

        // 创建 VESC 接口
        m_vesc = new VescInterface(this);

        // 连接信号
        connect(m_vesc->commands(), &Commands::valuesReceived,
                this, &MotorControlWidget::onValuesReceived);
        connect(m_vesc->commands(), &Commands::fwVersionReceived,
                this, &MotorControlWidget::onFwVersionReceived);
        connect(m_vesc->commands(), &Commands::printReceived,
                this, &MotorControlWidget::onPrintReceived);

        // 连接串口
        m_vesc->connectSerial("COM3", 115200);

        // 启动 50Hz 轮询
        m_pollTimer = new QTimer(this);
        connect(m_pollTimer, &QTimer::timeout, this, [this]() {
            m_vesc->commands()->getValues();
        });
        m_pollTimer->start(20); // 50Hz
    }

private slots:
    void onFwVersionReceived(int major, int minor, const QString &hwName) {
        qDebug() << "Firmware:" << major << "." << minor << "HW:" << hwName;
    }

    void onValuesReceived(const MC_VALUES &values) {
        // 更新 UI
        m_voltageLabel->setText(QString::number(values.v_in, 'f', 1) + " V");
        m_currentLabel->setText(QString::number(values.current_motor, 'f', 2) + " A");
        m_rpmLabel->setText(QString::number((int)values.rpm) + " RPM");
        m_tempLabel->setText(QString::number(values.temp_mos, 'f', 1) + " C");

        // 检查故障
        if (values.fault_code != FAULT_CODE_NONE) {
            qWarning() << "Fault detected:" << values.fault_code;
        }
    }

    void onPrintReceived(const QString &text) {
        m_terminalOutput->append(text);
    }

private:
    VescInterface *m_vesc;
    QTimer *m_pollTimer;
    QLabel *m_voltageLabel;
    QLabel *m_currentLabel;
    QLabel *m_rpmLabel;
    QLabel *m_tempLabel;
    QTextEdit *m_terminalOutput;
};
```

### 13.6 CAN 命令发送示例 (C++)

```cpp
// 通过 COMM_FORWARD_CAN 发送 CAN 命令
void sendCanCommand(VescInterface *vesc, uint32_t canId,
                    CAN_PACKET_ID cmd, double value, double scale) {
    VByteArray canData;
    canData.vbAppendUint8((uint8_t)cmd);
    canData.vbAppendDouble32(value, scale);

    // 通过 USB 转发到 CAN 总线
    vesc->commands()->forwardCan(canId, canData);
}

// 使用示例
void controlCanDevice(VescInterface *vesc) {
    // 设置 CAN ID=1 的设备电流为 5.0A
    sendCanCommand(vesc, 1, CAN_PACKET_SET_CURRENT, 5.0, 1000.0);

    // 设置 CAN ID=2 的设备转速为 3000 RPM
    VByteArray rpmData;
    rpmData.vbAppendUint8(CAN_PACKET_SET_RPM);
    rpmData.vbAppendInt32(3000);
    vesc->commands()->forwardCan(2, rpmData);

    // 设置 CAN ID=3 的设备位置为 90 度
    sendCanCommand(vesc, 3, CAN_PACKET_SET_POS, 90.0, 1000000.0);
}
```

### 13.7 CRC16 查表实现 (高效)

```cpp
// crc.h
#ifndef CRC_H
#define CRC_H

#include <cstdint>

uint16_t crc16(const unsigned char *buf, unsigned int len);

#endif // CRC_H

// crc.cpp
#include "crc.h"

// CRC-16-CCITT 查表法 (多项式 0x1021)
static const uint16_t crc16_table[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
};

uint16_t crc16(const unsigned char *buf, unsigned int len) {
    uint16_t crc = 0;
    for (unsigned int i = 0; i < len; i++) {
        crc = (crc << 8) ^ crc16_table[((crc >> 8) ^ buf[i]) & 0xFF];
    }
    return crc;
}
```

---

## 附录 A: 常见问题与调试

### A.1 CRC 校验失败

**症状**: VESC Tool 报告 crcError，帧被丢弃。

**常见原因**:
- 波特率不匹配
- 帧格式错误（长度字节计算错误）
- 传输线上的噪声干扰
- 长帧的长度编码错误（未设置 0x80 标志位）

**调试建议**:
```python
# 验证 CRC 计算是否正确
def test_crc():
    test_data = bytes([0x05, 0xB8, 0x24, 0x01, 0x00])
    calculated = crc16(test_data)
    expected = 0xF9B4  # 应与预期的 CRC 一致
    print(f'CRC16: {calculated:04X} (expected: {expected:04X})')
    assert calculated == expected, 'CRC mismatch'
```

### A.2 VESC 无响应

**检查清单**:
1. 串口号是否正确
2. 波特率是否为 115200（默认）
3. VESC 是否上电且正常启动（LED 状态）
4. 是否有其他程序占用串口
5. 发送 COMM_ALIVE 后是否收到响应

### A.3 缩放因子错误

**常见错误**: 使用错误的缩放因子解码数据。

**示例**:
```python
# 错误: 占空比使用 1000 缩放而非 100000
duty_wrong = pop_int32() / 1000    # 得到 75000/1000 = 75.0 (错误!)
duty_correct = pop_int32() / 100000 # 得到 75000/100000 = 0.75 (正确)
```

### A.4 字节序错误

VESC 使用**小端序 (Little-Endian)**。
```python
# 错误: 使用大端序解析 (网络字节序)
value_wrong = struct.unpack('>i', data)[0]  # 大端, 错误!

# 正确: 使用小端序
value_correct = struct.unpack('<i', data)[0]  # 小端, 正确!
```

---

## 附录 B: 命令速查表

| ID | 名称 | 方向 | 请求长度 | 响应长度 | 说明 |
|----|------|------|---------|---------|------|
| 0 | COMM_FW_VERSION | REQ-RES | 1 | 5+ | 获取固件版本 |
| 1 | COMM_JUMP_TO_BOOTLOADER | CMD | 1 | - | 进入 bootloader |
| 2 | COMM_ERASE_NEW_APP | CMD | 1 | - | 擦除应用区 |
| 3 | COMM_WRITE_NEW_APP_DATA | CMD | 7+N | - | 写入固件数据 |
| 4 | COMM_GET_VALUES | REQ-RES | 1 | 49 | 获取实时值 |
| 5 | COMM_SET_DUTY | CMD | 5 | - | 设置占空比 |
| 6 | COMM_SET_CURRENT | CMD | 5 | - | 设置电流 |
| 7 | COMM_SET_CURRENT_BRAKE | CMD | 5 | - | 设置刹车电流 |
| 8 | COMM_SET_RPM | CMD | 5 | - | 设置转速 |
| 9 | COMM_SET_POS | CMD | 5 | - | 设置位置 |
| 10 | COMM_SET_HANDBRAKE | CMD | 5 | - | 设置手刹 |
| 11 | COMM_SET_DETECT | CMD | 5+4 | - | 启动检测 |
| 12 | COMM_SET_SERVO_POS | CMD | 3 | - | 设置舵机 |
| 13 | COMM_SET_MCCONF | CMD | 8+N | - | 写入电机配置 |
| 14 | COMM_GET_MCCONF | REQ-RES | 1 | 1+N | 读取电机配置 |
| 15 | COMM_GET_MCCONF_DEFAULT | REQ-RES | 1 | 1+N | 读取默认电机配置 |
| 16 | COMM_SET_APPCONF | CMD | 8+N | - | 写入应用配置 |
| 17 | COMM_GET_APPCONF | REQ-RES | 1 | 1+N | 读取应用配置 |
| 18 | COMM_GET_APPCONF_DEFAULT | REQ-RES | 1 | 1+N | 读取默认应用配置 |
| 19 | COMM_SAMPLE_PRINT | REQ-RES | 12 | 1+N | 采样数据 |
| 20 | COMM_TERMINAL_CMD | CMD | 3+N | - | 终端命令 |
| 21 | COMM_PRINT | PUSH | - | 3+N | 诊断打印 |
| 22 | COMM_ROTOR_POSITION | PUSH | - | 5 | 转子位置 |
| 23 | COMM_EXPERIMENT_SAMPLE | PUSH | - | 5+N | 实验采样 |
| 24 | COMM_DETECT_MOTOR_PARAM | PUSH | - | 13 | 电机参数检测 |
| 25 | COMM_DETECT_MOTOR_R_L | PUSH | - | 9 | R/L 检测 |
| 26 | COMM_DETECT_MOTOR_FLUX | PUSH | - | 5 | 磁链检测 |
| 27 | COMM_DETECT_ENCODER | PUSH | - | 6 | 编码器检测 |
| 28 | COMM_DETECT_HALL_FOC | PUSH | - | 25 | 霍尔 FOC 检测 |
| 29 | COMM_REBOOT | CMD | 1 | - | 重启 |
| 30 | COMM_ALIVE | REQ-RES | 1 | 1 | 心跳 |
| 31 | COMM_GET_DECODED_PPM | REQ-RES | 1 | 9 | PPM 解码值 |
| 32 | COMM_GET_DECODED_ADC | REQ-RES | 1 | 9 | ADC 解码值 |
| 33 | COMM_GET_DECODED_CHUK | REQ-RES | 1 | 5 | CHUK 解码值 |
| 34 | COMM_FORWARD_CAN | CMD | 5+N | - | CAN 转发 |
| 36 | COMM_CUSTOM_APP_DATA | REQ-RES | 5+N | 5+N | 自定义数据 |
| 37 | COMM_GET_STATS | REQ-RES | 1 | 41 | 统计信息 |
| 38 | COMM_LISP_READ_CODE | REQ-RES | 1 | 3+N | 读 Lisp 代码 |
| 39 | COMM_LISP_WRITE_CODE | CMD | 3+N | - | 写 Lisp 代码 |
| 40 | COMM_LISP_ERASE_CODE | CMD | 1 | - | 擦除 Lisp 代码 |
| 41 | COMM_LISP_SET_RUNNING | CMD | 2 | - | 设置 Lisp 运行 |
| 42 | COMM_LISP_GET_STATS | REQ-RES | 1 | 17 | Lisp 统计 |
| 49 | COMM_GET_IMU_DATA | REQ-RES | 1 | 53 | IMU 数据 |
| 53 | COMM_PING_CAN | REQ-RES | 1 | 5+4*N | CAN Ping |
| 54 | COMM_QML_ERASE | CMD | 1 | - | 擦除 QML |
| 55 | COMM_QML_WRITE | CMD | 7+N | - | 写入 QML |
| 56 | COMM_QML_READ | REQ-RES | 1 | 5+N | 读取 QML |
| 57 | COMM_SET_BMS | CMD | 1+N | - | BMS 设置 |

**说明**: REQ-RES = 请求-响应, CMD = 单向指令, PUSH = 主动推送。长度以字节为单位。

---

## 附录 C: 参考文献

1. VESC 固件源代码: https://github.com/vedderb/bldc
   - `datatypes.h` - 数据结构定义
   - `commands.h/c` - 命令层实现
   - `packet.h/c` - 帧层实现
2. VESC Tool 源代码: https://github.com/vedderb/vesc_tool
   - `vbytearray.h/cpp` - 序列化工具
   - `commands.h/cpp` - 命令编解码实现
   - `packet.h/cpp` - 帧处理器
3. VESC 通信协议文档: https://vesc-project.com/documentation
4. Benjamin Vedder 博士论文: "Development of an Open Source Electric Vehicle Control System"
5. CRC-16-CCITT 规范: https://www.lammertbies.nl/comm/info/crc-calculation.html

---

> **前置文档**: [01_VESC_Tool_Overview_and_Architecture.md](01_VESC_Tool_Overview_and_Architecture.md) -- VESC Tool 概述与系统架构
>
> **下一文档**: [02_VESC_Binary_Communication_Protocol.md](02_VESC_Binary_Communication_Protocol.md) -- VESC 二进制通信协议规范

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*

