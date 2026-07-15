# 基于 VESC Tool 架构的 STM32G4 上位机完整设计指南

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 14 |
| **文档主题** | STM32G4_FOC_template 上位机完整设计指南 |
| **参考项目** | VESC Tool (vedderb/vesc_tool) |
| **目标平台** | STM32G4 系列 FOC 电机控制器 |
| **日期** | 2026-07-15 |

---

## 目录

1. [项目目标与范围](#1-项目目标与范围)
2. [技术选型建议](#2-技术选型建议)
3. [系统架构设计](#3-系统架构设计)
4. [通信协议设计](#4-通信协议设计)
5. [固件端协议栈实现](#5-固件端协议栈实现)
6. [上位机核心模块实现](#6-上位机核心模块实现)
7. [UI 界面设计](#7-ui-界面设计)
8. [实时数据可视化](#8-实时数据可视化)
9. [参数配置系统实现](#9-参数配置系统实现)
10. [电机标定向导实现](#10-电机标定向导实现)
11. [固件更新实现](#11-固件更新实现)
12. [多设备与 CAN 支持](#12-多设备与-can-支持)
13. [完整开发路线图](#13-完整开发路线图)
14. [项目文件结构](#14-项目文件结构)
15. [关键代码骨架](#15-关键代码骨架)

---

## 1. 项目目标与范围

### 1.1 对标分析

| 特性 | VESC Tool | STM32G4 上位机 (目标) |
|------|-----------|----------------------|
| **平台** | Windows/macOS/Linux/Android/iOS | Windows/Linux (初始), 跨平台 (后续) |
| **框架** | Qt 5/6 Widgets + QML | Qt 6 Widgets (初始), 可选 QML |
| **通信协议** | VESC 自定义二进制协议 | 自定义二进制协议 (参考 VESC) |
| **连接方式** | USB, BLE, TCP/UDP, CAN | USB/Serial (初始), CAN (后续), BLE (后续) |
| **实时数据** | QCustomPlot, 50Hz | QCustomPlot/QtCharts, 50-100Hz |
| **参数配置** | XML + ConfigParams | JSON + 代码生成器 |
| **脚本系统** | LispBM + QML | 可选 Lua/JSON 宏 (后续) |
| **固件更新** | Bootloader + SWD | 自定义 Bootloader + 串口 |
| **许可证** | GPL/商业 | MIT/自定 |

### 1.2 功能优先级

```
P0 (核心 - 第1-2周):
  ✅ 串口通信 (115200, 8N1)
  ✅ 二进制帧协议 (起始/结束标记 + CRC16)
  ✅ 固件版本查询
  ✅ 实时电机值获取和显示 (电压/电流/转速/温度)
  ✅ 基本电机控制 (占空比/电流/速度)

P1 (重要 - 第3-6周):
  ✅ 参数配置读写 (JSON 定义 + UI 生成)
  ✅ 实时波形图 (电流/转速/温度)
  ✅ 仪表盘显示 (表盘/数值)
  ✅ FOC 参数自动检测 (R/L/λ)
  ✅ 编码器/霍尔校准
  ✅ 故障码显示和诊断

P2 (增强 - 第7-10周):
  ✅ 配置导入/导出 (JSON/CSV)
  ✅ 高速采样示波器
  ✅ 终端命令行
  ✅ CAN 总线多设备管理
  ✅ 固件更新 (串口 Bootloader)

P3 (高级 - 第11+周):
  ✅ 脚本支持 (Lua/JSON 宏)
  ✅ 自定义仪表盘布局
  ✅ BLE 无线连接
  ✅ TCP 网络连接
  ✅ 日志录制和回放
```

---

## 2. 技术选型建议

### 2.1 上位机框架

| 方案 | 优点 | 缺点 | 推荐指数 |
|------|------|------|----------|
| **Qt 6 (C++)** | 原生性能、丰富组件、VESC Tool 同款 | 学习曲线、许可证 | ★★★★★ |
| **PyQt6 / PySide6** | Python 生态、开发快、Qt 全部功能 | 性能略低、打包大 | ★★★★☆ |
| **Electron + Web** | Web 技术栈、大量 UI 库、跨平台 | 内存占用大、串口/蓝牙需原生模块 | ★★★☆☆ |
| **WPF (.NET)** | Windows 原生体验、Visual Studio 集成 | 仅 Windows | ★★★☆☆ |
| **Rust + egui** | 极快性能、小内存、安全 | 生态较小、UI 组件有限 | ★★★☆☆ |

**推荐**: Qt 6 C++ (与 VESC Tool 相同技术栈，文档参考价值最大化) 或 PySide6 (快速原型)。

### 2.2 通信库

| 库 | 用途 | 选择 |
|----|------|------|
| **QSerialPort** | USB/串口通信 | ✅ Qt 内置 |
| **pyserial** | Python 串口 | ✅ (Python 方案) |
| **QCanBus / SocketCAN** | CAN 通信 | ✅ (后续) |
| **Qt Bluetooth** | BLE 通信 | ✅ (后续) |
| **QTcpSocket / QUdpSocket** | 网络通信 | ✅ (后续) |

### 2.3 数据可视化

| 库 | 用途 | 选择 |
|----|------|------|
| **QCustomPlot** | 实时 2D 波形图 | ✅ (VESC Tool 同款) |
| **Qt Charts** | 各种图表 | 备选 (Qt 内置) |
| **matplotlib** | Python 图表 | ✅ (Python 方案) |
| **pyqtgraph** | 高速 Python 绘图 | ✅ (Python 方案) |

### 2.4 参数配置格式

| 格式 | 优点 | 缺点 | 推荐 |
|------|------|------|------|
| **JSON** | 人类可读、广泛支持、Qt 原生解析 | 不支持注释 (可用 JSONC) | ★★★★★ |
| **XML** | VESC Tool 同款、支持 Schema | 冗长 | ★★★☆☆ |
| **TOML** | 极简、支持注释 | C++ 生态较小 | ★★★☆☆ |
| **Protocol Buffers** | 类型安全、二进制高效 | 需要代码生成步骤 | ★★★★☆ |

**推荐**: JSON (开发简单) + Protocol Buffers (固件通信优化)

---

## 3. 系统架构设计

### 3.1 总体架构

```
┌─────────────────────────────────────────────────────────────┐
│                 STM32G4 Upper Computer (Qt)                  │
├─────────────────────────────────────────────────────────────┤
│                                                             │
│  ┌─────────────────────────────────────────────────────┐    │
│  │                   UI Layer (Widgets)                  │    │
│  │  ┌───────────┐ ┌──────────┐ ┌──────────┐            │    │
│  │  │ MainWindow│ │ RtData   │ │ MotorCfg │ ...        │    │
│  │  │  侧边导航  │ │ 实时数据  │ │ 电机配置  │            │    │
│  │  └───────────┘ └──────────┘ └──────────┘            │    │
│  └───────────────────────┬─────────────────────────────┘    │
│                          │ Qt Signals/Slots                  │
│  ┌───────────────────────┴─────────────────────────────┐    │
│  │                 Core Layer (核心层)                   │    │
│  │  ┌─────────────┐ ┌────────────┐ ┌────────────────┐  │    │
│  │  │ CentralHub  │ │ CommandCodec│ │ ConfigManager  │  │    │
│  │  │ 中央枢纽     │ │ 命令编解码   │ │ JSON 配置管理   │  │    │
│  │  └─────────────┘ └────────────┘ └────────────────┘  │    │
│  │  ┌─────────────┐ ┌────────────┐ ┌────────────────┐  │    │
│  │  │ PacketLayer │ │ PollingMgr │ │ FaultManager   │  │    │
│  │  │ 帧处理       │ │ 轮询管理    │ │ 故障管理        │  │    │
│  │  └─────────────┘ └────────────┘ └────────────────┘  │    │
│  └───────────────────────┬─────────────────────────────┘    │
│                          │                                   │
│  ┌───────────────────────┴─────────────────────────────┐    │
│  │               Transport Layer (传输层)                │    │
│  │  ┌─────────────┐ ┌────────────┐ ┌────────────────┐  │    │
│  │  │ SerialTrans │ │  CanTrans  │ │ (BleTrans)     │  │    │
│  │  │ QSerialPort │ │  SocketCAN │ │  Qt Bluetooth  │  │    │
│  │  └─────────────┘ └────────────┘ └────────────────┘  │    │
│  └─────────────────────────────────────────────────────┘    │
│                                                             │
├─────────────────────────────────────────────────────────────┤
│                    STM32G4 Firmware                          │
│  ┌──────────┐ ┌──────────────┐ ┌──────────┐ ┌──────────┐  │
│  │ Protocol │ │ FOC Engine   │ │ CANopen  │ │ Bootloader│  │
│  │ Handler  │ │ (电流/速度/位置)│ │ Stack    │ │          │  │
│  └──────────┘ └──────────────┘ └──────────┘ └──────────┘  │
└─────────────────────────────────────────────────────────────┘
```

### 3.2 CentralHub 类设计

```cpp
// CentralHub.h - 核心枢纽类
class CentralHub : public QObject {
    Q_OBJECT

public:
    explicit CentralHub(QObject *parent = nullptr);

    // === 连接管理 ===
    void connectSerial(const QString &port, int baudrate = 115200);
    void connectCan(const QString &interface);
    void disconnect();
    bool isConnected() const;

    // === 子系统访问 ===
    CommandCodec* codec() const { return mCodec; }
    ConfigManager* config() const { return mConfig; }
    PollingManager* polling() const { return mPolling; }
    FaultManager* faults() const { return mFaults; }
    FirmwareUpdater* updater() const { return mUpdater; }

    // === 设备信息 ===
    QString fwVersion() const;
    QString hwName() const;
    int canDeviceId() const;

signals:
    void connected();
    void disconnected();
    void connectionFailed(const QString &reason);
    void fwVersionReceived(const QString &version);
    void communicationError(const QString &error);

private:
    // 传输层
    SerialTransport *mSerialTransport;
    CanTransport *mCanTransport;

    // 协议层
    PacketLayer *mPacketLayer;
    CommandCodec *mCodec;

    // 管理层
    ConfigManager *mConfig;
    PollingManager *mPolling;
    FaultManager *mFaults;
    FirmwareUpdater *mUpdater;

    // 状态
    bool mConnected;
    QString mFwVersion;
    QString mHwName;
};
```

---

## 4. 通信协议设计

### 4.1 协议概述

为 STM32G4 上位机设计一个轻量级二进制协议（参考 VESC 协议但简化）：

```
帧格式:
┌──────────┬──────────┬──────────────────┬──────────┬──────────┐
│   SOF    │  Length  │     Payload       │  CRC16   │   EOF    │
│  1 byte  │  1 byte  │   (0-255 bytes)   │  2 bytes │  1 byte  │
│   0xA5   │   N      │                   │          │   0x5A   │
└──────────┴──────────┴──────────────────┴──────────┴──────────┘

SOF:    0xA5 (Start of Frame)
Length: 载荷字节数 (1-255)
Payload: [Command ID (1 byte)] + [Arguments...]
CRC16:  CRC-16-CCITT (多项式 0x1021)，覆盖 Payload 部分
EOF:    0x5A (End of Frame)

总帧长度: 5 + N 字节 (N = 载荷长度)
```

### 4.2 命令集定义

```cpp
// ProtocolCommands.h - 完整命令枚举
enum class G4Command : uint8_t {
    // === 系统命令 (0x00-0x0F) ===
    CMD_FW_VERSION          = 0x00,   // 获取固件版本
    CMD_REBOOT              = 0x01,   // 重启设备
    CMD_ALIVE               = 0x02,   // 心跳保活
    CMD_FAULT               = 0x03,   // 故障通知 (MCU→PC)
    CMD_JUMP_BOOTLOADER     = 0x04,   // 跳转 Bootloader

    // === 实时数据 (0x10-0x1F) ===
    CMD_GET_VALUES          = 0x10,   // 获取电机实时值
    CMD_GET_TEMPS           = 0x11,   // 获取温度
    CMD_GET_POSITION        = 0x12,   // 获取转子位置
    CMD_GET_IMU             = 0x13,   // 获取 IMU 数据
    CMD_GET_SYS_INFO        = 0x14,   // 获取系统信息

    // === 电机控制 (0x20-0x2F) ===
    CMD_SET_DUTY            = 0x20,   // 设置占空比
    CMD_SET_CURRENT         = 0x21,   // 设置电流
    CMD_SET_RPM             = 0x22,   // 设置转速
    CMD_SET_POS             = 0x23,   // 设置位置
    CMD_SET_BRAKE           = 0x24,   // 设置制动电流
    CMD_RELEASE_MOTOR       = 0x25,   // 释放电机

    // === 配置 (0x30-0x3F) ===
    CMD_GET_CONFIG          = 0x30,   // 获取全部配置
    CMD_SET_CONFIG          = 0x31,   // 设置全部配置
    CMD_GET_PARAM           = 0x32,   // 读取单个参数
    CMD_SET_PARAM           = 0x33,   // 设置单个参数
    CMD_SAVE_CONFIG         = 0x34,   // 保存配置到 Flash
    CMD_LOAD_DEFAULTS       = 0x35,   // 加载默认配置

    // === 检测校准 (0x40-0x4F) ===
    CMD_DETECT_RL           = 0x40,   // 检测 R/L
    CMD_DETECT_FLUX         = 0x41,   // 检测磁链
    CMD_DETECT_ENCODER      = 0x42,   // 检测编码器偏移
    CMD_DETECT_HALL         = 0x43,   // 检测霍尔传感器
    CMD_DETECT_RESULT       = 0x44,   // 检测结果 (MCU→PC)

    // === 数据采集 (0x50-0x5F) ===
    CMD_SAMPLE_START        = 0x50,   // 开始高速采样
    CMD_SAMPLE_DATA         = 0x51,   // 采样数据 (MCU→PC)
    CMD_SAMPLE_STOP         = 0x52,   // 停止采样

    // === 固件更新 (0x60-0x6F) ===
    CMD_FW_ERASE            = 0x60,   // 擦除 APP 区域
    CMD_FW_WRITE            = 0x61,   // 写入固件块
    CMD_FW_VERIFY           = 0x62,   // 验证固件
    CMD_FW_JUMP             = 0x63,   // 跳转新固件

    // === CAN 管理 (0x70-0x7F) ===
    CMD_CAN_FORWARD         = 0x70,   // CAN 转发
    CMD_CAN_PING            = 0x71,   // CAN Ping
    CMD_CAN_SCAN            = 0x72,   // CAN 扫描
    CMD_CAN_SET_ID          = 0x73,   // 设置 CAN ID

    // === 故障 (0x80-0x8F) ===
    CMD_FAULT_GET           = 0x80,   // 获取当前故障
    CMD_FAULT_CLEAR         = 0x81,   // 清除故障
    CMD_FAULT_HISTORY       = 0x82,   // 获取故障历史

    // === 终端 (0xF0-0xFF) ===
    CMD_TERMINAL_CMD        = 0xF0,   // 终端命令
    CMD_PRINT               = 0xF1,   // 终端输出 (MCU→PC)
};
```

### 4.3 命令载荷格式

```cpp
// ===== CMD_GET_VALUES (0x10) Response =====
// 总载荷: 1 + 4*6 + 2*4 + 1*2 = 35 bytes (最小)
struct MotorValuesPayload {
    uint8_t cmd_id;              // 0x10
    float v_bus;                 // 4B, 母线电压 [V]
    float i_motor;               // 4B, 电机电流 [A]
    float i_q;                   // 4B, q 轴电流 [A]
    float i_d;                   // 4B, d 轴电流 [A]
    float rpm;                   // 4B, 转速 [RPM]
    float duty;                  // 4B, 占空比 [0-1]
    int16_t temp_fet;            // 2B, FET 温度 [°C/10]
    int16_t temp_motor;          // 2B, 电机温度 [°C/10]
    int16_t pos;                 // 2B, 位置 [度/10]
    uint8_t fault_code;          // 1B, 故障码
    uint8_t can_id;              // 1B, CAN ID
};
// 使用 float (32-bit IEEE 754) 而不是定标整数
// 更简单但带宽稍高（35 vs 73 bytes for VESC MC_VALUES）

// ===== CMD_SET_DUTY (0x20) Request =====
// Payload: [0x20][duty_f32:4B]
// duty: 0.0 ~ 1.0

// ===== CMD_DETECT_RL (0x40) Request =====
// Payload: [0x40][current_f32:4B]
// current: 检测电流 [A]

// ===== CMD_DETECT_RESULT (0x44) Response =====
struct DetectResultPayload {
    uint8_t cmd_id;              // 0x44
    uint8_t detect_type;         // 0=R/L, 1=Flux, 2=Encoder, 3=Hall
    uint8_t status;              // 0=OK, 1=Fail, 2=InProgress
    float value1;                // 4B, R [Ω] 或 Offset [°] 等
    float value2;                // 4B, L [H] 或 Direction 等
    float value3;                // 4B, λ [Wb] 或 0
    float value4;                // 4B, ObsGain 或 0
};
```

### 4.4 协议层实现

```cpp
// PacketLayer.h
class PacketLayer : public QObject {
    Q_OBJECT

public:
    static const uint8_t SOF = 0xA5;
    static const uint8_t EOF = 0x5A;
    static const int MAX_PAYLOAD = 255;
    static const int MIN_FRAME_SIZE = 5; // SOF + Len + Payload[1] + CRC16[2] + EOF

    void processByte(uint8_t byte);
    QByteArray buildFrame(const QByteArray &payload);
    static uint16_t crc16(const uint8_t *data, int len);

signals:
    void frameReceived(const QByteArray &payload);
    void crcError();
    void frameError(const QString &error);

private:
    enum RxState {
        WAIT_SOF,
        WAIT_LENGTH,
        WAIT_DATA,
        WAIT_CRC1,
        WAIT_CRC2,
        WAIT_EOF
    };

    RxState mState = WAIT_SOF;
    QByteArray mBuffer;
    int mExpectedLength = 0;
    uint16_t mExpectedCrc = 0;
};

// PacketLayer.cpp
void PacketLayer::processByte(uint8_t byte) {
    switch (mState) {
    case WAIT_SOF:
        if (byte == SOF) {
            mState = WAIT_LENGTH;
            mBuffer.clear();
        }
        break;

    case WAIT_LENGTH:
        if (byte > 0 && byte <= MAX_PAYLOAD) {
            mExpectedLength = byte;
            mState = WAIT_DATA;
        } else {
            mState = WAIT_SOF; // 无效长度，重置
        }
        break;

    case WAIT_DATA:
        mBuffer.append(byte);
        if (mBuffer.size() >= mExpectedLength) {
            mState = WAIT_CRC1;
        }
        break;

    case WAIT_CRC1:
        mExpectedCrc = (uint16_t)byte << 8;
        mState = WAIT_CRC2;
        break;

    case WAIT_CRC2:
        mExpectedCrc |= byte;
        uint16_t calcCrc = crc16(
            reinterpret_cast<const uint8_t*>(mBuffer.constData()),
            mBuffer.size());
        if (calcCrc == mExpectedCrc) {
            mState = WAIT_EOF;
        } else {
            emit crcError();
            mState = WAIT_SOF;
        }
        break;

    case WAIT_EOF:
        if (byte == EOF) {
            emit frameReceived(mBuffer);
        } else {
            emit frameError("Invalid EOF byte");
        }
        mState = WAIT_SOF;
        break;
    }
}
```

---

## 5. 固件端协议栈实现

### 5.1 协议处理器

```c
// protocol_handler.h
#ifndef PROTOCOL_HANDLER_H
#define PROTOCOL_HANDLER_H

#include <stdint.h>
#include <stdbool.h>

#define PROTOCOL_SOF    0xA5
#define PROTOCOL_EOF    0x5A
#define PROTOCOL_MAX_PAYLOAD 255

// 接收状态机
typedef enum {
    RX_WAIT_SOF,
    RX_WAIT_LENGTH,
    RX_WAIT_DATA,
    RX_WAIT_CRC1,
    RX_WAIT_CRC2,
    RX_WAIT_EOF,
} rx_state_t;

// 协议处理器结构体
typedef struct {
    rx_state_t state;
    uint8_t rx_buffer[PROTOCOL_MAX_PAYLOAD];
    uint8_t rx_index;
    uint8_t rx_length;
    uint16_t rx_crc;

    // 发送缓冲区
    uint8_t tx_buffer[PROTOCOL_MAX_PAYLOAD + 5];
} protocol_handler_t;

// API
void protocol_init(protocol_handler_t *ph);
void protocol_process_byte(protocol_handler_t *ph, uint8_t byte);
void protocol_send_frame(protocol_handler_t *ph, const uint8_t *payload, uint8_t len);
uint16_t protocol_crc16(const uint8_t *data, uint8_t len);

// 回调：当完整帧到达时调用
extern void protocol_on_frame_received(const uint8_t *payload, uint8_t len);

#endif
```

```c
// protocol_handler.c
#include "protocol_handler.h"

static const uint16_t crc16_table[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    // ... (完整 256 项 CRC 表，省略以节省空间)
};

uint16_t protocol_crc16(const uint8_t *data, uint8_t len) {
    uint16_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc = (crc << 8) ^ crc16_table[((crc >> 8) ^ data[i]) & 0xFF];
    }
    return crc;
}

void protocol_init(protocol_handler_t *ph) {
    ph->state = RX_WAIT_SOF;
    ph->rx_index = 0;
    ph->rx_length = 0;
}

void protocol_process_byte(protocol_handler_t *ph, uint8_t byte) {
    switch (ph->state) {
    case RX_WAIT_SOF:
        if (byte == PROTOCOL_SOF) {
            ph->state = RX_WAIT_LENGTH;
            ph->rx_index = 0;
        }
        break;

    case RX_WAIT_LENGTH:
        if (byte > 0 && byte <= PROTOCOL_MAX_PAYLOAD) {
            ph->rx_length = byte;
            ph->state = RX_WAIT_DATA;
        } else {
            ph->state = RX_WAIT_SOF;
        }
        break;

    case RX_WAIT_DATA:
        ph->rx_buffer[ph->rx_index++] = byte;
        if (ph->rx_index >= ph->rx_length) {
            ph->state = RX_WAIT_CRC1;
        }
        break;

    case RX_WAIT_CRC1:
        ph->rx_crc = (uint16_t)byte << 8;
        ph->state = RX_WAIT_CRC2;
        break;

    case RX_WAIT_CRC2:
        ph->rx_crc |= byte;
        uint16_t calc = protocol_crc16(ph->rx_buffer, ph->rx_length);
        if (calc == ph->rx_crc) {
            ph->state = RX_WAIT_EOF;
        } else {
            ph->state = RX_WAIT_SOF;  // CRC 错误，丢弃
        }
        break;

    case RX_WAIT_EOF:
        if (byte == PROTOCOL_EOF) {
            protocol_on_frame_received(ph->rx_buffer, ph->rx_length);
        }
        ph->state = RX_WAIT_SOF;
        break;
    }
}

void protocol_send_frame(protocol_handler_t *ph, const uint8_t *payload, uint8_t len) {
    uint8_t idx = 0;
    ph->tx_buffer[idx++] = PROTOCOL_SOF;
    ph->tx_buffer[idx++] = len;
    for (uint8_t i = 0; i < len; i++) {
        ph->tx_buffer[idx++] = payload[i];
    }
    uint16_t crc = protocol_crc16(payload, len);
    ph->tx_buffer[idx++] = (crc >> 8) & 0xFF;
    ph->tx_buffer[idx++] = crc & 0xFF;
    ph->tx_buffer[idx++] = PROTOCOL_EOF;

    // 发送到 UART
    uart_send(ph->tx_buffer, idx);
}
```

### 5.2 命令分发器

```c
// command_dispatcher.c
#include "command_dispatcher.h"
#include "foc_engine.h"
#include "config.h"

// 当完整帧到达时由协议层调用
void protocol_on_frame_received(const uint8_t *payload, uint8_t len) {
    if (len < 1) return;
    uint8_t cmd = payload[0];

    switch (cmd) {
    case CMD_FW_VERSION:
        handle_fw_version(payload, len);
        break;
    case CMD_GET_VALUES:
        handle_get_values(payload, len);
        break;
    case CMD_SET_DUTY:
        handle_set_duty(payload, len);
        break;
    case CMD_SET_CURRENT:
        handle_set_current(payload, len);
        break;
    case CMD_SET_RPM:
        handle_set_rpm(payload, len);
        break;
    case CMD_GET_CONFIG:
        handle_get_config(payload, len);
        break;
    case CMD_SET_CONFIG:
        handle_set_config(payload, len);
        break;
    case CMD_SAVE_CONFIG:
        handle_save_config(payload, len);
        break;
    case CMD_DETECT_RL:
        handle_detect_rl(payload, len);
        break;
    case CMD_FW_WRITE:
        handle_fw_write(payload, len);
        break;
    // ... 更多命令处理
    default:
        break;
    }
}

void handle_get_values(const uint8_t *payload, uint8_t len) {
    (void)payload; (void)len;

    // 构建响应载荷
    uint8_t resp[64];
    uint8_t idx = 0;
    resp[idx++] = CMD_GET_VALUES;

    // 读取 FOC 引擎的当前值
    float v_bus = foc_get_bus_voltage();
    float i_motor = foc_get_motor_current();
    float i_q = foc_get_iq();
    float i_d = foc_get_id();
    float rpm = foc_get_rpm();
    float duty = foc_get_duty();
    int16_t temp_fet = (int16_t)(temp_read_fet() * 10);
    int16_t temp_motor = (int16_t)(temp_read_motor() * 10);
    int16_t pos = (int16_t)(encoder_read_position() * 10);
    uint8_t fault = fault_get_current();

    memcpy(&resp[idx], &v_bus, 4);    idx += 4;
    memcpy(&resp[idx], &i_motor, 4);  idx += 4;
    memcpy(&resp[idx], &i_q, 4);      idx += 4;
    memcpy(&resp[idx], &i_d, 4);      idx += 4;
    memcpy(&resp[idx], &rpm, 4);      idx += 4;
    memcpy(&resp[idx], &duty, 4);     idx += 4;
    memcpy(&resp[idx], &temp_fet, 2); idx += 2;
    memcpy(&resp[idx], &temp_motor, 2); idx += 2;
    memcpy(&resp[idx], &pos, 2);      idx += 2;
    resp[idx++] = fault;
    resp[idx++] = config_get_can_id();

    protocol_send_frame(&g_proto, resp, idx);
}
```

---

## 6. 上位机核心模块实现

### 6.1 CommandCodec

```cpp
// CommandCodec.h
class CommandCodec : public QObject {
    Q_OBJECT

public:
    // === 发送命令 ===
    void requestFwVersion();
    void requestValues();
    void setDuty(float duty);
    void setCurrent(float current);
    void setRpm(float rpm);
    void setPosition(float position);
    void setBrakeCurrent(float current);
    void releaseMotor();

    // 配置
    void requestConfig();
    void sendConfig(const QByteArray &config);
    void requestParam(const QString &name);
    void setParam(const QString &name, float value);
    void saveConfig();
    void loadDefaults();

    // 检测
    void startRLDetection(float current);
    void startFluxDetection(float current, float minErpm, float maxErpm);
    void startEncoderDetection(float current);
    void startHallDetection(float current);

    // 固件
    void eraseFirmware();
    void writeFirmwareChunk(uint32_t address, const QByteArray &data);
    void verifyFirmware(uint32_t crc32);
    void jumpToFirmware();

    // CAN
    void canForward(uint8_t targetId, const QByteArray &command);
    void canPing(uint8_t targetId);
    void canScan();
    void canSetId(uint8_t newId);

signals:
    // 数据接收信号
    void valuesReceived(const MotorValues &values);
    void fwVersionReceived(const QString &version);
    void configReceived(const QByteArray &config);
    void detectionResultReceived(const DetectionResult &result);
    void faultReceived(uint8_t code, const QString &name);
    void canDeviceFound(uint8_t id, const QString &fwVersion);
    void printReceived(const QString &text);

private:
    void sendCommand(G4Command cmd, const QByteArray &args = QByteArray());
    void onFrameReceived(const QByteArray &payload);
    PacketLayer *mPacketLayer;

    // 响应处理器
    void handleFwVersion(const QByteArray &payload);
    void handleValues(const QByteArray &payload);
    void handleConfig(const QByteArray &payload);
    void handleDetectionResult(const QByteArray &payload);
    void handleFault(const QByteArray &payload);
};
```

### 6.2 PollingManager

```cpp
// PollingManager.h
class PollingManager : public QObject {
    Q_OBJECT

public:
    enum PollCategory {
        POLL_VALUES,       // 电机值: 默认 50Hz
        POLL_TEMPS,        // 温度: 默认 10Hz
        POLL_POSITION,     // 位置: 默认 100Hz
        POLL_SYS_INFO,     // 系统信息: 默认 1Hz
        POLL_CAN_STATUS,   // CAN 状态: 默认 10Hz
        COUNT
    };

    explicit PollingManager(CommandCodec *codec, QObject *parent = nullptr);

    void start();
    void stop();
    void startCategory(PollCategory cat);
    void stopCategory(PollCategory cat);
    void setInterval(PollCategory cat, int ms);
    int interval(PollCategory cat) const;

private:
    CommandCodec *mCodec;
    QTimer *mTimers[COUNT];

    // 默认间隔 [ms]
    static const int DEFAULT_INTERVALS[COUNT];
};

const int PollingManager::DEFAULT_INTERVALS[] = {
    20,    // VALUES: 50Hz
    100,   // TEMPS: 10Hz
    10,    // POSITION: 100Hz
    1000,  // SYS_INFO: 1Hz
    100,   // CAN_STATUS: 10Hz
};

PollingManager::PollingManager(CommandCodec *codec, QObject *parent)
    : QObject(parent), mCodec(codec) {

    for (int i = 0; i < COUNT; i++) {
        mTimers[i] = new QTimer(this);
        mTimers[i]->setInterval(DEFAULT_INTERVALS[i]);
    }

    connect(mTimers[POLL_VALUES], &QTimer::timeout, mCodec, &CommandCodec::requestValues);
    // ... 连接其他定时器
}
```

### 6.3 ConfigManager

```cpp
// ConfigManager.h
class ConfigManager : public QObject {
    Q_OBJECT

public:
    struct ParamDef {
        QString name;           // C 宏名称: "FOC_CURRENT_KP"
        QString displayName;    // 显示名: "Current Kp"
        QString description;    // HTML 描述
        QString category;       // 分类: "FOC"
        QString subcategory;    // 子分类: "Current Control"
        enum Type { DOUBLE, INT, BOOL, ENUM } type;
        QVariant min, max, defaultValue;
        double step;
        QString unit;           // 单位: "Ω", "H", "A", ""
        QStringList enumOptions;// 枚举选项
    };

    bool loadConfigSchema(const QString &jsonPath);
    const QMap<QString, ParamDef>& params() const;

    QVariant getParam(const QString &name) const;
    void setParam(const QString &name, const QVariant &value);

    void requestAll();
    void sendAll();

    QJsonObject serializeForFile() const;

signals:
    void schemaLoaded(int paramCount);
    void paramChanged(const QString &name, const QVariant &value);
    void configLoaded();
    void configSaved();

private:
    CommandCodec *mCodec;
    QMap<QString, ParamDef> mParamDefs;
    QMap<QString, QVariant> mParamValues;
    QByteArray mRawConfig;
};
```

---

## 7. UI 界面设计

### 7.1 主窗口布局

```cpp
// MainWindow.h
class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);

private:
    void setupUI();
    void setupNavigation();
    void setupToolbar();
    void setupStatusBar();
    void setupBottomPanel();

    // 核心
    CentralHub *mHub;

    // UI 组件
    QListWidget *mNavList;           // 侧边导航
    QStackedWidget *mPageContainer;  // 页面容器
    QToolBar *mToolbar;              // 工具栏
    QStatusBar *mStatusBar;          // 状态栏

    // 底部控制面板
    QSlider *mDutySlider;
    QDoubleSpinBox *mCurrentSpinBox;
    QDoubleSpinBox *mSpeedSpinBox;
    QPushButton *mBrakeButton;

    // 页面
    RtDataPage *mRtDataPage;
    MotorConfigPage *mMotorConfigPage;
    TerminalPage *mTerminalPage;
    FirmwarePage *mFirmwarePage;
    DetectionWizard *mDetectionWizard;
};
```

### 7.2 页面列表

```
侧边导航栏:
  📊 Realtime Data       → RtDataPage
  ⚙️ Motor Configuration → MotorConfigPage
  🔧 FOC Settings         → FocSettingsPage
  📈 Sampled Data         → SampledDataPage
  🔍 Detection Wizard     → DetectionWizard
  🏥 Fault Diagnostics    → FaultPage
  💻 Terminal             → TerminalPage
  📦 Firmware Update      → FirmwarePage
  🌐 CAN Network          → CanNetworkPage
  📋 Log Viewer           → LogViewerPage
```

### 7.3 实时数据页设计

```
┌──────────────────────────────────────────────────────────┐
│  ⚡ Realtime Data                              [Reset]   │
├──────────────────────────────────────────────────────────┤
│                                                          │
│  ┌─────────┐ ┌─────────┐ ┌─────────┐ ┌─────────┐       │
│  │ Voltage │ │ Current │ │   RPM   │ │  Duty   │       │
│  │  48.2V  │ │  12.5A  │ │  3200   │ │  45.2%  │       │
│  └─────────┘ └─────────┘ └─────────┘ └─────────┘       │
│  ┌─────────┐ ┌─────────┐ ┌─────────┐ ┌─────────┐       │
│  │ FET Temp│ │ Mtr Temp│ │  Id     │ │  Iq     │       │
│  │  42.3°C │ │  38.1°C │ │ 0.5A   │ │ 12.4A   │       │
│  └─────────┘ └─────────┘ └─────────┘ └─────────┘       │
│                                                          │
│  ┌──────────────────────────────────────────────────┐    │
│  │  [Current ▾] [Speed ▾] [Temp ▾] [FOC ▾] [All]   │    │
│  │  ┌──────────────────────────────────────────┐    │    │
│  │  │  ▲ Current Waveform                       │    │    │
│  │  │  │    ╱╲                                  │    │    │
│  │  │  │   ╱  ╲    ╱╲    ╱╲                   │    │    │
│  │  │  │──╱    ╲──╱  ╲──╱  ╲────               │    │    │
│  │  │  └──────────────────────────────────────┘  │    │    │
│  │  │  0    2    4    6    8    10  [sec]        │    │    │
│  │  └──────────────────────────────────────────┘    │    │
│  └──────────────────────────────────────────────────┘    │
│                                                          │
│  Status: ● Connected | FW: v1.2.0 | CAN ID: 0 | 50 Hz  │
└──────────────────────────────────────────────────────────┘
```

---

## 8. 实时数据可视化

### 8.1 仪表盘组件

采用 QPainter 自定义绘制（参考 VESC Tool 的 CustomGauge）：

```cpp
class GaugeWidget : public QWidget {
    Q_OBJECT
    Q_PROPERTY(double value READ value WRITE setValue)
    Q_PROPERTY(double minValue READ minValue WRITE setMinValue)
    Q_PROPERTY(double maxValue READ maxValue WRITE setMaxValue)
    Q_PROPERTY(QString unit READ unit WRITE setUnit)
    Q_PROPERTY(QString label READ label WRITE setLabel)

public:
    // 弧形仪表盘，参考 Document 08 的完整实现
    void setValue(double v) {
        mTargetValue = v;
        mAnimTimer->start();
    }

protected:
    void paintEvent(QPaintEvent *event) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);

        // 背景弧
        drawArc(p, mMinValue, mMaxValue, darkColor);

        // 值弧
        drawArc(p, mMinValue, mCurrentValue, accentColor);

        // 指针
        drawNeedle(p, valueToAngle(mCurrentValue));

        // 数值文本
        drawValueText(p, mCurrentValue);

        // 标签
        drawLabel(p, mLabel);
    }
};
```

### 8.2 实时波形图

使用 QCustomPlot：

```cpp
class WaveformWidget : public QWidget {
    Q_OBJECT

public:
    WaveformWidget(QWidget *parent = nullptr) {
        mPlot = new QCustomPlot(this);
        mPlot->addGraph(); // graph 0
        mPlot->xAxis->setLabel("Time [s]");
        mPlot->setInteractions(QCP::iRangeDrag | QCP::iRangeZoom);

        mReplotTimer = new QTimer(this);
        mReplotTimer->setInterval(33); // ~30 FPS
        connect(mReplotTimer, &QTimer::timeout, this, &WaveformWidget::replot);
        mReplotTimer->start();
    }

    void appendData(double value) {
        double t = mElapsed.elapsed() / 1000.0;
        mTimeBuf.append(t);
        mValueBuf.append(value);

        // 限制缓冲区大小 (保留 30 秒)
        while (mTimeBuf.size() > 0 && mTimeBuf.first() < t - 30.0) {
            mTimeBuf.removeFirst();
            mValueBuf.removeFirst();
        }
    }

private:
    void replot() {
        mPlot->graph(0)->setData(mTimeBuf, mValueBuf);
        mPlot->xAxis->setRange(mTimeBuf.last() - 10.0, mTimeBuf.last());
        mPlot->graph(0)->rescaleValueAxis();
        mPlot->replot(QCustomPlot::rpQueuedReplot);
    }

    QCustomPlot *mPlot;
    QTimer *mReplotTimer;
    QElapsedTimer mElapsed;
    QVector<double> mTimeBuf, mValueBuf;
};
```

---

## 9. 参数配置系统实现

### 9.1 JSON Schema 格式

```json
{
  "version": "1.0",
  "firmware_min": "1.0.0",
  "firmware_max": "2.0.0",
  "parameters": [
    {
      "name": "FOC_CURRENT_KP",
      "display": "Current Kp",
      "description": "FOC current controller proportional gain. Higher = faster response but more noise.",
      "category": "FOC",
      "subcategory": "Current Control",
      "type": "double",
      "min": 0.0,
      "max": 1.0,
      "step": 0.001,
      "default": 0.05,
      "unit": ""
    },
    {
      "name": "FOC_CURRENT_KI",
      "display": "Current Ki",
      "category": "FOC",
      "subcategory": "Current Control",
      "type": "double",
      "min": 0.0,
      "max": 500.0,
      "step": 0.1,
      "default": 100.0,
      "unit": ""
    },
    {
      "name": "FOC_SENSOR_MODE",
      "display": "Sensor Mode",
      "category": "FOC",
      "subcategory": "General",
      "type": "enum",
      "options": ["Sensorless", "Encoder", "Hall", "HFI"],
      "default": "Sensorless"
    },
    {
      "name": "MOTOR_POLE_PAIRS",
      "display": "Motor Pole Pairs",
      "category": "Motor",
      "subcategory": "Basic",
      "type": "int",
      "min": 1,
      "max": 100,
      "default": 7
    }
  ]
}
```

### 9.2 参数编辑器生成

```cpp
// 根据 JSON schema 自动生成参数编辑 UI
class ParamEditFactory {
public:
    static QWidget* createEditor(const ConfigManager::ParamDef &def,
                                  QWidget *parent = nullptr) {
        switch (def.type) {
        case ConfigManager::ParamDef::DOUBLE:
            return createDoubleEditor(def, parent);
        case ConfigManager::ParamDef::INT:
            return createIntEditor(def, parent);
        case ConfigManager::ParamDef::BOOL:
            return createBoolEditor(def, parent);
        case ConfigManager::ParamDef::ENUM:
            return createEnumEditor(def, parent);
        }
        return nullptr;
    }

private:
    static QWidget* createDoubleEditor(const ConfigManager::ParamDef &def,
                                        QWidget *parent) {
        QDoubleSpinBox *spin = new QDoubleSpinBox(parent);
        spin->setRange(def.min.toDouble(), def.max.toDouble());
        spin->setSingleStep(def.step);
        spin->setSuffix(" " + def.unit);
        spin->setDecimals(4);
        return spin;
    }
    // ... 其他类型的编辑器创建
};
```

---

## 10. 电机标定向导实现

### 10.1 向导流程

```cpp
class DetectionWizard : public QWizard {
    Q_OBJECT

public:
    enum Pages {
        PAGE_WELCOME = 0,
        PAGE_RL_DETECTION = 1,
        PAGE_FLUX_DETECTION = 2,
        PAGE_ENCODER_DETECTION = 3,
        PAGE_HALL_DETECTION = 4,
        PAGE_SUMMARY = 5
    };

    DetectionWizard(CentralHub *hub, QWidget *parent = nullptr)
        : QWizard(parent), mHub(hub) {

        setPage(PAGE_WELCOME, new DetectionWelcomePage);
        setPage(PAGE_RL_DETECTION, new RLDetectionPage(mHub));
        setPage(PAGE_FLUX_DETECTION, new FluxDetectionPage(mHub));
        setPage(PAGE_ENCODER_DETECTION, new EncoderDetectionPage(mHub));
        setPage(PAGE_HALL_DETECTION, new HallDetectionPage(mHub));
        setPage(PAGE_SUMMARY, new DetectionSummaryPage);

        connect(mHub->codec(), &CommandCodec::detectionResultReceived,
                this, &DetectionWizard::onDetectionResult);
    }

private slots:
    void onDetectionResult(const DetectionResult &result) {
        switch (result.type) {
        case DETECT_RL:
            mRLResult = result;
            mRLPage->showResult(result);
            break;
        case DETECT_FLUX:
            mFluxResult = result;
            mFluxPage->showResult(result);
            break;
        // ...
        }
    }

private:
    CentralHub *mHub;
    DetectionResult mRLResult, mFluxResult, mEncoderResult, mHallResult;
};
```

---

## 11. 固件更新实现

### 11.1 Bootloader 协议

```cpp
class FirmwareUpdater : public QObject {
    Q_OBJECT

public:
    void startUpdate(const QString &firmwarePath) {
        QFile file(firmwarePath);
        if (!file.open(QIODevice::ReadOnly)) {
            emit error("Cannot open firmware file");
            return;
        }

        mFirmwareData = file.readAll();
        file.close();

        // Step 1: 跳转到 Bootloader
        emit statusUpdate("Entering bootloader...");
        mHub->codec()->jumpToBootloader();

        // 等待设备重启进入 Bootloader
        QTimer::singleShot(2000, this, &FirmwareUpdater::onBootloaderReady);
    }

private slots:
    void onBootloaderReady() {
        // Step 2: 擦除 APP 区域
        emit statusUpdate("Erasing application area...");
        mHub->codec()->eraseFirmware();

        QTimer::singleShot(1000, this, &FirmwareUpdater::startWriting);
    }

    void startWriting() {
        // Step 3: 分块写入
        const int CHUNK_SIZE = 256;
        mTotalChunks = (mFirmwareData.size() + CHUNK_SIZE - 1) / CHUNK_SIZE;
        mCurrentChunk = 0;

        writeNextChunk();
    }

    void writeNextChunk() {
        if (mCurrentChunk >= mTotalChunks) {
            // Step 4: 验证
            emit statusUpdate("Verifying firmware...");
            verifyFirmware();
            return;
        }

        int offset = mCurrentChunk * CHUNK_SIZE;
        int size = qMin(CHUNK_SIZE, mFirmwareData.size() - offset);
        QByteArray chunk = mFirmwareData.mid(offset, size);

        mHub->codec()->writeFirmwareChunk(APP_START_ADDR + offset, chunk);

        int progress = (mCurrentChunk + 1) * 100 / mTotalChunks;
        emit progressUpdate(progress);

        mCurrentChunk++;
        QTimer::singleShot(10, this, &FirmwareUpdater::writeNextChunk);
    }

signals:
    void progressUpdate(int percent);
    void statusUpdate(const QString &msg);
    void complete();
    void error(const QString &msg);

private:
    CentralHub *mHub;
    QByteArray mFirmwareData;
    int mTotalChunks;
    int mCurrentChunk;
};
```

---

## 12. 多设备与 CAN 支持

### 12.1 CAN 设备扫描

```cpp
class CanNetworkManager : public QObject {
    Q_OBJECT

public:
    struct CanDevice {
        uint8_t id;
        QString fwVersion;
        QString hwName;
        bool online;
        QDateTime lastSeen;
    };

    void scanDevices() {
        mDevices.clear();
        for (int id = 1; id <= 254; id++) {
            mHub->codec()->canPing(id);
        }
        // 结果通过 canDeviceFound 信号异步接收
    }

    void forwardCommand(uint8_t targetId, G4Command cmd, const QByteArray &args) {
        QByteArray fullCmd;
        fullCmd.append((char)cmd);
        fullCmd.append(args);
        mHub->codec()->canForward(targetId, fullCmd);
    }

    const QMap<uint8_t, CanDevice>& devices() const { return mDevices; }

signals:
    void deviceFound(uint8_t id);
    void scanComplete();

private:
    CentralHub *mHub;
    QMap<uint8_t, CanDevice> mDevices;
};
```

---

## 13. 完整开发路线图

### 13.1 详细时间线

```
Week 1-2: 基础通信与数据获取
  Day 1-3:   协议定义 + 固件端协议处理器
  Day 4-6:   上位机 PacketLayer + CommandCodec
  Day 7-8:   串口连接 + 固件版本查询
  Day 9-10:  CMD_GET_VALUES 实现 (固件 + 上位机)
  Day 11-12: 数值显示 UI (表盘组件)
  Day 13-14: 集成测试 + 调试

Week 3-4: 电机控制与实时数据
  Day 1-3:   占空比/电流/转速/位置控制
  Day 4-6:   QCustomPlot 集成 + 实时波形
  Day 7-8:   底部控制面板
  Day 9-10:  侧边导航 + 页面框架
  Day 11-12: 多定时器轮询系统
  Day 13-14: UI 完善 + 主题

Week 5-6: 配置系统
  Day 1-3:   JSON Schema 设计
  Day 4-6:   ConfigManager + 参数编辑器
  Day 7-8:   固件端配置读写
  Day 9-10:  配置导入/导出
  Day 11-12: Flash 保存/加载
  Day 13-14: 测试 + 文档

Week 7-8: 电机标定
  Day 1-3:   固件端 R/L/λ 检测算法
  Day 4-6:   标定向导 UI
  Day 7-8:   编码器/霍尔校准
  Day 9-12:  检测结果验证 + 调试
  Day 13-14: 完整标定流程测试

Week 9-10: 固件更新 + 高级功能
  Day 1-4:   Bootloader (固件端)
  Day 5-8:   上位机 FirmwareUpdater
  Day 9-10:  终端命令行
  Day 11-14: 故障诊断系统

Week 11-12: CAN 与多设备
  Day 1-4:   CAN 协议 + 固件端 CAN 驱动
  Day 5-7:   上位机 CAN Manager
  Day 8-10:  多设备扫描 + 控制
  Day 11-12: 批量配置
  Day 13-14: 同步控制

Week 13-14: BLE + 完善
  Day 1-7:   BLE 连接 (可选)
  Day 8-14:  测试、文档、打包
```

### 13.2 里程碑

| 里程碑 | 时间 | 交付物 |
|--------|------|--------|
| M1: 基本通信 | Week 2 | 串口连接 + 数据获取 + 数值显示 |
| M2: 电机控制 | Week 4 | 实时波形 + 电机控制面板 |
| M3: 参数配置 | Week 6 | JSON 配置系统 + 参数编辑器 |
| M4: 电机标定 | Week 8 | 自动检测向导 + 编码器校准 |
| M5: 固件更新 | Week 10 | Bootloader + 固件更新 |
| M6: 多设备 | Week 12 | CAN 网络 + 多设备管理 |
| M7: 发布 | Week 14 | Beta 版本 + 文档 |

---

## 14. 项目文件结构

```
STM32G4_UpperComputer/
├── CMakeLists.txt                    # CMake 构建 (推荐)
├── README.md                         # 项目说明
├── LICENSE                           # 许可证
│
├── src/                              # 源代码
│   ├── main.cpp                      # 应用入口
│   │
│   ├── core/                         # 核心层
│   │   ├── centralhub.h/cpp          # 中央枢纽
│   │   ├── commandcodec.h/cpp        # 命令编解码
│   │   ├── packetlayer.h/cpp         # 帧协议层
│   │   ├── pollingmanager.h/cpp      # 轮询管理
│   │   ├── configmanager.h/cpp       # 配置管理
│   │   ├── faultmanager.h/cpp        # 故障管理
│   │   └── firmwareupdater.h/cpp     # 固件更新
│   │
│   ├── transport/                    # 传输层
│   │   ├── serialtransport.h/cpp     # 串口
│   │   ├── cantransport.h/cpp        # CAN
│   │   └── bletransport.h/cpp        # BLE (后续)
│   │
│   ├── ui/                           # 界面层
│   │   ├── mainwindow.h/cpp          # 主窗口
│   │   ├── pages/                    # 页面
│   │   │   ├── rtdatapage.h/cpp      # 实时数据
│   │   │   ├── motorconfigpage.h/cpp # 电机配置
│   │   │   ├── focsettingspage.h/cpp # FOC 设置
│   │   │   ├── sampleddatapage.h/cpp # 采样数据
│   │   │   ├── detectionwizard.h/cpp # 检测向导
│   │   │   ├── faultpage.h/cpp       # 故障诊断
│   │   │   ├── terminalpage.h/cpp    # 终端
│   │   │   ├── firmwarepage.h/cpp    # 固件更新
│   │   │   ├── cannetworkpage.h/cpp  # CAN 网络
│   │   │   └── logviewerpage.h/cpp   # 日志查看
│   │   ├── widgets/                  # 自定义组件
│   │   │   ├── gaugewidget.h/cpp     # 仪表盘
│   │   │   ├── waveformwidget.h/cpp  # 波形图
│   │   │   ├── parameditor.h/cpp     # 参数编辑器基类
│   │   │   ├── doubleditor.h/cpp     # 浮点数编辑
│   │   │   ├── inteditor.h/cpp       # 整数编辑
│   │   │   ├── booleditor.h/cpp      # 布尔编辑
│   │   │   └── enumeditor.h/cpp      # 枚举编辑
│   │   └── dialogs/                  # 对话框
│   │       ├── connectiondialog.h/cpp
│   │       └── aboutdialog.h/cpp
│   │
│   └── utils/                        # 工具
│       ├── crc16.h/cpp               # CRC16 实现
│       ├── byteutils.h/cpp           # 字节操作
│       └── logger.h/cpp              # 日志工具
│
├── res/                              # 资源
│   ├── config/                       # 参数定义
│   │   └── parameters_v1_0.json      # JSON Schema
│   ├── icons/                        # 图标
│   ├── styles/                       # 样式表 (QSS)
│   │   └── dark_theme.qss
│   └── resources.qrc                 # Qt 资源索引
│
├── firmware/                         # 固件端代码
│   └── protocol_handler.h/c          # 协议处理器 (参考)
│
├── tests/                            # 测试
│   ├── test_packetlayer.cpp
│   ├── test_commandcodec.cpp
│   └── test_crc16.cpp
│
└── docs/                             # 文档
    └── ...
```

---

## 15. 关键代码骨架

### 15.1 main.cpp

```cpp
#include <QApplication>
#include "ui/mainwindow.h"
#include "core/centralhub.h"

int main(int argc, char *argv[]) {
    QApplication app(argc, argv);
    app.setApplicationName("STM32G4 FOC Tool");
    app.setApplicationVersion("1.0.0");
    app.setOrganizationName("STM32G4 Project");

    // 加载样式表
    QFile styleFile(":/styles/dark_theme.qss");
    if (styleFile.open(QIODevice::ReadOnly)) {
        app.setStyleSheet(styleFile.readAll());
        styleFile.close();
    }

    // 创建核心枢纽
    CentralHub hub;

    // 创建主窗口
    MainWindow mainWindow(&hub);
    mainWindow.setWindowTitle("STM32G4 FOC Upper Computer");
    mainWindow.resize(1280, 800);
    mainWindow.show();

    return app.exec();
}
```

### 15.2 CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.16)
project(STM32G4_UpperComputer VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt6 REQUIRED COMPONENTS
    Core Gui Widgets SerialPort
    # Charts       # 可选，替代 QCustomPlot
    # Network      # 后续 TCP/UDP
    # Bluetooth    # 后续 BLE
)

# QCustomPlot (拷贝到 thirdparty/qcustomplot)
add_library(qcustomplot thirdparty/qcustomplot/qcustomplot.cpp)
target_include_directories(qcustomplot PUBLIC thirdparty/qcustomplot)
target_link_libraries(qcustomplot PUBLIC Qt6::Core Qt6::Gui Qt6::Widgets Qt6::PrintSupport)

# 主应用
add_executable(${PROJECT_NAME}
    src/main.cpp
    src/core/centralhub.cpp
    src/core/commandcodec.cpp
    src/core/packetlayer.cpp
    src/core/pollingmanager.cpp
    src/core/configmanager.cpp
    src/core/faultmanager.cpp
    src/core/firmwareupdater.cpp
    src/transport/serialtransport.cpp
    src/ui/mainwindow.cpp
    src/ui/pages/rtdatapage.cpp
    src/ui/pages/motorconfigpage.cpp
    src/ui/widgets/gaugewidget.cpp
    src/ui/widgets/waveformwidget.cpp
    src/utils/crc16.cpp
)

target_link_libraries(${PROJECT_NAME} PRIVATE
    Qt6::Core Qt6::Gui Qt6::Widgets Qt6::SerialPort
    qcustomplot
)

target_include_directories(${PROJECT_NAME} PRIVATE src)
```

---

## 附录 A: 与 VESC Tool 的架构差异对照

| 组件 | VESC Tool | STM32G4 上位机 |
|------|-----------|----------------|
| UI 框架 | Qt Widgets + QML | Qt Widgets (初始) |
| 配置格式 | XML (按固件版本) | JSON (单版本，可扩展) |
| 数据编码 | 定标整数 (int16/int32) | 直接 float (IEEE 754) |
| CRC 算法 | CRC16-CCITT (0x1021) | CRC16-CCITT (0x1021) 相同 |
| 帧标记 | 0x02/0x03 SOF, 0x03 EOF | 0xA5 SOF, 0x5A EOF |
| 命令空间 | 单字节 ID (0-255) | 单字节 ID, 分类组织 |
| 脚本引擎 | LispBM + QML | 可选 Lua/JSON |
| 固件更新 | Bootloader + SWD + ESP | Bootloader (串口) |
| CAN 协议 | 29-bit 扩展 ID, (CMD<<8)\|ID | 自定义 CAN 帧格式 |
| 许可证 | GPL/商业 | MIT |

## 附录 B: 快速开始指南

```
1. 克隆项目
   git clone <项目仓库>

2. 安装 Qt 6
   https://www.qt.io/download

3. 构建
   mkdir build && cd build
   cmake .. -DCMAKE_PREFIX_PATH=/path/to/Qt/6.x.x/gcc_64
   make -j8

4. 连接 STM32G4 硬件 (USB CDC)
   设备管理器确认 COM 端口号

5. 运行
   ./STM32G4_UpperComputer

6. 点击 Connect → 选择 COM 端口 → 开始使用
```

## 附录 C: Python 版快速原型

如果需要快速验证，可以使用 Python + PySide6：

```python
# minimal_upper_computer.py
import sys
import struct
from PySide6.QtWidgets import QApplication, QMainWindow, QLabel, QVBoxLayout, QWidget
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from PySide6.QtCore import QTimer

SOF = 0xA5
EOF = 0x5A

class MinimalUpperComputer(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("STM32G4 Minimal Tool")

        # UI
        central = QWidget()
        layout = QVBoxLayout(central)
        self.voltage_label = QLabel("Voltage: --- V")
        self.current_label = QLabel("Current: --- A")
        self.rpm_label = QLabel("RPM: ---")
        layout.addWidget(self.voltage_label)
        layout.addWidget(self.current_label)
        layout.addWidget(self.rpm_label)
        self.setCentralWidget(central)

        # Serial
        self.serial = QSerialPort()
        self.serial.setBaudRate(115200)
        self.serial.readyRead.connect(self.on_data)

        # Auto-connect to first available port
        ports = QSerialPortInfo.availablePorts()
        if ports:
            self.serial.setPort(ports[0])
            self.serial.open(QSerialPort.ReadWrite)
            print(f"Connected to {ports[0].portName()}")

        # Poll timer
        self.timer = QTimer()
        self.timer.timeout.connect(self.request_values)
        self.timer.start(20)  # 50 Hz

        # Rx buffer
        self.rx_buffer = bytearray()
        self.rx_state = 'WAIT_SOF'

    def request_values(self):
        """Send CMD_GET_VALUES"""
        payload = bytes([0x10])  # CMD_GET_VALUES
        frame = self.build_frame(payload)
        if self.serial.isOpen():
            self.serial.write(frame)

    def on_data(self):
        """Process incoming bytes"""
        while self.serial.bytesAvailable():
            byte = self.serial.read(1)[0]
            self.process_byte(byte)

    # ... (implement frame parsing and CRC verification)

if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = MinimalUpperComputer()
    window.show()
    sys.exit(app.exec())
```

---

> **起始文档**: [01_VESC_Tool_Overview_and_Architecture.md](01_VESC_Tool_Overview_and_Architecture.md) — VESC Tool 系统架构概述

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*

---

## 📚 完整文档系列

本参考手册共 **14 篇文档**，涵盖 VESC Tool 的完整架构和通信协议分析：

| 编号 | 文档 | 主题 |
|------|------|------|
| 01 | VESC Tool 概述与系统架构 | 生态系统、设计哲学、分层架构、项目结构 |
| 02 | 二进制通信协议 | 帧格式、CRC16-CCITT、接收状态机、完整实现 |
| 03 | 命令集完整参考 | 所有 COMM_PACKET_ID 的载荷格式和参数 |
| 04 | 数据结构与类型系统 | MC_VALUES、MCCONF、APPCONF、VByteArray |
| 05 | 参数配置系统 | XML Schema、参数类型、序列化、编辑器 |
| 06 | 传输层架构 | 串口/BLE/TCP/CAN 通信详解 |
| 07 | UI 架构 | 桌面 Widget、移动 QML、页面、组件 |
| 08 | 实时数据流与可视化 | 多定时器轮询、QCustomPlot、示波器 |
| 09 | 电机检测与校准 | FOC 参数检测、霍尔/编码器校准 |
| 10 | 固件更新与 Bootloader | SWD、串口 Bootloader、ESP32 编程 |
| 11 | 脚本与扩展系统 | LispBM、QML 脚本、VESC Package |
| 12 | 连接管理与多设备 | 扫描、CAN 转发、批量管理 |
| 13 | 故障码与诊断 | 完整故障码、DRV 诊断、故障日志 |
| 14 | **STM32G4 上位机设计指南** | 技术选型、架构、协议、完整实现 |
