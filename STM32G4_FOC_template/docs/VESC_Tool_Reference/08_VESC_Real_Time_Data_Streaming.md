# VESC 实时数据流与可视化系统参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 08 |
| **文档主题** | VESC 实时数据流与可视化系统 |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **日期** | 2026-07-15 |

---

## 目录

1. [实时遥测架构概述](#1-实时遥测架构概述)
2. [多定时器轮询系统](#2-多定时器轮询系统)
3. [MC_VALUES 数据管道](#3-mc_values-数据管道)
4. [QCustomPlot 集成](#4-qcustomplot-集成)
5. [仪表盘可视化](#5-仪表盘可视化)
6. [高速采样示波器](#6-高速采样示波器)
7. [数字信号处理](#7-数字信号处理)
8. [转子位置流](#8-转子位置流)
9. [IMU 数据流](#9-imu-数据流)
10. [性能优化策略](#10-性能优化策略)
11. [数据导出](#11-数据导出)
12. [日志分析](#12-日志分析)
13. [STM32G4 项目实现指南](#13-stm32g4-项目实现指南)

---

## 1. 实时遥测架构概述

### 1.1 数据流全景

VESC Tool 的实时数据系统是一个精心设计的多频率、多通道遥测管道。其核心设计原则是 **频率解耦** —— 数据采集频率与 UI 刷新频率完全分离。

```
┌─────────────────────────────────────────────────────────────────┐
│                         VESC 固件                                │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌──────────┐       │
│  │ MC_VALUES│  │IMU_VALUES│  │APP_DATA  │  │BMS_DATA  │       │
│  │ Generator│  │ Generator│  │ Generator│  │ Generator│       │
│  └────┬─────┘  └────┬─────┘  └────┬─────┘  └────┬─────┘       │
└───────┼─────────────┼─────────────┼─────────────┼──────────────┘
        │             │             │             │
   ┌────┴────┐   ┌────┴────┐   ┌────┴────┐   ┌────┴────┐
   │ 50Hz    │   │ 50Hz    │   │ 20Hz    │   │ 10Hz    │    轮询频率
   │ RtTimer │   │ ImuTimer│   │ AppTimer│   │ BmsTimer│
   └────┬────┘   └────┬────┘   └────┬────┘   └────┬────┘
        │             │             │             │
   ┌────┴─────────────┴─────────────┴─────────────┴────┐
   │              Commands::processPacket()              │
   │        解析 → 信号发射 → UI 组件接收                   │
   └────────────────────────┬───────────────────────────┘
                            │
        ┌───────────────────┼───────────────────┐
        │                   │                   │
   ┌────┴────┐         ┌────┴────┐         ┌────┴────┐
   │ 实时图表 │         │ 仪表盘  │         │ 数值显示 │
   │ QCustom │         │ Gauge   │         │ Labels  │
   │ Plot    │         │ Widget  │         │         │
   └─────────┘         └─────────┘         └─────────┘
           ↑                   ↑                   ↑
           └───────────────────┴───────────────────┘
                    20ms UI 刷新定时器
```

### 1.2 核心设计原则

#### 原则一：频率解耦

数据到达频率（由 VESC 固件决定）与 UI 刷新频率（由应用程序决定）完全解耦：

```cpp
// 数据到达：由 VESC 固件速度决定（通常 50Hz）
void PageRtData::valuesReceived(MC_VALUES values) {
    // 只追加数据，不触发重绘
    mBufferVIn.append(values.v_in);
    mBufferCurrent.append(values.current_motor);
    mBufferRpm.append(values.rpm);
    // ...
}

// UI 刷新：由 20ms 定时器独立驱动（50Hz）
void PageRtData::timerSlot() {
    // 批量更新所有图表
    updateAllPlots();
}
```

#### 原则二：环形缓冲区

每个遥测指标使用固定大小的环形缓冲区，自动丢弃旧数据：

```cpp
template<typename T>
class RingBuffer {
    QVector<T> mData;
    int mMaxSize;
    int mWriteIndex;

public:
    RingBuffer(int maxSize) : mMaxSize(maxSize), mWriteIndex(0) {
        mData.resize(maxSize);
    }

    void append(const T &value) {
        mData[mWriteIndex % mMaxSize] = value;
        mWriteIndex++;
    }

    // 获取按时间顺序排列的数据
    QVector<T> getOrderedData() const {
        QVector<T> result;
        int start = qMax(0, mWriteIndex - mMaxSize);
        for (int i = 0; i < mMaxSize && (start + i) < mWriteIndex; i++) {
            int idx = (start + i) % mMaxSize;
            result.append(mData[idx]);
        }
        return result;
    }
};
```

#### 原则三：批量重绘

高速采样数据的重绘不是每收到一个数据块就触发一次，而是收集完整缓冲区后一次性批量重绘。

#### 原则四：信令开销最小化

使用 Qt 的 DirectConnection（同线程）或 QueuedConnection（跨线程），确保信号传递效率。

### 1.3 数据分类与频率

| 数据类别 | 轮询定时器 | 默认频率 | 数据大小 | 延迟敏感 | 用途 |
|----------|-----------|----------|----------|----------|------|
| **实时电机值** | mPollRtTimer | 50 Hz | ~100 bytes | 中等 | 遥测波形、仪表盘 |
| **IMU 数据** | mPollImuTimer | 50 Hz | ~60 bytes | 中等 | 姿态显示、3D 可视化 |
| **应用数据** | mPollAppTimer | 20 Hz | ~30 bytes | 低 | PPM/ADC 输入显示 |
| **BMS 数据** | mPollBmsTimer | 10 Hz | ~50 bytes | 低 | 电池状态监控 |
| **转子位置** | 专用通道 | ~100 Hz | 8 bytes | 高 | 位置环调试 |
| **采样数据** | 按需触发 | >1 kHz | >10 KB | 低（批处理） | 示波器、FFT 分析 |
| **状态更新** | mTimer | 50 Hz | N/A | 低 | 连接状态、UI 刷新 |

---

## 2. 多定时器轮询系统

### 2.1 定时器架构

VESC Tool 使用 5 个独立的 QTimer 来管理不同类型的数据采集：

```
T=0ms     T=20ms    T=50ms    T=100ms   T=200ms
│         │         │         │         │
├─ mTimer (50Hz, 20ms) ─────────────────────→│ UI 状态更新
├─ mPollRtTimer (50Hz, 20ms) ───────────────→│ 电机值轮询
├─ mPollImuTimer (50Hz, 20ms) ───────────────→│ IMU 数据轮询
├─ mPollAppTimer (20Hz, 50ms) ───────────────→│ 应用数据轮询
├─ mPollBmsTimer (10Hz, 100ms) ──────────────→│ BMS 数据轮询
```

### 2.2 定时器初始化

```cpp
// VescInterface 构造函数中的定时器设置
VescInterface::VescInterface(QObject *parent) : QObject(parent) {
    // 主定时器：20ms (50Hz) - 用于 UI 状态更新和超时检测
    mTimer = new QTimer(this);
    mTimer->setInterval(20);
    connect(mTimer, &QTimer::timeout, this, &VescInterface::timerSlot);
    mTimer->start();

    // 实时数据轮询定时器：默认 20ms (50Hz)
    mPollRtTimer = new QTimer(this);
    mPollRtTimer->setInterval(20);
    connect(mPollRtTimer, &QTimer::timeout, this, [this]() {
        if (mIsConnected && mFwVersionCnt >= 0) {
            mCommands->getValues();
        }
    });

    // IMU 轮询定时器：默认 20ms (50Hz)
    mPollImuTimer = new QTimer(this);
    mPollImuTimer->setInterval(20);
    connect(mPollImuTimer, &QTimer::timeout, this, [this]() {
        if (mIsConnected && mImuSupported) {
            mCommands->getImuData();
        }
    });

    // 应用数据轮询定时器：默认 50ms (20Hz)
    mPollAppTimer = new QTimer(this);
    mPollAppTimer->setInterval(50);
    connect(mPollAppTimer, &QTimer::timeout, this, [this]() {
        if (mIsConnected) {
            mCommands->getDecodedPpm();
            mCommands->getDecodedAdc();
        }
    });

    // BMS 轮询定时器：默认 100ms (10Hz)
    mPollBmsTimer = new QTimer(this);
    mPollBmsTimer->setInterval(100);
    connect(mPollBmsTimer, &QTimer::timeout, this, [this]() {
        if (mIsConnected && mBmsSupported) {
            mCommands->getBmsData();
        }
    });
}
```

### 2.3 定时器生命周期管理

```cpp
void VescInterface::startPolling() {
    mPollRtTimer->start();
    mPollImuTimer->start();
    mPollAppTimer->start();
    mPollBmsTimer->start();
}

void VescInterface::stopPolling() {
    mPollRtTimer->stop();
    mPollImuTimer->stop();
    mPollAppTimer->stop();
    mPollBmsTimer->stop();
}

void VescInterface::setPollRtInterval(int ms) {
    mPollRtTimer->setInterval(ms);
}

// 连接建立时自动开始轮询
void VescInterface::onConnectionEstablished() {
    startPolling();
}

// 断开连接时停止轮询
void VescInterface::onDisconnected() {
    stopPolling();
}
```

### 2.4 智能轮询策略

VESC Tool 不是盲目地一直轮询，而是实现了智能轮询：

```cpp
// 只在相关页面可见时才轮询对应数据
void MainWindow::onPageChanged(int index) {
    QWidget *currentPage = pageContainer->widget(index);

    // 实时数据页面可见 → 启动高速遥测轮询
    if (qobject_cast<PageRtData*>(currentPage)) {
        mVescIf->setPollRtInterval(20);  // 50Hz
        mVescIf->startPolling();
    }
    // 配置页面 → 降低轮询频率以节省带宽
    else if (qobject_cast<PageMotor*>(currentPage)) {
        mVescIf->setPollRtInterval(100); // 10Hz
    }
    // 固件更新页面 → 完全停止轮询
    else if (qobject_cast<PageFirmware*>(currentPage)) {
        mVescIf->stopPolling();
    }
}
```

---

## 3. MC_VALUES 数据管道

### 3.1 从固件到 UI 的完整数据流

```
VESC 固件                                   VESC Tool
════════                                   ════════
mc_interface_read_values()                  Commands::getValues()
  │                                           │
  │ 填充 mc_values 结构体                      │ 发送 COMM_GET_VALUES (0x04)
  │                                           │
  ▼                                           ▼
commands_send_values()                      packetReceived(QByteArray)
  │                                           │
  │ [0x04][v_in_high][v_in_low]...            │ 剥离帧头/帧尾/CRC
  │                                           │
  ▼                                           ▼
packet_send_packet()                        Commands::processPacket()
  │                                           │
  │ [0x02][len][payload][crc16][0x03]         │ switch(cmd) { case COMM_GET_VALUES: ... }
  │                                           │
  ▼                                           ▼
UART/TCP/BLE 发送                           emit valuesReceived(MC_VALUES)
                                               │
                                               ▼
                                            PageRtData::valuesReceived()
                                               │
                                               ├→ 追加到环形缓冲区
                                               ├→ 更新仪表盘
                                               └→ (定时器触发) 更新图表
```

### 3.2 完整序列化/反序列化实现

```cpp
// 固件端序列化（commands.c）
void commands_send_values(mc_values *val) {
    int32_t send_index = 0;
    // 注意：使用全局发送缓冲区，线程安全由 mutex 保护
    commands_send_lock();

    send_buffer_global[send_index++] = COMM_GET_VALUES;          // byte 0: 命令ID

    // v_in: float → int16, scale 1e1
    buffer_append_int16(send_buffer_global, val->v_in * 1e1, &send_index);       // bytes 1-2

    // temp_mos: float → int16, scale 1e1
    buffer_append_int16(send_buffer_global, val->temp_mos * 1e1, &send_index);   // bytes 3-4

    // temp_mos_1: float → int16, scale 1e1
    buffer_append_int16(send_buffer_global, val->temp_mos_1 * 1e1, &send_index); // bytes 5-6

    // temp_mos_2: float → int16, scale 1e1
    buffer_append_int16(send_buffer_global, val->temp_mos_2 * 1e1, &send_index); // bytes 7-8

    // temp_mos_3: float → int16, scale 1e1
    buffer_append_int16(send_buffer_global, val->temp_mos_3 * 1e1, &send_index); // bytes 9-10

    // temp_motor: float → int16, scale 1e1
    buffer_append_int16(send_buffer_global, val->temp_motor * 1e1, &send_index); // bytes 11-12

    // current_motor: float → int32, scale 1e2
    buffer_append_int32(send_buffer_global, val->current_motor * 1e2, &send_index); // bytes 13-16

    // current_in: float → int32, scale 1e2
    buffer_append_int32(send_buffer_global, val->current_in * 1e2, &send_index);    // bytes 17-20

    // id: float → int32, scale 1e2
    buffer_append_int32(send_buffer_global, val->id * 1e2, &send_index);            // bytes 21-24

    // iq: float → int32, scale 1e2
    buffer_append_int32(send_buffer_global, val->iq * 1e2, &send_index);            // bytes 25-28

    // rpm: float → int32, scale 1e0
    buffer_append_int32(send_buffer_global, val->rpm * 1e0, &send_index);           // bytes 29-32

    // duty_now: float → int16, scale 1e3
    buffer_append_int16(send_buffer_global, val->duty_now * 1e3, &send_index);      // bytes 33-34

    // amp_hours: float → int32, scale 1e4
    buffer_append_int32(send_buffer_global, val->amp_hours * 1e4, &send_index);     // bytes 35-38

    // amp_hours_charged: float → int32, scale 1e4
    buffer_append_int32(send_buffer_global, val->amp_hours_charged * 1e4, &send_index); // bytes 39-42

    // watt_hours: float → int32, scale 1e4
    buffer_append_int32(send_buffer_global, val->watt_hours * 1e4, &send_index);    // bytes 43-46

    // watt_hours_charged: float → int32, scale 1e4
    buffer_append_int32(send_buffer_global, val->watt_hours_charged * 1e4, &send_index); // bytes 47-50

    // tachometer: int → int32
    buffer_append_int32(send_buffer_global, val->tachometer, &send_index);          // bytes 51-54

    // tachometer_abs: int → int32
    buffer_append_int32(send_buffer_global, val->tachometer_abs, &send_index);      // bytes 55-58

    // position: float → int32, scale 1e6
    buffer_append_int32(send_buffer_global, val->position * 1e6, &send_index);      // bytes 59-62

    // fault_code: enum → int8
    send_buffer_global[send_index++] = (uint8_t)val->fault_code;                     // byte 63

    // vesc_id: int → int8
    send_buffer_global[send_index++] = (uint8_t)val->vesc_id;                        // byte 64

    // vd: float → int32, scale 1e3
    buffer_append_int32(send_buffer_global, val->vd * 1e3, &send_index);            // bytes 65-68

    // vq: float → int32, scale 1e3
    buffer_append_int32(send_buffer_global, val->vq * 1e3, &send_index);            // bytes 69-72

    commands_send_unlock();
    commands_send_packet(send_buffer_global, send_index);
}
```

```cpp
// VESC Tool 端反序列化（Commands::processMcValues）
void Commands::processMcValues(VByteArray &vb) {
    MC_VALUES values;

    // 注意：数据已由 processPacket 剥离了命令 ID 字节
    values.v_in = vb.vbPopFrontDouble16(1e1);           // 2 bytes, ÷10
    values.temp_mos = vb.vbPopFrontDouble16(1e1);       // 2 bytes, ÷10
    values.temp_mos_1 = vb.vbPopFrontDouble16(1e1);     // 2 bytes, ÷10
    values.temp_mos_2 = vb.vbPopFrontDouble16(1e1);     // 2 bytes, ÷10
    values.temp_mos_3 = vb.vbPopFrontDouble16(1e1);     // 2 bytes, ÷10
    values.temp_motor = vb.vbPopFrontDouble16(1e1);     // 2 bytes, ÷10

    values.current_motor = vb.vbPopFrontDouble32(1e2);  // 4 bytes, ÷100
    values.current_in = vb.vbPopFrontDouble32(1e2);     // 4 bytes, ÷100
    values.id = vb.vbPopFrontDouble32(1e2);             // 4 bytes, ÷100
    values.iq = vb.vbPopFrontDouble32(1e2);             // 4 bytes, ÷100

    values.rpm = vb.vbPopFrontDouble32(1e0);            // 4 bytes, no scaling
    values.duty_now = vb.vbPopFrontDouble16(1e3);       // 2 bytes, ÷1000

    values.amp_hours = vb.vbPopFrontDouble32(1e4);      // 4 bytes, ÷10000
    values.amp_hours_charged = vb.vbPopFrontDouble32(1e4);// 4 bytes, ÷10000
    values.watt_hours = vb.vbPopFrontDouble32(1e4);     // 4 bytes, ÷10000
    values.watt_hours_charged = vb.vbPopFrontDouble32(1e4);// 4 bytes, ÷10000

    values.tachometer = vb.vbPopFrontInt32();           // 4 bytes
    values.tachometer_abs = vb.vbPopFrontInt32();       // 4 bytes
    values.position = vb.vbPopFrontDouble32(1e6);       // 4 bytes, ÷1000000

    values.fault_code = (mc_fault_code)vb.vbPopFrontInt8(); // 1 byte
    values.vesc_id = vb.vbPopFrontInt8();               // 1 byte

    values.vd = vb.vbPopFrontDouble32(1e3);             // 4 bytes, ÷1000 (newer FW)
    values.vq = vb.vbPopFrontDouble32(1e3);             // 4 bytes, ÷1000 (newer FW)

    emit valuesReceived(values);
}
```

### 3.3 完整 MC_VALUES 字节映射表

| 字节偏移 | 字段 | 类型 | 字节数 | 缩放 | 解码公式 |
|----------|------|------|--------|------|----------|
| 0 | cmd_id | uint8 | 1 | N/A | COMM_GET_VALUES = 4 |
| 1-2 | v_in | int16 | 2 | ×10 | raw / 10.0 |
| 3-4 | temp_mos | int16 | 2 | ×10 | raw / 10.0 |
| 5-6 | temp_mos_1 | int16 | 2 | ×10 | raw / 10.0 |
| 7-8 | temp_mos_2 | int16 | 2 | ×10 | raw / 10.0 |
| 9-10 | temp_mos_3 | int16 | 2 | ×10 | raw / 10.0 |
| 11-12 | temp_motor | int16 | 2 | ×10 | raw / 10.0 |
| 13-16 | current_motor | int32 | 4 | ×100 | raw / 100.0 |
| 17-20 | current_in | int32 | 4 | ×100 | raw / 100.0 |
| 21-24 | id | int32 | 4 | ×100 | raw / 100.0 |
| 25-28 | iq | int32 | 4 | ×100 | raw / 100.0 |
| 29-32 | rpm | int32 | 4 | ×1 | raw |
| 33-34 | duty_now | int16 | 2 | ×1000 | raw / 1000.0 |
| 35-38 | amp_hours | int32 | 4 | ×10000 | raw / 10000.0 |
| 39-42 | amp_hours_charged | int32 | 4 | ×10000 | raw / 10000.0 |
| 43-46 | watt_hours | int32 | 4 | ×10000 | raw / 10000.0 |
| 47-50 | watt_hours_charged | int32 | 4 | ×10000 | raw / 10000.0 |
| 51-54 | tachometer | int32 | 4 | ×1 | raw |
| 55-58 | tachometer_abs | int32 | 4 | ×1 | raw |
| 59-62 | position | int32 | 4 | ×1000000 | raw / 1000000.0 |
| 63 | fault_code | uint8 | 1 | ×1 | enum |
| 64 | vesc_id | uint8 | 1 | ×1 | raw |
| 65-68 | vd | int32 | 4 | ×1000 | raw / 1000.0 |
| 69-72 | vq | int32 | 4 | ×1000 | raw / 1000.0 |

**总载荷大小: 73 字节（不含帧头/CRC/帧尾）**

### 3.4 Python 实现

```python
import struct
from dataclasses import dataclass
from enum import IntEnum

class McFaultCode(IntEnum):
    FAULT_CODE_NONE = 0
    FAULT_CODE_OVER_VOLTAGE = 1
    FAULT_CODE_UNDER_VOLTAGE = 2
    FAULT_CODE_DRV = 3
    FAULT_CODE_ABS_OVER_CURRENT = 4
    FAULT_CODE_OVER_TEMP_FET = 5
    FAULT_CODE_OVER_TEMP_MOTOR = 6
    FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE = 7
    FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE = 8
    FAULT_CODE_MCU_UNDER_VOLTAGE = 9
    FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET = 10
    FAULT_CODE_ENCODER_SPI = 11
    FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE = 12
    FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE = 13
    FAULT_CODE_FLASH_CORRUPTION = 14
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1 = 15
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2 = 16
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3 = 17
    FAULT_CODE_UNBALANCED_CURRENTS = 18
    FAULT_CODE_BRK = 19
    FAULT_CODE_RESOLVER_LOT = 20
    FAULT_CODE_RESOLVER_DOS = 21
    FAULT_CODE_RESOLVER_LOS = 22
    FAULT_CODE_FLASH_CORRUPTION_APP_CFG = 23
    FAULT_CODE_FLASH_CORRUPTION_MC_CFG = 24
    FAULT_CODE_ENCODER_NO_MAGNET = 25
    FAULT_CODE_ENCODER_MAGNET_TOO_STRONG = 26
    FAULT_CODE_PHASE_FILTER = 27
    FAULT_CODE_ENCODER_FAULT = 28
    FAULT_CODE_LV_OUTPUT_FAULT = 29

@dataclass
class McValues:
    """VESC 实时电机值"""
    v_in: float = 0.0
    temp_mos: float = 0.0
    temp_mos_1: float = 0.0
    temp_mos_2: float = 0.0
    temp_mos_3: float = 0.0
    temp_motor: float = 0.0
    current_motor: float = 0.0
    current_in: float = 0.0
    id: float = 0.0
    iq: float = 0.0
    rpm: float = 0.0
    duty_now: float = 0.0
    amp_hours: float = 0.0
    amp_hours_charged: float = 0.0
    watt_hours: float = 0.0
    watt_hours_charged: float = 0.0
    tachometer: int = 0
    tachometer_abs: int = 0
    position: float = 0.0
    fault_code: McFaultCode = McFaultCode.FAULT_CODE_NONE
    vesc_id: int = 0
    vd: float = 0.0
    vq: float = 0.0

    @classmethod
    def deserialize(cls, data: bytes) -> 'McValues':
        """从原始字节反序列化"""
        # 格式字符串 (big-endian):
        # > h: int16, i: int32, b: int8
        # 注意：第一个字节是命令 ID，已由帧解析器移除
        fmt = '>hhhhhhiiiiihiiiiiiibii'
        unpacked = struct.unpack(fmt, data)

        idx = 0
        return cls(
            v_in=unpacked[idx] / 10.0,           idx := idx + 1,
            temp_mos=unpacked[idx] / 10.0,        # idx+1 → next
            temp_mos_1=unpacked[2] / 10.0,
            temp_mos_2=unpacked[3] / 10.0,
            temp_mos_3=unpacked[4] / 10.0,
            temp_motor=unpacked[5] / 10.0,
            current_motor=unpacked[6] / 100.0,
            current_in=unpacked[7] / 100.0,
            id=unpacked[8] / 100.0,
            iq=unpacked[9] / 100.0,
            rpm=float(unpacked[10]),
            duty_now=unpacked[11] / 1000.0,
            amp_hours=unpacked[12] / 10000.0,
            amp_hours_charged=unpacked[13] / 10000.0,
            watt_hours=unpacked[14] / 10000.0,
            watt_hours_charged=unpacked[15] / 10000.0,
            tachometer=unpacked[16],
            tachometer_abs=unpacked[17],
            position=unpacked[18] / 1000000.0,
            fault_code=McFaultCode(unpacked[19]),
            vesc_id=unpacked[20],
            vd=unpacked[21] / 1000.0,
            vq=unpacked[22] / 1000.0,
        )

    def to_dict(self) -> dict:
        """转换为字典，便于 JSON 序列化或 UI 显示"""
        return {
            'v_in': round(self.v_in, 1),
            'temp_mos': round(self.temp_mos, 1),
            'temp_mos_1': round(self.temp_mos_1, 1),
            'temp_mos_2': round(self.temp_mos_2, 1),
            'temp_mos_3': round(self.temp_mos_3, 1),
            'temp_motor': round(self.temp_motor, 1),
            'current_motor': round(self.current_motor, 2),
            'current_in': round(self.current_in, 2),
            'id': round(self.id, 2),
            'iq': round(self.iq, 2),
            'rpm': int(self.rpm),
            'duty_now': round(self.duty_now * 100, 1),  # 百分比
            'amp_hours': round(self.amp_hours, 4),
            'amp_hours_charged': round(self.amp_hours_charged, 4),
            'watt_hours': round(self.watt_hours, 4),
            'watt_hours_charged': round(self.watt_hours_charged, 4),
            'tachometer': self.tachometer,
            'tachometer_abs': self.tachometer_abs,
            'position': round(self.position, 2),
            'fault_code': self.fault_code.name,
            'vesc_id': self.vesc_id,
            'vd': round(self.vd, 3),
            'vq': round(self.vq, 3),
        }
```

---

## 4. QCustomPlot 集成

### 4.1 QCustomPlot 概述

QCustomPlot 是一个紧凑高效的 Qt/C++ 2D 绘图库，VESC Tool 用它来渲染所有实时遥测波形。选择它的原因：

| 特性 | QCustomPlot | Qwt | Qt Charts |
|------|-------------|-----|-----------|
| 依赖 | 仅 Qt (2 个文件) | Qt + 自定义构建 | Qt 模块 |
| 性能 | 优秀（软件渲染，优化路径） | 优秀 | 中（依赖 OpenGL） |
| 实时更新 | 原生支持 | 良好 | 一般 |
| 许可证 | GPL/商业 | LGPL | GPL/商业 |
| 文件大小 | ~500KB | ~2MB | 内置于 Qt |
| 学习曲线 | 低 | 中 | 低 |

### 4.2 五图布局实现

```cpp
// PageRtData.h
class PageRtData : public QWidget {
    Q_OBJECT

private:
    // 5 个 QCustomPlot 实例
    QCustomPlot *mPlotCurrent;     // 电流图 (motor, input, id, iq)
    QCustomPlot *mPlotTemperature; // 温度图 (MOS, MOS1-3, motor)
    QCustomPlot *mPlotRpm;       // 转速图 (ERPM, duty)
    QCustomPlot *mPlotFoc;        // FOC图 (vd, vq)
    QCustomPlot *mPlotPosition;   // 位置图

    // 数据缓冲区
    QVector<double> mTimeVector;
    RingBuffer<double> *mBufCurrentMotor;
    RingBuffer<double> *mBufCurrentIn;
    RingBuffer<double> *mBufId;
    RingBuffer<double> *mBufIq;
    RingBuffer<double> *mBufTempMos;
    RingBuffer<double> *mBufTempMotor;
    RingBuffer<double> *mBufRpm;
    RingBuffer<double> *mBufDuty;
    RingBuffer<double> *mBufVd;
    RingBuffer<double> *mBufVq;
    RingBuffer<double> *mBufPosition;

    // 重绘定时器 (20ms = 50Hz)
    QTimer *mReplotTimer;

    // 时间基准
    QElapsedTimer mElapsed;
    static const int BUFFER_SIZE = 5000; // 保留 100 秒 @ 50Hz
    static const double DISPLAY_RANGE = 10.0; // 默认显示 10 秒
};
```

```cpp
// PageRtData.cpp - 初始化
PageRtData::PageRtData(QWidget *parent) : QWidget(parent) {
    // 创建布局
    QGridLayout *layout = new QGridLayout(this);

    // 初始化所有图表
    mPlotCurrent = createPlot("Current [A]", "Motor", "Input", "Id", "Iq");
    mPlotTemperature = createPlot("Temperature [°C]", "MOS", "MOS1", "MOS2", "MOS3", "Motor");
    mPlotRpm = createPlot("Speed [RPM]", "ERPM");
    mPlotFoc = createPlot("FOC Voltage [V]", "Vd", "Vq");
    mPlotPosition = createPlot("Position [deg]", "Rotor");

    // 2x3 网格布局（温度图跨两列）
    layout->addWidget(mPlotCurrent, 0, 0);
    layout->addWidget(mPlotTemperature, 0, 1);
    layout->addWidget(mPlotRpm, 1, 0);
    layout->addWidget(mPlotFoc, 1, 1);
    layout->addWidget(mPlotPosition, 2, 0, 1, 2);

    // 初始化数据缓冲区
    mBufCurrentMotor = new RingBuffer<double>(BUFFER_SIZE);
    mBufCurrentIn = new RingBuffer<double>(BUFFER_SIZE);
    mBufId = new RingBuffer<double>(BUFFER_SIZE);
    mBufIq = new RingBuffer<double>(BUFFER_SIZE);
    mBufTempMos = new RingBuffer<double>(BUFFER_SIZE);
    mBufTempMotor = new RingBuffer<double>(BUFFER_SIZE);
    mBufRpm = new RingBuffer<double>(BUFFER_SIZE);
    mBufDuty = new RingBuffer<double>(BUFFER_SIZE);
    mBufVd = new RingBuffer<double>(BUFFER_SIZE);
    mBufVq = new RingBuffer<double>(BUFFER_SIZE);
    mBufPosition = new RingBuffer<double>(BUFFER_SIZE);

    // 启动重绘定时器
    mReplotTimer = new QTimer(this);
    mReplotTimer->setInterval(20); // 50Hz 刷新
    connect(mReplotTimer, &QTimer::timeout, this, &PageRtData::replotAll);
    mReplotTimer->start();

    // 开始计时
    mElapsed.start();
}

QCustomPlot* PageRtData::createPlot(const QString &title,
                                     const QString &name1,
                                     const QString &name2,
                                     const QString &name3,
                                     const QString &name4,
                                     const QString &name5) {
    QCustomPlot *plot = new QCustomPlot(this);

    // 设置交互
    plot->setInteractions(QCP::iRangeDrag | QCP::iRangeZoom | QCP::iSelectPlottables);
    plot->axisRect()->setRangeDrag(Qt::Horizontal);
    plot->axisRect()->setRangeZoom(Qt::Horizontal);

    // 坐标轴
    plot->xAxis->setLabel("Time [s]");
    plot->yAxis->setLabel(title);

    // 图例
    plot->legend->setVisible(true);
    plot->legend->setFont(QFont("Helvetica", 8));

    // 默认显示范围
    plot->xAxis->setRange(0, DISPLAY_RANGE);

    // 创建图形（最多 5 条）
    QVector<QString> names = {name1, name2, name3, name4, name5};
    QVector<QColor> colors = {Qt::red, Qt::blue, Qt::green,
                              QColor(255, 128, 0), QColor(128, 0, 255)};

    for (int i = 0; i < names.size() && !names[i].isEmpty(); i++) {
        plot->addGraph();
        plot->graph(i)->setName(names[i]);
        plot->graph(i)->setPen(QPen(colors[i]));
    }

    return plot;
}
```

### 4.3 数据追加与重绘解耦

```cpp
// 数据到达回调（由 VESC 通信速度驱动，约 50Hz）
void PageRtData::valuesReceived(MC_VALUES values) {
    double time = mElapsed.elapsed() / 1000.0; // 转换为秒

    // 批量追加到环形缓冲区（不做重绘！）
    mTimeVector.append(time);
    mBufCurrentMotor->append(values.current_motor);
    mBufCurrentIn->append(values.current_in);
    mBufId->append(values.id);
    mBufIq->append(values.iq);
    mBufTempMos->append(values.temp_mos);
    mBufTempMotor->append(values.temp_motor);
    mBufRpm->append(values.rpm);
    mBufDuty->append(values.duty_now);
    mBufVd->append(values.vd);
    mBufVq->append(values.vq);
    mBufPosition->append(values.position);

    // 更新仪表盘（轻量级操作）
    updateGauges(values);

    // 更新数值标签（轻量级操作）
    updateLabels(values);

    // 如果启用了无限缓冲区模式，修剪旧数据
    pruneOldData();
}

// 重绘回调（由独立定时器驱动，50Hz）
void PageRtData::replotAll() {
    // 获取有序数据
    QVector<double> t = mTimeVector.mid(qMax(0, mTimeVector.size() - BUFFER_SIZE));

    updatePlotData(mPlotCurrent, t, {
        mBufCurrentMotor->getOrderedData(),
        mBufCurrentIn->getOrderedData(),
        mBufId->getOrderedData(),
        mBufIq->getOrderedData()
    });

    updatePlotData(mPlotTemperature, t, {
        mBufTempMos->getOrderedData(),
        mBufTempMotor->getOrderedData()
    });

    updatePlotData(mPlotRpm, t, {
        mBufRpm->getOrderedData()
    });

    updatePlotData(mPlotFoc, t, {
        mBufVd->getOrderedData(),
        mBufVq->getOrderedData()
    });

    updatePlotData(mPlotPosition, t, {
        mBufPosition->getOrderedData()
    });

    // 批量重绘
    mPlotCurrent->replot(QCustomPlot::rpQueuedReplot);
    mPlotTemperature->replot(QCustomPlot::rpQueuedReplot);
    mPlotRpm->replot(QCustomPlot::rpQueuedReplot);
    mPlotFoc->replot(QCustomPlot::rpQueuedReplot);
    mPlotPosition->replot(QCustomPlot::rpQueuedReplot);
}

void PageRtData::updatePlotData(QCustomPlot *plot,
                                 const QVector<double> &time,
                                 const QVector<QVector<double>> &dataVectors) {
    for (int i = 0; i < dataVectors.size() && i < plot->graphCount(); i++) {
        int n = qMin(time.size(), dataVectors[i].size());
        plot->graph(i)->setData(
            QVector<double>(time.end() - n, time.end()),
            QVector<double>(dataVectors[i].end() - n, dataVectors[i].end())
        );
    }

    // 自动滚动 X 轴（如果用户在跟踪最新数据）
    if (plot->xAxis->range().upper > time.last() - 0.5) {
        plot->xAxis->setRange(time.last() - DISPLAY_RANGE, time.last());
    }

    // 自动缩放 Y 轴
    plot->graph(0)->rescaleValueAxis(false);
    for (int i = 1; i < plot->graphCount(); i++) {
        plot->graph(i)->rescaleValueAxis(true);
    }
}
```

### 4.4 性能优化技术

```cpp
void PageRtData::optimizePlotPerformance() {
    // 1. 减少抗锯齿（提速 2-3x）
    for (auto *plot : {mPlotCurrent, mPlotTemperature, mPlotRpm,
                        mPlotFoc, mPlotPosition}) {
        for (int i = 0; i < plot->graphCount(); i++) {
            plot->graph(i)->setAntialiased(false);
        }
    }

    // 2. 使用 QueuedReplot（合并多次重绘请求）
    // 已在 replotAll() 中使用 QCustomPlot::rpQueuedReplot

    // 3. 限制数据点数量（超出时降采样）
    if (mTimeVector.size() > BUFFER_SIZE) {
        downsampleData(2); // 降采样因子 2
    }

    // 4. 使用 OpenGL 加速（如果可用）
    #ifdef QCUSTOMPLOT_USE_OPENGL
    for (auto *plot : {mPlotCurrent, mPlotTemperature, ...}) {
        plot->setOpenGl(true);
    }
    #endif
}

void PageRtData::downsampleData(int factor) {
    int newSize = BUFFER_SIZE / factor;
    // 使用 Largest Triangle Three Buckets (LTTB) 算法降采样
    QVector<double> newTime(newSize);
    QVector<double> newData(newSize);
    lttb_downsample(mTimeVector, mBufCurrentMotor->getOrderedData(), newSize,
                    newTime, newData);
    // 替换旧数据...
}
```

---

## 5. 仪表盘可视化

### 5.1 CustomGauge Widget (C++ / QPainter)

```cpp
// customgauge.h
class CustomGauge : public QWidget {
    Q_OBJECT
    Q_PROPERTY(double value READ value WRITE setValue NOTIFY valueChanged)
    Q_PROPERTY(double minValue READ minValue WRITE setMinValue)
    Q_PROPERTY(double maxValue READ maxValue WRITE setMaxValue)
    Q_PROPERTY(QString unit READ unit WRITE setUnit)
    Q_PROPERTY(QString title READ title WRITE setTitle)
    Q_PROPERTY(int precision READ precision WRITE setPrecision)

public:
    explicit CustomGauge(QWidget *parent = nullptr);

    double value() const { return mValue; }
    double minValue() const { return mMinValue; }
    double maxValue() const { return mMaxValue; }
    QString unit() const { return mUnit; }
    QString title() const { return mTitle; }
    int precision() const { return mPrecision; }

public slots:
    void setValue(double value);
    void setMinValue(double minValue);
    void setMaxValue(double maxValue);
    void setUnit(const QString &unit);
    void setTitle(const QString &title);
    void setPrecision(int precision);

    // 添加彩色区域
    void addColorZone(double start, double end, const QColor &color);

signals:
    void valueChanged(double value);

protected:
    void paintEvent(QPaintEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    double mValue;
    double mMinValue;
    double mMaxValue;
    QString mUnit;
    QString mTitle;
    int mPrecision;

    // 动画
    QPropertyAnimation *mValueAnimation;

    // 颜色区域
    struct ColorZone {
        double start, end;
        QColor color;
    };
    QVector<ColorZone> mColorZones;

    // 缓存尺寸
    int mRadius;
    QPointF mCenter;

    void recalculateGeometry();
    double valueToAngle(double val) const;
};
```

```cpp
// customgauge.cpp - 绘制实现
void CustomGauge::paintEvent(QPaintEvent *event) {
    Q_UNUSED(event);
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    int side = qMin(width(), height());
    int radius = side / 2 - 20;

    // ===== 1. 背景弧 =====
    QPen bgPen(QColor(60, 60, 60), 15);
    painter.setPen(bgPen);
    painter.drawArc(QRectF(mCenter.x() - radius, mCenter.y() - radius,
                            radius * 2, radius * 2),
                    225 * 16, 270 * 16);

    // ===== 2. 彩色区域弧 =====
    for (const auto &zone : mColorZones) {
        int startAngle = valueToAngle(zone.start);
        int spanAngle = valueToAngle(zone.end) - startAngle;
        QPen zonePen(zone.color, 15);
        painter.setPen(zonePen);
        painter.drawArc(QRectF(mCenter.x() - radius, mCenter.y() - radius,
                                radius * 2, radius * 2),
                        startAngle * 16, spanAngle * 16);
    }

    // ===== 3. 数值弧 =====
    int valueAngle = valueToAngle(mValue);
    // 渐变色：绿色（低值）→ 黄色（中间）→ 红色（高值）
    double ratio = (mValue - mMinValue) / (mMaxValue - mMinValue);
    QColor valueColor = interpolateColor(ratio);
    QPen valuePen(valueColor, 15);
    painter.setPen(valuePen);
    painter.drawArc(QRectF(mCenter.x() - radius, mCenter.y() - radius,
                            radius * 2, radius * 2),
                    225 * 16, (valueAngle - 225) * 16);

    // ===== 4. 指针 =====
    painter.save();
    painter.translate(mCenter);
    painter.rotate(valueAngle);

    QPen needlePen(Qt::white, 2);
    painter.setPen(needlePen);
    painter.setBrush(Qt::red);
    // 指针三角形
    QPolygonF needle;
    needle << QPointF(0, -radius + 20)
           << QPointF(-5, 0)
           << QPointF(5, 0);
    painter.drawPolygon(needle);

    // 中心圆
    painter.setBrush(Qt::darkGray);
    painter.drawEllipse(QPointF(0, 0), 12, 12);
    painter.restore();

    // ===== 5. 数值文本 =====
    painter.setPen(Qt::white);
    QFont valueFont("Arial", 18, QFont::Bold);
    painter.setFont(valueFont);
    QString valueStr = QString::number(mValue, 'f', mPrecision) + " " + mUnit;
    painter.drawText(QRectF(mCenter.x() - 80, mCenter.y() + 20, 160, 30),
                     Qt::AlignCenter, valueStr);

    // ===== 6. 标题 =====
    QFont titleFont("Arial", 10);
    painter.setFont(titleFont);
    painter.drawText(QRectF(mCenter.x() - 80, mCenter.y() + 50, 160, 20),
                     Qt::AlignCenter, mTitle);

    // ===== 7. 刻度标签 =====
    QFont tickFont("Arial", 8);
    painter.setFont(tickFont);
    for (int angle = 225; angle <= 495; angle += 30) {
        double val = angleToValue(angle);
        double rad = qDegreesToRadians((double)angle);
        int x = mCenter.x() + (radius - 25) * qCos(rad);
        int y = mCenter.y() + (radius - 25) * qSin(rad);
        QString label = QString::number(val, 'f', 1);
        painter.drawText(QRectF(x - 20, y - 10, 40, 20), Qt::AlignCenter, label);
    }
}
```

### 5.2 QML 仪表盘 (Canvas-based)

```qml
// CustomGauge.qml
import QtQuick 2.15

Item {
    id: gauge

    // 属性
    property double value: 0.0
    property double minValue: 0.0
    property double maxValue: 100.0
    property string unit: "A"
    property string title: "Motor Current"
    property int precision: 2
    property color gaugeColor: "#00BCD4"

    // 颜色区域
    property var colorZones: []

    width: 200
    height: 200

    Canvas {
        id: canvas
        anchors.fill: parent

        onPaint: {
            var ctx = getContext("2d");
            var cx = width / 2;
            var cy = height / 2;
            var radius = Math.min(cx, cy) - 25;

            ctx.clearRect(0, 0, width, height);

            // 背景弧
            ctx.beginPath();
            ctx.arc(cx, cy, radius, radians(225), radians(495));
            ctx.lineWidth = 15;
            ctx.strokeStyle = "#3C3C3C";
            ctx.stroke();

            // 彩色区域
            for (var i = 0; i < colorZones.length; i++) {
                var zone = colorZones[i];
                var startAngle = valueToAngle(zone.start);
                var endAngle = valueToAngle(zone.end);
                ctx.beginPath();
                ctx.arc(cx, cy, radius, radians(startAngle), radians(endAngle));
                ctx.lineWidth = 15;
                ctx.strokeStyle = zone.color;
                ctx.stroke();
            }

            // 数值弧
            var valueAngle = valueToAngle(value);
            var ratio = (value - minValue) / (maxValue - minValue);
            var color = interpolateColor(ratio);
            ctx.beginPath();
            ctx.arc(cx, cy, radius, radians(225), radians(valueAngle));
            ctx.lineWidth = 15;
            ctx.strokeStyle = color;
            ctx.stroke();

            // 数值文本
            ctx.font = "bold 18px Arial";
            ctx.fillStyle = "white";
            ctx.textAlign = "center";
            ctx.fillText(value.toFixed(precision) + " " + unit, cx, cy + 40);

            // 标题
            ctx.font = "10px Arial";
            ctx.fillStyle = "#AAAAAA";
            ctx.fillText(title, cx, cy + 60);

            // 刻度标签
            ctx.font = "8px Arial";
            ctx.fillStyle = "#888888";
            for (var angle = 225; angle <= 495; angle += 30) {
                var rad = radians(angle);
                var val = angleToValue(angle).toFixed(1);
                var tx = cx + (radius - 25) * Math.cos(rad);
                var ty = cy + (radius - 25) * Math.sin(rad);
                ctx.fillText(val, tx, ty);
            }
        }

        function radians(degrees) { return degrees * Math.PI / 180; }
        function valueToAngle(val) {
            return 225 + (val - minValue) / (maxValue - minValue) * 270;
        }
        function angleToValue(angle) {
            return minValue + (angle - 225) / 270 * (maxValue - minValue);
        }
    }

    // 值变化时重绘
    onValueChanged: canvas.requestPaint()
    onMinValueChanged: canvas.requestPaint()
    onMaxValueChanged: canvas.requestPaint()
    onColorZonesChanged: canvas.requestPaint()
}
```

---

## 6. 高速采样示波器

### 6.1 采样架构

VESC Tool 的高速采样/示波器模式 (`PageSampledData`) 用于捕获电机相电流和电压的高速瞬态波形，类似于传统示波器。

```
┌──────────────────────────────────────────────────────┐
│                    采样触发模型                       │
├──────────────────────────────────────────────────────┤
│                                                      │
│  采样缓冲区 (预触发)    │    触发点    │  采样缓冲区 (后触发)  │
│  ←─ buffer_before ──→  │      ↑      │←── buffer_after ──→  │
│                         │  Trigger    │                     │
│                         │  Event      │                     │
│                                                      │
│  触发模式:                                            │
│  1. Sample Now     - 立即采样（无触发条件）             │
│  2. Trigger Fault  - 故障发生时触发                    │
│  3. Trigger Start  - 电机启动时触发                    │
└──────────────────────────────────────────────────────┘
```

### 6.2 采样数据接收

```cpp
// PageSampledData.cpp
void PageSampledData::samplesReceived(QByteArray bytes) {
    // 使用临时缓冲区（双缓冲）
    VByteArray vb(bytes);

    // 读取采样配置
    int sampleCount = vb.vbPopFrontInt32();
    int numChannels = vb.vbPopFrontInt8();

    // 读取每个通道的数据
    QVector<QVector<double>> channels(numChannels);
    for (int ch = 0; ch < numChannels; ch++) {
        channels[ch].resize(sampleCount);
        for (int i = 0; i < sampleCount; i++) {
            channels[ch][i] = vb.vbPopFrontFloat32();
        }
    }

    // 追加到临时缓冲区（不做重绘）
    mTmpCurr1Vector.append(channels[0]);  // 相电流 1
    mTmpCurr2Vector.append(channels[1]);  // 相电流 2
    mTmpVoltageVector.append(channels[2]); // 相电压

    // 检查是否收到完整缓冲区
    if (mTmpCurr1Vector.size() >= mExpectedSamples) {
        // 交换缓冲区（原子操作）
        swapBuffers();
        // 触发一次性重绘
        QMetaObject::invokeMethod(this, "replotAll", Qt::QueuedConnection);
    }
}

void PageSampledData::swapBuffers() {
    std::swap(mCurr1Vector, mTmpCurr1Vector);
    std::swap(mCurr2Vector, mTmpCurr2Vector);
    std::swap(mVoltageVector, mTmpVoltageVector);

    // 清空临时缓冲区
    mTmpCurr1Vector.clear();
    mTmpCurr2Vector.clear();
    mTmpVoltageVector.clear();
}
```

### 6.3 示波器绘图

```cpp
void PageSampledData::replotAll() {
    // 生成时间轴
    double sampleRate = mSampleRate; // Hz
    double dt = 1.0 / sampleRate;
    QVector<double> time(mCurr1Vector.size());
    for (int i = 0; i < time.size(); i++) {
        time[i] = i * dt;
    }

    // 更新图形数据
    mPlot->graph(0)->setData(time, mCurr1Vector);
    mPlot->graph(1)->setData(time, mCurr2Vector);

    // 计算 FFT
    computeAndDisplayFFT();

    // 自动缩放
    mPlot->rescaleAxes();
    mPlot->replot();
}
```

---

## 7. 数字信号处理

### 7.1 FIR 滤波器设计

```cpp
class DigitalFiltering {
public:
    // 设计低通 FIR 滤波器（窗函数法）
    static QVector<double> designFirLowPass(double cutoffFreq,
                                              double sampleRate,
                                              int numTaps) {
        QVector<double> taps(numTaps);
        double fc = cutoffFreq / sampleRate;  // 归一化截止频率
        int M = numTaps - 1;

        for (int n = 0; n < numTaps; n++) {
            if (n == M / 2) {
                taps[n] = 2.0 * fc;  // 中心抽头
            } else {
                taps[n] = sin(2.0 * M_PI * fc * (n - M / 2.0))
                          / (M_PI * (n - M / 2.0));
            }
            // 应用汉明窗
            taps[n] *= (0.54 - 0.46 * cos(2.0 * M_PI * n / M));
        }
        return taps;
    }

    // 应用 FIR 滤波器
    static QVector<double> applyFirFilter(const QVector<double> &input,
                                            const QVector<double> &taps) {
        QVector<double> output(input.size());
        for (int i = 0; i < input.size(); i++) {
            double sum = 0.0;
            for (int j = 0; j < taps.size(); j++) {
                int idx = i - j;
                if (idx >= 0) {
                    sum += taps[j] * input[idx];
                }
            }
            output[i] = sum;
        }
        return output;
    }

    // 计算 FFT（快速傅里叶变换）
    static void computeFFT(const QVector<double> &input,
                           QVector<double> &magnitude,
                           QVector<double> &frequency,
                           double sampleRate) {
        int N = input.size();
        // 使用 FFTW 或自定义 FFT 实现
        // 简化示例：使用 QFourierTransformer (Qt 5.15+)
        // ...
        // 计算幅度谱和频率轴
        for (int i = 0; i < N/2; i++) {
            frequency[i] = i * sampleRate / N;
            // magnitude[i] = sqrt(real[i]^2 + imag[i]^2)
        }
    }
};
```

---

## 8. 转子位置流

### 8.1 实时位置跟踪

转子位置数据通过专用的高频通道传输，与主遥测数据流分离：

```cpp
// 转子位置接收
void Commands::processRotorPosition(VByteArray &vb) {
    double position = vb.vbPopFrontDouble32(1e6); // 角度，缩放 1e6
    emit rotorPosReceived(position);
}

// PageRtData 中的处理
void PageRtData::rotorPosReceived(double pos) {
    mRotorPosition = pos;
    // 直接更新位置图（不需要缓冲，因为只需要最新值）
    double time = mElapsed.elapsed() / 1000.0;
    mPlotPosition->graph(0)->addData(time, pos);
    // 保持最近 300 个点
    if (mPlotPosition->graph(0)->dataCount() > 300) {
        mPlotPosition->graph(0)->data()->removeBefore(
            time - 3.0); // 保留 3 秒
    }
    mPlotPosition->replot(QCustomPlot::rpQueuedReplot);
}
```

---

## 9. IMU 数据流

### 9.1 IMU 数据处理

```cpp
// IMU 数据反序列化
void Commands::processImuData(VByteArray &vb) {
    IMU_VALUES imu;

    imu.roll = vb.vbPopFrontDouble32(1e6);    // float32 * 1e6
    imu.pitch = vb.vbPopFrontDouble32(1e6);
    imu.yaw = vb.vbPopFrontDouble32(1e6);

    imu.accX = vb.vbPopFrontDouble32(1e6);    // G * 1e6
    imu.accY = vb.vbPopFrontDouble32(1e6);
    imu.accZ = vb.vbPopFrontDouble32(1e6);

    imu.gyroX = vb.vbPopFrontDouble32(1e6);   // deg/s * 1e6
    imu.gyroY = vb.vbPopFrontDouble32(1e6);
    imu.gyroZ = vb.vbPopFrontDouble32(1e6);

    imu.magX = vb.vbPopFrontDouble32(1e6);    // uT * 1e6
    imu.magY = vb.vbPopFrontDouble32(1e6);
    imu.magZ = vb.vbPopFrontDouble32(1e6);

    imu.temp = vb.vbPopFrontDouble32(1e6);    // °C * 1e6

    emit imuDataReceived(imu);
}
```

---

## 10. 性能优化策略

### 10.1 CPU 使用率优化

| 策略 | 效果 | 实现难度 |
|------|------|----------|
| 频率解耦（数据到达 ≠ 重绘） | CPU 使用率降低 40-60% | 低 |
| 环形缓冲区（固定内存） | 避免内存分配/释放抖动 | 低 |
| LTTB 降采样 | 大数据集绘制提速 5-10x | 中 |
| QCustomPlot::rpQueuedReplot | 合并重绘请求，避免重复渲染 | 低 |
| 禁用抗锯齿 | 线条绘制提速 2-3x | 低 |
| OpenGL 加速 | 大数据集提速 5-10x | 高 |

### 10.2 内存管理

```cpp
// 固定大小的环形缓冲区（无动态分配）
template<typename T, int MaxSize>
class StaticRingBuffer {
    T mData[MaxSize];
    int mWriteIndex;
    int mCount;

public:
    StaticRingBuffer() : mWriteIndex(0), mCount(0) {}

    void append(const T &val) {
        mData[mWriteIndex] = val;
        mWriteIndex = (mWriteIndex + 1) % MaxSize;
        if (mCount < MaxSize) mCount++;
    }

    // 直接访问底层数组（零拷贝）
    const T* data() const { return mData; }
    int size() const { return mCount; }
    int capacity() const { return MaxSize; }
};
```

---

## 11. 数据导出

### 11.1 CSV 导出

```cpp
bool PageRtData::exportToCsv(const QString &filename) {
    QFile file(filename);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return false;
    }

    QTextStream stream(&file);
    // CSV 表头
    stream << "Time[s],V_in[V],Temp_MOS[°C],Temp_Motor[°C],"
           << "Current_Motor[A],Current_In[A],Id[A],Iq[A],"
           << "RPM,Duty,Ah_Consumed,Ah_Charged,Wh_Consumed,Wh_Charged,"
           << "Tacho,Tacho_Abs,Position[deg],Fault,Vd[V],Vq[V]\n";

    // 数据行
    int n = mTimeVector.size();
    auto t = mTimeVector;
    auto v_in = mBufVIn->getOrderedData();
    // ... 获取所有缓冲区的有序数据

    for (int i = 0; i < n; i++) {
        stream << t[i] << ","
               << v_in[i] << ","
               << temp_mos[i] << ","
               << temp_motor[i] << ","
               // ... 更多列
               << "\n";
    }

    file.close();
    return true;
}
```

### 11.2 MATLAB 导出

```cpp
bool PageRtData::exportToMatlab(const QString &filename) {
    // 使用 MATLAB 的 .mat 文件格式或简单文本格式
    // 简化方案：导出为 MATLAB 可读取的文本格式
    QFile file(filename);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return false;
    }

    QTextStream stream(&file);
    stream << "% VESC Tool Data Export\n";
    stream << "% Generated: " << QDateTime::currentDateTime().toString() << "\n\n";

    // 写入矩阵格式
    auto data = mBufCurrentMotor->getOrderedData();
    stream << "current_motor = [";
    for (double val : data) {
        stream << val << "; ";
    }
    stream << "];\n";
    // ... 写入其他变量

    file.close();
    return true;
}
```

---

## 12. 日志分析

### 12.1 日志记录

VESC Tool 支持将实时数据流记录到日志文件，以便离线分析：

```cpp
class LogRecorder {
    QFile mFile;
    QDataStream mStream;
    bool mRecording;

public:
    bool startRecording(const QString &filename) {
        mFile.setFileName(filename);
        if (!mFile.open(QIODevice::WriteOnly)) {
            return false;
        }
        mStream.setDevice(&mFile);
        mStream.setVersion(QDataStream::Qt_5_15);

        // 写入文件头
        mStream << (quint32)0x56455343;  // Magic: "VESC"
        mStream << (quint16)1;            // Version
        mStream << QDateTime::currentDateTime();

        mRecording = true;
        return true;
    }

    void recordValues(const MC_VALUES &values, double timestamp) {
        if (!mRecording) return;

        mStream << timestamp;
        mStream << values.v_in << values.temp_mos << values.temp_motor
                << values.current_motor << values.current_in
                << values.rpm << values.duty_now
                << values.amp_hours << values.watt_hours
                << values.tachometer << values.position
                << (qint8)values.fault_code;
    }

    void stopRecording() {
        mRecording = false;
        mFile.close();
    }
};
```

### 12.2 日志回放

```cpp
class LogPlayer {
public:
    struct LogEntry {
        double timestamp;
        MC_VALUES values;
    };

    QVector<LogEntry> loadLog(const QString &filename) {
        QVector<LogEntry> entries;
        QFile file(filename);
        if (!file.open(QIODevice::ReadOnly)) {
            return entries;
        }

        QDataStream stream(&file);
        // 读取文件头
        quint32 magic;
        quint16 version;
        QDateTime dateTime;
        stream >> magic >> version >> dateTime;

        if (magic != 0x56455343) {
            qWarning() << "Invalid log file format";
            return entries;
        }

        // 读取所有条目
        while (!stream.atEnd()) {
            LogEntry entry;
            qint8 fault;
            stream >> entry.timestamp
                   >> entry.values.v_in >> entry.values.temp_mos
                   >> entry.values.temp_motor >> entry.values.current_motor
                   >> entry.values.current_in >> entry.values.rpm
                   >> entry.values.duty_now >> entry.values.amp_hours
                   >> entry.values.watt_hours >> entry.values.tachometer
                   >> entry.values.position >> fault;
            entry.values.fault_code = (mc_fault_code)fault;
            entries.append(entry);
        }

        return entries;
    }
};
```

---

## 13. STM32G4 项目实现指南

### 13.1 推荐的轮询方案

为 STM32G4_FOC_template 上位机推荐的轮询架构：

```cpp
// 建议的数据类别和频率
enum PollCategory {
    POLL_MOTOR_VALUES,     // 电机值: 50Hz (20ms)
    POLL_TEMPERATURES,     // 温度: 10Hz (100ms)
    POLL_POSITION,         // 位置: 100Hz (10ms, 专用高速通道)
    POLL_CANOPEN_STATUS,   // CANopen 状态: 10Hz (100ms)
    POLL_SYSTEM_INFO,      // 系统信息: 1Hz (1000ms)
};

class Stm32G4Poller {
    QTimer *mMotorTimer;       // 20ms
    QTimer *mTempTimer;        // 100ms
    QTimer *mPositionTimer;    // 10ms
    QTimer *mCanStatusTimer;   // 100ms
    QTimer *mSysInfoTimer;     // 1000ms

    // 支持动态频率调整
    void setPollRate(PollCategory cat, int intervalMs);

    // 支持按页面可见性自动调整
    void onPageChanged(int pageIndex);
};
```

### 13.2 数据缓冲区设计

```cpp
// 为 STM32G4 项目优化的数据缓冲区
template<typename T>
class DataSeries {
    static const int DEFAULT_CAPACITY = 6000; // 120 秒 @ 50Hz
    QVector<T> mData;
    int mCapacity;
    double mLastTimestamp;

public:
    void append(double timestamp, const T &value) {
        mData.append(value);
        mLastTimestamp = timestamp;
        // 自动修剪
        while (mData.size() > mCapacity) {
            mData.removeFirst();
        }
    }

    // 获取时间窗口内的数据
    QPair<QVector<double>, QVector<T>>
    getWindow(double startTime, double endTime) const;

    // 降采样
    QPair<QVector<double>, QVector<T>>
    downsample(int targetPoints) const;
};
```

### 13.3 绘图库选择建议

| 库 | 推荐场景 | 优点 | 缺点 |
|----|----------|------|------|
| **QCustomPlot** | C++/Qt 项目 | 高性能、易集成、功能全面 | GPL 许可证 |
| **ECharts** | Web/Electron 项目 | 最丰富的图表类型、交互好 | 数据量大时性能下降 |
| **Chart.js** | 轻量 Web 项目 | 简单、文件小 | 功能较少 |
| **plotters** | Rust 项目 | 高性能、类型安全 | 生态较小 |
| **matplotlib** | Python 项目 | 功能最全面 | GIL、实时性差 |
| **pyqtgraph** | PyQt/PySide 项目 | 专为实时数据优化 | 文档不完善 |

### 13.4 仪表盘设计建议

```
┌──────────────────────────────────────────────────────┐
│               STM32G4 上位机仪表盘布局建议              │
├─────────────┬─────────────┬─────────────┬────────────┤
│   Bus       │   Motor     │   MOSFET    │   Motor    │
│   Voltage   │   Current   │   Temp     │   Temp     │
│   (V)       │   (A)       │   (°C)     │   (°C)     │
├─────────────┼─────────────┼─────────────┼────────────┤
│   Speed     │   Duty      │   Id        │   Iq       │
│   (RPM)     │   (%)       │   (A)       │   (A)       │
├─────────────┴─────────────┴─────────────┴────────────┤
│                  Time-Series Plot                     │
│  ┌──────────────────────────────────────────────────┐ │
│  │  Current / Speed / Voltage waveforms             │ │
│  │                                                  │ │
│  └──────────────────────────────────────────────────┘ │
├──────────────────────────────────────────────────────┤
│  Status Bar: Connected | FW: v1.0 | CAN ID: 0       │
└──────────────────────────────────────────────────────┘
```

### 13.5 完整 C++ 实时数据管道示例

```cpp
// ===== stm32g4_realtime.h =====
class Stm32G4RealtimeEngine : public QObject {
    Q_OBJECT

public:
    explicit Stm32G4RealtimeEngine(QObject *parent = nullptr);

    // 启动/停止数据采集
    void start();
    void stop();
    void setPollInterval(PollCategory cat, int ms);

    // 访问数据
    const DataSeries<MotorValues>& motorData() const;
    const DataSeries<TemperatureValues>& tempData() const;

signals:
    void newMotorValues(const MotorValues &values);
    void newTemperatureValues(const TemperatureValues &values);
    void faultDetected(FaultCode fault);
    void connectionTimeout();

private slots:
    void pollMotorValues();
    void pollTemperatures();
    void onDataReceived(const QByteArray &data);

private:
    // 定时器
    QTimer *mMotorTimer;
    QTimer *mTempTimer;

    // 数据缓冲区
    DataSeries<MotorValues> mMotorData;
    DataSeries<TemperatureValues> mTempData;

    // 通信层
    ProtocolLayer *mProtocol;
    FrameLayer *mFrame;
    TransportLayer *mTransport;

    // 重绘定时器
    QTimer *mReplotTimer;
};
```

---

## 附录 A: 缩放因子速查表

| 测量量 | 缩放因子 | 传输类型 | 字节数 | 精度 |
|--------|----------|----------|--------|------|
| 电压 | 10 | int16 | 2 | 0.1V |
| 电流（电机/输入） | 100 | int32 | 4 | 0.01A |
| d/q 轴电流 | 100 | int32 | 4 | 0.01A |
| 温度 | 10 | int16 | 2 | 0.1°C |
| RPM/ERPM | 1 | int32 | 4 | 1 RPM |
| 占空比 | 1000 | int16 | 2 | 0.1% |
| 安时 | 10000 | int32 | 4 | 0.0001Ah |
| 瓦时 | 10000 | int32 | 4 | 0.0001Wh |
| 角度位置 | 1000000 | int32 | 4 | 0.000001° |
| d/q 轴电压 | 1000 | int32 | 4 | 0.001V |
| IMU 角度 | 1000000 | int32 | 4 | ~0.00006° |
| 加速度 | 1000000 | int32 | 4 | ~0.001mg |
| 角速度 | 1000000 | int32 | 4 | ~0.00006°/s |

## 附录 B: 性能基准测试数据

| 场景 | 数据速率 | 缓冲区大小 | 内存 | CPU (绘制) | CPU (接收) |
|------|----------|-----------|------|------------|------------|
| 4通道遥测 @50Hz | 200 pts/s | 5000 | <1 MB | ~5% | ~1% |
| 8通道遥测 @50Hz | 400 pts/s | 5000 | <2 MB | ~8% | ~2% |
| 示波器 @10kHz | 10000 pts/ch | 2000 | ~50 MB | ~20% | ~3% |
| 日志记录 @50Hz | 200 pts/s | N/A | N/A | ~1% | ~1%(disk) |

---

> **下一文档**：[09_VESC_Motor_Detection_and_Calibration.md](09_VESC_Motor_Detection_and_Calibration.md) — 电机检测与校准协议

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*
