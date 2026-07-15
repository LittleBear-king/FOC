# VESC 连接管理与多设备通信参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 12 |
| **文档主题** | VESC 连接管理与多设备通信 |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **日期** | 2026-07-15 |

---

## 目录

1. [连接管理体系概述](#1-连接管理体系概述)
2. [设备发现与扫描](#2-设备发现与扫描)
3. [自动连接机制](#3-自动连接机制)
4. [CAN 总线多设备架构](#4-can-总线多设备架构)
5. [CAN 转发协议详解](#5-can-转发协议详解)
6. [多设备同步控制](#6-多设备同步控制)
7. [连接状态机](#7-连接状态机)
8. [超时与心跳机制](#8-超时与心跳机制)
9. [批量配置管理](#9-批量配置管理)
10. [STM32G4 项目实现指南](#10-stm32g4-项目实现指南)

---

## 1. 连接管理体系概述

### 1.1 统一连接抽象

VESC Tool 通过 `VescInterface` 类实现了统一的连接管理，所有传输类型共享相同的上层接口：

```cpp
// 连接类型枚举
typedef enum {
    CONN_NONE = 0,       // 未连接
    CONN_SERIAL = 1,     // USB 串口
    CONN_TCP = 2,        // TCP 网络
    CONN_UDP = 3,        // UDP 网络
    CONN_BLE = 4,        // BLE 蓝牙
    CONN_CAN = 5,        // CAN 总线 (SocketCAN)
    CONN_TCP_HUB = 6,    // TCP Hub 中继
} conn_t;

// 统一接口
class VescInterface {
public:
    void connectSerial(const QString &port, int baudrate = 115200);
    void connectTcp(const QString &host, int port = 65102);
    void connectUdp(const QString &host, int port = 65102);
    void connectBle(const QString &address);
    void disconnect();

    bool isConnected() const;
    conn_t connectionType() const;
    QString connectionInfo() const;
};
```

### 1.2 多传输共存的场景

```
┌──────────────────────────────────────────────────────────┐
│                 VESC Tool (PC/Mobile)                     │
│                                                          │
│  ┌──────────────────────────────────────────────────┐    │
│  │              VescInterface                        │    │
│  │              (连接管理器)                           │    │
│  └─────┬──────────┬──────────┬──────────┬───────────┘   │
│        │          │          │          │                │
│   ┌────┴────┐ ┌──┴───┐ ┌───┴───┐ ┌───┴────┐            │
│   │ Serial  │ │ BLE  │ │ TCP   │ │  CAN   │             │
│   │ (USB)   │ │      │ │       │ │(Socket)│             │
│   └────┬────┘ └──┬───┘ └───┬───┘ └───┬────┘            │
│        │         │         │         │                   │
├────────┼─────────┼─────────┼─────────┼───────────────────┤
│        │         │         │         │                   │
│   ┌────┴────┐ ┌──┴───┐ ┌───┴───┐ ┌───┴────┐            │
│   │ VESC #0 │ │Phone │ │ TCP   │ │SocketCAN│            │
│   │ (USB)   │ │Bridge│ │ Hub   │ │ Adapter │            │
│   └─────────┘ └──┬───┘ └───┬───┘ └───┬────┘            │
│                  │         │         │                   │
│              ┌───┴───┐     │     ┌───┴────────┐         │
│              │ VESC  │     │     │  VESC CAN   │         │
│              │ (BLE) │     │     │  Network    │         │
│              └───────┘     │     └────────────┘         │
│                            │                             │
│                        ┌───┴────────┐                    │
│                        │ Remote     │                    │
│                        │ VESC (TCP) │                    │
│                        └────────────┘                    │
└──────────────────────────────────────────────────────────┘
```

---

## 2. 设备发现与扫描

### 2.1 串口设备枚举

```cpp
// 枚举可用的串口设备
QStringList VescInterface::listSerialPorts() {
    QStringList ports;
    const auto availablePorts = QSerialPortInfo::availablePorts();

    for (const QSerialPortInfo &info : availablePorts) {
        // VESC 设备识别：
        // 1. USB VID/PID 匹配
        // 2. 描述符包含 "VESC"
        // 3. 对于 STM32 VCP，通常没有特定 VID/PID
        QString desc = info.description() + " " + info.manufacturer();
        ports << QString("%1 (%2)").arg(info.portName()).arg(desc);
    }

    return ports;
}

// 特定 VESC USB 标识
static const struct {
    uint16_t vid, pid;
    QString name;
} VescUsbIds[] = {
    {0x0483, 0x5740, "VESC (STM32 VCP)"},     // STM32 Virtual COM Port
    {0x1D50, 0x607F, "VESC (BlackMagic Probe)"}, // BMP 模式
    {0x1209, 0x4F44, "ODrive"},                // 参考：ODrive
};
```

### 2.2 BLE 设备扫描

```cpp
// BLE 扫描（通过 BleUart 类）
class BleUart : public QObject {
public:
    void startScan(int timeoutMs = 10000) {
        mDiscoveryAgent = new QBluetoothDeviceDiscoveryAgent(this);

        // 过滤：只查找低功耗蓝牙设备
        mDiscoveryAgent->setLowEnergyDiscoveryTimeout(timeoutMs);

        connect(mDiscoveryAgent, &QBluetoothDeviceDiscoveryAgent::deviceDiscovered,
                this, [this](const QBluetoothDeviceInfo &device) {
            // 检查是否可能是 VESC BLE 设备
            // VESC BLE 通常使用 nRF51/nRF52 芯片
            if (device.name().contains("VESC") ||
                device.deviceUuid().toString().contains("6E400001")) {
                mDiscoveredDevices.append(device);
                emit deviceDiscovered(device.name(), device.address().toString());
            }
        });

        connect(mDiscoveryAgent, &QBluetoothDeviceDiscoveryAgent::finished,
                this, &BleUart::scanFinished);

        mDiscoveryAgent->start(QBluetoothDeviceDiscoveryAgent::LowEnergyMethod);
    }

private:
    QBluetoothDeviceDiscoveryAgent *mDiscoveryAgent;
    QList<QBluetoothDeviceInfo> mDiscoveredDevices;
};
```

**BLE 平台特定要求:**

| 平台 | 要求 |
|------|------|
| **Windows** | 先在系统蓝牙设置中配对 VESC，然后在 VESC Tool 中扫描 |
| **macOS** | 无特殊要求，直接扫描即可 |
| **Linux** | 需要 BlueZ 和蓝牙权限 |
| **Android** | 需要位置权限（`ACCESS_FINE_LOCATION`），Android 12+ 需要 `BLUETOOTH_SCAN` |
| **iOS** | 需要 `NSBluetoothAlwaysUsageDescription` 权限描述 |

### 2.3 CAN 总线设备扫描

```cpp
// CAN 总线设备发现
QVector<int> Utility::scanCanVescOnly(VescInterface *vescIf) {
    QVector<int> foundIds;
    QElapsedTimer timer;
    timer.start();

    // 向所有可能的 CAN ID (1-254) 发送 PING
    const int CAN_ID_MIN = 1;
    const int CAN_ID_MAX = 254;
    const int TIMEOUT_MS = 500;

    // 设置 CAN 转发模式
    bool prevSendCan = vescIf->sendCan();
    vescIf->setSendCan(true);

    for (int id = CAN_ID_MIN; id <= CAN_ID_MAX && timer.elapsed() < 5000; id++) {
        vescIf->setCanSendId(id);
        vescIf->commands()->pingCan();

        // 等待响应（异步处理）
        // 响应通过 firmwareVersionReceived 信号判断
    }

    vescIf->setSendCan(prevSendCan);
    return foundIds;
}

// COMM_PING_CAN 命令
void Commands::pingCan() {
    VByteArray vb;
    vb.vbAppendInt8(COMM_PING_CAN);
    emit sendPacket(vb);
}
```

### 2.4 TCP 连接发现

TCP 连接通常通过手动输入地址和端口，或通过 TCP Hub 中继服务发现：

```cpp
void PageConnection::onTcpConnect() {
    QString host = mTcpHostEdit->text();
    int port = mTcpPortEdit->text().toInt();
    mVescIf->connectTcp(host, port);
}

// TCP Hub 模式：通过中继服务器发现远程 VESC
void PageConnection::connectToHub() {
    // TCP Hub 是 VESC Tool Mobile 的一个功能
    // 手机充当 TCP 中继，桌面 VESC Tool 通过 WiFi 连接到手机
    mVescIf->connectTcp(mHubAddress, 65102);
}
```

---

## 3. 自动连接机制

### 3.1 自动重连

```cpp
class AutoReconnectManager : public QObject {
    Q_OBJECT

public:
    AutoReconnectManager(VescInterface *vescIf) : mVescIf(vescIf) {
        mReconnectTimer = new QTimer(this);
        mReconnectTimer->setInterval(2000);  // 每 2 秒尝试重连

        connect(mReconnectTimer, &QTimer::timeout, this, &AutoReconnectManager::tryReconnect);
        connect(mVescIf, &VescInterface::disconnected, this, [this]() {
            if (mAutoReconnectEnabled) {
                mReconnectAttempts = 0;
                mReconnectTimer->start();
            }
        });
        connect(mVescIf, &VescInterface::connected, this, [this]() {
            mReconnectTimer->stop();
            mReconnectAttempts = 0;
        });
    }

    void enableAutoReconnect(bool enable) {
        mAutoReconnectEnabled = enable;
    }

private slots:
    void tryReconnect() {
        if (mReconnectAttempts >= MAX_ATTEMPTS) {
            mReconnectTimer->stop();
            emit autoReconnectFailed();
            return;
        }
        mReconnectAttempts++;
        mVescIf->connectLast();  // 使用上次的连接参数
    }

signals:
    void autoReconnectFailed();

private:
    VescInterface *mVescIf;
    QTimer *mReconnectTimer;
    bool mAutoReconnectEnabled = false;
    int mReconnectAttempts = 0;
    static const int MAX_ATTEMPTS = 10;
};
```

### 3.2 连接参数持久化

```cpp
// 保存和恢复连接参数
struct ConnectionProfile {
    conn_t type;
    QString serialPort;
    int serialBaudrate;
    QString bleAddress;
    QString tcpHost;
    int tcpPort;
    int canId;
    bool sendCan;
};

class ConnectionManager {
public:
    void saveLastConnection(const ConnectionProfile &profile) {
        QSettings settings("VESC Project", "VESC Tool");
        settings.setValue("connection/type", (int)profile.type);
        settings.setValue("connection/serialPort", profile.serialPort);
        settings.setValue("connection/bleAddress", profile.bleAddress);
        settings.setValue("connection/tcpHost", profile.tcpHost);
        settings.setValue("connection/tcpPort", profile.tcpPort);
        settings.setValue("connection/canId", profile.canId);
        settings.setValue("connection/sendCan", profile.sendCan);
    }

    ConnectionProfile loadLastConnection() {
        QSettings settings("VESC Project", "VESC Tool");
        ConnectionProfile profile;
        profile.type = (conn_t)settings.value("connection/type", 0).toInt();
        profile.serialPort = settings.value("connection/serialPort").toString();
        profile.bleAddress = settings.value("connection/bleAddress").toString();
        profile.tcpHost = settings.value("connection/tcpHost").toString();
        profile.tcpPort = settings.value("connection/tcpPort", 65102).toInt();
        profile.canId = settings.value("connection/canId", 0).toInt();
        profile.sendCan = settings.value("connection/sendCan", false).toBool();
        return profile;
    }

    // 快捷键重连
    void quickReconnect() {
        auto profile = loadLastConnection();
        switch (profile.type) {
        case CONN_SERIAL:
            mVescIf->connectSerial(profile.serialPort, profile.serialBaudrate);
            break;
        case CONN_BLE:
            mVescIf->connectBle(profile.bleAddress);
            break;
        case CONN_TCP:
            mVescIf->connectTcp(profile.tcpHost, profile.tcpPort);
            break;
        // ...
        }
    }
};
```

---

## 4. CAN 总线多设备架构

### 4.1 CAN 网络拓扑

```
┌──────────────────────────────────────────────────────┐
│          VESC CAN 总线网络拓扑                         │
├──────────────────────────────────────────────────────┤
│                                                      │
│   PC/VESC Tool                                       │
│       │                                              │
│       │ USB / Serial / BLE                           │
│       ▼                                              │
│   ┌────────────────────┐                            │
│   │  VESC Master       │  CAN ID = 0 (本地)          │
│   │  (网关/转发器)      │                             │
│   └────────┬───────────┘                            │
│            │ CAN Bus (CANH / CANL)                    │
│            │                                          │
│   ┌────────┼──────────┬──────────┬──────────┐       │
│   ▼        ▼          ▼          ▼          ▼        │
│ ┌────┐  ┌────┐     ┌────┐     ┌────┐     ┌────┐     │
│ │ID=1│  │ID=2│     │ID=3│     │ID=4│  ...│ID=N│     │
│ └────┘  └────┘     └────┘     └────┘     └────┘     │
│                                                      │
│  总线规范:                                            │
│  - CAN 2.0B, 扩展帧 (29-bit ID)                      │
│  - 速率: 通常 500 kbps 或 1 Mbps                      │
│  - 终端: 120Ω 电阻在总线两端                          │
│  - 节点: 最多 255 个地址                              │
│                                                      │
│  120Ω                                                  │
│  ┌───R───┐                       ┌───R───┐           │
│  │       │   CANH ═══════════════│       │           │
│  │       │   CANL ═══════════════│       │           │
│  └───────┘                       └───────┘           │
│   终端节点                     终端节点               │
│  (两端各 120Ω, 中间节点移除终端)                      │
│                                                      │
└──────────────────────────────────────────────────────┘
```

### 4.2 CAN 消息格式

```
VESC CAN 消息使用 29-bit 扩展 ID:

   28          8  7         0
  ┌─────────────┬───────────┐
  │ COMM_PACKET  │ CAN_DEVICE│
  │ _ID (8 bits) │ _ID (8 bits)│
  └─────────────┴───────────┘

EID = (COMM_PACKET_ID << 8) | CAN_DEVICE_ID

示例:
  CAN_DEVICE_ID = 3
  COMM_PACKET_ID = COMM_SET_DUTY (5)
  → EID = (5 << 8) | 3 = 0x0503

接收端过滤:
  CAN_DEVICE_ID = EID & 0xFF
  COMM_PACKET_ID = EID >> 8
```

### 4.3 CAN 状态消息

每个 VESC 节点自动广播状态信息：

```cpp
// CAN 状态消息 ID
enum CAN_PACKET_ID {
    CAN_PACKET_STATUS = 9,               // 状态 1: ERPM, 电流, 占空比
    CAN_PACKET_STATUS_2 = 16,            // 状态 2: 安时, 瓦时
    CAN_PACKET_STATUS_3 = 17,            // 状态 3: 瓦时计数
    CAN_PACKET_STATUS_4 = 18,            // 状态 4: 温度, 电压, 位置
    CAN_PACKET_STATUS_5 = 19,            // 状态 5: 速度, 转速
    CAN_PACKET_STATUS_6 = 20,            // 状态 6: d/q 电流/电压
};

// CAN 状态 1 消息格式 (8 字节)
// [erpm_hi][erpm_lo][current_hi][current_lo][duty_hi][duty_lo]
struct CAN_STATUS_MSG_1 {
    int16_t erpm;       // 2 bytes, /1
    int16_t current;    // 2 bytes, /10
    int16_t duty;       // 2 bytes, /10
};

// CAN 状态 2 消息格式 (8 字节)
// [ah_hi][ah_lo][ah_chg_hi][ah_chg_lo]
struct CAN_STATUS_MSG_2 {
    int32_t amp_hours;          // 4 bytes, /10000
    int32_t amp_hours_charged;  // 4 bytes, /10000
};
```

### 4.4 CAN 消息组装（大于 8 字节）

VESC 数据的完整载荷通常超过 CAN 数据帧的 8 字节限制。解决方案是使用 CAN 缓冲区：

```cpp
// 大于 8 字节的 VESC 命令通过 CAN 缓冲区传输
// Step 1: 将数据填入 CAN 缓冲区
CAN_PACKET_FILL_RX_BUFFER (5)     // 填充缓冲区
CAN_PACKET_FILL_RX_BUFFER_LONG (6) // 填充缓冲区（长）

// Step 2: 处理缓冲区中的完整命令
CAN_PACKET_PROCESS_RX_BUFFER (7)   // 处理完整数据
CAN_PACKET_PROCESS_SHORT_BUFFER (8) // 处理短数据

// CAN 缓冲区填充消息格式:
// Byte 0: 数据起始偏移
// Bytes 1-7: 数据字节
void fillCanRxBuffer(uint8_t offset, const uint8_t *data, int len) {
    // 构建 CAN 消息
    uint8_t canData[8];
    canData[0] = offset;           // 偏移量
    memcpy(canData + 1, data, 7);  // 7 字节数据

    // 发送 CAN 消息
    canSend(CAN_PACKET_FILL_RX_BUFFER, canData, 8);
}
```

---

## 5. CAN 转发协议详解

### 5.1 转发架构

```
PC → USB → Master VESC (ID=0) → CAN Bus → Slave VESC (ID=N)

流程:
1. PC 发送 VESC 命令给 Master (通过 USB/BLE/TCP)
2. VescInterface 设置 mSendCan=true, mCanSendId=N
3. Master 收到命令后不执行，而是通过 CAN 转发给 Slave N
4. Slave N 执行命令
5. Slave N 的响应通过 CAN 发回 Master
6. Master 将响应通过 USB 回传给 PC
```

### 5.2 COMM_FORWARD_CAN 命令

```cpp
// 转发任意 VESC 命令到 CAN 总线
void Commands::forwardCan(int canId, const QByteArray &command) {
    VByteArray vb;
    vb.vbAppendInt8(COMM_FORWARD_CAN);
    vb.vbAppendInt8(canId);        // 目标 CAN ID
    vb.append(command);             // 要转发的完整 VESC 命令

    // 此消息发送给 Master VESC (CAN ID = 0)
    // Master 将其 CAN 转发给目标 Slave
    emit sendPacket(vb);
}

// VescInterface 中的自动封装
void VescInterface::sendCommand(const QByteArray &data) {
    if (mSendCan && mCanSendId > 0) {
        // 自动封装为 COMM_FORWARD_CAN
        VByteArray vb;
        vb.vbAppendInt8(COMM_FORWARD_CAN);
        vb.vbAppendInt8(mCanSendId);
        vb.append(data);
        mCommands->emitSendPacket(vb);
    } else {
        // 直接发送
        mCommands->emitSendPacket(data);
    }
}
```

### 5.3 多设备透传控制

```cpp
// 设置目标设备 ID
void VescInterface::setSendCan(bool sendCan, int canId) {
    mSendCan = sendCan;
    if (canId >= 0) {
        mCanSendId = canId;
    }
}

// 使用示例：控制 CAN ID 为 3 的电机
void controlMotor3() {
    mVescIf->setSendCan(true, 3);    // 目标：CAN ID 3
    mVescIf->commands()->setRpm(5000);  // 命令自动通过 CAN 转发
    mVescIf->commands()->getValues();   // 读取电机 3 的值
    mVescIf->setSendCan(false);      // 恢复本地控制
}
```

---

## 6. 多设备同步控制

### 6.1 CAN Sync 信号

VESC 支持 CAN 同步信号，用于多轴同步控制：

```
同步控制流程:
1. Master 向所有 Slave 发送目标位置/速度
2. 每个 Slave 接收并缓存目标值（不立即执行）
3. Master 广播 CAN SYNC 信号
4. 所有 Slave 同时执行缓存的命令
```

```cpp
// CAN 同步消息
const int CAN_PACKET_SYNC = 0xFF;  // 同步信号

void sendSyncSignal(int canId) {
    uint8_t data[1] = {0x01};  // SYNC 命令
    canSend(CAN_PACKET_SYNC, canId, data, 1);
}
```

### 6.2 多轴机器人应用

```cpp
// 3 轴机器人臂控制
class MultiAxisController {
public:
    void moveToPosition(float pos1, float pos2, float pos3) {
        // Step 1: 发送目标位置到每个轴
        sendAxisPosition(1, pos1);
        sendAxisPosition(2, pos2);
        sendAxisPosition(3, pos3);

        // Step 2: 发送同步信号（所有轴同时执行）
        sendSyncSignal();
    }

private:
    void sendAxisPosition(int canId, float position) {
        mVescIf->setSendCan(true, canId);
        mVescIf->commands()->setPos(position);
        mVescIf->setSendCan(false);
    }

    void sendSyncSignal() {
        // 广播同步信号
        mVescIf->commands()->broadcastSync();
    }

    VescInterface *mVescIf;
};
```

---

## 7. 连接状态机

### 7.1 完整状态图

```
                          ┌──────────┐
     ┌────────────────────│  IDLE    │◄────────────────────┐
     │                    │ (未连接)  │                      │
     │                    └────┬─────┘                      │
     │                         │ connect*()                  │
     │                         ▼                             │
     │                    ┌──────────┐                      │
     │               ┌───→│CONNECTING├───→ failure          │
     │               │    └────┬─────┘                      │
     │               │         │ success                     │
     │               │         ▼                             │
     │               │    ┌──────────┐                      │
     │               │    │CONNECTED │                      │
     │               │    └────┬─────┘                      │
     │               │         │ 验证固件版本                │
     │               │         ▼                             │
     │               │    ┌──────────┐                      │
     │               │    │ FW_SCAN  │                      │
     │               │    └────┬─────┘                      │
     │               │         │ 版本正确                   │
     │               │         ▼                             │
     │               │    ┌──────────┐                      │
     │               │    │ READY    │                      │
     │               │    └────┬─────┘                      │
     │               │         │ 读取配置                    │
     │               │         ▼                             │
     │               │    ┌──────────┐                      │
     │               │    │CFG_LOAD  │                      │
     │               │    └────┬─────┘                      │
     │               │         │ 配置就绪                   │
     │               │         ▼                             │
     │               │    ┌──────────┐                      │
     │               │    │FULL_READY│                      │
     │               │    └────┬─────┘                      │
     │               │         │ 断开/超时/错误             │
     │               │         ▼                             │
     │               │    ┌──────────┐                      │
     │  reconnect     │    │DISCONN   │─→ 超时清理           │
     │               │    └──────────┘                      │
     │               │                                      │
     └───────────────┘                                      │
```

### 7.2 状态机实现

```cpp
class ConnectionStateMachine {
public:
    enum State {
        STATE_IDLE,
        STATE_CONNECTING,
        STATE_CONNECTED,
        STATE_FW_SCAN,
        STATE_READY,
        STATE_CFG_LOAD,
        STATE_FULL_READY,
        STATE_DISCONNECTING,
        STATE_ERROR
    };

    ConnectionStateMachine(VescInterface *vescIf) : mVescIf(vescIf) {
        connect(mVescIf, &VescInterface::connected,
                this, &ConnectionStateMachine::onConnected);
        connect(mVescIf, &VescInterface::disconnected,
                this, &ConnectionStateMachine::onDisconnected);
        connect(mVescIf, &VescInterface::fwVersionReceived,
                this, &ConnectionStateMachine::onFwVersion);
        connect(mVescIf, &VescInterface::mcconfReceived,
                this, &ConnectionStateMachine::onMcConfig);
        connect(mVescIf, &VescInterface::appconfReceived,
                this, &ConnectionStateMachine::onAppConfig);
    }

    State currentState() const { return mState; }

    void connect() {
        transitionTo(STATE_CONNECTING);
    }

    void disconnect() {
        if (mState != STATE_IDLE) {
            transitionTo(STATE_DISCONNECTING);
            mVescIf->disconnect();
        }
    }

private:
    void transitionTo(State newState) {
        State oldState = mState;
        mState = newState;
        emit stateChanged(oldState, newState);
    }

    State mState = STATE_IDLE;
    VescInterface *mVescIf;

signals:
    void stateChanged(State oldState, State newState);
};
```

---

## 8. 超时与心跳机制

### 8.1 超时检测

```cpp
class ConnectionWatchdog : public QObject {
    Q_OBJECT

public:
    ConnectionWatchdog(VescInterface *vescIf, int timeoutMs = 3000)
        : mVescIf(vescIf), mTimeoutMs(timeoutMs) {

        mTimer = new QTimer(this);
        mTimer->setInterval(100);  // 100ms 检查间隔
        connect(mTimer, &QTimer::timeout, this, &ConnectionWatchdog::check);

        // 收到任何数据时重置计时器
        connect(mVescIf, &VescInterface::dataReceived,
                this, &ConnectionWatchdog::reset);
        connect(mVescIf, &VescInterface::connected,
                this, &ConnectionWatchdog::start);
        connect(mVescIf, &VescInterface::disconnected,
                this, &ConnectionWatchdog::stop);
    }

    void start() {
        mLastActivity = QDateTime::currentDateTime();
        mConsecutiveTimeouts = 0;
        mTimer->start();
    }

    void stop() {
        mTimer->stop();
    }

    void reset() {
        mLastActivity = QDateTime::currentDateTime();
        mConsecutiveTimeouts = 0;
    }

private slots:
    void check() {
        int elapsed = mLastActivity.msecsTo(QDateTime::currentDateTime());
        if (elapsed > mTimeoutMs) {
            mConsecutiveTimeouts++;

            if (mConsecutiveTimeouts >= MAX_TIMEOUTS) {
                emit connectionLost();
                mTimer->stop();
            }
        }
    }

signals:
    void connectionLost();

private:
    VescInterface *mVescIf;
    QTimer *mTimer;
    QDateTime mLastActivity;
    int mTimeoutMs;
    int mConsecutiveTimeouts = 0;
    static const int MAX_TIMEOUTS = 3;
};
```

### 8.2 COMM_ALIVE 心跳

```cpp
// 固件端：定期发送 COMM_ALIVE
void sendAliveHeartbeat() {
    // 在固件主循环中，每 100ms 发送一次
    if (systime - last_alive_time > 100) {
        commands_send_alive();
        last_alive_time = systime;
    }
}

// VESC Tool 端：接收心跳
void Commands::processAlive() {
    // 心跳信号仅用于重置超时计数器
    // 不需要发送响应
}
```

---

## 9. 批量配置管理

### 9.1 批量参数写入

```cpp
// 向所有 CAN 设备写入相同配置
void Utility::setMcParamsFromCurrentConfigAllCan(VescInterface *vescIf) {
    auto ids = scanCanVescOnly(vescIf);
    auto currentConfig = vescIf->mcConfig()->serialize();

    for (int id : ids) {
        vescIf->setSendCan(true, id);
        vescIf->commands()->setMcconf(currentConfig);
        QThread::msleep(100);  // 等待写入完成
    }

    vescIf->setSendCan(false);
}

// 批量配置备份/恢复
class BatchConfigManager {
public:
    void backupAll(QMap<int, QByteArray> &configs) {
        for (int id : mCanIds) {
            mVescIf->setSendCan(true, id);
            // 请求配置读取
            mVescIf->commands()->getMcconf();
            // 收集响应（异步）
            configs[id] = mPendingConfig;
            mVescIf->setSendCan(false);
        }
    }

    void restoreAll(const QMap<int, QByteArray> &configs) {
        for (auto it = configs.begin(); it != configs.end(); ++it) {
            mVescIf->setSendCan(true, it.key());
            mVescIf->commands()->setMcconf(it.value());
            QThread::msleep(200);
            mVescIf->setSendCan(false);
        }
    }
};
```

---

## 10. STM32G4 项目实现指南

### 10.1 连接架构建议

```
┌─────────────────────────────────────────────────────┐
│            STM32G4 上位机连接架构                      │
├─────────────────────────────────────────────────────┤
│                                                     │
│  PC 上位机                                            │
│  ┌─────────────────────────────────────────┐        │
│  │ ConnectionManager                        │        │
│  │  ┌─────────┐  ┌──────────┐  ┌────────┐  │        │
│  │  │ Serial  │  │   CAN    │  │ (BLE)  │  │        │
│  │  │ Manager │  │  Manager │  │ Manager│  │        │
│  │  └────┬────┘  └────┬─────┘  └────────┘  │        │
│  └───────┼────────────┼────────────────────┘        │
│          │            │                              │
├──────────┼────────────┼──────────────────────────────┤
│          │            │                              │
│     ┌────┴────┐  ┌────┴────────┐                    │
│     │ USB/UART│  │ CAN Adapter │                    │
│     │         │  │ (CANable)   │                    │
│     └────┬────┘  └────┬────────┘                    │
│          │            │                              │
│     ┌────┴────────────┴────┐                        │
│     │   STM32G4 (节点 0)    │                        │
│     │   主控制器            │                        │
│     └──────────┬───────────┘                        │
│                │ CAN Bus                             │
│     ┌──────────┼───────────┐                        │
│     ▼          ▼           ▼                         │
│  ┌──────┐  ┌──────┐   ┌──────┐                     │
│  │节点 1│  │节点 2│   │节点 3│  ...                 │
│  └──────┘  └──────┘   └──────┘                     │
│                                                     │
└─────────────────────────────────────────────────────┘
```

### 10.2 多设备协议设计

为 STM32G4 项目设计的多设备通信协议：

```cpp
// 设备寻址方案
struct DeviceAddress {
    uint8_t bus_type;    // 0=Direct, 1=CAN, 2=Future
    uint8_t device_id;   // 设备 ID (0=local, 1-254=CAN)
};

// 命令头（所有命令共享）
struct CommandHeader {
    uint8_t start_byte;      // 0x02 (small frame)
    uint8_t payload_length;  // 载荷长度
    uint8_t target_bus;      // 目标总线 (0=local, 1=CAN)
    uint8_t target_id;       // 目标设备 ID
    uint8_t command_id;      // 命令 ID
    // ... payload follows
    // uint16_t crc16;
    // uint8_t end_byte;  // 0x03
};

// 多设备发现
class DeviceDiscovery {
public:
    enum DiscoverMethod {
        SCAN_DIRECT,    // 扫描直连设备 (USB/UART)
        SCAN_CAN,       // 扫描 CAN 总线设备
        SCAN_ALL,       // 扫描所有接口
    };

    struct DeviceInfo {
        uint8_t bus;
        uint8_t id;
        QString name;
        QString fwVersion;
        QString hwVersion;
        bool isOnline;
    };

    QVector<DeviceInfo> discover(DiscoverMethod method);
    DeviceInfo pingDevice(const DeviceAddress &addr);
};
```

### 10.3 连接 UI 设计建议

```
┌──────────────────────────────────────────────────────┐
│          Connection Manager                           │
├──────────────────────────────────────────────────────┤
│                                                      │
│  ┌── Connection ─────────────────────────────────┐   │
│  │                                               │   │
│  │  [Serial ▾] [CAN ▾] [TCP ▾]                   │   │
│  │                                               │   │
│  │  Serial: [COM3 ▾]  Baud: [115200 ▾]          │   │
│  │                                               │   │
│  │  Device List:                                  │   │
│  │  ┌─────────────────────────────────────────┐  │   │
│  │  │ ID │ Name        │ FW Ver │ Status      │  │   │
│  │  │  0 │ STM32G4 #0  │ v1.0   │ ● Connected │  │   │
│  │  │  1 │ STM32G4 #1  │ v1.0   │ ● Online    │  │   │
│  │  │  2 │ STM32G4 #2  │ v0.9   │ ○ Offline   │  │   │
│  │  │  3 │ (scanning...)                      │  │   │
│  │  └─────────────────────────────────────────┘  │   │
│  │                                               │   │
│  │  [Connect] [Disconnect] [Scan Devices]        │   │
│  │                                               │   │
│  │  ☑ Auto-reconnect    ☑ Send CAN heartbeats   │   │
│  │  ☑ Remember last connection                    │   │
│  │                                               │   │
│  └───────────────────────────────────────────────┘   │
│                                                      │
│  Status: Connected to Device 0 (COM3, 115200, CAN) │
│  Last Activity: 0.05s ago                            │
│                                                      │
└──────────────────────────────────────────────────────┘
```

### 10.4 快速实现清单

为 STM32G4 上位机的连接管理，建议按以下优先级实现：

```
P0 (必需):
  ☐ 串口连接/断开
  ☐ 串口设备枚举
  ☐ 连接状态显示
  ☐ 基本超时检测

P1 (重要):
  ☐ 连接参数持久化
  ☐ 自动重连
  ☐ CAN 转发基础支持
  ☐ 多设备 ID 管理

P2 (增强):
  ☐ BLE 连接支持
  ☐ TCP 连接支持
  ☐ 多设备发现/扫描
  ☐ 批量配置管理

P3 (高级):
  ☐ 自动协议协商
  ☐ 连接质量监控
  ☐ 多设备同步控制
  ☐ 远程 Web 访问
```

---

## 附录 A: CAN 终端电阻配置

```
2 个节点:
  Node 1 ──────────── Node 2
  R=120Ω             R=120Ω

3 个节点:
  Node 1 ─────── Node 2 ─────── Node 3
  R=120Ω         (无终端)      R=120Ω

4+ 个节点:
  Node 1 ─── Node 2 ─── Node 3 ─── Node 4
  R=120Ω     (无终端)   (无终端)   R=120Ω

测量方法: CANH-CANL 间应为 ~60Ω (两个120Ω并联)
```

## 附录 B: VESC CAN 消息速率推荐

| 消息类型 | 推荐速率 | CAN 负载 |
|----------|----------|----------|
| CAN_PACKET_STATUS | 100 Hz | ~8 bytes × 100 = 800 B/s |
| CAN_PACKET_STATUS_2 | 10 Hz | ~8 bytes × 10 = 80 B/s |
| CAN_PACKET_STATUS_4 | 10 Hz | ~8 bytes × 10 = 80 B/s |
| 控制命令 | 按需 (1-100 Hz) | 可变 |
| 配置读写 | 按需 | 可变 (多帧) |

---

> **下一文档**: [13_VESC_Fault_Codes_and_Diagnostics.md](13_VESC_Fault_Codes_and_Diagnostics.md) — 故障码与诊断系统

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*
