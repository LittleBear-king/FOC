# VESC Tool 概述与系统架构参考手册

## 文档信息

| 项目 | 内容 |
|------|------|
| **文档编号** | 01 |
| **文档主题** | VESC Tool 概述与系统架构 |
| **适用版本** | VESC Tool 6.06 / Firmware 6.06 |
| **对标项目** | STM32G4_FOC_template 上位机开发 |
| **作者** | BearKing |
| **日期** | 2026-07-15 |

---

## 目录

1. [VESC 生态系统概述](#1-vesc-生态系统概述)
2. [VESC Tool 设计哲学](#2-vesc-tool-设计哲学)
3. [系统架构总览](#3-系统架构总览)
4. [核心组件详解](#4-核心组件详解)
5. [项目目录结构](#5-项目目录结构)
6. [构建系统与依赖](#6-构建系统与依赖)
7. [许可证与版本体系](#7-许可证与版本体系)
8. [双界面架构设计](#8-双界面架构设计)
9. [通信层次架构](#9-通信层次架构)
10. [数据流架构](#10-数据流架构)
11. [线程模型与异步设计](#11-线程模型与异步设计)
12. [扩展性设计](#12-扩展性设计)
13. [对 STM32G4 上位机开发的启示](#13-对-stm32g4-上位机开发的启示)

---

## 1. VESC 生态系统概述

### 1.1 什么是 VESC

VESC（Vedder Electronic Speed Controller）是由 Benjamin Vedder 创建的开源电机控制器项目。它是一个完整的生态系统，包含：

| 组件 | 说明 | 仓库地址 |
|------|------|----------|
| **VESC 固件** | 运行在 STM32/NRF 上的电机控制固件 | github.com/vedderb/bldc |
| **VESC Tool** | 跨平台 PC/移动端配置调试工具 | github.com/vedderb/vesc_tool |
| **VESC 硬件** | 参考硬件设计（VESC 4.x, 6.x 等） | vesc-project.com |
| **VESC Package** | 扩展脚本和 UI 的分发格式 | github.com/vedderb/vesc_pkg |
| **nRF51 VESC** | BLE 无线通信模块固件 | github.com/vedderb/nrf51_vesc |

### 1.2 VESC 的核心能力

VESC 作为一种先进的电机控制器，具备以下核心能力：

1. **FOC（磁场定向控制）**：支持无传感器、霍尔传感器、编码器和 HFI（高频注入）等多种位置反馈方式
2. **BLDC（梯形换向）**：传统六步换向控制
3. **DC 电机控制**：有刷直流电机支持
4. **多种通信接口**：USB、UART、CAN Bus、BLE、TCP/UDP
5. **实时遥测**：电压、电流、转速、温度、功耗等
6. **可编程脚本**：LispBM 脚本引擎用于自定义控制逻辑
7. **可扩展 UI**：QML 动态界面注入
8. **多种传感器支持**：ABI 增量编码器、SPI 绝对编码器、Sin/Cos 编码器、霍尔传感器、Resolver

### 1.3 VESC Tool 的定位

VESC Tool 是 VESC 生态系统的核心调试和配置工具。它的定位类似于：

- **ST Motor Control Workbench** — ST 官方的电机控制配置工具
- **TI MotorWare** — TI 的电机控制套件
- **ODrive GUI** — ODrive 的 Python GUI 工具
- **SimpleFOC Studio** — SimpleFOC 的可视化调试工具

但与上述工具不同的是，VESC Tool 是**完全开源**的，支持**桌面和移动双平台**，并且具备**脚本扩展能力**。

### 1.4 支持的平台

VESC Tool 通过 Qt 框架实现了出色的跨平台能力：

| 平台 | 界面框架 | 编译方式 |
|------|----------|----------|
| **Windows** | Qt Widgets | QMake / MSVC / MinGW |
| **macOS** | Qt Widgets | QMake / Clang |
| **Linux** | Qt Widgets | QMake / GCC，支持 Nix |
| **Android** | Qt Quick / QML | QMake + Gradle |
| **iOS** | Qt Quick / QML | QMake + Xcode |

### 1.5 支持的硬件版本

VESC Tool 通过版本化的配置系统支持多种固件版本：

- **VESC 4.x 系列**：基于 STM32F405，DRV8302 驱动
- **VESC 6.x 系列**：基于 STM32F405，三通道电流采样，DRV8301 驱动
- **VESC 75/300**：基于 STM32F405，高功率版本
- **VESC 100/250**：基于 STM32H7，极高性能版本
- **VESC Express**：基于 ESP32-C3/S3 的扩展模块
- **各种第三方兼容硬件**：MakerX、Flipsky、Trampa、Stormcore 等

### 1.6 VESC Tool 的功能矩阵

```
┌─────────────────────────────────────────────────────┐
│                    VESC Tool 功能矩阵                │
├─────────────────┬───────────────────────────────────┤
│ 功能类别         │ 具体功能                          │
├─────────────────┼───────────────────────────────────┤
│ 连接管理         │ USB串口、BLE蓝牙、TCP/UDP网络、    │
│                 │ CAN总线转发、自动扫描、多设备管理  │
├─────────────────┼───────────────────────────────────┤
│ 电机配置         │ FOC参数（R/L/λ）、电流环PI、       │
│                 │ 速度环PID、位置环PID、观测器增益   │
├─────────────────┼───────────────────────────────────┤
│ 电机标定         │ FOC参数自动检测（R/L/λ）、         │
│                 │ 霍尔传感器检测、编码器偏移校准      │
├─────────────────┼───────────────────────────────────┤
│ 实时数据         │ 遥测仪表盘、实时波形图、           │
│                 │ 高速采样示波器、FFT频谱分析        │
├─────────────────┼───────────────────────────────────┤
│ 电机控制         │ 占空比控制、电流控制、速度控制、    │
│                 │ 位置控制、刹车控制、手动/自动模式   │
├─────────────────┼───────────────────────────────────┤
│ 固件管理         │ 固件刷写、Bootloader 更新、       │
│                 │ SWD 编程、ESP32 编程、             │
│                 │ CAN 多设备批量更新                 │
├─────────────────┼───────────────────────────────────┤
│ 脚本扩展         │ LispBM 嵌入式脚本、               │
│                 │ QML 自定义界面、VESC Package 分发  │
├─────────────────┼───────────────────────────────────┤
│ 故障诊断         │ 故障码实时显示、故障历史记录、     │
│                 │ 终端命令行调试、日志分析           │
├─────────────────┼───────────────────────────────────┤
│ 应用配置         │ 控制模式映射、PPM/ADC/NRF 输入、   │
│                 │ 电池管理 BMS、平衡车/机器人模式    │
└─────────────────┴───────────────────────────────────┘
```

---

## 2. VESC Tool 设计哲学

### 2.1 核心设计原则

VESC Tool 的设计遵循以下核心原则：

#### 原则一：前后端严格分离

VESC Tool 的核心逻辑（通信、配置、数据处理）与用户界面（桌面 Widget / 移动 QML）完全分离。同一套 C++ 后端代码同时服务于两种截然不同的前端：

```cpp
// 核心后端（共享）
class VescInterface : public QObject {
    // 所有通信逻辑、配置管理、命令编解码
    // 完全不依赖任何 UI 类
};

// 桌面前端（Qt Widgets）
class MainWindow : public QMainWindow {
    VescInterface *mVescIf;  // 引用共享后端
};

// 移动前端（QML）
class QmlUi : public QObject {
    VescInterface *mVescIf;  // 引用同一共享后端
    void startQmlUi();        // 加载 main.qml
};
```

#### 原则二：层次化通信协议

通信协议被严格分为四层，每层职责清晰：

```
应用层        Commands::getValues() / Commands::setDuty()
    ↓
命令层        Commands 类（编解码 COMM_PACKET_ID）
    ↓
帧层          Packet 类（起始/结束字节、长度、CRC16）
    ↓
传输层        SerialPort / BLE / TCP / UDP / CAN
```

这种分层设计使得替换传输层变得极其容易——只需实现新的 `sendData()` / `dataReceived()` 接口即可。

#### 原则三：异步非阻塞通信

所有通信都是异步的。指令发出后立即返回，响应通过 Qt 信号槽机制异步通知：

```cpp
// 发送命令（非阻塞）
mVescIf->commands()->getValues();

// 响应通过信号异步到达
connect(mVescIf->commands(), &Commands::valuesReceived,
        this, &PageRtData::valuesReceived);
```

这种设计避免了 UI 冻结，即使在高延迟的 BLE 连接上也能保持界面流畅。

#### 原则四：多定时器轮询架构

不同类型的数据使用独立的 QTimer 以不同频率轮询，实现了精细的资源管理：

| 定时器 | 轮询对象 | 默认频率 | 说明 |
|--------|----------|----------|------|
| `mPollRtTimer` | 实时电机值 | 50Hz | 电压/电流/转速/温度 |
| `mPollAppTimer` | 应用数据 | 20Hz | PPM/ADC/输入状态 |
| `mPollImuTimer` | IMU 数据 | 50Hz | 姿态角/加速度/陀螺仪 |
| `mPollBmsTimer` | BMS 数据 | 10Hz | 电池管理状态 |
| `mTimer` | UI 刷新 | 50Hz | 连接状态/通用界面更新 |

#### 原则五：版本化兼容

固件和工具的版本演进通过以下机制保持兼容：

- 配置参数按固件版本分别存储（`res/config/6.05/parameters_mcconf.xml`）
- 使用签名（Signature）验证配置序列化数据的有效性
- 固件版本号作为通信协议协商的第一步

### 2.2 VESC Tool 的架构模式

VESC Tool 采用的是 **Hub-and-Spoke（中心辐射）** 架构模式：

```
                         ┌──────────────────┐
                         │   VescInterface   │
                         │   （中央枢纽）      │
                         └────────┬─────────┘
                                  │
          ┌───────────────────────┼───────────────────────┐
          │                       │                       │
    ┌─────┴─────┐          ┌─────┴─────┐          ┌─────┴─────┐
    │  Commands │          │  Packet   │          │ConfigParams│
    │  （命令）   │          │  （帧）    │          │ （配置）    │
    └───────────┘          └───────────┘          └───────────┘
          │                       │                       │
    ┌─────┴─────┐          ┌─────┴─────┐          ┌─────┴─────┐
    │  Transport │          │  CRC16    │          │   XML     │
    │ Serial/BLE │          │ 验证/生成   │          │ 解析/序列化│
    └───────────┘          └───────────┘          └───────────┘
```

这种模式的核心优势在于：
- 所有组件通过中央枢纽通信，避免了复杂的网状依赖
- 添加新功能只需在中央枢纽注册新的子组件
- 状态集中管理，易于调试和维护

---

## 3. 系统架构总览

### 3.1 分层架构图

```
┌─────────────────────────────────────────────────────────────┐
│                     UI 表示层                                │
│  ┌─────────────────────┐  ┌─────────────────────────────┐   │
│  │   桌面 UI (Widget)   │  │     移动 UI (QML)            │   │
│  │  MainWindow         │  │  ApplicationWindow          │   │
│  │  PageRtData          │  │  RtData.qml                 │   │
│  │  PageMotor           │  │  CustomGauge.qml            │   │
│  │  PageFoc             │  │  ConnectScreen.qml          │   │
│  │  PageSampledData     │  │  CanScreen.qml              │   │
│  │  QCustomPlot         │  │  SwipeView + TabBar         │   │
│  └─────────────────────┘  └─────────────────────────────┘   │
├─────────────────────────────────────────────────────────────┤
│                     核心逻辑层                               │
│  ┌───────────────┐  ┌──────────────┐  ┌─────────────────┐  │
│  │  VescInterface │  │  Commands    │  │  ConfigParams   │  │
│  │  - 连接管理    │  │  - 命令编解码 │  │  - XML 解析      │  │
│  │  - 状态跟踪    │  │  - 响应路由   │  │  - 参数验证      │  │
│  │  - 超时处理    │  │  - 数据缩放   │  │  - 版本管理      │  │
│  └───────────────┘  └──────────────┘  └─────────────────┘  │
│  ┌───────────────┐  ┌──────────────┐  ┌─────────────────┐  │
│  │  Packet       │  │  CodeLoader   │  │  LogParser      │  │
│  │  - 帧封装     │  │  - 固件刷写    │  │  - 日志分析      │  │
│  │  - CRC 校验   │  │  - 包安装      │  │  - GPS 轨迹     │  │
│  └───────────────┘  └──────────────┘  └─────────────────┘  │
├─────────────────────────────────────────────────────────────┤
│                     传输抽象层                               │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌────────────┐  │
│  │ Serial   │  │  BLE     │  │  TCP     │  │   UDP      │  │
│  │ QSerial  │  │ BleUart  │  │ QTcp     │  │  QUdp      │  │
│  │ Port     │  │          │  │ Socket   │  │  Socket    │  │
│  └──────────┘  └──────────┘  └──────────┘  └────────────┘  │
├─────────────────────────────────────────────────────────────┤
│                     外部工具层                               │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌────────────┐  │
│  │ LZO 压缩 │  │ Heatshrink│  │ CRC16   │  │  SWD/BMP   │  │
│  │ lzokay   │  │ 压缩      │  │ 查表     │  │ 调试协议    │  │
│  └──────────┘  └──────────┘  └──────────┘  └────────────┘  │
└─────────────────────────────────────────────────────────────┘
```

### 3.2 核心类的职责矩阵

| 类名 | 文件位置 | 核心职责 | 依赖 |
|------|----------|----------|------|
| `VescInterface` | `vescinterface.h/cpp` | 中央枢纽：连接管理、状态维护、超时处理、收发协调 | Commands, Packet, ConfigParams |
| `Commands` | `commands.h/cpp` | VESC 协议编解码：将高级请求序列化为字节流，解析响应 | VByteArray, datatypes.h |
| `Packet` | `packet.h/cpp` | 底层帧封装：添加起始/结束标志、长度头、CRC16 校验 | crc.h |
| `ConfigParams` | `configparams.h/cpp` | 参数管理：XML 解析、参数验证、UI 编辑器生成 | QXmlStreamReader |
| `VByteArray` | `vbytearray.h/cpp` | 序列化工具：扩展 QByteArray，支持定标整数编码 | QByteArray |
| `CodeLoader` | `codloader.h/cpp` | 固件/包加载：SWD 命令发送、HEX 解析、进度回调 | LZO, Heatshrink |
| `BleUart` | `bleuart.h/cpp` | BLE 抽象：设备扫描、GATT 连接、UART 服务特征读写 | Qt Bluetooth |
| `QmlUi` | `mobile/qmlui.h/cpp` | QML 启动器：注册单例、加载根 QML 文件、启动自定义 UI | QmlEngine |
| `Utility` | `utility.h/cpp` | 工具函数：CAN 扫描、参数比较、安全区域适配 | VescInterface |

### 3.3 数据流总览

```
                    ┌──────────────┐
                    │   VESC 硬件   │
                    │  (STM32/NRF) │
                    └──────┬───────┘
                           │ 物理传输 (Serial/BLE/TCP/CAN)
                           ↓
                    ┌──────────────┐
                    │   Transport  │  ← QSerialPort/QTcpSocket/BleUart
                    │   Layer      │     bytesReceived(QByteArray)
                    └──────┬───────┘
                           │ raw bytes
                           ↓
                    ┌──────────────┐
                    │   Packet     │  ← 验证 CRC、剥离帧头尾
                    │   Layer      │     packetReceived(QByteArray)
                    └──────┬───────┘
                           │ valid payload
                           ↓
                    ┌──────────────┐
                    │   Commands   │  ← 根据 COMM_PACKET_ID 分发
                    │   Layer      │     → valuesReceived(MC_VALUES)
                    └──────┬───────┘     → imuDataReceived(IMU_VALUES)
                           │             → fwVersionReceived(FW_RX_PARAMS)
                           ↓             → ...
                    ┌──────────────┐
                    │   UI Layer   │  ← 信号槽 → 更新图表/仪表/表格
                    │   (Widget/   │
                    │    QML)      │
                    └──────────────┘
```

### 3.4 状态机架构

VescInterface 管理整个应用的状态，核心状态包括：

```
                    ┌──────────┐
                    │ DISCONN  │ ← 初始状态 / 断开后
                    └────┬─────┘
                         │ connectSerial() / connectBle() / ...
                         ↓
                    ┌──────────┐
                    │ CONNECTING│ ← 正在连接
                    └────┬─────┘
                         │ onConnectionSuccess()
                         ↓
                    ┌──────────┐
                    │ CONNECTED │ ← 已连接（开始轮询）
                    └────┬─────┘
                         │ 开始获取固件版本
                         ↓
                    ┌──────────┐
                    │ FW_SCAN   │ ← 获取固件版本中
                    └────┬─────┘
                         │ fwVersionReceived()
                         ↓
                    ┌──────────┐
                    │ READY     │ ← 就绪状态（可以交互）
                    └────┬─────┘
                         │ 开始获取配置
                         ↓
                    ┌──────────┐
                    │ CFG_LOAD  │ ← 加载配置中
                    └────┬─────┘
                         │ mcconfReceived() + appconfReceived()
                         ↓
                    ┌──────────┐
                    │ FULL_READY│ ← 完全就绪（所有功能可用）
                    └──────────┘
```

---

## 4. 核心组件详解

### 4.1 VescInterface — 中央枢纽

`VescInterface` 是整个 VESC Tool 的核心类，是所有通信和数据管理的中枢。以下是详细的类结构分析：

#### 4.1.1 关键成员变量

```cpp
class VescInterface : public QObject {
    Q_OBJECT

private:
    // === 核心子系统 ===
    Commands *mCommands;           // 命令编解码器
    Packet *mPacket;               // 帧处理器
    ConfigParams *mMcConfig;       // 电机配置参数
    ConfigParams *mAppConfig;      // 应用配置参数
    ConfigParams *mInfoConfig;     // 信息/元数据参数
    CodeLoader *mCodeLoader;       // 固件/包加载器

    // === 传输层 ===
    QSerialPort *mSerialPort;      // 串口对象
    QTcpSocket *mTcpSocket;        // TCP Socket
    QUdpSocket *mUdpSocket;        // UDP Socket
    BleUart *mBle;                 // BLE 抽象

    // === 连接状态 ===
    conn_t mConn;                  // 当前连接类型枚举
    bool mSendCan;                 // CAN 转发标志
    int mCanSendId;                // CAN 目标设备 ID
    bool mIsConnected;             // 连接状态标志

    // === 超时管理 ===
    QTimer *mTimer;                // 主定时器（20ms）
    int mTimeoutCnt;               // 超时计数器
    static const int TIMEOUT_MAX = 100; // 超时阈值

    // === 数据版本跟踪 ===
    int mFwVersionCnt;             // 固件版本获取计数
    int mMcconfCnt;                // 电机配置获取计数
    int mAppconfCnt;               // 应用配置获取计数

    // === 轮询定时器 ===
    QTimer *mPollRtTimer;          // 实时数据轮询
    QTimer *mPollAppTimer;         // 应用数据轮询
    QTimer *mPollImuTimer;         // IMU 数据轮询
    QTimer *mPollBmsTimer;         // BMS 数据轮询

    // === 配置数据 ===
    ConfigParams *mInfoConfig;     // 设备信息配置
    QString mFwVersion;            // 固件版本字符串
    QString mHwName;               // 硬件名称
    QByteArray mUuid;              // 设备唯一标识

    // === 自定义 UI ===
    QByteArray mHwUi;              // 硬件自定义 QML
    QByteArray mAppUi;             // 应用自定义 QML
};
```

#### 4.1.2 关键方法

```cpp
public:
    // === 连接管理 ===
    void connectSerial(const QString &port, int baudrate = 115200);
    void connectTcp(const QString &host, int port);
    void connectBle(const QString &address);
    void connectUdp(const QString &host, int port);
    void disconnect();

    // === CAN 管理 ===
    void setSendCan(bool sendCan, int canId = -1);
    bool sendCan() const;
    int canSendId() const;

    // === 配置访问 ===
    Commands* commands() const { return mCommands; }
    ConfigParams* mcConfig() const { return mMcConfig; }
    ConfigParams* appConfig() const { return mAppConfig; }
    ConfigParams* infoConfig() const { return mInfoConfig; }

    // === 数据访问 ===
    QString getFwVersion() const;
    QString getHwName() const;
    QByteArray getUuid() const;
    QByteArray getHwUi() const;
    QByteArray getAppUi() const;

    // === 命令转发 ===
    void sendCommand(const QByteArray &data);

signals:
    // === 连接状态信号 ===
    void connected();
    void disconnected();
    void connectionFailed(const QString &reason);

    // === 数据到达信号 ===
    void fwVersionReceived(int major, int minor);
    void mcconfReceived();
    void appconfReceived();

    // === 错误信号 ===
    void communicationError(const QString &error);
    void timeoutError();
```

#### 4.1.3 核心处理循环

```cpp
// VescInterface 的事件循环（简化版）
void VescInterface::timerSlot() {
    // 1. 检查超时
    if (mTimeoutCnt > TIMEOUT_MAX) {
        emit timeoutError();
        disconnect();
        return;
    }
    mTimeoutCnt++;

    // 2. 检查待发送队列
    processSendQueue();

    // 3. 处理接收缓冲区
    processReceiveBuffer();

    // 4. 更新状态
    updateConnectionStatus();
}

void VescInterface::dataReceived(const QByteArray &data) {
    mTimeoutCnt = 0;  // 重置超时计数器
    mPacket->processData(data);  // 送入帧处理器
}
```

### 4.2 Commands — 命令编解码器

`Commands` 类是 VESC 通信协议的应用层实现。它将高级 API 调用（如 `getValues()`）序列化为符合 VESC 协议的字节流，并解析来自固件的响应。

#### 4.2.1 命令编解码流程

```
高级调用: commands()->getValues()
    │
    ▼
Commands::getValues():
    VByteArray vb;
    vb.vbAppendInt8(COMM_GET_VALUES);   // 添加命令 ID
    emit sendPacket(vb);                 // 发送到 Packet 层
    │
    ▼
Packet 层添加帧头/帧尾/CRC，通过 Transport 发送
    │
    ▼ ... 硬件响应到达 ...
    │
    ▼
Commands::processPacket(QByteArray &data):
    VByteArray vb(data);
    int cmd = vb.vbPopFrontInt8();       // 提取命令 ID
    switch (cmd) {
        case COMM_GET_VALUES:
            // 解析 MC_VALUES 结构体
            MC_VALUES values;
            values.v_in = vb.vbPopFrontDouble16(1e1);
            values.temp_mos = vb.vbPopFrontDouble16(1e1);
            // ... 更多字段
            emit valuesReceived(values);
            break;
        // ... 更多 case 分支
    }
```

#### 4.2.2 数据缩放约定

浮点数在 VESC 协议中以定标整数传输，以节省带宽：

| 数据类型 | 传输格式 | 缩放因子 | 示例 |
|----------|----------|----------|------|
| 电压 | int16 | ×10 | 36.5V → 365 |
| 电流 | int32 | ×1000 | 15.235A → 15235 |
| 温度 | int16 | ×10 | 42.5°C → 425 |
| 转速(ERPM) | int32 | ×1 | 12000 → 12000 |
| 占空比 | int16 | ×1000 | 0.75 → 750 |
| 安时计 | int32 | ×10000 | 1.2345Ah → 12345 |
| 瓦时计 | int32 | ×10000 | 45.6789Wh → 456789 |
| 角度位置 | int32 | ×1000000 | 180.5° → 180500000 |

#### 4.2.3 响应处理路由

```cpp
void Commands::processPacket(const QByteArray &data) {
    VByteArray vb(data);
    int cmd = vb.vbPopFrontInt8();

    switch (cmd) {
    // === 系统命令 ===
    case COMM_FW_VERSION:
        processFwVersion(vb);
        break;
    case COMM_ALIVE:
        // 心跳响应，更新超时计数
        break;

    // === 实时数据 ===
    case COMM_GET_VALUES:
        processMcValues(vb);
        break;
    case COMM_GET_IMU_DATA:
        processImuData(vb);
        break;

    // === 配置命令 ===
    case COMM_GET_MCCONF:
    case COMM_GET_MCCONF_DEFAULT:
        processMcConfig(vb);
        break;
    case COMM_GET_APPCONF:
    case COMM_GET_APPCONF_DEFAULT:
        processAppConfig(vb);
        break;

    // === 采样数据 ===
    case COMM_GET_DECODED_PPM:
    case COMM_GET_DECODED_ADC:
    case COMM_GET_DECODED_CHUK:
        processDecodedData(vb, cmd);
        break;

    // === 检测/诊断 ===
    case COMM_DETECT_MOTOR_PARAM:
    case COMM_DETECT_MOTOR_R_L:
    case COMM_DETECT_MOTOR_FLUX_LINKAGE:
    case COMM_DETECT_ENCODER:
    case COMM_DETECT_HALL_FOC:
        processDetectionResult(vb, cmd);
        break;

    // === 采样/示波器 ===
    case COMM_SAMPLE_PRINT:
        processSampleData(vb);
        break;

    // === 终端 ===
    case COMM_PRINT:
        emit printReceived(vb.popFrontNullTerminatedString());
        break;

    default:
        qWarning() << "Unknown command ID:" << cmd;
        break;
    }
}
```

### 4.3 Packet — 帧处理器

`Packet` 类负责 VESC 通信协议的最底层——帧的封装与解析。

#### 4.3.1 核心功能

```cpp
class Packet : public QObject {
    Q_OBJECT

public:
    // 发送：将载荷封装成帧并发送
    void sendPacket(const QByteArray &payload);

    // 接收：处理到达的原始字节流
    void processData(const QByteArray &data);

    // CRC 校验
    static quint16 crc16(const QByteArray &data);
    static quint16 crc16(const unsigned char *data, int len);

signals:
    void packetReceived(const QByteArray &payload);  // 完整有效的载荷
    void crcError(const QByteArray &data);            // CRC 校验失败
    void frameError(const QString &error);            // 帧格式错误

private:
    QByteArray mRxBuffer;  // 接收缓冲区
    int mExpectedLength;   // 期望的载荷长度
    bool mInFrame;         // 是否正在接收帧
};
```

### 4.4 ConfigParams — 参数管理系统

`ConfigParams` 是 VESC Tool 的参数配置子系统，负责管理数百个可配置参数。

#### 4.4.1 参数类型体系

```cpp
enum CFG_T {
    CFG_T_DOUBLE = 0,    // 浮点数 (QDoubleSpinBox)
    CFG_T_INT = 1,       // 整数 (QSpinBox)
    CFG_T_QSTRING = 2,   // 字符串 (QLineEdit)
    CFG_T_ENUM = 3,      // 枚举 (QComboBox)
    CFG_T_BOOL = 4,      // 布尔 (QCheckBox)
    CFG_T_BITFIELD = 5   // 位字段 (自定义复选框组)
};
```

#### 4.4.2 参数结构

```cpp
struct ConfigParam {
    QString longName;           // 人类可读名称："Motor Current Max"
    QString description;        // HTML 格式的详细描述
    QString cDefine;            // C 宏名称："MCCONF_L_CURRENT_MAX"
    CFG_T type;                 // 参数类型
    bool transmittable;         // 是否可传输到硬件
    double vTx;                 // 传输值（整数）
    double vTxDoubleScale;      // 浮点数缩放因子

    // 类型相关
    double maxDouble, minDouble, stepDouble;  // 浮点数范围
    int maxInt, minInt, stepInt;               // 整数范围
    int vTxInt;                                 // 整数传输值
    QStringList enumNames;                      // 枚举选项列表
    int vTxEnum;                                // 枚举传输值
};
```

#### 4.4.3 XML 解析流程

```
res/config/6.05/parameters_mcconf.xml
    │
    ▼ loadXml()
QXmlStreamReader 逐元素解析
    │
    ▼ 对每个 <parameter> 元素
创建 ConfigParam 对象
    │
    ▼ 根据 type 属性设置编辑器
添加到 QHash<QString, ConfigParam> mParams
    │
    ▼ 按 Group/Subgroup 组织
UI 树形结构展示
```

### 4.5 CodeLoader — 固件加载器

`CodeLoader` 类处理两类加载任务：
1. **固件上传**：将 `.bin`/`.hex` 文件烧录到 VESC 的 STM32 芯片
2. **VESC Package 安装**：将 `.vescpkg` 包安装到设备

#### 4.5.1 固件上传流程

```
1. 验证文件（Intel HEX 解析 / BIN 校验）
2. 擦除 Flash 扇区
3. 分块传输（每块通过 SWD 命令发送）
4. 写入 Flash
5. 读回校验
6. 重启设备
```

#### 4.5.2 支持的固件格式

| 格式 | 扩展名 | 解析器 | 说明 |
|------|--------|--------|------|
| Intel HEX | `.hex` | `parseIHex()` | 包含地址信息的文本格式 |
| Raw Binary | `.bin` | 直接使用 | 纯二进制固件映像 |

---

## 5. 项目目录结构

### 5.1 完整目录树

```
vesc_tool/
├── vesc_tool.pro              # QMake 项目文件
├── README.md                  # 项目说明
├── res/                       # 资源文件
│   ├── vesc_tool.qrc          # Qt 资源文件索引
│   ├── config/                # 配置文件（按版本）
│   │   ├── 3.55/              # FW 3.55 的配置
│   │   ├── 6.05/              # FW 6.05 的配置
│   │   │   ├── parameters_mcconf.xml
│   │   │   └── parameters_appconf.xml
│   │   ├── 6.06/              # FW 6.06 的配置
│   │   └── 7.00/              # FW 7.00 的配置
│   ├── images/                # 图标和图片
│   ├── fonts/                 # 自定义字体
│   ├── lisp/                  # LispBM 编辑器语法高亮
│   ├── CHANGELOG.md           # 更新日志
│   └── firmwares/             # 内置固件文件
│       ├── 410_o_411_o_75_300_R2.bin
│       └── ...
├── pages/                     # 桌面端页面（Qt Widgets）
│   ├── pagertdata.h/cpp       # 实时数据页
│   ├── pagesampleddata.h/cpp  # 采样数据/示波器页
│   ├── pagemotor.h/cpp        # 电机基本设置页
│   ├── pagefoc.h/cpp          # FOC 配置页
│   ├── pageappgeneral.h/cpp   # 应用通用配置页
│   ├── pageappppm.h/cpp       # PPM 输入配置页
│   ├── pageappadc.h/cpp       # ADC 输入配置页
│   ├── pageappnrf.h/cpp       # NRF 输入配置页
│   ├── pagebldc.h/cpp         # BLDC 配置页
│   ├── pageconnection.h/cpp   # 连接管理页
│   ├── pageterminal.h/cpp     # 终端页
│   ├── pagescripting.h/cpp    # 脚本编辑页
│   ├── pagefirmware.h/cpp     # 固件管理页
│   ├── pageswdprog.h/cpp      # SWD 编程页
│   ├── pageespprog.h/cpp      # ESP32 编程页
│   ├── pageloganalysis.h/cpp  # 日志分析页
│   ├── pagenrfprog.h/cpp      # NRF 编程页
│   ├── pagebms.h/cpp          # BMS 管理页
│   ├── pagelisp.h/cpp         # LispBM 编辑页
│   ├── pagecan.h/cpp          # CAN 总线管理页
│   ├── pagemcconf.h/cpp       # 原始电机配置编辑页
│   ├── pageappconf.h/cpp      # 原始应用配置编辑页
│   ├── welcomepage.h/cpp      # 欢迎页
│   ├── wizardmotor.h/cpp      # 电机设置向导
│   └── setupwizardmotor.h/cpp # FOC 设置向导
├── mobile/                    # 移动端界面（QML）
│   ├── qmlui.h/cpp            # QML 启动器
│   ├── main.qml               # 主 QML 文件
│   ├── ConnectScreen.qml      # 连接扫描界面
│   ├── RtData.qml             # 实时数据界面
│   ├── CustomGauge.qml        # 自定义仪表组件
│   ├── CanScreen.qml          # CAN 管理界面
│   ├── Settings.qml           # 设置界面
│   ├── Packages.qml           # 包管理界面
│   ├── WelcomeQmlPanel.qml    # 欢迎面板
│   ├── DynamicLoader.qml      # 动态 QML 加载器
│   ├── MainLoader.qml         # 独立窗口加载器
│   ├── VescIf_*.qml           # VESC 接口 QML 绑定
│   ├── Utility_*.qml          # 工具函数 QML 绑定
│   ├── bleuart.h/cpp          # BLE 抽象类
│   ├── fwhelper.h/cpp         # 固件帮助类
│   ├── vforegroundservice.h/cpp # Android 前台服务
│   └── android/               # Android 特定文件
│       ├── AndroidManifest.xml
│       └── build.gradle
├── widgets/                   # 自定义桌面端组件
│   ├── paramedit.h/cpp        # 参数编辑基类
│   ├── parameditdouble.h/cpp  # 浮点数编辑组件
│   ├── parameditint.h/cpp     # 整数编辑组件
│   ├── parameditstring.h/cpp  # 字符串编辑组件
│   ├── parameditenum.h/cpp    # 枚举编辑组件
│   ├── parameditbool.h/cpp    # 布尔编辑组件
│   ├── parameditbitfield.h/cpp # 位字段编辑组件
│   ├── customgauge.h/cpp      # 自定义仪表组件
│   ├── rtdataplot.h/cpp       # 实时数据绘图组件
│   ├── digitalfiltering.h/cpp # 数字滤波器组件
│   └── ...
├── lzokay/                    # LZO 压缩库
│   └── lzokay.cpp/hpp
├── heatshrink/                # Heatshrink 压缩库
│   ├── heatshrink_encoder.c
│   └── heatshrink_decoder.c
├── QCodeEditor/               # 代码编辑器组件
│   ├── qcodeeditor.h/cpp
│   ├── qlispcompleter.h/cpp
│   ├── qlisphighlighter.h/cpp
│   └── ...
├── esp32/                     # ESP32 刷写实现
│   └── esp32flash.h/cpp
├── mobile/                    # 移动端特定 C++ 桥接
│   ├── vescif.h/cpp           # VescInterface 的 QML 桥接
│   └── utility.h/cpp          # 工具函数的 QML 桥接
└── util/                      # 通用工具
    ├── vbytearray.h/cpp       # 序列化工具
    ├── crc.h/cpp              # CRC16 实现
    └── datatypes.h            # 数据结构定义（从固件同步）
```

### 5.2 关键文件说明

#### 5.2.1 项目文件 `vesc_tool.pro`

```qmake
QT += core gui widgets network quick serialport bluetooth positioning

TARGET = vesc_tool
TEMPLATE = app

# 构建配置
CONFIG += c++17

# 源文件
SOURCES += \
    main.cpp \
    mainwindow.cpp \
    vescinterface.cpp \
    commands.cpp \
    packet.cpp \
    # ... 更多源文件

HEADERS += \
    mainwindow.h \
    vescinterface.h \
    commands.h \
    packet.h \
    datatypes.h \
    # ... 更多头文件

RESOURCES += \
    res/vesc_tool.qrc

# 平台特定配置
android {
    QT += androidextras
    ANDROID_PACKAGE_SOURCE_DIR = $$PWD/mobile/android
}
```

#### 5.2.2 `main.cpp` — 应用入口

```cpp
#include <QApplication>
#include "mainwindow.h"

int main(int argc, char *argv[]) {
    QApplication app(argc, argv);
    app.setApplicationName("VESC Tool");
    app.setOrganizationName("VESC Project");

    // 解析命令行参数
    // 加载设置
    // 启动主窗口

    MainWindow mainWindow;
    mainWindow.show();

    return app.exec();
}
```

---

## 6. 构建系统与依赖

### 6.1 编译依赖

#### 6.1.1 Qt 模块依赖

```
Qt Core           - 基础类库（QObject, QTimer, QString 等）
Qt GUI            - GUI 基础（QPainter, QFont 等）
Qt Widgets        - 桌面 UI 组件（QMainWindow, QListWidget 等）
Qt Network        - 网络通信（QTcpSocket, QUdpSocket）
Qt Quick          - QML 引擎（QQmlEngine, QQmlComponent）
Qt SerialPort     - 串口通信（QSerialPort）
Qt Bluetooth      - 蓝牙通信（QBluetoothSocket, QLowEnergyController）
Qt Positioning    - 位置服务（GPS 轨迹记录）
```

#### 6.1.2 第三方库依赖

| 库名 | 用途 | 许可证 |
|------|------|--------|
| **lzokay** | LZO 数据压缩（固件传输） | MIT |
| **Heatshrink** | 嵌入式压缩（QML 传输） | ISC |
| **QCustomPlot** | 2D 科学绘图（遥测波形） | GPL/商业 |
| **QCodeEditor** | 代码编辑器（Lisp/QML 编辑） | MIT |

### 6.2 构建流程

```
qmake vesc_tool.pro CONFIG+=release_lin
    │
    ▼ 生成 Makefile
make -j8
    │
    ▼ 编译 C++ 源文件
    ├── MOC 处理（Qt Meta-Object Compiler）
    ├── RCC 处理（Qt Resource Compiler）
    │   └── 将 res/* 编译进二进制
    └── UIC 处理（Qt UI Compiler）
    │   └── 将 .ui 文件转换为 C++
    ▼
链接
    ├── Qt 库
    ├── lzokay
    ├── Heatshrink
    └── 平台库（Win32 API / udev / BLE framework）
    ▼
输出二进制
    ├── Linux:   build/lin/vesc_tool_6.06
    ├── Windows: build/win/vesc_tool_6.06.exe
    ├── macOS:   build/mac/vesc_tool_6.06.app
    ├── Android: build/android/vesc_tool.apk
    └── iOS:     build/ios/vesc_tool.ipa
```

### 6.3 构建配置宏

```cpp
// 许可证级别
CONFIG += build_free        // 免费版（功能受限）
CONFIG += build_bronze      // 铜牌版
CONFIG += build_silver      // 银牌版
CONFIG += build_gold        // 金牌版
CONFIG += build_platinum    // 铂金版
CONFIG += build_original    // 原版（全部功能）

// 排除固件（减小包体积）
CONFIG += exclude_fw

// 平台
CONFIG += release_lin       // Linux
CONFIG += release_win       // Windows
CONFIG += release_mac       // macOS
```

---

## 7. 许可证与版本体系

### 7.1 许可证层级

VESC Tool 采用分层许可证模式：

| 级别 | 功能范围 | 适用场景 |
|------|----------|----------|
| **Free** | 基本连接、实时数据查看、基本电机配置 | 个人爱好者 |
| **Bronze** | Free + FOC 参数设置、应用配置 | 进阶用户 |
| **Silver** | Bronze + 采样数据/示波器、固件更新 | 专业用户 |
| **Gold** | Silver + LispBM 脚本、QML 脚本 | 开发商 |
| **Platinum** | Gold + VESC Packages、批量部署 | 商业量产 |
| **Original** | 全部功能（开源编译） | 开发者 |

### 7.2 固件-工具版本对应

VESC Tool 的版本号与支持的固件版本有严格的对应关系：

| VESC Tool | 支持的最低固件 | 支持的最高固件 |
|-----------|---------------|---------------|
| 2.0 | 3.55 | 4.xx |
| 3.0 | 5.00 | 5.03 |
| 6.00 | 5.03 | 6.00 |
| 6.05 | 6.00 | 6.05 |
| 6.06 | 6.00 | 6.06 |
| 7.00 | 6.00 | 7.00 |

---

## 8. 双界面架构设计

### 8.1 架构对比

```
桌面版 (Qt Widgets)                          移动版 (Qt Quick/QML)
═══════════════════                          ═══════════════════

MainWindow                                  QmlUi
  ├─ QListWidget (侧边导航)                   ├─ ApplicationWindow (根窗口)
  ├─ QStackedWidget (页面容器)                 ├─ TabBar + SwipeView (导航)
  ├─ QToolBar (工具栏)                         ├─ Drawer (侧边菜单)
  ├─ QStatusBar (状态栏)                       ├─ CustomGauge (仪表组件)
  └─ BottomControlPanel (底部控制栏)           ├─ ConnectScreen (连接界面)
                                               └─ CanScreen (CAN 管理)
共享层:
  └─ VescInterface *mVescIf (同一个实例)
  └─ Commands *mCommands (同一个实例)
  └─ ConfigParams *mMcConfig (同一个实例)
  └─ ConfigParams *mAppConfig (同一个实例)
```

### 8.2 桌面版页面导航系统

```cpp
class MainWindow : public QMainWindow {
private:
    QListWidget *pageList;         // 侧边导航栏
    QStackedWidget *pageContainer; // 页面堆栈

    // 所有页面实例
    PageRtData *mPageRtData;
    PageSampledData *mPageSampledData;
    PageMotor *mPageMotor;
    PageFoc *mPageFoc;
    // ... 更多页面

    void setupNavigation() {
        // 创建导航项目
        QListWidgetItem *rtItem = new QListWidgetItem("Realtime Data");
        QListWidgetItem *motorItem = new QListWidgetItem("Motor Settings");
        // ...

        // 页面添加到堆栈
        pageContainer->addWidget(mPageRtData);       // Index 0
        pageContainer->addWidget(mPageMotor);         // Index 1
        // ...

        // 连接导航信号
        connect(pageList, &QListWidget::currentRowChanged,
                pageContainer, &QStackedWidget::setCurrentIndex);
    }
};
```

### 8.3 移动版导航系统

```qml
// main.qml
ApplicationWindow {
    // TabBar 水平导航
    footer: TabBar {
        id: tabBar
        TabButton { text: "Start" }
        TabButton { text: "RT Data" }
        TabButton { text: "BMS" }
        TabButton { text: "Profiles" }
        TabButton { text: "Terminal" }
    }

    // SwipeView 页面容器
    SwipeView {
        id: swipeView
        currentIndex: tabBar.currentIndex

        StartPage {}
        RtDataPage {}
        BmsPage {}
        ProfilesPage {}
        TerminalPage {}
    }

    // 右侧 Drawer
    Drawer {
        id: canDrawer
        edge: Qt.RightEdge
        CanScreen {}
    }
}
```

---

## 9. 通信层次架构

### 9.1 分层模型

VESC 通信协议分为五个层次：

```
┌─────────────────────────────────────────┐
│  Layer 5: 应用层 (Application Layer)     │
│  - 高级 API (getValues, setDuty...)      │
│  - 业务逻辑语义                           │
├─────────────────────────────────────────┤
│  Layer 4: 命令层 (Command Layer)         │
│  - COMM_PACKET_ID 枚举                  │
│  - VByteArray 序列化                     │
│  - 数据缩放（浮点→整数）                   │
├─────────────────────────────────────────┤
│  Layer 3: 帧层 (Frame Layer)             │
│  - 起始/结束标志 (0x02/0x03)             │
│  - 长度字段                               │
│  - CRC16 校验和                           │
├─────────────────────────────────────────┤
│  Layer 2: 分发层 (Dispatch Layer)        │
│  - CAN ID 路由                           │
│  - COMM_FORWARD_CAN 封装                 │
│  - 多设备寻址                             │
├─────────────────────────────────────────┤
│  Layer 1: 传输层 (Transport Layer)       │
│  - Serial: QSerialPort                   │
│  - BLE: BleUart                          │
│  - TCP: QTcpSocket                       │
│  - UDP: QUdpSocket                       │
│  - CAN: CAN 控制器 (固件端)               │
└─────────────────────────────────────────┘
```

### 9.2 请求-响应数据流

```
发送路径:
  getValues()                                  [应用层]
    → Commands::encodeGetValues()              [命令层]
      → vb.vbAppendInt8(COMM_GET_VALUES)       [序列化]
    → Packet::sendPacket(payload)              [帧层]
      → addFrameHeader(payload)                 [添加 0x02 + len]
      → uint16_t crc = crc16(payload)           [计算 CRC]
      → addFrameFooter(crc)                     [添加 CRC + 0x03]
    → VescInterface::sendCommand(framedData)   [分发层]
      → if(mSendCan) wrapCanForward(framedData) [CAN 封装]
    → transport.write(framedData)              [传输层]

接收路径:
  transport.readyRead()                        [传输层]
    → data = transport.readAll()               [读取原始字节]
    → Packet::processData(data)                [帧层]
      → 扫描起始字节 (0x02/0x03)
      → 读取长度字段
      → 提取载荷
      → 计算/比较 CRC
      → 验证结束字节 (0x03)
    → emit packetReceived(payload)            [帧层 → 命令层]
    → Commands::processPacket(payload)        [命令层]
      → int cmd = payload[0]
      → switch(cmd) decode...
      → emit valuesReceived(values)           [命令层 → 应用层]
    → UI update                                [应用层]
```

---

## 10. 数据流架构

### 10.1 数据分类

VESC Tool 处理五类数据流：

| 数据类别 | 流向 | 频率 | 数据量 | 处理方式 |
|----------|------|------|--------|----------|
| **请求-响应** | 双向 | 按需 | 小(< 1KB) | 同步队列 + 异步回调 |
| **轮询遥测** | 设备→PC | 10-50Hz | 中(~100B) | QTimer + 信号槽 |
| **高速采样** | 设备→PC | >1kHz | 大(>10KB) | 双缓冲 + 批量重绘 |
| **配置读写** | 双向 | 按需 | 中(< 5KB) | 签名验证 + 版本匹配 |
| **固件传输** | PC→设备 | 按需 | 大(>100KB) | 分块传输 + 校验确认 |

### 10.2 请求-响应配对机制

```cpp
// 请求-响应通过信号槽配对
class VescInterface {
    // 发送请求
    void requestMcValues() {
        mCommands->getValues();  // 非阻塞发送
        mValuesPending = true;
    }

    // 接收响应
    void onValuesReceived(MC_VALUES values) {
        mValuesPending = false;
        mLastValues = values;
        emit valuesUpdated(values);
    }
};
```

### 10.3 超时和重试机制

```cpp
void VescInterface::timerSlot() {
    const int MAX_RETRIES = 3;

    // 超时检测
    if (mTimeoutCnt > TIMEOUT_MAX) {
        if (mRetryCount < MAX_RETRIES) {
            mRetryCount++;
            resendLastCommand();
        } else {
            emit timeoutError();
            disconnect();
        }
    }
    mTimeoutCnt++;
}
```

---

## 11. 线程模型与异步设计

### 11.1 线程架构

VESC Tool 采用**单主线程 + Qt 事件驱动**的线程模型：

```
┌───────────────────────────────────────┐
│         主线程 (GUI Thread)            │
│                                       │
│  QApplication::exec()                 │
│    ├── Qt Event Loop (事件循环)        │
│    ├── UI 渲染 (QPainter/QML)         │
│    ├── 信号槽处理 (Signal/Slot)        │
│    ├── 定时器回调 (QTimer)            │
│    └── 网络I/O (QsocketNotifier)      │
│                                       │
│  注意：所有 I/O 都是非阻塞的           │
│  QSerialPort 使用异步 readyRead 信号   │
│  QTcpSocket 使用异步模式               │
│  BleUart 使用 QLowEnergyController 异步API │
└───────────────────────────────────────┘
```

### 11.2 异步通信模式

```cpp
// 非阻塞串口通信
void VescInterface::connectSerial(const QString &port, int baudrate) {
    mSerialPort = new QSerialPort(port, this);
    mSerialPort->setBaudRate(baudrate);

    // 异步 readyRead 信号（不阻塞主线程）
    connect(mSerialPort, &QSerialPort::readyRead, this, [this]() {
        QByteArray data = mSerialPort->readAll();
        dataReceived(data);
    });

    mSerialPort->open(QIODevice::ReadWrite);  // 非阻塞打开
}

// 非阻塞 BLE 连接
void VescInterface::connectBle(const QString &address) {
    mBle = new BleUart(this);
    connect(mBle, &BleUart::dataReceived, this, &VescInterface::dataReceived);
    connect(mBle, &BleUart::connected, this, &VescInterface::bleConnected);
    mBle->connectToDevice(address);
}
```

### 11.3 信号槽总览

VESC Tool 使用大量信号槽实现组件间松耦合通信：

```cpp
// VescInterface 信号
signals:
    void connected();                              // 任意传输连接成功
    void disconnected();                           // 断开
    void connectionFailed(QString reason);         // 连接失败
    void fwVersionReceived(int major, int minor); // 固件版本
    void statusMessage(QString msg, int timeout);  // 状态栏消息

// Commands 信号
signals:
    void valuesReceived(MC_VALUES values);         // 实时电机值
    void imuDataReceived(IMU_VALUES values);       // IMU 数据
    void mcconfReceived(QByteArray conf);          // 电机配置
    void appconfReceived(QByteArray conf);         // 应用配置
    void samplesReceived(QByteArray samples);      // 采样数据
    void printReceived(QString text);               // 终端输出
    void faultReceived(mc_fault_code fault);       // 故障码
    void rotorPosReceived(double pos);             // 转子位置
    void experimentSamplesReceived(QByteArray data);// 实验采样

// Packet 信号
signals:
    void packetReceived(QByteArray payload);       // 有效帧到达
    void crcError();                               // CRC 错误
```

---

## 12. 扩展性设计

### 12.1 插件化扩展点

VESC Tool 设计了以下扩展点：

#### 扩展点一：硬件自定义 UI (HwUi / AppUi)

固件可以在编译时嵌入自定义 QML 代码，连接后自动注入 VESC Tool：

```c
// 固件端 (conf_general.h)
#define QMLUI_SOURCE_HW    "qml_hw_w600.c"    // 硬件特定 UI
#define QMLUI_SOURCE_APP   "qml_app_w600.c"   // 应用特定 UI
#define QMLUI_HW_FULLSCREEN  0                // 是否全屏显示
#define QMLUI_APP_FULLSCREEN  1               // 是否全屏显示
```

#### 扩展点二：VESC Packages

第三方开发者可以创建 `.vescpkg` 包，包含 LispBM 脚本和 QML UI：

```
mypackage.vescpkg
├── manifest.json           # 包元数据
├── script.lbm              # LispBM 脚本
└── ui.qml                  # QML 用户界面
```

#### 扩展点三：传输层插件

可以通过实现新的传输类来添加新的连接方式（如 WebSocket）：

```cpp
class MyTransport : public QObject {
    Q_OBJECT
public:
    virtual void connectToDevice(const QString &address) = 0;
    virtual void disconnect() = 0;
    virtual void sendData(const QByteArray &data) = 0;
signals:
    void connected();
    void disconnected();
    void dataReceived(const QByteArray &data);
};
```

### 12.2 固件版本兼容性管理

```cpp
// 配置加载时根据固件版本选择正确的 XML
void ConfigParams::loadXml(const QString &fwVersion) {
    QString configPath = QString("res/config/%1/").arg(fwVersion);

    // 尝试精确版本匹配
    if (QFile::exists(configPath + "parameters_mcconf.xml")) {
        parseXml(configPath + "parameters_mcconf.xml");
    } else {
        // 回退到最近的高版本
        QString bestMatch = findBestVersionMatch(fwVersion);
        parseXml(bestMatch + "/parameters_mcconf.xml");
    }
}
```

---

## 13. 对 STM32G4 上位机开发的启示

### 13.1 可直接借鉴的设计模式

| VESC Tool 设计 | 适用性 | 实现建议 |
|----------------|--------|----------|
| **Hub-and-Spoke 架构** | ★★★★★ | 创建 `CentralHub` 类，统一管理通信、配置、命令 |
| **分层协议栈** | ★★★★★ | 分为 应用层→命令层→帧层→传输层 |
| **双界面架构** | ★★★★☆ | 优先桌面端，预留 QML/Web 接口 |
| **多定时器轮询** | ★★★★☆ | 为不同数据设计不同的轮询频率 |
| **版本化配置系统** | ★★★★★ | 使用 XML/JSON + 版本号管理参数 |
| **异步非阻塞通信** | ★★★★★ | 串口/网络使用异步模式，信号通知 |
| **定标整数编码** | ★★★★★ | 浮点数乘以缩放因子以整数传输 |
| **CRC16 校验** | ★★★★★ | 相同多项式 0x1021，查表实现 |
| **命令-响应配对** | ★★★★☆ | 使用回调或 Promise 处理响应 |
| **动态 UI 注入** | ★★★☆☆ | 高级功能，后期扩展 |

### 13.2 建议的技术选型

```
桌面端:
  - 框架: Qt (C++ / PyQt / PySide6)
  - 或: Electron (JS/TS) + SerialPort API
  - 或: WPF (.NET) + System.IO.Ports

跨平台:
  - Qt: 同时支持 Windows/Linux/macOS
  - 或: Rust + egui/tauri

通信:
  - 串口: QSerialPort / pyserial / serialport-rs
  - CAN: 通过 VESC 或 CANable 适配器
  - BLE: Qt Bluetooth / noble / Web Bluetooth API

数据可视化:
  - QCustomPlot (Qt)
  - 或: ECharts / Chart.js (Web)
  - 或: plotters (Rust)
```

### 13.3 架构设计建议

```
┌─────────────────────────────────────────────┐
│                 STM32G4 上位机               │
├─────────────────────────────────────────────┤
│  UI 层: Qt MainWindow + Pages               │
│  ┌──────────┐ ┌──────────┐ ┌─────────────┐  │
│  │ 实时数据  │ │ 电机配置  │ │ 终端/脚本   │  │
│  └──────────┘ └──────────┘ └─────────────┘  │
├─────────────────────────────────────────────┤
│  核心层: CentralHub                          │
│  ┌──────────┐ ┌──────────┐ ┌─────────────┐  │
│  │ Command  │ │ Config   │ │ Packet      │  │
│  │ 命令编解码│ │ 参数管理  │ │ 帧处理      │  │
│  └──────────┘ └──────────┘ └─────────────┘  │
├─────────────────────────────────────────────┤
│  传输层: Transport                           │
│  ┌──────────┐ ┌──────────┐ ┌─────────────┐  │
│  │ Serial   │ │ CAN      │ │ (未来) BLE   │  │
│  └──────────┘ └──────────┘ └─────────────┘  │
├─────────────────────────────────────────────┤
│  STM32G4 固件端                              │
│  ┌──────────┐ ┌──────────┐ ┌─────────────┐  │
│  │ Protocol │ │ FOC Engine│ │ CANopen     │  │
│  │ 协议处理  │ │ 电机控制  │ │ 总线管理    │  │
│  └──────────┘ └──────────┘ └─────────────┘  │
└─────────────────────────────────────────────┘
```

### 13.4 开发路线图建议

```
Phase 1: 基础通信 (第1-2周)
  - 串口连接/断开
  - 基本帧协议 (CRC16 帧封装)
  - 固件版本查询

Phase 2: 实时数据 (第3-4周)
  - 遥测数据轮询 (电压/电流/转速/温度)
  - 实时波形图显示
  - 仪表盘 UI

Phase 3: 参数配置 (第5-6周)
  - 配置读/写/保存
  - 参数编辑 UI (按类别组织)
  - 配置导入/导出

Phase 4: 电机标定 (第7-8周)
  - FOC 参数自动检测
  - 编码器/霍尔校准
  - 标定向导 UI

Phase 5: 高级功能 (第9-12周)
  - 高速采样示波器
  - CAN 总线多设备管理
  - 固件更新
  - 脚本支持
```

---

## 附录 A: 关键术语表

| 术语 | 说明 |
|------|------|
| **VESC** | Vedder Electronic Speed Controller |
| **FOC** | Field-Oriented Control，磁场定向控制 |
| **BLDC** | Brushless DC Motor，无刷直流电机 |
| **MCCONF** | Motor Controller Configuration，电机控制器配置 |
| **APPCONF** | Application Configuration，应用层配置 |
| **COMM_PACKET_ID** | 通信协议中的命令标识符枚举 |
| **CRC16-CCITT** | VESC 使用的 CRC 校验算法 (多项式 0x1021) |
| **BMS** | Battery Management System，电池管理系统 |
| **PPM** | Pulse Position Modulation，脉冲位置调制（遥控输入）|
| **SWD** | Serial Wire Debug，ARM 调试接口 |
| **BLE** | Bluetooth Low Energy，低功耗蓝牙 |
| **LispBM** | Lisp for Bare Metal，嵌入式 Lisp 脚本引擎 |
| **ERPM** | Electrical RPM，电气转速 |
| **HFI** | High Frequency Injection，高频注入（无感低速控制）|
| **BEMF** | Back Electromotive Force，反电动势 |
| **NUS** | Nordic UART Service，Nordic BLE 串口服务 |
| **IDCODE** | ARM CoreSight 调试接口的芯片识别码 |
| **UICR** | User Information Configuration Registers (Nordic NRF) |

## 附录 B: 参考文献

1. VESC Project 官方网站: https://vesc-project.com
2. VESC Tool 源代码: https://github.com/vedderb/vesc_tool
3. VESC 固件源代码: https://github.com/vedderb/bldc
4. VESC Packages: https://github.com/vedderb/vesc_pkg
5. nRF51 VESC BLE 固件: https://github.com/vedderb/nrf51_vesc
6. Benjamin Vedder 的博士论文: "Development of an Open Source Electric Vehicle Control System"
7. Qt 官方文档: https://doc.qt.io

---

> **下一文档**：[02_VESC_Binary_Communication_Protocol.md](02_VESC_Binary_Communication_Protocol.md) — VESC 二进制通信协议的完整规范，包括帧格式、CRC 算法、接收状态机和实现示例。

---

*文档版本: v1.0 | 最后更新: 2026-07-15 | 作者: BearKing*
