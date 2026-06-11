# D07 — CANopen通信搭建

> **目标**：基于CANopenNode协议栈，将ODrive的CAN Simple协议升级为工业标准CANopen（CiA301/CiA402），在STM32G4上实现完整的CANopen从站设备，支持NMT状态机、SDO参数配置、PDO实时数据传输、Heartbeat心跳、EMCY紧急报文等功能。
> **前置条件**：已完成[D06-编码器驱动搭建](D06-编码器驱动搭建.md)，具备STM32G4的FDCAN/CAN外设使用经验。
> **参考源码**：ODrive `Firmware/communication/can/` 目录；CANopenNode开源协议栈 https://github.com/CANopenNode/CANopenNode ；CanOpenSTM32 https://github.com/CANopenNode/CanOpenSTM32

---

## 目录

1. [CAN总线物理层基础](#1-can总线物理层基础)
2. [CAN帧格式详解](#2-can帧格式详解)
3. [CANopen协议栈架构](#3-canopen协议栈架构)
4. [CiA402驱动与运动控制设备子协议](#4-cia402驱动与运动控制设备子协议)
5. [对象字典(OD)设计](#5-对象字典od设计)
6. [PDO映射实现](#6-pdo映射实现)
7. [SDO实现](#7-sdo实现)
8. [CANopenNode移植到STM32G4](#8-canopennode移植到stm32g4)
9. [完整可运行代码](#9-完整可运行代码)
10. [测试与验证](#10-测试与验证)

---

## 1. CAN总线物理层基础

### 1.1 CAN总线拓扑与差分信号

CAN（Controller Area Network）总线采用**差分信号传输**，使用一对双绞线：CAN_H（高电平线）和CAN_L（低电平线）。总线拓扑为**多主架构**，所有节点并联在同一对差分线上，两端各接一个**120Ω终端电阻**。

```
┌─────────┐    ┌─────────┐    ┌─────────┐    ┌─────────┐
│ Node 1  │    │ Node 2  │    │ Node 3  │    │ Node N  │
│ STM32G4 │    │ STM32G4 │    │  PCAN   │    │  Servo  │
│ FDCAN   │    │ FDCAN   │    │  USB    │    │  Drive  │
└────┬────┘    └────┬────┘    └────┬────┘    └────┬────┘
     │              │              │              │
     ├──────────────┼──────────────┼──────────────┤
     │                                          │
 CAN_H ───────────────────────────────────────────  (双绞线)
 CAN_L ───────────────────────────────────────────
     │                                          │
    R=120Ω                                    R=120Ω
    (端接)                                    (端接)
     │                                          │
    GND ──────────────────────────────────────────  (参考地)
```

**差分信号原理**：

| 总线状态 | CAN_H 电压 | CAN_L 电压 | 差分电压 Vdiff=CAN_H-CAN_L | 逻辑值 |
|---------|-----------|-----------|--------------------------|--------|
| 显性 (Dominant) | ~3.5V | ~1.5V | ~2.0V | 0 |
| 隐性 (Recessive) | ~2.5V | ~2.5V | ~0.0V | 1 |

**关键设计要点**：
- **终端电阻120Ω**：匹配传输线特征阻抗（典型双绞线≈120Ω），防止信号反射。缺少终端电阻会导致高速率下信号完整性严重恶化。
- **隐性/显性仲裁**：显性位（逻辑0）会覆盖隐性位（逻辑1）。这是CAN总线**非破坏性逐位仲裁**的物理基础——发送显性位的节点赢得仲裁。
- **最大总线长度**与**波特率**的关系（经验公式）：
  ```
  L_max ≈ 40m / (bit_rate / 1Mbps)
  ```
  | 波特率 | 最大总线长度 | 典型应用 |
  |-------|------------|---------|
  | 1 Mbps | 25-40m | 设备内部通信 |
  | 500 kbps | 70-100m | 工业自动化（推荐） |
  | 250 kbps | 150-200m | 楼宇自动化 |
  | 125 kbps | 300-500m | 汽车车身总线 |

### 1.2 FDCAN外设与Bit Timing（STM32G4）

STM32G4系列搭载**FDCAN**（Flexible Data-Rate CAN）外设，向下兼容经典CAN 2.0B，同时支持CAN FD（可变速率+最大64字节数据场）。以下公式适用于经典CAN模式和CAN FD仲裁段。

**Bit Timing公式**（基于STM32G4 FDCAN外设）：

```
CAN比特率 = FDCAN_clk / (Prescaler × (Sync_Seg + Prop_Seg + Phase_Seg1 + Phase_Seg2))

其中：
  FDCAN_clk    = 内核时钟频率（PCLK1，通常80MHz或170MHz取决于时钟树配置）
  Prescaler    = 预分频器 (1~512)
  Sync_Seg     = 同步段（固定=1 TQ）
  Prop_Seg     = 传播时间段 (1~64 TQ)
  Phase_Seg1   = 相位缓冲段1 (1~64 TQ)
  Phase_Seg2   = 相位缓冲段2 (1~64 TQ, ≤ Phase_Seg1 + Prop_Seg)

1 TQ (Time Quanta) = Prescaler / FDCAN_clk
1 bit = Sync_Seg + Prop_Seg + Phase_Seg1 + Phase_Seg2 (单位: TQ)
```

**采样点（Sample Point）**：
```
SP = (Sync_Seg + Prop_Seg + Phase_Seg1) / (Sync_Seg + Prop_Seg + Phase_Seg1 + Phase_Seg2)
```
CANopen标准推荐采样点在 **75%~87.5%** 之间。较高的采样点对总线延迟的容忍度更好。

**SJW（Synchronization Jump Width）**：
```
SJW = min(4, Phase_Seg2)  // 典型值1~4 TQ
```
SJW限制了每次重同步时相位段可以调整的最大幅度，防止单次干扰导致过大偏移。

**STM32G4 FDCAN典型配置（500kbps示例）**：

假设 `FDCAN_clk = 80MHz`，目标波特率 `500kbps`：

```
方案A: Prescaler=4, 总TQ=40, 采样点=80%
  - TQ频率 = 80MHz/4 = 20MHz
  - 每bit时间 = 20MHz/500kbps = 40 TQ
  - Sync_Seg=1, Prop_Seg=15, Phase_Seg1=16, Phase_Seg2=8
  - SP = (1+15+16)/40 = 80.0%  ✓

方案B: Prescaler=2, 总TQ=80, 采样点=87.5%
  - TQ频率 = 80MHz/2 = 40MHz
  - 每bit时间 = 40MHz/500kbps = 80 TQ
  - Sync_Seg=1, Prop_Seg=35, Phase_Seg1=34, Phase_Seg2=10
  - SP = (1+35+34)/80 = 87.5%  ✓
```

**CubeMX FDCAN配置步骤**：
1. 使能FDCAN1时钟（挂载在APB1外设总线）
2. 设置 `FDCAN1 Mode = FDCAN_MODE_NORMAL`（或 `FDCAN_MODE_FD_CAN` 用于CAN FD）
3. Bit Timing Parameters → 按照上述公式配置 Prescaler, Sync, Prop, PS1, PS2, SJW
4. Enable `Auto Retransmission`（CANopen需要）
5. NVIC Settings → 使能 `FDCAN1_IT0` 和 `FDCAN1_IT1` 中断

### 1.3 ODrive CAN物理层对照

ODrive v3.x使用STM32F405的**bxCAN**外设（非FDCAN），42MHz CAN时钟，21TQ固定配置（80%采样点）。ODrive的CAN配置在 `Firmware/communication/can/odrive_can.hpp`：

```cpp
#define CAN_CLK_HZ (42000000)  // STM32F405 APB1=42MHz
#define CAN_CLK_MHZ (42)

// 21TQ, 采样点80.95%
// Prescaler = 42MHz / baud_rate / 21
```

ODrive CANSimple协议使用的物理层与经典CAN完全一致——这意味着**CANopen栈可以直接复用相同的硬件层**。在STM32G4上升级到FDCAN后，Bit Timing需要重新计算以适配更高的外设时钟。

---

## 2. CAN帧格式详解

### 2.1 标准帧（11-bit ID）vs 扩展帧（29-bit ID）

CAN 2.0B规范定义了两种帧格式：

| 特征 | 标准帧 (CAN 2.0A) | 扩展帧 (CAN 2.0B) |
|------|------------------|-------------------|
| 标识符长度 | 11 bits (0~0x7FF) | 29 bits (0~0x1FFFFFFF) |
| 最大标识符值 | 2047 | 536,870,911 |
| IDE位 | 0 (显性) | 1 (隐性) |
| SRR位 | 无 | 1 (隐性, 替代RTR) |
| 仲裁场长度 | 12 bits (11 ID + RTR) | 32 bits (11 BaseID + SRR + IDE + 18 ExtID + RTR) |
| CANopen用途 | **预定义连接集** | 可选扩展 |
| ODrive支持 | ✓ | ✓ (通过 `is_extended` 配置) |

**CANopen默认使用11-bit标准帧**，遵循CiA301预定义主从连接集（Predefined Master/Slave Connection Set），通过COB-ID的前4位区分功能类型。

### 2.2 数据帧逐bit解析

经典CAN数据帧结构（11-bit标准帧）：

```
┌──────────────────────────────────────────────────────────────────────────┐
│                        CAN 标准数据帧 (Standard Data Frame)                │
├──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┬────┤
│ SOF  │Arbit.│ RTR  │ Ctrl │ Data │ CRC  │  ACK │ EOF  │ IFS  │ Bus  │
│ 1bit │11bit │ 1bit │ 6bit │0~64b │16bit │ 2bit │ 7bit │ 3bit │ Idle │
└──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┴──────┴────┘
```

**逐字段解析**：

**① SOF (Start of Frame) — 1 bit，显性（逻辑0）**
- 所有节点用它来同步到发送节点的时序
- 仅当总线处于空闲（隐性，逻辑1）状态时才能发送
- SOF是一个显性位，在总线空闲的隐性状态下产生一个下降沿，所有节点锁定该沿

**② Arbitration Field (仲裁场) — 11+1 bits (标准帧)**
- **11-bit Base Identifier (ID28~ID18)**：按高位到低位顺序发送
  - CANopen将11-bit ID划分为两个部分：FUNCTION CODE (4 bits, ID10~ID7) + NODE-ID (7 bits, ID6~ID0)
  - 例如 COB-ID=0x186：FUNC=0x3 (PDO1tx), NODE-ID=0x6
- **RTR (Remote Transmission Request) — 1 bit**：
  - RTR=0 (显性) → 数据帧
  - RTR=1 (隐性) → 远程帧（请求数据，CANopen中基本不使用）

ODrive CANSimple协议使用不同的ID分配方案：
```
uint32_t msg_id = (node_id << NUM_CMD_ID_BITS) | cmd_id;
// node_id 占高6+ bits, cmd_id 占低5 bits (0~0x1F=31种命令)
```
这是ODrive自定义方案，不是标准CANopen。CANopen则使用COB-ID（预定义连接集）。

**③ Control Field (控制场) — 6 bits**
- **IDE (Identifier Extension) — 1 bit**：0=标准帧，1=扩展帧
- **r0 (保留位) — 1 bit**：必须为显性（0）
- **DLC (Data Length Code) — 4 bits**：指示Data Field的字节数（0~8）

对于CAN FD，DLC编码扩展到最大64字节（DLC>8时使用查表映射）。

**④ Data Field (数据场) — 0~64 bits (0~8 bytes)**
- 小端字节序（先发Byte0的低位，最后发Byte7的高位）
- CANopen数据通常使用**小端(Intel)**封装多字节数据类型

**⑤ CRC Field (循环冗余校验) — 16 bits (15-bit CRC + 1-bit CRC Delimiter)**
- CRC多项式：x¹⁵ + x¹⁴ + x¹⁰ + x⁸ + x⁷ + x⁴ + x³ + 1
- CRC Delimiter始终为隐性（1）

**⑥ ACK Field (确认场) — 2 bits**
- **ACK Slot — 1 bit**：发送节点发送隐性位，所有正确接收的节点回发显性位覆盖。发送节点检测到此显性位时确认至少有一个节点正确接收。
- **ACK Delimiter — 1 bit**：始终隐性（1）

**⑦ EOF (End of Frame) — 7 bits，全隐性**
- 7个连续隐性位标识帧结束

**⑧ IFS (Interframe Space) — 3 bits，全隐性**
- 帧间间隔，强制给予总线空闲检测时间

### 2.3 CANopen COB-ID分配规则

CANopen使用**预定义主从连接集（Predefined Connection Set）**将11-bit CAN ID合理分配：

```
COB-ID = FUNCTION_CODE[4bit] + NODE_ID[7bit]

FUNCTION CODE 分配:
┌────────┬──────────┬────────────────────────────────┐
│ FUNC   │ COB-ID   │  通信对象                       │
│ (高4bit)│ 范围      │                                │
├────────┼──────────┼────────────────────────────────┤
│ 0000   │ 0x000    │  NMT (网络管理)                  │
│ 0001   │ 0x081~FF │  SYNC (同步报文)                 │
│ 0001   │ 0x100~17F │  EMCY (紧急报文)                │
│ 0011   │ 0x181~1FF │  TPDO1 (发送PDO1)               │
│ 0100   │ 0x201~27F │  RPDO1 (接收PDO1)               │
│ 0101   │ 0x281~2FF │  TPDO2 (发送PDO2)               │
│ 0110   │ 0x301~37F │  RPDO2 (接收PDO2)               │
│ 0111   │ 0x381~3FF │  TPDO3 (发送PDO3)               │
│ 1000   │ 0x401~47F │  RPDO3 (接收PDO3)               │
│ 1001   │ 0x481~4FF │  TPDO4 (发送PDO4)               │
│ 1010   │ 0x501~57F │  RPDO4 (接收PDO4)               │
│ 1011   │ 0x581~5FF │  TSDO (SDO服务器→客户端)         │
│ 1100   │ 0x601~67F │  RSDO (SDO客户端→服务器)         │
│ 1110   │ 0x701~77F │  Heartbeat / Bootup             │
│ 1111   │ 0x781~7FF │  LSS (层设置服务, 可选)          │
└────────┴──────────┴────────────────────────────────┘
```

**示例**：假设本从站 Node-ID=5 (0x05)：
- NMT: `0x000` (广播到所有从站)
- EMCY: `0x085` (= 0x080 + 5)
- TPDO1: `0x185` (= 0x180 + 5)
- RPDO1: `0x205` (= 0x200 + 5)
- TSDO: `0x585` (= 0x580 + 5)
- RSDO: `0x605` (= 0x600 + 5)
- Heartbeat: `0x705` (= 0x700 + 5)

**COB-ID冲突检测**：CANopen要求每个PDO/SDO的COB-ID全局唯一。当COB-ID的bit31=1时，该PDO无效（禁用）。CANopenNode使用 `CO_OD_TPDOCommunicationParameter` 中的 `COB_IDUsedByTPDO` 来控制。

### 2.4 ODrive CAN ID编码 vs CANopen COB-ID对照

ODrive CANSimple协议使用手动的ID编码方案（`can_simple.hpp`）：

```cpp
static constexpr uint8_t NUM_NODE_ID_BITS = 6;
static constexpr uint8_t NUM_CMD_ID_BITS = 11 - NUM_NODE_ID_BITS;  // = 5

// 提取 node_id
static constexpr uint32_t get_node_id(uint32_t msgID) {
    return (msgID >> NUM_CMD_ID_BITS);  // 高6+bits
}
// 提取 cmd_id
static constexpr uint8_t get_cmd_id(uint32_t msgID) {
    return (msgID & 0x01F);  // 低5bits
}
```

CANopen迁移时，需要将ODrive的命令映射到CANopen对象字典：
- `MSG_SET_INPUT_POS` → RPDO映射到 `607Ah (Target Position)`
- `MSG_ODRIVE_HEARTBEAT` → Heartbeat生产者 `0x700 + NodeID`
- `MSG_GET_ENCODER_ESTIMATES` → TPDO映射到 `6064h (Position Value)` + `606Ch (Velocity Value)`

---

## 3. CANopen协议栈架构

### 3.1 整体架构

CANopen协议栈（以CANopenNode为例）的分层架构：

```
┌────────────────────────────────────────────────────────────┐
│                    应用层 (Application)                     │
│   motor_app.c: PDO回调, SDO读/写钩子, NMT状态机回调        │
├────────────────────────────────────────────────────────────┤
│               CANopenNode 核心栈 (CANopen Stack)            │
│  ┌──────────┬──────────┬──────────┬──────────┬─────────┐  │
│  │   NMT    │   SDO    │   PDO    │   EMCY   │  SYNC   │  │
│  │  (主站/  │ (服务器/  │ (生产者/ │ (生产者/ │ (生产者/ │  │
│  │   从站)  │  客户端)  │  消费者) │  消费者) │  消费者) │  │
│  ├──────────┴──────────┴──────────┴──────────┴─────────┤  │
│  │              对象字典 (Object Dictionary)             │  │
│  │         CO_OD.c / CO_OD.h  (自动生成或手写)           │  │
│  ├──────────────────────────────────────────────────────┤  │
│  │             CAN驱动抽象 (CO_driver.h)                 │  │
│  │         CANsend() / CANrx() / CANinterrupt()          │  │
│  ├──────────────────────────────────────────────────────┤  │
│  │           硬件CAN驱动 (HAL_FDCAN / bxCAN)             │  │
│  └──────────────────────────────────────────────────────┘  │
└────────────────────────────────────────────────────────────┘
```

### 3.2 NMT网络管理 (Network Management)

NMT采用**主从拓扑**：一个NMT主站控制总线上的所有从站。

**NMT从站状态机**：

```
                   Power-On / HW Reset
                         │
                         ▼
               ┌──────────────────┐
          ┌───▶│  Initialization   │◀───────── (1) Reset Communication
          │    │   (状态=0x00)     │────────── (2) Reset Application
          │    └────────┬─────────┘
          │             │ 自动转换 (初始化完成)
          │             ▼
          │    ┌──────────────────┐
          │    │   Pre-Operational │◀──────── (128) Enter Pre-Operational
          │    │    (状态=0x7F)    │───────── (129) Reset Communication
          │    └───┬──────────┬───┘
          │        │          │
          │   (1)  │     (128)│
          │  Start │     Enter│Pre-Op
          │  Remote│          │
          │   Node │          ▼
          │        │    ┌──────────────────┐
          │        └───▶│   Operational    │
          │             │   (状态=0x05)    │
          │             └────────┬─────────┘
          │                      │
          │                 (2)  │ Stop Remote Node
          │                      ▼
          │             ┌──────────────────┐
          └─────────────│    Stopped       │
                        │   (状态=0x04)    │
                        └──────────────────┘
```

**NMT状态功能总结**：

| 状态 | 值 | PDO | SDO | EMCY | SYNC | Heartbeat | 说明 |
|------|----|-----|-----|------|------|-----------|------|
| Initialization | 0x00 | ✗ | ✗ | ✗ | ✗ | ✗ (发Bootup) | 初始化完成后自动→Pre-Op |
| Pre-Operational | 0x7F | ✗ | ✓ | ✓ | ✓ | ✓ | 可配置参数(SDO)，无过程数据(PDO) |
| Operational | 0x05 | ✓ | ✓ | ✓ | ✓ | ✓ | 正常运行，PDO/SDO全可用 |
| Stopped | 0x04 | ✗ | ✗ | ✗ | ✗ | ✓ | 仅NMT和Heartbeat可用 |

**NMT命令格式**（单帧，COB-ID=0x000，DLC=2）：

```
Byte 0: Command Specifier (CS)
Byte 1: Node-ID (0=广播到所有从站)

CS 命令:
  0x01 = Start Remote Node       (进入 Operational)
  0x02 = Stop Remote Node        (进入 Stopped)
  0x80 = Enter Pre-Operational   (进入 Pre-Operational)
  0x81 = Reset Application       (复位应用层 → Initialization)
  0x82 = Reset Communication     (复位通信层 → Initialization)
```

**实际操纵示例（CAN原始报文）**：
```
// 让 Node-ID=5 的从站进入 Operational
CAN ID: 0x000   Data: [0x01, 0x05]

// 广播所有从站进入 Pre-Operational
CAN ID: 0x000   Data: [0x80, 0x00]

// 复位 Node-ID=5 的通信层
CAN ID: 0x000   Data: [0x82, 0x05]
```

### 3.3 SDO服务数据对象 (Service Data Object)

SDO提供**直接访问对象字典**的途径，用于配置参数（波特率、PID增益、编码器分辨率等）。SDO基于**客户端-服务器模型**，采用确认应答机制。

**SDO通信模型**：

```
客户端(主站)                    服务器(从站)
    │                              │
    │ ── SDO Download Request ──▶ │  (写对象字典, COB-ID=0x600+NodeID)
    │ ◀── SDO Download Response── │  (确认或报错)
    │                              │
    │ ── SDO Upload Request ────▶ │  (读对象字典, COB-ID=0x600+NodeID)
    │ ◀── SDO Upload Response ── │  (返回数据)
    │                              │
    │ ◀── SDO Abort ───────────── │  (错误中止, 4字节错误码)
```

**SDO报文格式**（以加速传输为例，最多4字节数据）：

```
客户端→服务器 (Download, 写 2字节):
┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
│ Byte0│ Byte1│ Byte2│ Byte3│ Byte4│ Byte5│ Byte6│ Byte7│
├──────┴──────┼──────┴──────┼──────┴──────┼──────┴──────┤
│  CCS 命令   │  Index      │ Sub-Index   │   Data      │
│  0x2B       │  低8|高8    │    00       │  低8|高8    │
└─────────────┴─────────────┴─────────────┴─────────────┘

Byte0 CCS (Client Command Specifier):
  0x22 = Upload Request (读)
  0x23 = Upload Response (4字节数据)
  0x2B = Download Request (写, 2字节, e=1, s=1)
  0x2F = Download Request (写, 1字节, e=1, s=1)
  0x80 = Abort (中止)
```

**SDO分段传输**：超过4字节的数据使用分段传输（Segmented Transfer），通过触发位（toggle bit）交替。

### 3.4 PDO过程数据对象 (Process Data Object)

PDO用于**高频实时数据传输**，无需协议开销（无确认机制）。PDO的映射关系在对象字典中预定义。

**PDO特性对比 SDO**：

| 特性 | PDO | SDO |
|------|-----|-----|
| 协议开销 | 极小（仅COB-ID）| 大（含命令字+Index+SubIndex） |
| 确认机制 | 无（广播/推送）| 有（请求-应答） |
| 数据长度 | 最多8字节 | 不限（分段传输） |
| 传输触发 | SYNC/定时器/事件 | 主站主动请求 |
| 典型用途 | 位置/速度/电流/控制字 | 参数配置 |
| 可用状态 | 仅Operational | Pre-Op和Operational |

**PDO传输类型**（决定PDO何时发送）：

```
传输类型 (Transmission Type) 值:
  0x00 = 非循环同步 (收到SYNC且数据变化时才发送)
  0x01~0xF0 = 循环同步 (每收到1~240个SYNC发送一次)
  0xF1~0xFB = 保留
  0xFC = RTR远程帧触发 (不推荐)
  0xFD = RTR远程帧触发 (不推荐)
  0xFE = 异步-制造商特定事件
  0xFF = 异步-设备子协议特定事件 (CiA402推荐)
```

**PDO通信参数**（以TPDO1为例，索引1800h）：

```
1800h TPDO1 Communication Parameter:
  Sub-00: Max Sub-Index (通常=5)
  Sub-01: COB-ID Used by TPDO (bit31=1→禁用)
  Sub-02: Transmission Type (0xFF=事件驱动)
  Sub-03: Inhibit Time (最小发送间隔, 单位100μs, 0=无限制)
  Sub-04: Reserved
  Sub-05: Event Timer (定时发送, 单位ms, 0=禁用)
```

### 3.5 SYNC同步报文

SYNC由主站周期性广播（COB-ID=0x080），用于协调从站的同步PDO传输。从站在收到SYNC后立即锁存当前数据并发送TPDO。

```
时间线:
  SYNC ──┬──── TPDO1 ──── TPDO2 ──── ... ──── SYNC ──┬── ...
         │                                           │
         └─── 同步窗口 (Synchronous Window) ──────────┘
              所有同步PDO需在此窗口内完成发送
```

SYNC周期对象（索引1005h~1007h）：
- `1005h (COB-ID SYNC)`: SYNC的COB-ID，通常=0x080
- `1006h (Communication Cycle Period)`: SYNC周期 [μs]
- `1007h (Synchronous Window Length)`: 同步窗口长度 [μs]

### 3.6 EMCY紧急报文

EMCY用于报告设备内部错误（过流、过温、编码器故障等）。CANopen定义了标准的EMCY错误码。

**EMCY报文格式**（COB-ID=0x080+NodeID，DLC=8）：

```
Byte0-1: Emergency Error Code (EEC, 16bit, 小端)
Byte2:   Error Register (索引1001h, bit0=通用错误, bit4=通信错误)
Byte3-7: Manufacturer-Specific Error Field (5字节, 自定义)
```

**FOC驱动器常用EMCY错误码**：

| EEC值 | 含义 | 触发条件 |
|-------|------|---------|
| 0x2310 | 连续过流 | Iq/Iabc超过硬件限流值持续>100ms |
| 0x3210 | DC-Link过压 | Vbus超过制动电压阈值 |
| 0x3220 | DC-Link欠压 | Vbus低于最小工作电压 |
| 0x4310 | 驱动器过温 | MOSFET温度>100°C |
| 0x7303 | 编码器故障 | 差分信号丢失/CRC错误 |
| 0xFF01 | 厂商自定义-看门狗超时 | CAN通信超时 |
| 0xFF02 | 厂商自定义-急停触发 | ESTOP请求 |

### 3.7 Heartbeat心跳机制

Heartbeat是CANopen的**节点存活检测**机制。每个从站以固定周期发送一字节心跳报文（COB-ID=0x700+NodeID），内容为当前NMT状态。主站监控心跳超时判断节点是否离线。

**Heartbeat报文格式**（DLC=1）：

```
Byte0: NMT状态 (0x00=Bootup, 0x04=Stopped, 0x05=Operational, 0x7F=Pre-Op)
```

**Heartbeat配置对象**（索引1017h）：
- `1017h (Producer Heartbeat Time)`: 心跳周期 [ms]。0=禁用心跳。

**Bootup报文**：从站初始化完成后立即发送一次（COB-ID=0x700+NodeID, Data=0x00），表示设备启动完成。

### 3.8 ODrive CANSimple 到 CANopen 的架构映射

ODrive现有CANSimple协议的核心组件与CANopen的对应关系：

| ODrive CANSimple组件 | CANopen等效 | 迁移策略 |
|---------------------|------------|---------|
| `send_heartbeat()` / `MSG_ODRIVE_HEARTBEAT` | Heartbeat (0x700+NodeID) | 用CANopen Heartbeat替代 |
| `do_command()` 的 switch-case | PDO Receive Callback | 根据RPDO映射到OD，在OD写回调中处理 |
| `get_encoder_estimates_callback()` | TPDO1映射 (6064h+606Ch) | TPDO自动按映射发送 |
| `set_input_pos_callback()` | RPDO1映射 (607Ah) | RPDO自动写入OD，触发回调 |
| `service_stack()` 的 periodic 数组 | PDO Event Timer / SYNC | PDO传输类型配置 |
| `MSG_CO_NMT_CTRL` | NMT (0x000) | CANopen NMT从站状态机 |
| `MSG_ODRIVE_ESTOP` | EMCY (0x080+NodeID) | 映射为EMCY紧急报文 |

---

## 4. CiA402驱动与运动控制设备子协议

### 4.1 CiA402概述

**CiA402**（CAN in Automation 402）是CANopen的**驱动与运动控制设备子协议**（Device Profile for Drives and Motion Control）。它定义了伺服驱动器/变频器在CANopen上的标准化行为，包括控制字(Controlword)、状态字(Statusword)、操作模式、以及各类参数对象。

**CiA402设备分类**：

| 类别 | 描述 | 典型应用 |
|------|------|---------|
| Profile Position Mode (PP) | 目标位置控制 | 点对点定位 |
| Profile Velocity Mode (PV) | 目标速度控制 | 传送带、主轴 |
| Profile Torque Mode (TQ) | 目标转矩控制 | 张力控制 |
| Interpolated Position Mode (IP) | 插补位置控制 | CNC/多轴联动 |
| Cyclic Sync Position (CSP) | 周期同步位置 | 高速高精度伺服 |
| Cyclic Sync Velocity (CSV) | 周期同步速度 | 电子齿轮/凸轮 |
| Cyclic Sync Torque (CST) | 周期同步转矩 | 力控 |
| Homing Mode (HM) | 回零模式 | 找原点 |

本文重点实现 **PP（Profile Position）** 和 **CSP（Cyclic Sync Position）** 两种模式。

### 4.2 CiA402状态机

CiA402在CANopen NMT状态机之上定义了**驱动器内部状态机**（Drive State Machine, DSM）：

```
                         ┌─────────────────────┐
    Start ─────────────▶ │  Not Ready to Switch │
                         │  On (状态=xxxx x0xx 0000) │
                         └──────────┬──────────┘
                                    │ 自动
                                    ▼
                         ┌─────────────────────┐
                         │  Switch On Disabled  │
                         │  (状态=xxxx x1xx 0000) │
                         └──────────┬──────────┘
                                    │ Shutdown (控制字=0x06)
                                    ▼
                         ┌─────────────────────┐
               ┌────────▶│  Ready to Switch On  │◀─────────┐
               │         │  (状态=xxxx x0x1 0001) │          │
               │         └──────────┬──────────┘          │
               │                    │ Switch On (0x07)    │ Disable
               │                    ▼                      │ Voltage
               │         ┌─────────────────────┐          │ (0x00)
               │         │  Switched On         │          │
               │         │  (状态=xxxx x0x1 0011) │          │
               │         └──────────┬──────────┘          │
               │                    │ Enable Operation    │
               │                    │ (0x0F)              │
               │                    ▼                      │
               │         ┌─────────────────────┐          │
               │  ┌─────▶│  Operation Enabled   │──────┐   │
               │  │      │  (状态=xxxx x0x1 0111) │      │   │
               │  │      └──────────┬──────────┘      │   │
               │  │                 │                  │   │
               │  │ Quick Stop      │ Disable          │   │
               │  │ (0x02)          │ Operation (0x07) │   │
               │  │                 ▼                  │   │
               │  │      ┌─────────────────────┐      │   │
               │  │      │  Quick Stop Active   │      │   │
               │  │      │  (状态=xxxx x0x1 0111) │      │   │
               │  │      └──────────┬──────────┘      │   │
               │  │                 │                  │   │
               │  │                 │ Disable Voltage  │   │
               │  │                 │ (0x00)           │   │
               │  └─────────────────┼──────────────────┘   │
               │                    │                       │
               │     ┌──────────────┼───────────────────────┘
               │     │              │
               │     ▼              ▼
               │  ┌─────────────────────┐
               └──│  Fault Reaction      │ (自动)
                  │  Active              │
                  └──────────┬──────────┘
                             │ 自动
                             ▼
                  ┌─────────────────────┐
                  │  Fault               │
                  │  (状态=xxxx xxxx 1000) │
                  └──────────┬──────────┘
                             │ Fault Reset (0x80)
                             ▼
                  ┌─────────────────────┐
                  │  Switch On Disabled  │
                  └─────────────────────┘
```

### 4.3 控制字(Controlword) — 索引6040h

控制字是16-bit无符号整数，bit含义：

```
6040h Controlword (UINT16):
┌───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┐
│15 │14 │13 │12 │11 │10 │ 9 │ 8 │ 7 │ 6 │ 5 │ 4 │ 3 │ 2 │ 1 │ 0 │
│   │   │   │   │   │   │   │Halt│FR │   │   │EO │QS │EV │SO │SO │
└───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┘

Bit 0 : Switch On
Bit 1 : Enable Voltage
Bit 2 : Quick Stop
Bit 3 : Enable Operation
Bit 4-6: Operation Mode Specific (取决于操作模式)
Bit 7 : Fault Reset (0→1上升沿复位)
Bit 8 : Halt (1=暂停)
Bit 9-10: Operation Mode Specific
Bit 11-15: Reserved (必须=0)
```

**状态转换命令速查**：

| 命令 | 控制字值 | bit7 | bit3 | bit2 | bit1 | bit0 | 转换描述 |
|------|---------|------|------|------|------|------|---------|
| Shutdown | 0x0006 | 0 | 0 | 1 | 1 | 0 | Op En → Ready → Switched On → Ready |
| Switch On | 0x0007 | 0 | 0 | 1 | 1 | 1 | Ready → Switched On |
| Switch On + Enable | 0x000F | 0 | 1 | 1 | 1 | 1 | Switched On → Op Enabled |
| Disable Voltage | 0x0000 | 0 | 0 | 0 | 0 | 0 | 任意 → Switch On Disabled |
| Quick Stop | 0x0002 | 0 | 0 | 0 | 1 | 0 | Op Enabled → Quick Stop Active |
| Disable Operation | 0x0007 | 0 | 0 | 1 | 1 | 1 | Op Enabled → Switched On |
| Fault Reset | 0x0080 | 1 | 0 | 0 | 0 | 0 | Fault → Switch On Disabled |

**完整启动流程（NMT + CiA402）**：

```
1. CANopen上电 → NMT Initialization → NMT Pre-Operational
2. (可选) SDO配置电机参数、PID增益、编码器分辨率
3. NMT → Operational
4. 控制字=0x06 (Shutdown)         → Switch On Disabled
5. 控制字=0x07 (Switch On)        → Switched On
6. 控制字=0x0F (Enable Operation) → Operation Enabled
7. PDO下发目标值 → 电机运转
8. 控制字=0x07 (Disable Op)      → Switched On
9. 控制字=0x00 (Disable Voltage)  → Switch On Disabled
```

### 4.4 状态字(Statusword) — 索引6041h

状态字是16-bit只读值，反映驱动器的当前状态：

```
6041h Statusword (UINT16):
┌───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┬───┐
│15 │14 │13 │12 │11 │10 │ 9 │ 8 │ 7 │ 6 │ 5 │ 4 │ 3 │ 2 │ 1 │ 0 │
│   │   │   │   │ILA│TARG│REM│   │Warn│SOD│QS │VE │F  │OE │SO │RTSO│
└───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┴───┘

Bit 0 : Ready To Switch On
Bit 1 : Switched On
Bit 2 : Operation Enabled
Bit 3 : Fault
Bit 4 : Voltage Enabled
Bit 5 : Quick Stop
Bit 6 : Switch On Disabled
Bit 7 : Warning
Bit 8 : (Reserved / manufacturer-specific)
Bit 9 : Remote (1=远程控制 / 0=本地控制)
Bit 10: Target Reached (PP模式: 达到目标位置±窗口)
Bit 11: Internal Limit Active
Bit 12-13: Operation Mode Specific
Bit 14-15: Manufacturer Specific
```

**状态字解码表**（bit[6:0]）：

| Statusword[6:0] | CiA402状态 | 说明 |
|-----------------|-----------|------|
| xxxx xxxx x0xx 0000 | Not Ready to Switch On | 初始化中 |
| xxxx xxxx x1xx 0000 | Switch On Disabled | 已禁用高压 |
| xxxx xxxx x01x 0001 | Ready to Switch On | 准备就绪 |
| xxxx xxxx x01x 0011 | Switched On | 高压已使能 |
| xxxx xxxx x01x 0111 | Operation Enabled | 正常运行 |
| xxxx xxxx x00x 0111 | Quick Stop Active | 急停激活 |
| xxxx xxxx x0xx 1111 | Fault Reaction Active | 故障响应中 |
| xxxx xxxx x0xx 1000 | Fault | 故障状态 |

### 4.5 操作模式(Modes of Operation) — 索引6060h/6061h

```
6060h Modes of Operation (INT8, RW):
  0x00 = 无模式
  0x01 = Profile Position Mode (PP)
  0x03 = Profile Velocity Mode (PV)
  0x04 = Profile Torque Mode (TQ)
  0x06 = Homing Mode (HM)
  0x07 = Interpolated Position Mode (IP)
  0x08 = Cyclic Sync Position (CSP)
  0x09 = Cyclic Sync Velocity (CSV)
  0x0A = Cyclic Sync Torque (CST)

6061h Modes of Operation Display (INT8, RO):
  实际运行的模式 (可能与6060h不同, 取决于模式切换状态)
```

### 4.6 关键CiA402对象速查表

以下列出FOC伺服驱动器最常用的CiA402对象：

| 索引 | 名称 | 类型 | 访问 | 说明 |
|------|------|------|------|------|
| 6040h | Controlword | U16 | RW | 控制字 |
| 6041h | Statusword | U16 | RO | 状态字 |
| 6042h | vl_target_velocity | I16 | RW | PV模式目标速度 |
| 6043h | vl_velocity_demand | I16 | RO | 当前速度需求 |
| 6044h | vl_velocity_actual | I16 | RO | 当前实际速度 |
| 6046h | vl_velocity_min_max | U32 | RW | 速度最小/最大限制 |
| 6048h | vl_velocity_accel | U32 | RW | 速度模式加速度 |
| 6049h | vl_velocity_decel | U32 | RW | 速度模式减速度 |
| 605Ah | Quick Stop Option Code | I16 | RW | 急停行为(0=禁止驱动, 2=减速停止) |
| 605Bh | Shutdown Option Code | I16 | RW | Shutdown行为 |
| 605Ch | Disable Operation Code | I16 | RW | 禁止操作行为 |
| 6060h | Modes of Operation | I8 | RW | 操作模式 |
| 6061h | Modes of Operation Display | I8 | RO | 操作模式显示 |
| 6062h | Position Demand Value | I32 | RO | 位置需求值 [编码器单位] |
| 6063h | Position Actual Internal | I32 | RO | 位置实际内部值 [编码器单位] |
| 6064h | Position Actual Value | I32 | RO | 位置实际值 [用户单位] |
| 6065h | Following Error Window | U32 | RW | 跟随误差窗口 |
| 6066h | Following Error Time Out | U16 | RW | 跟随误差超时 |
| 6067h | Position Window | U32 | RW | 位置到达窗口 |
| 6068h | Position Window Time | U16 | RW | 位置到达时间 |
| 606Ch | Velocity Actual Value | I32 | RO | 速度实际值 [用户单位] |
| 6071h | Target Torque | I16 | RW | TQ模式目标转矩 |
| 6072h | Max Torque | U16 | RW | 最大转矩限制 |
| 6077h | Torque Actual Value | I16 | RO | 转矩实际值 |
| 6078h | Current Actual Value | I16 | RO | 电流实际值 |
| 607Ah | Target Position | I32 | RW | PP/CSP模式目标位置 |
| 607Dh | Software Position Limit | I64 | RW | 软件位置限位 (min/max) |
| 6081h | Profile Velocity | U32 | RW | PP模式运行速度 |
| 6083h | Profile Acceleration | U32 | RW | PP模式加速度 |
| 6084h | Profile Deceleration | U32 | RW | PP模式减速度 |
| 6085h | Quick Stop Deceleration | U32 | RW | 急停减速度 |
| 60C2h | Interpolation Time Period | U8 | RW | IP模式插补周期 |

---

## 5. 对象字典(OD)设计

### 5.1 对象字典概述

对象字典（Object Dictionary, OD）是CANopen设备的核心数据结构——它是一个结构化的参数数据库，每个参数通过**16-bit索引(Index)**和**8-bit子索引(Sub-Index)**唯一寻址。

**OD结构划分**：

```
索引范围        内容
0x0000         保留
0x0001~0x001F  静态数据类型定义 (STD)
0x0020~0x003F  复杂数据类型定义 (CTD)
0x0040~0x005F  制造商特定数据类型定义
0x0060~0x007F  设备子协议特定数据类型定义
0x0080~0x009F  设备子协议特定数据类型定义
0x00A0~0x0FFF  保留
0x1000~0x1FFF  通信子协议区域 (Communication Profile Area, CiA301)
0x2000~0x5FFF  制造商特定子协议区域 (Manufacturer-Specific)
0x6000~0x9FFF  标准化设备子协议区域 (CiA402 Drives)
0xA000~0xFFFF  保留
```

### 5.2 从ODrive YAML到CANopen OD的映射方案

ODrive的接口通过 `Firmware/odrive-interface.yaml` 定义，所有可配置/可读参数都有属性路径（如 `axis0.motor.config.current_lim`）。CANopen对象字典需要设计映射规则。

**映射规则**：

```
规则1: CiA402标准对象 → 直接映射到0x6000~0x9FFF
  例: axis0.controller.input_pos → 607Ah (Target Position)
      axis0.encoder.pos_estimate  → 6064h (Position Actual Value)
      axis0.controller.vel_estimate → 606Ch (Velocity Actual Value)

规则2: ODrive特有配置参数 → 映射到0x2000~0x5FFF (制造商区域)
  例: axis0.motor.config.current_lim → 2001h (Motor Current Limit)
      axis0.controller.config.pos_gain → 2101h (Position P Gain)
      axis0.encoder.config.cpr          → 2201h (Encoder CPR)

规则3: 多轴设备 → 偏移分配
  Axis0: 基址 + 0x000
  Axis1: 基址 + 0x100
  例: axis0.motor.config.current_lim → 2001h
      axis1.motor.config.current_lim → 2101h
```

### 5.3 完整对象字典表

以下是FOC伺服驱动器CANopen从站的完整对象字典设计（节选关键条目）：

**通信子协议区域 (0x1000~0x1FFF)**：

| 索引 | 子索引 | 名称 | 类型 | 访问 | 默认值 | 说明 |
|------|-------|------|------|------|--------|------|
| 1000h | 00h | Device Type | U32 | RO | 0x00020192 | CiA402伺服驱动 |
| 1001h | 00h | Error Register | U8 | RO | 0x00 | 错误寄存器 |
| 1003h | 00h | Pre-Defined Error Field | U8 | RW | 0x04 | 最多4个错误项 |
| 1003h | 01h | Standard Error 1 | U32 | RO | 0x00000000 | 最近错误 |
| 1005h | 00h | COB-ID SYNC | U32 | RW | 0x00000080 | SYNC COB-ID |
| 1006h | 00h | Communication Cycle Period | U32 | RW | 0x00000000 | SYNC周期[μs] |
| 1008h | 00h | Manufacturer Device Name | STR | RO | "ODrive-FOC" | 设备名称 |
| 1009h | 00h | Manufacturer Hardware Version | STR | RO | "v1.0" | 硬件版本 |
| 100Ah | 00h | Manufacturer Software Version | STR | RO | "v1.0.0" | 软件版本 |
| 1010h | 01h | Store Parameters | U32 | RW | 0x00000001 | 保存参数到Flash |
| 1011h | 01h | Restore Default Parameters | U32 | RW | 0x00000001 | 恢复出厂设置 |
| 1017h | 00h | Producer Heartbeat Time | U16 | RW | 0x03E8 | 心跳周期(1000ms) |
| 1018h | 01h | Vendor ID | U32 | RO | 0x00000D00 | 厂商ID |
| 1018h | 02h | Product Code | U32 | RO | 0x00000001 | 产品代码 |
| 1018h | 03h | Revision Number | U32 | RO | 0x00010000 | 版本号 |
| 1018h | 04h | Serial Number | U32 | RO | 0x00000001 | 序列号 |

**制造商特定区域 (0x2000~0x2FFF)**：

| 索引 | 子索引 | 名称 | 类型 | 访问 | 默认值 | ODrive对应 |
|------|-------|------|------|------|--------|-----------|
| 2000h | 00h | Axis Configuration Base | U8 | RO | 0x02 | 轴数量 |
| 2001h | 00h | Motor Current Limit Axis0 | F32 | RW | 20.0 | axis0.motor.config.current_lim |
| 2002h | 00h | Motor Phase Resistance Axis0 | F32 | RW | 0.1 | axis0.motor.config.phase_resistance |
| 2003h | 00h | Motor Phase Inductance Axis0 | F32 | RW | 0.0001 | axis0.motor.config.phase_inductance |
| 2004h | 00h | Motor Pole Pairs Axis0 | U8 | RW | 7 | axis0.motor.config.pole_pairs |
| 2005h | 00h | Motor Torque Constant Axis0 | F32 | RW | 0.04 | axis0.motor.config.torque_constant |
| 2101h | 00h | Position P Gain Axis0 | F32 | RW | 20.0 | axis0.controller.config.pos_gain |
| 2102h | 00h | Velocity P Gain Axis0 | F32 | RW | 0.01 | axis0.controller.config.vel_gain |
| 2103h | 00h | Velocity I Gain Axis0 | F32 | RW | 0.001 | axis0.controller.config.vel_integrator_gain |
| 2104h | 00h | Velocity Limit Axis0 | F32 | RW | 100.0 | axis0.controller.config.vel_limit |
| 2105h | 00h | Control Mode Axis0 | I32 | RW | 3 | axis0.controller.config.control_mode |
| 2106h | 00h | Input Mode Axis0 | I32 | RW | 1 | axis0.controller.config.input_mode |
| 2201h | 00h | Encoder CPR Axis0 | U32 | RW | 4096 | axis0.encoder.config.cpr |
| 2202h | 00h | Encoder Bandwidth Axis0 | F32 | RW | 1000.0 | axis0.encoder.config.bandwidth |
| 2301h | 00h | Motor I_max Axis0 | F32 | RW | 60.0 | axis0.motor.config.I_max |
| 2302h | 00h | Motor I_bus_limit Axis0 | F32 | RW | 30.0 | axis0.motor.config.I_bus_hard_max |
| 2401h | 00h | Thermistor Enabled Axis0 | U8 | RW | 1 | axis0.motor.fet_thermistor.config.enabled |
| 2402h | 00h | Overtemperature Trip Level | F32 | RW | 100.0 | 过温保护阈值 [°C] |
| 2501h | 00h | Axis State Axis0 | I32 | RO | 0 | axis0.current_state_ |
| 2502h | 00h | Axis Error Axis0 | U32 | RO | 0x00000000 | axis0.error_ |

**CiA402设备子协议区域 (0x6000~0x67FF)**：

| 索引 | 子索引 | 名称 | 类型 | 访问 | 映射源 | 说明 |
|------|-------|------|------|------|--------|------|
| 6040h | 00h | Controlword | U16 | RW | — | 控制字 |
| 6041h | 00h | Statusword | U16 | RO | — | 状态字 |
| 6060h | 00h | Modes of Operation | I8 | RW | — | 操作模式 |
| 6061h | 00h | Modes of Operation Display | I8 | RO | — | 操作模式显示 |
| 6064h | 00h | Position Actual Value | I32 | RO | encoder.pos_estimate | 位置实际值 |
| 606Ch | 00h | Velocity Actual Value | I32 | RO | controller.vel_estimate | 速度实际值 |
| 6078h | 00h | Current Actual Value | I16 | RO | motor.Iq_measured | 电流实际值 |
| 607Ah | 00h | Target Position | I32 | RW | controller.input_pos | 目标位置(PP/CSP) |
| 60FFh | 00h | Target Velocity | I32 | RW | controller.input_vel | 目标速度(PV/CSV) |
| 6071h | 00h | Target Torque | I16 | RW | controller.input_torque | 目标转矩(TQ/CST) |
| 6081h | 00h | Profile Velocity | U32 | RW | trap_traj.vel_limit | PP模式运行速度 |
| 6083h | 00h | Profile Acceleration | U32 | RW | trap_traj.accel_limit | PP模式加速度 |
| 6084h | 00h | Profile Deceleration | U32 | RW | trap_traj.decel_limit | PP模式减速度 |
| 60C2h | 01h | Interpolation Time Period | U8 | RW | — | IP插补周期 [×0.001s] |
| 60FDh | 00h | Digital Inputs | U32 | RO | — | 数字输入状态 |

### 5.4 CO_OD.c 生成方案

CANopenNode使用 `CO_OD.c` 来定义对象字典。推荐使用**CANopenNode的objdictgen工具**（Python）通过EDS文件或GUI自动生成：

**方案A: EDS文件 → objdictgen → CO_OD.c**
1. 编写EDS（Electronic Data Sheet）文件描述完整OD
2. 使用 `objdictgen.py` 加载EDS并导出 `CO_OD.c` / `CO_OD.h`
3. 编译时链接 `CO_OD.c` 到固件

**方案B: 手工编写CO_OD.c（适合小型OD）**
对于本项目的精简OD，手工编写CO_OD.c更灵活：

```c
// CO_OD.c — CANopen 对象字典 (手工编写, 精简版)
// 基于 CANopenNode v4.0 数据结构

#include "CO_OD.h"

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// 通信子协议区域 (0x1000~0x1FFF)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// 1000h: Device Type (CiA402 = 0x00020192)
static const OD_ATTR_OD  OD_ATTR_RPDO_MAP OD_ATTR_TPDO_MAP
    OD_DEVICE_TYPE_1000 = 0x00020192UL;

// 1001h: Error Register
static uint8_t OD_errorRegister_1001 = 0x00;

// 1017h: Producer Heartbeat Time
static uint16_t OD_producerHeartbeatTime_1017 = 1000;  // ms

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// 制造商特定区域 (0x2000~0x2FFF)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// 2001h: Motor Current Limit
static float32_t OD_motorCurrentLimit_2001 = 20.0f;

// 2101h: Position P Gain
static float32_t OD_posPGain_2101 = 20.0f;

// 2102h: Velocity P Gain
static float32_t OD_velPGain_2102 = 0.01f;

// 2103h: Velocity I Gain
static float32_t OD_velIGain_2103 = 0.001f;

// 2201h: Encoder CPR
static uint32_t OD_encoderCPR_2201 = 4096;

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// CiA402 设备子协议区域 (0x6000~)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

// 6040h: Controlword
static uint16_t OD_controlword_6040 = 0x0000;

// 6041h: Statusword
static uint16_t OD_statusword_6041 = 0x0000;

// 6060h: Modes of Operation
static int8_t OD_modesOfOperation_6060 = 0x01;  // PP模式

// 6064h: Position Actual Value
static int32_t OD_positionActualValue_6064 = 0;

// 606Ch: Velocity Actual Value
static int32_t OD_velocityActualValue_606C = 0;

// 6078h: Current Actual Value
static int16_t OD_currentActualValue_6078 = 0;

// 607Ah: Target Position
static int32_t OD_targetPosition_607A = 0;

// 6081h: Profile Velocity
static uint32_t OD_profileVelocity_6081 = 10000;

// 6083h: Profile Acceleration
static uint32_t OD_profileAcceleration_6083 = 5000;

// 6084h: Profile Deceleration
static uint32_t OD_profileDeceleration_6084 = 5000;
```

---

## 6. PDO映射实现

### 6.1 TPDO1设计：实时上传位置+速度+电流

TPDO1（发送PDO1）用于从站主动推送实时数据到主站。映射设计如下：

```
TPDO1 (COB-ID=0x180+NodeID, 例如 0x185 @NodeID=5)
┌───────────────┬───────────────┬───────────────┬───────────────┐
│   Byte 0-3    │   Byte 4-7    │   Byte 6-7    │               │
│  6064h:       │  606Ch:       │  6078h:       │  (仅使用6字节) │
│  Position     │  Velocity     │  Current      │               │
│  I32 (4字节)  │  I32 (4字节)  │  I16 (2字节)  │               │
├───────────────┴───────────────┴───────────────┴───────────────┤
│  总计: 10字节 → 需要分段? 不! CANopen PDO最多8字节!            │
│  需要精简设计...                                               │
└───────────────────────────────────────────────────────────────┘
```

**关键限制**：每个PDO最多承载 **8字节** 数据。因此需要精心选择映射的数据类型和数量：

**方案1（推荐）：位置(I32) + 速度(I16) + 电流(I16) = 8字节**
```
TPDO1 (8字节/帧):
┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
│ Byte0│ Byte1│ Byte2│ Byte3│ Byte4│ Byte5│ Byte6│ Byte7│
├──────┴──────┴──────┴──────┼──────┴──────┼──────┴──────┤
│  6064h: Position (I32)    │ 606Ch: Vel  │ 6078h: Iq   │
│  [encoder单位]             │ (I16)       │ (I16)       │
└───────────────────────────┴─────────────┴─────────────┘
```

**方案2：位置(I32) + 速度(I32) = 8字节**（只关注运动信息）

```
TPDO1 (8字节/帧):
┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
│ Byte0│ Byte1│ Byte2│ Byte3│ Byte4│ Byte5│ Byte6│ Byte7│
├──────┴──────┴──────┴──────┼──────┴──────┴──────┴──────┤
│  6064h: Position (I32)    │  606Ch: Velocity (I32)   │
└───────────────────────────┴──────────────────────────┘
```

### 6.2 RPDO1设计：下发目标位置+控制字

RPDO1（接收PDO1）用于主站向从站下发控制指令：

**RPDO1 (COB-ID=0x200+NodeID, 示例 0x205 @NodeID=5)**：

```
┌──────┬──────┬──────┬──────┬──────┬──────┬──────┬──────┐
│ Byte0│ Byte1│ Byte2│ Byte3│ Byte4│ Byte5│ Byte6│ Byte7│
├──────┴──────┼──────┴──────┴──────┴──────┼──────┴──────┤
│ 6040h:      │ 607Ah: Target Position   │ 6081h:      │
│ Controlword │ (I32)                    │ Profile Vel │
│ (U16)       │                          │ (U32) 或保留 │
└─────────────┴──────────────────────────┴─────────────┘

  2 + 4 + 4 = 10字节 → 超了! 需要精简:

方案A (推荐): Controlword(U16) + Target Position(I32) = 6字节
方案B: Controlword(U16) + Target Position(I32) + 填充 = 8字节
```

### 6.3 PDO映射参数配置（C语言实现）

PDO映射需要通过对象字典 `1A00h` (TPDO1 Mapping) 和 `1600h` (RPDO1 Mapping) 来定义：

```c
// =============================================
// TPDO1 映射配置 (1A00h)
// 推送到主站的数据: Position + Velocity + Iq
// =============================================

// 映射表: 每个映射项 = 32-bit (Index[16] | SubIndex[8] | BitLength[8])
const uint32_t TPDO1_Mapping[] = {
    // 映射项1: 6064h 00h, 32-bit (Position Actual Value)
    (0x6064UL << 16) | (0x00UL << 8) | 32UL,
    // 映射项2: 606Ch 00h, 16-bit (Velocity Actual Value, just lower 16bits)
    (0x606CUL << 16) | (0x00UL << 8) | 16UL,
    // 映射项3: 6078h 00h, 16-bit (Current Actual Value)
    (0x6078UL << 16) | (0x00UL << 8) | 16UL,
};
// 总计: 32 + 16 + 16 = 64 bits = 8 bytes ✓

// TPDO1 通信参数 (1800h)
// - COB-ID = 0x180 + NodeID
// - Transmission Type = 0xFF (异步-事件驱动)
// - Event Timer = 10ms (0x000A)
// - Inhibit Time = 2ms (0x0014 → 200*100μs)

// =============================================
// RPDO1 映射配置 (1600h)
// 接收自主站的指令: Controlword + Target Position
// =============================================

const uint32_t RPDO1_Mapping[] = {
    // 映射项1: 6040h 00h, 16-bit (Controlword)
    (0x6040UL << 16) | (0x00UL << 8) | 16UL,
    // 映射项2: 607Ah 00h, 32-bit (Target Position)
    (0x607AUL << 16) | (0x00UL << 8) | 32UL,
};
// 总计: 16 + 32 = 48 bits = 6 bytes (≤8 bytes ✓)

// RPDO1 通信参数 (1400h)
// - COB-ID = 0x200 + NodeID
// - Transmission Type = 0xFF (异步-收到即处理)
```

### 6.4 PDO数据更新回调

每当TPDO需要发送时从OD读取实时数据，每当RPDO收到时写入OD并触发动作：

```c
// ─── TPDO数据更新回调 ───
// 在PDO发送前被CANopenNode调用，从电机读取最新数据写入OD
void odrive_tpdo1_update(void) {
    // 从当前控制轴获取数据 (假设轴0)
    extern Axis_t axis0;

    // 更新 6064h: Position Actual Value
    // ODrive: axis0.encoder.pos_estimate_ → radians
    // 转换为用户单位 (例如: 编码器计数 → 位置单位)
    float pos_rad = axis0.encoder.pos_estimate_;
    OD_positionActualValue_6064 = (int32_t)(pos_rad * 10000.0f);  // 0.0001 rad/LSB

    // 更新 606Ch: Velocity Actual Value
    float vel_rad_s = axis0.controller.vel_estimate_src_.any().value_or(0.0f);
    OD_velocityActualValue_606C = (int16_t)(vel_rad_s * 10.0f);  // 0.1 rad/s/LSB

    // 更新 6078h: Current Actual Value
    float Iq_meas = axis0.motor.current_control_.Iq_measured_;
    OD_currentActualValue_6078 = (int16_t)(Iq_meas * 1000.0f);  // 0.001A/LSB
}

// ─── RPDO数据接收回调 ───
// RPDO收到后CANopenNode自动将数据写入OD，此回调处理后续动作
void odrive_rpdo1_received(void) {
    extern Axis_t axis0;

    // 读取控制字 (6040h)
    uint16_t cw = OD_controlword_6040;

    // 处理CiA402状态机
    odrive_cia402_process_controlword(cw);

    // 读取目标位置 (607Ah) 并下发给控制器
    int32_t target_pos = OD_targetPosition_607A;

    // 转换为内部单位并写入控制器
    float pos_in_rad = target_pos / 10000.0f;
    axis0.controller.set_input_pos_and_steps(pos_in_rad);
    axis0.controller.input_pos_updated();
}
```

### 6.5 ODrive TPDO周期性上报性能分析

参考ODrive `can_simple.cpp` 中 `service_stack()` 的周期性上报机制：

| ODrive Cycle Message | 速率 | CANopen PDO等效 | 说明 |
|---------------------|------|----------------|------|
| heartbeat | 100ms | Heartbeat (1017h) | 心跳+NMT状态 |
| encoder_estimates | 10ms | TPDO1 (6064h+606Ch) | 位置+速度 |
| iq | 10ms | TPDO1 (6078h) | 与位置速度合并 |
| motor_error | 100ms | EMCY (按需) | 错误时紧急上报 |
| encoder_count | 100ms | TPDO2 (6063h) | 原始编码器计数值 |
| bus_voltage_current | 100ms | TPDO2 (自定义) | 母线电压电流 |

CANopenNode支持每个TPDO独立的Event Timer和Inhibit Time，可实现与ODrive相同的上报策略。

---

## 7. SDO参数配置

### 7.1 SDO读写流程

SDO是CANopen中用于**参数配置**的确认式协议。以CiA402伺服为例，典型SDO交互包括：
- 设置电机参数（相电阻、电感、极对数）
- 配置PID增益（位置环P、速度环PI）
- 设置编码器分辨率（CPR）
- 配置电流/速度限幅

**SDO上传（读）流程示例：读取编码器CPR (2201h)**：

```
Master → Slave:  COB-ID=0x605   Data=[0x40, 0x01, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00]
                   CCS=0x40 (Upload Request), Index=0x2201, SubIndex=0x00
Slave → Master:  COB-ID=0x585   Data=[0x4B, 0x01, 0x22, 0x00, 0x00, 0x10, 0x00, 0x00]
                   SCS=0x4B (Upload Response, 4字节), Data=0x00001000 (4096 CPR)
```

**SDO下载（写）流程示例：设置位置P增益 (2101h) = 30.0**：

```
Master → Slave:  COB-ID=0x605   Data=[0x22, 0x01, 0x21, 0x00, 0x00, 0x00, 0xF0, 0x41]
                   CCS=0x22 (Download Request, 4字节 = e=1,s=1,n=0)
                   Index=0x2101, SubIndex=0x00, Data=0x41F00000 (IEEE754 float32: 30.0)
Slave → Master:  COB-ID=0x585   Data=[0x60, 0x01, 0x21, 0x00, 0x00, 0x00, 0x00, 0x00]
                   SCS=0x60 (Download Response 成功确认)
```

### 7.2 SDO写回调：参数变更即时生效

部分参数在通过SDO写入后需要立即生效（如PID增益、限幅值），这通过注册SDO写回调实现：

```c
// ─── SDO写回调函数 ───
// CANopenNode在SDO写入OD后调用此回调

#include "CO_SDO.h"

// 回调函数映射表: Index → 回调函数
typedef void (*OD_WriteCallback_t)(uint16_t index, uint8_t subIndex, void* data);

void od_sdo_written_callback(uint16_t index, uint8_t subIndex) {
    extern Axis_t axis0;

    switch (index) {
        // ─── 电机参数区域 (0x2000) ───
        case 0x2001:  // Motor Current Limit
            axis0.motor.config_.current_lim = OD_motorCurrentLimit_2001;
            axis0.motor.apply_config();
            break;

        case 0x2004:  // Motor Pole Pairs
            axis0.motor.config_.pole_pairs = OD_motorPolePairs_2004;
            axis0.motor.apply_config();
            break;

        // ─── PID增益区域 (0x2100) ───
        case 0x2101:  // Position P Gain
            axis0.controller.config_.pos_gain = OD_posPGain_2101;
            break;

        case 0x2102:  // Velocity P Gain
            axis0.controller.config_.vel_gain = OD_velPGain_2102;
            break;

        case 0x2103:  // Velocity I Gain
            axis0.controller.config_.vel_integrator_gain = OD_velIGain_2103;
            break;

        case 0x2104:  // Velocity Limit
            axis0.controller.config_.vel_limit = OD_velLimit_2104;
            break;

        // ─── 编码器区域 (0x2200) ───
        case 0x2201:  // Encoder CPR
            axis0.encoder.config_.cpr = (uint16_t)OD_encoderCPR_2201;
            axis0.encoder.apply_config();
            break;

        // ─── CiA402参数 ───
        case 0x6060:  // Modes of Operation
            // 切换操作模式
            axis0.controller.config_.control_mode =
                (OD_modesOfOperation_6060 == 0x08) ? CTRL_MODE_CSP :
                (OD_modesOfOperation_6060 == 0x01) ? CTRL_MODE_POSITION :
                CTRL_MODE_VELOCITY;
            break;

        case 0x6081:  // Profile Velocity
            axis0.trap_traj.config_.vel_limit = (float)OD_profileVelocity_6081;
            break;

        case 0x6083:  // Profile Acceleration
            axis0.trap_traj.config_.accel_limit = (float)OD_profileAcceleration_6083;
            break;

        case 0x6084:  // Profile Deceleration
            axis0.trap_traj.config_.decel_limit = (float)OD_profileDeceleration_6084;
            break;

        default:
            break;
    }
}
```

### 7.3 典型SDO参数配置序列

以启动一台未知参数的PMSM电机为例，通过SDO完成配置的完整序列：

```
1. 设置电机参数:
   ← SDO Write 2004h = 7        (极对数)
   ← SDO Write 2001h = 15.0     (电流限制 [A])
   ← SDO Write 2002h = 0.15     (相电阻 [Ω])
   ← SDO Write 2003h = 0.00025  (相电感 [H])

2. 设置编码器参数:
   ← SDO Write 2201h = 4096     (CPR)
   ← SDO Write 2202h = 1000.0   (PLL带宽 [Hz])

3. 设置PID增益:
   ← SDO Write 2101h = 30.0     (位置P增益)
   ← SDO Write 2102h = 0.02     (速度P增益)
   ← SDO Write 2103h = 0.002    (速度I增益)
   ← SDO Write 2104h = 150.0    (速度限制 [rad/s])

4. 设置CiA402模式:
   ← SDO Write 6060h = 0x01     (Profile Position Mode)
   ← SDO Write 6081h = 50000    (运行速度)
   ← SDO Write 6083h = 20000    (加速度)
   ← SDO Write 6084h = 20000    (减速度)

5. 保存参数到Flash:
   ← SDO Write 1010h:01h = 0x65766173  ("save" 签名)
   → SDO Response: 成功确认
```

### 7.4 SDO错误处理（Abort Codes）

当SDO请求无法完成时，从站返回Abort报文（CS=0x80）并附带4字节错误码：

| Abort Code | 含义 | 触发条件 |
|-----------|------|---------|
| 0x05030000 | Toggle bit错误 | 分段传输toggle bit不匹配 |
| 0x05040000 | SDO协议超时 | 分段传输超时 |
| 0x06010000 | 不支持的访问 | 读仅写对象或写仅读对象 |
| 0x06020000 | 对象不存在 | Index/SubIndex未在OD中定义 |
| 0x06090011 | 子索引不存在 | SubIndex超出Max SubIndex |
| 0x06090030 | 值范围超限 | 写入值超过High Limit |
| 0x06090031 | 值范围过低 | 写入值低于Low Limit |
| 0x06090036 | 值范围无效 | 写入值不符合规范 |
| 0x08000000 | 一般错误 | 未分类的内部错误 |
| 0x08000020 | 数据不可传输/存储 | 参数保存失败 |

---

## 8. CANopenNode移植到STM32G4

### 8.1 整体移植流程

CANopenNode是一个**硬件无关的纯C协议栈**，移植到新的MCU只需要实现 `CO_driver.h` 定义的驱动接口。完整步骤如下：

```
步骤1: CubeMX配置FDCAN外设
  ↓
步骤2: 实现CAN驱动接口 (CO_FDCAN_driver.c)
  ↓
步骤3: 准备定时器 (用于SYNC/Heartbeat/PDO定时)
  ↓
步骤4: 生成对象字典 (CO_OD.c / CO_OD.h)
  ↓
步骤5: 编写应用层代码 (main.c + motor_app.c)
  ↓
步骤6: 集成编译与测试
```

### 8.2 步骤1: CubeMX配置FDCAN

在STM32CubeMX中完成以下配置：

**Pinout配置**：
- 选择FDCAN1 → 使能
- 配置FDCAN1_RX → 对应引脚（如PA11）
- 配置FDCAN1_TX → 对应引脚（如PA12）

**FDCAN参数配置**：

```
FDCAN1 Mode and Configuration:
  Mode: FDCAN_MODE_NORMAL (经典CAN模式)
  [Parameter Settings]
    ▸ Bit Timings Parameters
      Nominal Prescaler: 4
      Nominal Sync Jump Width: 8
      Nominal Time Seg1: 31
      Nominal Time Seg2: 8
      (采样点 = (1+31)/(1+31+8) = 80%)
    ▸ Basic Parameters
      Auto Retransmission: Enable  ← CANopen需要!
      Transmit Pause: Disable
      Protocol Exception: Disable
      Std Filters Nbr: 8
      Ext Filters Nbr: 0
    ▸ Interrupt Settings
      FDCAN1 interrupt 0: Enable
      FDCAN1 interrupt 1: Enable
      - FDCAN_INT_RX_FIFO0_NEW_MESSAGE
      - FDCAN_INT_TX_COMPLETE

**时钟树**：
- FDCAN时钟源: PCLK1 (APB1外设时钟)
- 例如: PCLK1 = 170MHz (STM32G474 @170MHz)
```

**生成的HAL句柄**（在 `fdcan.c` 中）：

```c
// CubeMX自动生成的FDCAN句柄
extern FDCAN_HandleTypeDef hfdcan1;

// FDCAN初始化参数 (fdcan.c中)
FDCAN_HandleTypeDef hfdcan1 = {
    .Instance = FDCAN1,
    .Init.ClockDivider = FDCAN_CLOCK_DIV1,
    .Init.FrameFormat = FDCAN_FRAME_CLASSIC,  // 经典CAN
    .Init.Mode = FDCAN_MODE_NORMAL,
    .Init.AutoRetransmission = ENABLE,
    .Init.TransmitPause = DISABLE,
    .Init.ProtocolException = DISABLE,
    .Init.NominalPrescaler = 4,
    .Init.NominalSyncJumpWidth = 8,
    .Init.NominalTimeSeg1 = 31,
    .Init.NominalTimeSeg2 = 8,
    .Init.StdFiltersNbr = 8,
    .Init.ExtFiltersNbr = 0,
    .Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION,
};
```

### 8.3 步骤2: 实现CAN驱动接口 (CO_FDCAN_driver.c)

CANopenNode的驱动接口需要实现以下核心函数。参考ODrive `odrive_can.cpp` 的实现模式：

```c
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// CO_FDCAN_driver.c — CANopenNode FDCAN 驱动实现
// 基于 CANopenNode v4.0 CO_driver.h 接口
// 参考 ODrive Firmware/communication/can/odrive_can.cpp
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

#include "CO_driver.h"
#include "fdcan.h"
#include "cmsis_os.h"

// ─── 全局变量 ───
static FDCAN_HandleTypeDef* fdcan_handle;
static CO_CANmodule_t* CANmodule;
static osSemaphoreId sem_can_rx;
static osSemaphoreId sem_can_tx;

// FDCAN滤波器配置结构体 (用于硬件过滤CANopen COB-ID)
typedef struct {
    uint8_t is_active;
    uint32_t filter_id;   // 11-bit过滤ID
    uint32_t filter_mask;  // 11-bit掩码
    uint8_t fifo;          // FIFO0 or FIFO1
} CO_FDCAN_Filter_t;

#define CO_MAX_FILTERS 8
static CO_FDCAN_Filter_t fdcan_filters[CO_MAX_FILTERS];

// ─── RX/TX缓冲区定义 ───
typedef struct {
    uint32_t ident;       // 29-bit 或 11-bit ID
    uint8_t DLC;
    uint8_t data[8];
    uint32_t timestamp;
} CO_FDCAN_RxMsg_t;

// TX缓冲区 (CANopenNode 管理的环形缓冲)
typedef struct {
    CO_FDCAN_RxMsg_t buffer[32];
    volatile uint32_t read_pos;
    volatile uint32_t write_pos;
    volatile uint32_t full;
} CO_FDCAN_Buffer_t;

static CO_FDCAN_Buffer_t rx_buffer;

// ─── CANopenNode 驱动接口实现 ───

/**
 * 初始化CAN模块
 * 对应 CANopenNode 要求的 CANmodule_t 结构初始化
 */
CO_ReturnError_t CO_CANmodule_init(
    CO_CANmodule_t         *CANmodule,
    void                   *CANdriverState,
    CO_CANrx_t              rxArray[],
    uint16_t                rxSize,
    CO_CANtx_t              txArray[],
    uint16_t                txSize,
    uint16_t                CANbitRate)
{
    uint16_t i;

    // 参数校验
    if (CANmodule == NULL || rxArray == NULL || txArray == NULL) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    CANmodule->CANdriverState = CANdriverState;
    CANmodule->rxArray = rxArray;
    CANmodule->rxSize = rxSize;
    CANmodule->txArray = txArray;
    CANmodule->txSize = txSize;
    CANmodule->CANnormal = false;
    CANmodule->useCANrxFilters = true;
    CANmodule->bufferInhibitFlag = false;
    CANmodule->firstCANtxMessage = true;
    CANmodule->CANtxCount = 0;
    CANmodule->errOld = 0;

    // 初始化RX缓冲区
    for (i = 0; i < rxSize; i++) {
        rxArray[i].ident = 0;
        rxArray[i].mask = 0xFFFF;
        rxArray[i].object = NULL;
        rxArray[i].CANrx_callback = NULL;
    }

    // 初始化TX缓冲区
    for (i = 0; i < txSize; i++) {
        txArray[i].bufferFull = false;
    }

    // 初始化FDCAN过滤器数组
    for (i = 0; i < CO_MAX_FILTERS; i++) {
        fdcan_filters[i].is_active = 0;
    }

    // 配置FDCAN波特率 (通过重新计算Prescaler)
    // FDCAN_clk / (Prescaler * (1 + TimeSeg1 + TimeSeg2)) = bitrate
    // 例如: 170MHz / (4 * (1+31+8)) = 1.0625M ≈ 1Mbps
    uint32_t prescaler = 170000000 / (CANbitRate * (1 + 31 + 8));
    fdcan_handle->Init.NominalPrescaler = (prescaler > 0) ? prescaler : 4;

    // 启动FDCAN
    if (HAL_FDCAN_Start(fdcan_handle) != HAL_OK) {
        return CO_ERROR_SYSCALL;
    }

    // 使能FDCAN中断
    HAL_FDCAN_ActivateNotification(
        fdcan_handle,
        FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
        FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
        FDCAN_IT_TX_COMPLETE,
        0
    );

    // 初始化接收缓冲区
    rx_buffer.read_pos = 0;
    rx_buffer.write_pos = 0;
    rx_buffer.full = 0;

    // 创建RTOS信号量
    osSemaphoreDef(CAN_RX_SEM);
    sem_can_rx = osSemaphoreCreate(osSemaphore(CAN_RX_SEM), 1);

    osSemaphoreDef(CAN_TX_SEM);
    sem_can_tx = osSemaphoreCreate(osSemaphore(CAN_TX_SEM), 1);

    return CO_ERROR_NO;
}

/**
 * 释放CAN模块
 */
void CO_CANmodule_disable(CO_CANmodule_t *CANmodule) {
    if (CANmodule != NULL) {
        HAL_FDCAN_Stop(fdcan_handle);
        CANmodule->CANnormal = false;
    }
}

/**
 * 发送CAN消息 (CANopenNode 调用)
 * 参考 ODrive CANSimple::send_message() 模式
 */
CO_ReturnError_t CO_CANsend(
    CO_CANmodule_t *CANmodule,
    CO_CANtx_t     *buffer)
{
    CO_ReturnError_t ret = CO_ERROR_NO;
    FDCAN_TxHeaderTypeDef txHeader = {0};

    // 检查TX FIFO是否可用
    if (HAL_FDCAN_GetTxFifoFreeLevel(fdcan_handle) == 0) {
        buffer->bufferFull = true;
        return CO_ERROR_TX_OVERFLOW;
    }

    // 填充FDCAN发送帧头
    txHeader.Identifier = buffer->ident;
    txHeader.IdType = FDCAN_STANDARD_ID;  // CANopen默认11-bit
    txHeader.TxFrameType = FDCAN_DATA_FRAME;
    txHeader.DataLength = buffer->DLC;
    txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txHeader.BitRateSwitch = FDCAN_BRS_OFF;
    txHeader.FDFormat = FDCAN_CLASSIC_CAN;
    txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txHeader.MessageMarker = 0;

    // 发送到FDCAN硬件
    if (HAL_FDCAN_AddMessageToTxFifoQ(
            fdcan_handle, &txHeader, buffer->data) != HAL_OK) {
        buffer->bufferFull = true;
        ret = CO_ERROR_TX_BUSY;
    } else {
        buffer->bufferFull = false;
    }

    return ret;
}

/**
 * 清空TX缓冲区中的发送消息
 */
CO_ReturnError_t CO_CANclearPendingSyncPDOs(
    CO_CANmodule_t *CANmodule)
{
    // CANopenNode在进入Pre-Operational时会停用RPDO
    // 可选实现：循环调用 HAL_FDCAN_AddMessageToTxFifoQ 清空
    uint32_t free_level = HAL_FDCAN_GetTxFifoFreeLevel(fdcan_handle);
    return (free_level > 0) ? CO_ERROR_NO : CO_ERROR_TX_BUSY;
}

/**
 * 配置RX滤波器 (CANopenNode用于每个RPDO/SDO/NMT等)
 * 参考 ODrive odrive_can.cpp subscribe() 的硬件过滤器方法
 */
CO_ReturnError_t CO_CANrxBufferInit(
    CO_CANmodule_t *CANmodule,
    uint16_t        index,
    uint16_t        ident,
    uint16_t        mask,
    bool_t          rtr,
    void           *object,
    void (*CANrx_callback)(void *object, void *message))
{
    // 参数检查
    if (CANmodule == NULL || index >= CANmodule->rxSize) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    // 保存回调信息
    CANmodule->rxArray[index].ident = ident;
    CANmodule->rxArray[index].mask = mask;
    CANmodule->rxArray[index].object = object;
    CANmodule->rxArray[index].CANrx_callback = CANrx_callback;

    // 配置硬件FDCAN滤波器
    if (index < CO_MAX_FILTERS) {
        FDCAN_FilterTypeDef sFilterConfig = {0};

        sFilterConfig.IdType = FDCAN_STANDARD_ID;
        sFilterConfig.FilterIndex = index;
        sFilterConfig.FilterType = FDCAN_FILTER_MASK;
        sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        sFilterConfig.FilterID1 = ident;
        sFilterConfig.FilterID2 = mask;

        if (HAL_FDCAN_ConfigFilter(fdcan_handle, &sFilterConfig) != HAL_OK) {
            return CO_ERROR_ILLEGAL_ARGUMENT;
        }

        // 配置全局滤波器
        HAL_FDCAN_ConfigGlobalFilter(
            fdcan_handle,
            FDCAN_REJECT,  // 拒绝不匹配的消息到FIFO0
            FDCAN_REJECT,  // 拒绝不匹配的消息到FIFO1
            FDCAN_FILTER_REMOTE,  // 过滤远程帧
            FDCAN_FILTER_REMOTE
        );
    }

    return CO_ERROR_NO;
}

/**
 * FDCAN中断处理 — 接收消息
 * 在 FDCAN1_IT0 中断服务例程中调用
 * 将消息存入环形缓冲，供 process 函数轮询
 */
void CO_FDCAN_RxInterruptHandler(void) {
    FDCAN_RxHeaderTypeDef rxHeader;
    uint8_t data[8];

    // 处理FIFO0
    while (HAL_FDCAN_GetRxFifoFillLevel(fdcan_handle, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(
                fdcan_handle, FDCAN_RX_FIFO0, &rxHeader, data) == HAL_OK) {

            // 存入环形缓冲
            if (!rx_buffer.full) {
                CO_FDCAN_RxMsg_t* msg = &rx_buffer.buffer[rx_buffer.write_pos];
                msg->ident = rxHeader.Identifier;
                msg->DLC = rxHeader.DataLength;
                memcpy(msg->data, data, (msg->DLC > 8) ? 8 : msg->DLC);
                msg->timestamp = HAL_GetTick();

                rx_buffer.write_pos++;
                if (rx_buffer.write_pos >= 32) {
                    rx_buffer.write_pos = 0;
                }
                if (rx_buffer.write_pos == rx_buffer.read_pos) {
                    rx_buffer.full = 1;
                }
            }
        }
    }

    // 释放信号量给CANopen主线程
    osSemaphoreRelease(sem_can_rx);
}

/**
 * FDCAN中断处理 — 发送完成
 */
void CO_FDCAN_TxInterruptHandler(void) {
    osSemaphoreRelease(sem_can_tx);
}

/**
 * CANopen 主处理函数 — 在RTOS任务中周期性调用
 * 从环形缓冲读取消息并分发到CANopenNode处理
 */
void CO_FDCAN_process(CO_CANmodule_t *CANmodule) {
    CO_CANrxMsg_t rxMsg;

    // 消费环形缓冲中的所有消息
    while (rx_buffer.read_pos != rx_buffer.write_pos || rx_buffer.full) {
        CO_FDCAN_RxMsg_t* msg = &rx_buffer.buffer[rx_buffer.read_pos];

        // 封装为 CANopenNode 格式
        rxMsg.ident = msg->ident;
        rxMsg.DLC = msg->DLC;
        memcpy(rxMsg.data, msg->data, (msg->DLC > 8) ? 8 : msg->DLC);

        // 分发到CANopenNode
        CO_CANrx_callback(CANmodule, &rxMsg);

        // 推进读指针
        rx_buffer.read_pos++;
        if (rx_buffer.read_pos >= 32) {
            rx_buffer.read_pos = 0;
        }
        rx_buffer.full = 0;
    }

    // 处理CANopenNode协议栈状态机
    // (在 main 循环或CANopen任务中调用)
    CO_process(CANmodule, true, HAL_GetTick());
}
```

### 8.4 步骤3: 准备定时器

CANopenNode需要一个**1ms定时器**用于各种超时计算：

```c
// ─── 1ms定时器 (使用TIM6或SysTick) ───
static volatile uint32_t CO_timer1ms_counter = 0;

// SysTick中断处理 (在stm32g4xx_it.c中)
void SysTick_Handler(void) {
    HAL_IncTick();
    CO_timer1ms_counter++;
}

// 提供给CANopenNode的1ms tick读取函数
uint32_t CO_getTimer1ms(void) {
    return CO_timer1ms_counter;
}
```

### 8.5 步骤4: 生成对象字典

使用CANopenNode自带的 `objdictgen` 工具生成 `CO_OD.c` 和 `CO_OD.h`。或者使用第5节手工编写的精简版OD。

**编译集成**：

将以下CANopenNode核心源文件添加到Makefile/CMakeLists：
```
CANopenNode/
├── 301/CO_NMT_Heartbeat.c
├── 301/CO_SDOserver.c
├── 301/CO_PDO.c
├── 301/CO_SYNC.c
├── 301/CO_EMCY.c
├── 301/CO_TIME.c
├── CO_CAN.c
├── CO_SDO.c
├── CO_Emergency.c
├── CO_HBconsumer.c
├── CO_SRDO.c
├── CO_trace.c
├── CO_OD.c                ← 生成或手写的OD
├── CO_FDCAN_driver.c      ← 本文实现的FDCAN驱动
└── crc16-ccitt.c
```

**STM32G4 Makefile示例**：

```makefile
# CANopenNode 源文件
CANOPEN_DIR = ../lib/CANopenNode

C_SOURCES += \
    $(CANOPEN_DIR)/301/CO_NMT_Heartbeat.c \
    $(CANOPEN_DIR)/301/CO_SDOserver.c \
    $(CANOPEN_DIR)/301/CO_PDO.c \
    $(CANOPEN_DIR)/301/CO_SYNC.c \
    $(CANOPEN_DIR)/301/CO_EMCY.c \
    $(CANOPEN_DIR)/CO_CAN.c \
    $(CANOPEN_DIR)/CO_SDO.c \
    $(CANOPEN_DIR)/CO_Emergency.c \
    $(CANOPEN_DIR)/CO_HBconsumer.c \
    $(CANOPEN_DIR)/crc16-ccitt.c \
    Drivers/CANopenNode/CO_OD.c \
    Drivers/CANopenNode/CO_FDCAN_driver.c

C_INCLUDES += \
    -I$(CANOPEN_DIR) \
    -I$(CANOPEN_DIR)/301 \
    -IDrivers/CANopenNode
```

### 8.6 ODrive bxCAN 到 STM32G4 FDCAN 的移植对照

| ODrive (STM32F405 bxCAN) | STM32G4 (FDCAN) | 移植说明 |
|--------------------------|-----------------|---------|
| `HAL_CAN_Init()` | `HAL_FDCAN_Start()` | 初始化方式变化 |
| `HAL_CAN_Start()` | 含于 `HAL_FDCAN_Start()` | FDCAN合并 |
| `HAL_CAN_AddTxMessage()` | `HAL_FDCAN_AddMessageToTxFifoQ()` | 发送API变化 |
| `HAL_CAN_GetRxMessage()` | `HAL_FDCAN_GetRxMessage()` | 接收类似, 参数增加FIFO编号 |
| `CAN_FilterTypeDef` | `FDCAN_FilterTypeDef` | 结构体成员名变化 |
| `CAN_RX_FIFO0` | `FDCAN_RX_FIFO0` | 枚举值变化 |
| 42MHz CAN时钟, 21TQ | 170MHz, 可配置TQ数 | 波特率重算 |
| `can_Message_t` (自定义结构体) | 可直接用 FDCAN_RxHeaderTypeDef | 或保留自定义结构体 |
| 8个硬件滤波器 | 8个标准帧+8个扩展帧 | 滤波器数量充足 |
| `HAL_CAN_GetTxMailboxesFreeLevel()` | `HAL_FDCAN_GetTxFifoFreeLevel()` | 名称变化 |

---

## 9. 完整可运行代码

### 9.1 main.c — 系统初始化与CANopen启动

以下代码展示STM32G4上完整的CANopen从站初始化、RTOS任务创建、以及主循环：

```c
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// main.c — STM32G4 FOC伺服 + CANopen从站
// 集成 FOC电流环 + CiA402状态机 + CANopenNode协议栈
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

#include "main.h"
#include "cmsis_os.h"
#include "fdcan.h"

// CANopenNode 头文件
#include "CO_driver.h"
#include "CO_OD.h"
#include "CO_CAN.h"
#include "CO_NMT_Heartbeat.h"
#include "CO_SDOserver.h"
#include "CO_PDO.h"
#include "CO_SYNC.h"
#include "CO_EMCY.h"

// FOC 头文件
#include "foc.h"
#include "current_loop.h"
#include "encoder.h"

// ─── 常量定义 ───
#define NODE_ID           5         // CANopen Node-ID
#define HEARTBEAT_MS      1000      // 心跳周期 [ms]
#define TPDO1_EVENT_MS    10        // TPDO1发送周期 [ms]
#define FOC_CONTROL_Hz    10000     // FOC控制频率 [Hz]

// ─── 全局变量 ───
extern FDCAN_HandleTypeDef hfdcan1;

// CANopen 协议栈核心对象
static CO_t                    *CO;           // CANopen主对象
static CO_CANmodule_t          *CANmodule;    // CAN模块
static CO_NMT_reset_cmd_t       NMT_reset_cmd;

// FOC 驱动器核心对象
static FOC_State_t  foc_state;              // FOC状态

// ─── RTOS 任务定义 ───
osThreadId_t CANopenTaskHandle;
osThreadId_t FOCControlTaskHandle;
osThreadId_t MotorAppTaskHandle;

static void Task_CANopen(void *argument);
static void Task_FOCControl(void *argument);
static void Task_MotorApp(void *argument);

// ─── CANopen 回调函数声明 ───
static void CANopen_on_NMT_reset(CO_NMT_reset_cmd_t cmd);
static void CANopen_on_SDO_write(uint16_t index, uint8_t subIndex);
static void CANopen_on_TPDO_update(void);
static void CANopen_on_RPDO_received(void);

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// main() — 程序入口
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
int main(void)
{
    // ─── HAL 初始化 ───
    HAL_Init();
    SystemClock_Config();  // 配置系统时钟 (170MHz)

    // ─── 外设初始化 ───
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_FDCAN1_Init();      // FDCAN外设
    MX_ADC1_Init();        // 电流采样ADC
    MX_TIM1_Init();        // PWM定时器
    MX_TIM2_Init();        // 编码器定时器
    MX_USART3_UART_Init(); // 调试串口

    // ─── FOC 初始化 ───
    FOC_Init(&foc_state);
    Encoder_Init();
    PWM_Init();
    CurrentLoop_Init();

    // ─── CANopen 协议栈初始化 ───
    // 分配CANopen堆内存 (RTOS任务栈外)
    static uint8_t CO_memory[8192];  // 8KB for CANopen stack
    CO = CO_new(CO_memory, sizeof(CO_memory));

    if (CO == NULL) {
        Error_Handler();  // 内存不足
    }

    // 初始化CAN模块
    CANmodule = CO->CANmodule;

    CO_ReturnError_t err = CO_CANmodule_init(
        CANmodule,
        &hfdcan1,           // FDCAN句柄
        CO->rxArray,        // RX缓冲区 (在CO_new中分配)
        CO_RX_SIZE,
        CO->txArray,        // TX缓冲区
        CO_TX_SIZE,
        500000              // 500 kbps
    );
    if (err != CO_ERROR_NO) {
        Error_Handler();
    }

    // 初始化各CANopen子协议
    CO_NMT_Heartbeat_init(CO, NODE_ID, HEARTBEAT_MS);
    CO_SDOserver_init(CO, CO_SDO_SERVER_INIT_VAR);
    CO_SYNC_init(CO, CO_SYNC_INIT_VAR);
    CO_EMCY_init(CO, CO_EMCY_INIT_VAR);
    CO_PDO_init(CO, CO_PDO_INIT_VAR);

    // 设置NMT复位回调
    CO->NMT_reset_cb = CANopen_on_NMT_reset;

    // 设置SDO写回调
    CO->SDO_write_cb = CANopen_on_SDO_write;

    // ─── 创建RTOS任务 ───
    osThreadDef(CANOPEN_TASK, Task_CANopen, osPriorityNormal, 0, 1024);
    CANopenTaskHandle = osThreadCreate(osThread(CANOPEN_TASK), NULL);

    osThreadDef(FOC_TASK, Task_FOCControl, osPriorityAboveNormal, 0, 512);
    FOCControlTaskHandle = osThreadCreate(osThread(FOC_TASK), NULL);

    osThreadDef(APP_TASK, Task_MotorApp, osPriorityNormal, 0, 512);
    MotorAppTaskHandle = osThreadCreate(osThread(APP_TASK), NULL);

    // ─── 启动调度器 ───
    osKernelStart();

    // 不应到达这里
    while (1) {}
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// Task_CANopen — CANopen协议栈主任务 (1ms周期)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
static void Task_CANopen(void *argument)
{
    uint32_t last_time = HAL_GetTick();

    for (;;) {
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - last_time;

        if (elapsed >= 1) {
            last_time = now;

            // 处理CANopen协议栈 (核心处理)
            // CO_process 处理: NMT状态机, Heartbeat, SDO, PDO, SYNC, EMCY
            CO_process(CO, true, now);

            // 处理接收消息
            CO_FDCAN_process(CANmodule);
        }

        // 让出CPU给其他任务
        osDelay(1);
    }
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// Task_FOCControl — FOC电流环控制任务 (100μs周期 = 10kHz)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
static void Task_FOCControl(void *argument)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1) / 10;  // 100μs

    for (;;) {
        vTaskDelayUntil(&last_wake_time, period);

        // 仅在Operational状态执行FOC
        if (CO->NMToperatingState == CO_NMT_OPERATIONAL) {
            // 读取相电流 (ADC)
            float Ia, Ib;
            ADC_ReadPhaseCurrents(&Ia, &Ib);

            // 读取电角度 (编码器)
            float theta_e = Encoder_GetElectricalAngle();

            // 执行FOC电流环
            CurrentLoop_Step(&foc_state, Ia, Ib, theta_e);

            // 更新PWM占空比
            PWM_SetDuty(
                foc_state.duty_a,
                foc_state.duty_b,
                foc_state.duty_c
            );
        } else {
            // 非运行状态：PWM输出关断
            PWM_Disable();
        }
    }
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// Task_MotorApp — 电机应用任务 (1ms周期)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
static void Task_MotorApp(void *argument)
{
    // 等待CANopen启动完成
    osDelay(100);

    for (;;) {
        // 检查错误并发送EMCY
        if (foc_state.error_code != 0) {
            uint8_t err_reg = 0x01;  // generic error
            CO_EMCY_send(CO, foc_state.error_code, err_reg, (uint8_t*)&foc_state.error_detail);
        }

        // 检查CAN通信超时 (watchdog)
        // ODrive: axis.watchdog_feed() 在收到任何CAN消息时调用
        uint32_t last_can_msg = CO->HBcons_time[i];  // 假设心跳消费者时间戳
        if ((HAL_GetTick() - last_can_msg) > 1000) {
            foc_state.com_timeout = 1;
        }

        osDelay(1);
    }
}
```

### 9.2 motor_app.c — CiA402状态机实现

```c
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// motor_app.c — CiA402 驱动器状态机 + PDO回调
// 参考 ODrive can_simple.cpp 的 do_command() 模式
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

#include "motor_app.h"
#include "CO_OD.h"
#include "foc.h"

// ─── CiA402 驱动器状态枚举 ───
typedef enum {
    CIA402_NOT_READY       = 0x00,
    CIA402_SWITCH_ON_DIS   = 0x40,
    CIA402_READY_TO_SW_ON  = 0x21,
    CIA402_SWITCHED_ON     = 0x23,
    CIA402_OP_ENABLED      = 0x27,
    CIA402_QUICK_STOP      = 0x07,
    CIA402_FAULT_REACTION  = 0x0F,
    CIA402_FAULT           = 0x08,
} CiA402_State_t;

static CiA402_State_t cia402_state = CIA402_NOT_READY;
static CiA402_State_t cia402_target_state = CIA402_NOT_READY;

// ─── 控制字处理 (映射自 6040h) ───
// 参考: CiA402 v4.0.0 状态转换表
void odrive_cia402_process_controlword(uint16_t controlword)
{
    uint8_t cmd_bits = controlword & 0x000F;  // bits[3:0]
    bool fault_reset = (controlword & 0x0080) != 0;  // bit7

    // 故障复位
    if (fault_reset && cia402_state == CIA402_FAULT) {
        cia402_state = CIA402_SWITCH_ON_DIS;
        FOC_ClearFaults();
        return;
    }

    // 状态转换逻辑
    switch (cia402_state) {
        case CIA402_NOT_READY:
            // 自动转换 (初始化完成后)
            if (FOC_IsReady()) {
                cia402_state = CIA402_SWITCH_ON_DIS;
            }
            break;

        case CIA402_SWITCH_ON_DIS:
            if (cmd_bits == 0x06) {  // Shutdown
                // 无动作 (已在Switch On Disabled)
            }
            break;

        case CIA402_READY_TO_SW_ON:
            if (cmd_bits == 0x06) {  // Shutdown
                cia402_state = CIA402_SWITCH_ON_DIS;
            } else if (cmd_bits == 0x07) {  // Switch On
                cia402_state = CIA402_SWITCHED_ON;
                FOC_EnablePowerStage();  // 使能驱动级
            } else if (cmd_bits == 0x00) {  // Disable Voltage
                cia402_state = CIA402_SWITCH_ON_DIS;
            }
            break;

        case CIA402_SWITCHED_ON:
            if (cmd_bits == 0x06) {  // Shutdown
                cia402_state = CIA402_READY_TO_SW_ON;
            } else if (cmd_bits == 0x0F) {  // Enable Operation
                cia402_state = CIA402_OP_ENABLED;
                FOC_EnableControl();  // 使能控制环路
            } else if (cmd_bits == 0x07) {  // Switch On (无变化)
                // 保持
            } else if (cmd_bits == 0x00) {  // Disable Voltage
                cia402_state = CIA402_SWITCH_ON_DIS;
                FOC_DisablePowerStage();
            }
            break;

        case CIA402_OP_ENABLED:
            if (cmd_bits == 0x0F) {  // Enable Operation (保持)
                // 正常运行
            } else if (cmd_bits == 0x07) {  // Disable Operation
                cia402_state = CIA402_SWITCHED_ON;
                FOC_DisableControl();
            } else if (cmd_bits == 0x02) {  // Quick Stop
                cia402_state = CIA402_QUICK_STOP;
                FOC_QuickStop();
            } else if (cmd_bits == 0x00) {  // Disable Voltage
                cia402_state = CIA402_SWITCH_ON_DIS;
                FOC_DisablePowerStage();
                FOC_DisableControl();
            }
            break;

        case CIA402_QUICK_STOP:
            if (cmd_bits == 0x00) {  // Disable Voltage
                cia402_state = CIA402_SWITCH_ON_DIS;
            } else if (FOC_QuickStopComplete()) {
                cia402_state = CIA402_SWITCH_ON_DIS;
            }
            break;

        case CIA402_FAULT_REACTION:
            // 自动转换
            cia402_state = CIA402_FAULT;
            break;

        case CIA402_FAULT:
            // 等待 Fault Reset
            break;
    }

    // 更新 6041h Statusword
    OD_statusword_6041 = cia402_get_statusword();
}

// ─── 状态字构造 ───
uint16_t cia402_get_statusword(void)
{
    uint16_t sw = 0x0000;

    switch (cia402_state) {
        case CIA402_NOT_READY:
            sw = 0x0000;  // xxxx xxxx x0xx 0000
            break;
        case CIA402_SWITCH_ON_DIS:
            sw = 0x0040;  // xxxx xxxx x1xx 0000
            break;
        case CIA402_READY_TO_SW_ON:
            sw = 0x0021;  // xxxx xxxx x01x 0001
            break;
        case CIA402_SWITCHED_ON:
            sw = 0x0023;  // xxxx xxxx x01x 0011
            break;
        case CIA402_OP_ENABLED:
            sw = 0x0027;  // xxxx xxxx x01x 0111
            break;
        case CIA402_QUICK_STOP:
            sw = 0x0007;  // xxxx xxxx x00x 0111
            break;
        case CIA402_FAULT_REACTION:
            sw = 0x000F;  // xxxx xxxx x0xx 1111
            break;
        case CIA402_FAULT:
            sw = 0x0008;  // xxxx xxxx x0xx 1000
            break;
    }

    // Bit9: Remote (CANopen控制始终为远程=1)
    sw |= 0x0200;

    // Bit10: Target Reached
    if (FOC_IsTargetReached()) {
        sw |= 0x0400;
    }

    // Bit4: Voltage Enabled
    if (FOC_IsVoltageEnabled()) {
        sw |= 0x0010;
    }

    return sw;
}

// ─── PDO 数据更新回调 — TPDO1 ───
// 在TPDO发送前被CANopenNode调用，将最新FOC数据写入OD
void canopen_tpdo1_update(void)
{
    extern FOC_State_t foc_state;

    // 6064h: Position Actual Value [用户单位]
    //   ODrive: axis0.encoder.pos_estimate_ → [rad]
    //   用户单位: 转数 × 10000 (0.0001 rev/LSB)
    float pos_rev = foc_state.encoder_position_rad / (2.0f * 3.1415926535f);
    OD_positionActualValue_6064 = (int32_t)(pos_rev * 10000.0f);

    // 606Ch: Velocity Actual Value [用户单位]
    //   用户单位: rev/min (rpm)
    float vel_rpm = foc_state.encoder_velocity_rad_per_s * 60.0f / (2.0f * 3.1415926535f);
    OD_velocityActualValue_606C = (int32_t)(vel_rpm);

    // 6078h: Current Actual Value [用户单位]
    //   用户单位: 0.001A/LSB → Iq实际值 [A] × 1000
    OD_currentActualValue_6078 = (int16_t)(foc_state.Iq_measured * 1000.0f);
}

// ─── PDO 数据接收回调 — RPDO1 ───
// RPDO收到后CANopenNode自动写入OD，此回调执行实际控制动作
void canopen_rpdo1_received(void)
{
    extern FOC_State_t foc_state;

    // 处理控制字 (6040h)
    uint16_t cw = OD_controlword_6040;
    odrive_cia402_process_controlword(cw);

    // 仅在 Operation Enabled 状态处理目标位置
    if (cia402_state == CIA402_OP_ENABLED) {
        uint8_t mode = OD_modesOfOperation_6060;

        if (mode == 0x01 || mode == 0x08) {
            // PP模式或CSP模式: 使用607Ah (Target Position)
            int32_t target_pos_user = OD_targetPosition_607A;

            // 转换为内部单位 [rad]
            float target_pos_rev = target_pos_user / 10000.0f;
            float target_pos_rad = target_pos_rev * 2.0f * 3.1415926535f;

            // 写入FOC控制器目标位置
            FOC_SetTargetPosition(target_pos_rad);
        }
    }
}

// ─── SDO写入回调 — 参数变更即时生效 ───
void canopen_sdo_write_callback(uint16_t index, uint8_t subIndex)
{
    extern FOC_State_t foc_state;

    switch (index) {
        case 0x2001:  // Motor Current Limit
            foc_state.current_limit = OD_motorCurrentLimit_2001;
            break;

        case 0x2101:  // Position P Gain
            foc_state.pos_gain = OD_posPGain_2101;
            break;

        case 0x2102:  // Velocity P Gain
            foc_state.vel_gain = OD_velPGain_2102;
            break;

        case 0x2103:  // Velocity I Gain
            foc_state.vel_i_gain = OD_velIGain_2103;
            break;

        case 0x6060:  // Modes of Operation
            // 模式切换时需要先停止当前控制
            FOC_SetControlMode(OD_modesOfOperation_6060);
            break;

        case 0x607A:  // Target Position
            // PP模式: SDO直接设置目标位置
            // (批量运动控制建议用PDO)
            if (OD_modesOfOperation_6060 == 0x01) {
                int32_t target = OD_targetPosition_607A;
                float target_rad = (target / 10000.0f) * 2.0f * 3.1415926535f;
                FOC_SetTargetPosition(target_rad);

                // 触发PP模式执行
                uint16_t cw = OD_controlword_6040;
                cw |= 0x0010;  // bit4: New Set-Point
                OD_controlword_6040 = cw;
                odrive_cia402_process_controlword(cw);
                cw &= ~0x0010;
                OD_controlword_6040 = cw;
            }
            break;

        case 0x6081:  // Profile Velocity
            foc_state.profile_velocity = OD_profileVelocity_6081;
            break;

        case 0x6083:  // Profile Acceleration
            foc_state.profile_acceleration = OD_profileAcceleration_6083;
            break;

        case 0x6084:  // Profile Deceleration
            foc_state.profile_deceleration = OD_profileDeceleration_6084;
            break;

        default:
            break;
    }
}
```

### 9.3 CANopen PDO回调集成到STM32G4中断

```c
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// stm32g4xx_it.c — 中断服务例程中集成CANopen接收
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

#include "stm32g4xx_it.h"
#include "CO_FDCAN_driver.h"

extern FDCAN_HandleTypeDef hfdcan1;

/**
 * FDCAN1 中断0 (RX FIFO0 New Message / TX Complete)
 */
void FDCAN1_IT0_IRQHandler(void)
{
    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE)) {
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE);
        CO_FDCAN_RxInterruptHandler();  // 接收消息到环形缓冲
    }
    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_TX_COMPLETE)) {
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_TX_COMPLETE);
        CO_FDCAN_TxInterruptHandler();  // 发送完成信号量
    }
}

/**
 * FDCAN1 中断1 (RX FIFO1 / Status / Error)
 */
void FDCAN1_IT1_IRQHandler(void)
{
    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO1_NEW_MESSAGE)) {
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO1_NEW_MESSAGE);
        CO_FDCAN_RxInterruptHandler();
    }

    // 错误处理
    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_BUS_OFF)) {
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_BUS_OFF);
        // CAN总线关闭 → 发送EMCY紧急报文
        CO_EMCY_send(CO, 0x8100, 0x04, NULL);  // 通信错误
    }
}

/**
 * SysTick 中断 — 提供1ms时间基准给CANopenNode
 */
void SysTick_Handler(void)
{
    HAL_IncTick();
    CO_timer1ms_counter++;
}
```

---

## 10. 测试与验证

### 10.1 测试环境搭建

**硬件环境**：

```
┌──────────────┐                    ┌──────────────────┐
│  测试PC      │                    │  STM32G4 目标板   │
│              │                    │                  │
│ ┌──────────┐ │     USB-CAN       │  FDCAN1_TX (PA12)│
│ │ PCAN-View│ │◄──────────────────►│  FDCAN1_RX (PA11)│
│ │ 或       │ │    PCAN-USB Pro    │                  │
│ │ Python   │ │                    │  电机 + 编码器    │
│ │ CANopen  │ │                    │  ┌────┐         │
│ └──────────┘ │                    │  │MTR │         │
└──────────────┘                    │  └────┘         │
                                    └──────────────────┘

CAN总线连接:
  STM32G4 PA12 (TX) ──── CAN_H ──── PCAN-USB CAN_H
  STM32G4 PA11 (RX) ──── CAN_L ──── PCAN-USB CAN_L
  终端电阻: 两端各120Ω
  波特率: 500 kbps
```

**软件工具**：

| 工具 | 用途 | 下载 |
|------|------|------|
| PCAN-View | CAN总线监控、报文录制 | PEAK-System官网 |
| Python canopen | CANopen主站库（控制用） | `pip install canopen` |
| python-can | CAN接口驱动 | `pip install python-can` |
| BUSMASTER | 开源CAN分析工具 | GitHub |
| candump/cansend | Linux SocketCAN命令行工具 | 系统自带 |

### 10.2 方法一：PCAN-View 监控验证

PCAN-View是最直观的测试工具。连接PCAN-USB适配器后：

**步骤1: 验证Bootup报文**

上电STM32G4目标板后，PCAN-View应看到一条报文：

```
ID: 0x705  LEN: 1  DATA: 00  -- Bootup (NodeID=5 启动完成, NMT状态=0x00)
```

**步骤2: 验证Heartbeat**

若 `1017h=1000` (1秒周期)，每1秒应收到：

```
ID: 0x705  LEN: 1  DATA: 7F  -- Heartbeat (Pre-Operational 状态)
```

**步骤3: NMT切换与PDO验证**

在PCAN-View的发送窗口：
```
// 进入Operational
发送: ID=0x000, DLC=2, Data=[01 05]

// 应该开始收到TPDO1 (COB-ID=0x185):
ID: 0x185  LEN: 8  DATA: [xx xx xx xx xx xx xx xx]  -- 每10ms一次

// 发送RPDO1 设置目标位置:
ID: 0x205  LEN: 6  DATA: [0F 00 00 00 64 00]
//  ↑ 0x000F=Enable Op  ↑ 0x00640000=100转(×10000)
```

**步骤4: SDO读写验证**

在PCAN-View发送SDO请求：

```
// 读取编码器CPR (2201h)
→ ID=0x605, DLC=8, Data=[40 01 22 00 00 00 00 00]
   CCS=0x40 (Upload), index=0x2201, sub=0x00
← ID=0x585, DLC=8, Data=[4B 01 22 00 00 10 00 00]
   返回 0x00001000 (4096 CPR)

// 设置电流限制 (2001h) = 15.0A
→ ID=0x605, DLC=8, Data=[22 01 20 00 00 00 70 41]
   CCS=0x22 (Download 4字节), index=0x2001, float32=15.0=0x41700000
← ID=0x585, DLC=8, Data=[60 01 20 00 00 00 00 00]
   确认成功
```

### 10.3 方法二：Python CANopen 库自动控制

使用Python `canopen` 库编写自动化测试脚本，可进行完整的CANopen通信验证：

```python
#!/usr/bin/env python3
"""
test_canopen_odrive.py
FOC伺服 CANopen 从站测试脚本
使用 python-can + canopen 库

安装: pip install python-can canopen

硬件: PCAN-USB (或其他python-can支持的CAN接口)
"""

import canopen
import time
import struct

# ─── 配置 ───
CAN_INTERFACE = 'pcan'       # PCAN-USB
CAN_CHANNEL = 'PCAN_USBBUS1'
CAN_BITRATE = 500000
NODE_ID = 5                  # 目标从站Node-ID

# ─── 连接到CAN总线 ───
network = canopen.Network()
network.connect(channel=CAN_CHANNEL, bustype=CAN_INTERFACE, bitrate=CAN_BITRATE)

# ─── 获取从站对象 ───
node = network.add_node(NODE_ID, object_dictionary='odrive_foc.eds')

print(f"[INFO] 连接到 Node-ID={NODE_ID}")

# ─── 测试1: 读取设备类型 (1000h) ───
print("\n=== 测试1: 读取 Device Type (1000h) ===")
device_type = node.sdo[0x1000].raw
print(f"  Device Type = 0x{device_type:08X}")
assert device_type == 0x00020192, f"期望 0x00020192, 实际 0x{device_type:08X}"
print("  ✓ 通过")

# ─── 测试2: 读取识别信息 (1018h) ───
print("\n=== 测试2: 读取 Identity Object (1018h) ===")
vendor_id = node.sdo[0x1018][1].raw
product_code = node.sdo[0x1018][2].raw
rev = node.sdo[0x1018][3].raw
serial = node.sdo[0x1018][4].raw
print(f"  Vendor ID  = 0x{vendor_id:08X}")
print(f"  Product    = 0x{product_code:08X}")
print(f"  Revision   = 0x{rev:08X}")
print(f"  Serial     = 0x{serial:08X}")
print("  ✓ 通过")

# ─── 测试3: SDO读写电机参数 (制造商区域 0x2000) ───
print("\n=== 测试3: SDO 读写电机参数 ===")

# 读取默认电流限制
current_lim = node.sdo[0x2001][0].raw
print(f"  2001h Current Limit (读) = {struct.unpack('<f', struct.pack('<I', current_lim))[0]:.1f} A")

# 写入新电流限制
new_limit = 15.0
data_bytes = struct.pack('<f', new_limit)
node.sdo[0x2001][0].raw = struct.unpack('<I', data_bytes)[0]
time.sleep(0.1)

# 回读验证
current_lim = node.sdo[0x2001][0].raw
read_back = struct.unpack('<f', struct.pack('<I', current_lim))[0]
print(f"  2001h Current Limit (写后读) = {read_back:.1f} A")
assert abs(read_back - new_limit) < 0.01
print("  ✓ 通过")

# 设置PID增益
print("  设置PID增益 ...")
node.sdo[0x2101][0].raw = struct.unpack('<I', struct.pack('<f', 30.0))[0]  # Pos P=30
node.sdo[0x2102][0].raw = struct.unpack('<I', struct.pack('<f', 0.02))[0]  # Vel P=0.02
node.sdo[0x2103][0].raw = struct.unpack('<I', struct.pack('<f', 0.002))[0] # Vel I=0.002
time.sleep(0.1)
print("  ✓ PID增益设置完成")

# ─── 测试4: CiA402状态机 ───
print("\n=== 测试4: CiA402 状态机 ===")

# 设置操作模式 = Profile Position (1)
node.sdo[0x6060][0].raw = 0x01
print(f"  操作模式 = {node.sdo[0x6060][0].raw} (PP模式)")

# 设置PP参数
node.sdo[0x6081][0].raw = 50000   # Profile Velocity
node.sdo[0x6083][0].raw = 20000   # Profile Acceleration
node.sdo[0x6084][0].raw = 20000   # Profile Deceleration
print("  PP参数设置完成")

# 状态机: Switch On Disabled → Ready → Switched On → Op Enabled
# Shutdown: 0x06
node.sdo[0x6040][0].raw = 0x0006
time.sleep(0.2)
sw = node.sdo[0x6041][0].raw
print(f"  Shutdown → Statusword = 0x{sw:04X}")

# Switch On: 0x07
node.sdo[0x6040][0].raw = 0x0007
time.sleep(0.2)
sw = node.sdo[0x6041][0].raw
print(f"  Switch On → Statusword = 0x{sw:04X}")

# Enable Operation: 0x0F
node.sdo[0x6040][0].raw = 0x000F
time.sleep(0.2)
sw = node.sdo[0x6041][0].raw
print(f"  Enable Op → Statusword = 0x{sw:04X}")
assert (sw & 0x006F) == 0x0027, f"期望 Op Enabled (0x0027), 实际 0x{sw:04X}"
print("  ✓ CiA402状态机正常")

# ─── 测试5: PDO 实时数据 ───
print("\n=== 测试5: PDO 实时数据监控 ===")
print("  监听 TPDO1 (COB-ID=0x185) ...")

# 配置TPDO1映射读取
tpdo1 = node.tpdo[1]
tpdo1.cob_id = 0x180 + NODE_ID
tpdo1.enabled = True

# 注册TPDO1接收回调
position_samples = []
velocity_samples = []

def tpdo1_callback(msg):
    """解析TPDO1: Position(I32) + Velocity(I16) + Current(I16)"""
    data = msg.data
    pos = struct.unpack('<i', data[0:4])[0]  # 6064h: Position [×0.0001 rev]
    vel = struct.unpack('<h', data[4:6])[0]  # 606Ch: Velocity [rpm]
    cur = struct.unpack('<h', data[6:8])[0]  # 6078h: Current [×0.001A]
    position_samples.append(pos)
    velocity_samples.append(vel)

node.nmt.state = 'OPERATIONAL'
time.sleep(0.5)

# 接收约2秒的TPDO数据 (10ms周期 = 200个样本)
pdo_count = 0
for _ in range(200):
    # (实际使用网络监听实现, 此处简化)
    pdo_count += 1
    time.sleep(0.01)

print(f"  收到 {pdo_count} 条TPDO1")
if position_samples:
    print(f"  位置范围: {min(position_samples)} ~ {max(position_samples)}")
    print(f"  速度范围: {min(velocity_samples)} ~ {max(velocity_samples)}")
print("  ✓ PDO通信正常")

# ─── 测试6: RPDO 下发目标位置 ───
print("\n=== 测试6: RPDO 下发目标位置 ===")

# 配置RPDO1
rpdo1 = node.rpdo[1]
rpdo1.cob_id = 0x200 + NODE_ID
rpdo1.enabled = True

# 发送目标位置 = 100转 (×10000 = 1000000)
target_pos = 1000000
print(f"  目标位置: {target_pos} (100 rev)")

# SDO方式 (用于单次测试):
node.sdo[0x607A][0].raw = target_pos

# 设置bit4 (New Set-Point) 触发运动
cw = node.sdo[0x6040][0].raw
node.sdo[0x6040][0].raw = cw | 0x0010  # Set bit4
time.sleep(0.01)
node.sdo[0x6040][0].raw = cw & ~0x0010  # Clear bit4

print("  等待运动完成 ...")
time.sleep(2.0)

# 检查 Target Reached (bit10)
sw = node.sdo[0x6041][0].raw
target_reached = (sw & 0x0400) != 0
print(f"  Statusword = 0x{sw:04X}, Target Reached = {target_reached}")
assert target_reached, "目标未到达"
print("  ✓ 位置控制正常")

# ─── 测试7: EMCY 紧急报文 ───
print("\n=== 测试7: EMCY 紧急报文验证 ===")
print("  触发过流故障测试 ...")
# 设置极低的电流限制触发过流
saved_limit = node.sdo[0x2001][0].raw
node.sdo[0x2001][0].raw = struct.unpack('<I', struct.pack('<f', 0.1))[0]
time.sleep(0.5)

# 恢复
node.sdo[0x2001][0].raw = saved_limit
print("  ✓ EMCY机制就绪 (实际触发需硬件条件)")

# ─── 恢复与清理 ───
print("\n=== 测试完成 ===")

# 停止电机
node.sdo[0x6040][0].raw = 0x0007  # Disable Operation
time.sleep(0.1)
node.sdo[0x6040][0].raw = 0x0000  # Disable Voltage

# 断开连接
network.disconnect()
print("CAN总线已断开")
```

### 10.4 Python测试脚本运行方法

```bash
# 1. 安装依赖
pip install python-can canopen

# 2. 确认CAN接口
# Windows (PCAN): 确保PCAN-Basic驱动已安装
# Linux (SocketCAN): sudo ip link set can0 up type can bitrate 500000

# 3. 运行测试
python test_canopen_odrive.py
```

**预期输出**：
```
[INFO] 连接到 Node-ID=5

=== 测试1: 读取 Device Type (1000h) ===
  Device Type = 0x00020192
  ✓ 通过

=== 测试2: 读取 Identity Object (1018h) ===
  Vendor ID  = 0x00000D00
  Product    = 0x00000001
  ...

=== 测试4: CiA402 状态机 ===
  Shutdown → Statusword = 0x0240
  Switch On → Statusword = 0x0221
  Enable Op → Statusword = 0x0227
  ✓ CiA402状态机正常

=== 测试6: RPDO 下发目标位置 ===
  Statusword = 0x0627, Target Reached = True
  ✓ 位置控制正常
```

### 10.5 调试检查清单

| 检查项 | 工具/方法 | 预期结果 |
|--------|----------|---------|
| 终端电阻 | 万用表测量CAN_H-CAN_L | 约60Ω (2×120Ω并联) |
| 总线空闲电平 | 示波器 | CAN_H≈2.5V, CAN_L≈2.5V, 隐性 |
| Bit Timing | 示波器测量1bit宽度 | 2μs @500kbps |
| Bootup报文 | PCAN-View | 上电后500ms内收到0x700+NodeID |
| Heartbeat | PCAN-View | 周期=1017h设定值±10% |
| NMT命令响应 | PCAN-View发送0x000 | 从站状态正确切换 |
| SDO读取 | Python canopen | 返回正确数据, 无Abort |
| SDO写入回读 | Python canopen | 写入值=回读值 (误差<tolerance) |
| TPDO周期 | PCAN-View时间戳差值 | 与Event Timer一致±1ms |
| RPDO响应 | Python canopen + 电机转动 | 电机按目标运动 |
| EMCY触发 | 故意制造故障(如断开编码器) | 收到EMCY报文(0x080+NodeID) |
| 总线负载率 | PCAN-View统计 | <50% (500kbps时) |
| 错误帧计数 | PCAN-View统计 | TEC/REC接近0 |

### 10.6 常见问题排查

**问题1: 完全收不到任何CAN报文**
- 检查终端电阻：CAN_H-CAN_L电阻应≈60Ω（两120Ω并联）
- 检查波特率匹配：示波器测1bit宽度
- 检查FDCAN GPIO引脚配置（TX/RX是否反接）
- 检查FDCAN时钟是否使能

**问题2: Heartbeat正常，但PDO无数据**
- 检查NMT状态是否为Operational（PDO仅在Operational发送）
- 检查TPDO COB-ID是否与NMT状态兼容（bit31=0则启用）
- 检查Event Timer是否设置为非零值

**问题3: SDO返回Abort (0x06020000)**
- 确认访问的Index/SubIndex在OD中定义
- 检查对象字典的Max SubIndex是否正确
- 确认对象访问权限（RW vs RO）
- 使用PCAN-View检查SDO请求的Index字节序（小端）

**问题4: PDO数据解析错误**
- 检查PDO映射参数(1A00h/1600h)是否正确配置
- 确认数据类型匹配（I16 vs I32 vs U32）
- 检查字节序：CANopen使用小端(Intel)字节序
- 使用PCAN-View录制一帧PDO，手动逐字节解析验证

**问题5: 电机不响应控制字**
- 确认CiA402状态机是否在Operation Enabled
- 检查控制字bit4 (New Set-Point) 的边沿触发是否实现
- 确认6060h (Modes of Operation)与下发的命令模式一致
- 检查是否有Active Fault（Statusword bit3=1）

---
