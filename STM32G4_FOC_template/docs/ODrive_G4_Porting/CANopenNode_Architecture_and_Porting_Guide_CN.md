# STM32G4 ODrive 工程 CANopenNode 架构、移植与扩展指南

> 文档状态：以 2026-07-13 工程代码为准  
> 目标平台：STM32G431 + FreeRTOS + STM32 HAL FDCAN + ODrive 单轴控制  
> 当前节点号：1  
> 当前总线：Classic CAN，1 Mbit/s，29 位扩展帧自定义映射

## 1. 文档目的

本文档系统说明以下内容：

1. CANopen 是什么、解决什么问题、采用了什么设计思想。
2. CANopen 中对象字典、NMT、SDO、PDO、Heartbeat、EMCY、SYNC、CiA 402 的关系。
3. CANopenNode 协议栈在本工程中是如何移植到 STM32G4 和 ODrive 控制程序中的。
4. 当前工程 CANopenNode 的目录结构、启动过程、收发路径、线程模型和数据流。
5. 当前对象字典、SDO、CiA 402 桥接的实际实现状态。
6. 如何增加或修改对象字典与 SDO 对象。
7. 如何在当前工程中正确启用 RPDO、TPDO 和 SYNC。
8. 当前实现与标准 CANopen 的差异、风险以及推荐演进路线。

本文档重点描述当前实际运行的 CANopenNode 路径。工程中的 `App/Protocol/CANopen/` 还保留了一套早期自研最小 CANopen 实现，但它不是当前运行路径，不应与 CANopenNode 混淆。

---

## 2. CAN、CANopen 与 CiA 402 的关系

### 2.1 CAN 只定义了可靠的报文传输

CAN 总线提供：

- 多主仲裁；
- 帧优先级；
- CRC、位填充、错误检测和自动重发；
- 标准帧和扩展帧；
- 面向报文的广播通信。

CAN 本身并不规定：

- 节点怎样启动和停止；
- 一个报文 ID 代表位置、速度还是故障；
- 参数怎样读写；
- 设备身份怎样描述；
- 心跳和掉线怎样检测；
- 电机驱动器怎样使能。

因此，只有 CAN 仍然需要每个项目自行定义协议。

### 2.2 CANopen 在 CAN 之上定义设备通信模型

CANopen 是 CiA 制定的高层协议族。它在 CAN 之上规定：

- 对象字典 Object Dictionary；
- 网络管理 NMT；
- 参数访问 SDO；
- 实时过程数据 PDO；
- Heartbeat；
- 紧急报文 EMCY；
- 同步报文 SYNC；
- 时间、节点守护、LSS 等可选服务；
- 标准设备配置文件。

CANopen 的核心思想不是“定义一组固定报文”，而是先为设备建立统一的数据模型，再规定这些数据如何通过不同通信服务访问。

### 2.3 CiA 301 与 CiA 402

CiA 301 是 CANopen 通信基础规范，定义 NMT、SDO、PDO、Heartbeat、EMCY 和对象字典基本规则。

CiA 402 是驱动器和运动控制设备配置文件，建立在 CiA 301 之上，定义：

- `0x6040` Controlword；
- `0x6041` Statusword；
- 驱动状态机；
- 位置、速度、转矩运行模式；
- Profile Position/Velocity/Torque；
- CSP、CSV、CST 等周期同步模式；
- 目标值、反馈值、限幅和轨迹参数。

CANopenNode 负责通用 CANopen 通信机制，但不会自动把 CiA 402 控制字转换成 ODrive 电机动作。这一层必须由应用程序实现。

---

## 3. CANopen 的主要设计思想

### 3.1 对象字典是设备唯一的数据中心

对象字典可以理解为设备内部的一张标准化数据表。每个数据由以下信息唯一确定：

```text
Index + Sub-index
```

例如：

```text
0x1017:00  Heartbeat周期
0x6040:00  控制字
0x6041:00  状态字
0x60FF:00  目标速度
```

每个对象还具有：

- 数据类型；
- 长度；
- 默认值；
- 读写权限；
- 是否可以映射到 RPDO；
- 是否可以映射到 TPDO；
- 是否需要掉电保存。

SDO、PDO、EDS、设备配置工具都围绕同一份对象字典运行。这是 CANopen 可扩展、可互操作的根本。

### 3.2 配置通道与实时通道分离

CANopen 将通信分为两类：

| 通道 | 主要用途 | 特点 |
|---|---|---|
| SDO | 参数配置、诊断、调试 | 有应答、支持索引寻址、开销较大 |
| PDO | 周期控制、快速状态反馈 | 无应答、数据紧凑、实时性高 |

典型使用方式：

```text
上电配置阶段：使用 SDO 配置模式、限幅、PDO映射
运行阶段：使用 RPDO 下发目标，使用 TPDO反馈状态
```

### 3.3 通信机制与设备功能解耦

CANopenNode 不需要知道对象代表电机速度还是温度。协议栈只负责：

- 找到对象；
- 检查权限和长度；
- 执行 SDO/PDO 传输；
- 维护网络状态和超时。

应用层负责：

- 参数合法性；
- 控制状态机；
- 单位换算；
- 安全条件；
- 将对象值应用到真实硬件。

### 3.4 模块化和按需裁剪

CANopenNode 通过编译宏独立启用 NMT、SDO、PDO、SYNC、LSS、Storage 等模块。资源受限 MCU 可以只启用所需功能。

当前工程正是采用最小配置：先启用 NMT、Heartbeat、EMCY 和 SDO，暂时关闭 PDO、SYNC、LSS 等功能。

### 3.5 基于状态而不是基于命令字符串

CANopen 通常不发送诸如 `START_MOTOR` 的字符串命令，而是更新对象和状态：

```text
0x6060 = 速度模式
0x60FF = 目标速度
0x6040 = 使能操作
```

这种模型更适合 PLC、运动控制器、多厂商设备和自动配置工具。

---

## 4. CANopen 的主要优势与代价

### 4.1 优势

1. **标准化**：统一的对象、状态和通信服务降低多厂商集成成本。
2. **自描述能力**：EDS/XDD 可以描述设备对象、类型、范围和默认值。
3. **配置与实时控制兼顾**：SDO 适合配置，PDO 适合实时控制。
4. **总线效率高**：PDO 不携带对象索引，单帧最多 8 字节都可用于有效过程数据。
5. **明确的网络管理**：NMT、Heartbeat、EMCY 提供统一生命周期和故障处理。
6. **适合嵌入式系统**：无需 TCP/IP，Classic CAN 即可工作。
7. **设备模型成熟**：CiA 402 等 profile 可直接用于伺服、变频器和机器人关节。
8. **可裁剪**：CANopenNode 可以根据 Flash/RAM 预算启用有限模块。

### 4.2 代价与局限

1. 对象字典和 PDO 映射规则较多，手写容易出错。
2. 完整 CiA 402 状态机比简单“使能/停机”逻辑复杂。
3. Classic CAN 单帧只有 8 字节，需要精心设计 PDO。
4. SDO 不适合作为高频控制通道。
5. 标准工具通常假设 11 位 CANopen COB-ID；本工程的自定义扩展 ID 会降低兼容性。
6. 动态 PDO、LSS、Storage、一致性测试会增加代码和 RAM 使用。

---

## 5. 当前工程总体架构

```text
┌──────────────────────────────────────────────┐
│ ODrive Motor Control                         │
│ Axis / Controller / Motor / Encoder          │
└───────────────────────▲──────────────────────┘
                        │ 目标值、状态、单位换算
┌───────────────────────┴──────────────────────┐
│ canopen_node_g4.cpp                          │
│ CANopen运行任务 + CiA402/ODrive应用桥接       │
└───────────────────────▲──────────────────────┘
                        │ OD_CIA402 / OD_RAM
┌───────────────────────┴──────────────────────┐
│ OD.h + canopen_od.c                          │
│ 手写对象字典                                  │
└───────────────────────▲──────────────────────┘
                        │ OD接口
┌───────────────────────┴──────────────────────┐
│ Middlewares/Third_Party/CANopenNode          │
│ NMT / Heartbeat / EMCY / SDO Server          │
└───────────────────────▲──────────────────────┘
                        │ CO_CAN* 驱动接口
┌───────────────────────┴──────────────────────┐
│ canopen_node_g4_driver.c                     │
│ CANopenNode ↔ STM32 HAL FDCAN适配             │
│ 11-bit内部COB-ID ↔ 29-bit总线ID               │
└───────────────────────▲──────────────────────┘
                        │ HAL FDCAN API / IRQ
┌───────────────────────┴──────────────────────┐
│ Core/Src/fdcan.c + stm32g4xx_it.c            │
│ FDCAN1、GPIO、NVIC、位时序                    │
└───────────────────────▲──────────────────────┘
                        │ PA11/PA12
┌───────────────────────┴──────────────────────┐
│ 外部CAN收发器 → CANH/CANL                     │
└──────────────────────────────────────────────┘
```

架构约束是：硬件驱动层不访问电机对象，协议栈不包含电机业务，应用桥接层不直接操作 FDCAN 寄存器。

---

## 6. 源码目录与职责

### 6.1 上游协议栈

```text
Middlewares/Third_Party/CANopenNode/
```

当前编译的核心文件：

```text
CANopen.c
301/CO_NMT_Heartbeat.c
301/CO_Emergency.c
301/CO_SDOserver.c
301/CO_ODinterface.c
301/CO_fifo.c
```

构建入口位于根目录 `CMakeLists.txt`。

### 6.2 平台配置

```text
Odriver/Port/CANopen/CO_driver_target.h
```

职责：

- 定义 CANopenNode 需要的目标平台类型；
- 定义锁、内存屏障和标志操作；
- 控制协议模块裁剪；
- 定义 CAN RX/TX 缓冲结构。

当前关键配置：

```c
#define CO_CONFIG_SDO_SRV (CO_CONFIG_SDO_SRV_SEGMENTED | CO_CONFIG_FLAG_TIMERNEXT)
#define CO_CONFIG_SDO_SRV_BUFFER_SIZE (32)
#define CO_CONFIG_PDO (0)
#define CO_CONFIG_SYNC (0)
```

### 6.3 FDCAN 初始化

```text
Core/Src/fdcan.c
Core/Inc/fdcan.h
```

当前配置：

```text
FDCAN kernel clock = 170 MHz
Classic CAN
Normal mode
Auto retransmission enabled
Nominal prescaler = 10
TSEG1 = 14
TSEG2 = 2
SJW = 2
Baud = 1 Mbit/s
Sample point = 88.24%
```

引脚：

```text
PA11 = FDCAN1_RX
PA12 = FDCAN1_TX
AF9
```

PA11/PA12 与 USB FS 冲突，启用该 FDCAN 引脚方案后不能同时使用同一组 USB 引脚。

### 6.4 CANopenNode FDCAN 适配层

```text
Odriver/Port/CANopen/canopen_node_g4_driver.c
```

实现 CANopenNode 要求的接口：

```text
CO_CANsetConfigurationMode
CO_CANsetNormalMode
CO_CANmodule_init
CO_CANmodule_disable
CO_CANrxBufferInit
CO_CANtxBufferInit
CO_CANsend
CO_CANclearPendingSyncPDOs
CO_CANmodule_process
```

同时实现 `HAL_FDCAN_RxFifo0Callback()`，将 HAL 收到的帧分发给 CANopenNode 注册的接收回调。

### 6.5 对象字典

```text
Odriver/Port/OD.h
Odriver/Port/canopen_od.c
```

这是当前工程手写的最小对象字典。`OD.h` 定义变量结构、对象数量和入口宏；`canopen_od.c` 定义变量实例、属性、长度和 OD 列表。

### 6.6 运行任务与应用桥接

```text
Odriver/Port/CANopen/canopen_node_g4.cpp
Odriver/Port/CANopen/canopen_node_g4.hpp
```

职责：

- 创建 CANopenNode 实例；
- 初始化 CAN 模块和对象字典；
- 创建 FreeRTOS CANopen 任务；
- 周期调用 `CO_process()`；
- 把 CiA 402 对象转换为 ODrive 控制操作；
- 把 ODrive 状态写回对象字典；
- 导出调试变量。

### 6.7 全局配置

```text
Odriver/Port/Configuration/odrive_g4_config.h
```

当前关键宏：

```c
#define ODRIVE_G4_ENABLE_CANOPEN_NODE 1
#define ODRIVE_G4_CANOPEN_NODE_ID 1U
#define ODRIVE_G4_CANOPEN_BAUDRATE 1000000UL
#define ODRIVE_G4_CANOPEN_HEARTBEAT_MS 1000U
#define ODRIVE_G4_CANOPEN_USE_EXTENDED_ID 1
#define ODRIVE_G4_CANOPEN_ENABLE_CIA402 1
```

---

## 7. 启动过程

CANopenNode 不是在 MCU 复位后的最早阶段启动，而是在 ODrive 主程序完成基础初始化后启动。

```text
main()
  → FreeRTOS启动
  → rtos_main()
  → ODrive硬件和对象初始化
  → odrive_canopen_node_start()
  → 创建canopen_thread
  → odrive_canopen_init_stack()
```

协议栈初始化顺序：

```text
odrive_canopen_prepare_od()
  → 填充设备类型、Heartbeat、身份信息

CO_new()
  → 创建并分配CANopenNode对象

CO_CANinit()
  → 调用本工程CO_CANmodule_init()
  → 配置FDCAN过滤和中断

CO_CANopenInit()
  → 初始化NMT、Heartbeat、EMCY、SDO和OD

CO_CANsetNormalMode()
  → HAL_FDCAN_Start()
```

初始化状态通过以下变量观察：

```text
odrv_canopen_status
odrv_canopen_last_error
```

状态值：

```text
0          stopped
1          allocated
2          CAN ready
3          running
0x80000000 error
```

---

## 8. 运行线程模型

CANopen 使用独立的 FreeRTOS 任务：

```text
Priority: osPriorityBelowNormal
Stack: 1024 bytes
Period: approximately 1 ms
```

当前循环：

```cpp
CO_process(co, false, elapsed_us, nullptr);
CO_CANmodule_process(co->CANmodule);
odrv_canopen_nmt_state = CO_NMT_getInternalState(co->NMT);
odrive_canopen_process_odrive_bridge();
osDelay(1);
```

CANopen 不运行在电流环 ISR 中，这是正确设计。FOC ISR 的确定性和优先级高于 CANopen 配置与网络管理任务。

当前 RX 回调直接在 FDCAN IRQ 中查找 CANopenNode RX buffer 并调用协议回调。基础通信可以工作，但启用大量 PDO 或提高总线负载后，需要重新评估 IRQ 执行时间。更严格的实现可以在 ISR 中只入队，再由高优先级通信任务处理。

---

## 9. 报文发送与接收路径

### 9.1 发送路径

```text
CANopenNode模块生成内部COB-ID和数据
  → CO_CANsend()
  → send_buffer()
  → canopen_to_ext_id()
  → 构造FDCAN_TxHeaderTypeDef
  → HAL_FDCAN_AddMessageToTxFifoQ()
  → CAN收发器
```

发送帧固定为：

```text
29-bit extended ID
Classic CAN
BRS off
DLC <= 8
```

### 9.2 接收路径

```text
CAN收发器
  → FDCAN RX FIFO0
  → FDCAN1_IT0_IRQHandler()
  → HAL_FDCAN_IRQHandler()
  → HAL_FDCAN_RxFifo0Callback()
  → HAL_FDCAN_GetRxMessage()
  → ext_id_to_canopen()
  → 遍历CANopenNode RX buffer
  → 调用NMT/SDO等注册回调
```

调试计数器：

```text
odrv_canopen_rx_count
odrv_canopen_tx_count
```

---

## 10. 29 位扩展 ID 映射

标准 CANopen 预定义连接集通常使用 11 位 ID。本工程让 CANopenNode 内部继续使用标准 11 位语义，在 FDCAN 边界进行转换：

```text
标准内部COB-ID       当前总线扩展ID
0x000 NMT        <-> 0x18FF0000
0x080 SYNC       <-> 0x18FF0080
0x080+n EMCY     <-> 0x18FF0800 | n
0x180+n TPDO1    <-> 0x18FF1800 | n
0x200+n RPDO1    <-> 0x18FF2000 | n
0x580+n SDO Tx   <-> 0x18FF5800 | n
0x600+n SDO Rx   <-> 0x18FF6000 | n
0x700+n Heartbeat<-> 0x18FF7000 | n
```

节点 1：

```text
NMT       18FF0000
EMCY      18FF0801
TPDO1     18FF1801
RPDO1     18FF2001
SDO响应   18FF5801
SDO请求   18FF6001
Heartbeat 18FF7001
```

### 10.1 兼容性说明

这是自定义传输映射，不是大多数 CANopen 主站默认采用的预定义连接集。

影响：

- 原始 CAN 分析仪可以正常使用；
- 自己编写的主站可以正常使用；
- 标准 CANopen 工具可能无法直接识别；
- EDS 本身不能保证工具接受这种外部 ID 转换；
- 将来若要接 PLC、标准伺服主站或一致性测试工具，建议恢复标准 11 位 CANopen ID。

---

## 11. 当前对象字典

| Index | 名称 | 权限 | 类型/长度 |
|---:|---|---|---|
| 0x1000 | Device Type | RO | U32 |
| 0x1001 | Error Register | RO | U8 |
| 0x1003 | Pre-defined Error Field | 部分RW | U32 array |
| 0x1014 | COB-ID EMCY | RW | U32 |
| 0x1017 | Producer Heartbeat Time | RW | U16 |
| 0x1018 | Identity | RO | record |
| 0x1200 | SDO Server Parameter | RO | record |
| 0x6040 | Controlword | RW | U16 |
| 0x6041 | Statusword | RO | U16 |
| 0x6060 | Modes of Operation | RW | I8 |
| 0x6061 | Modes Display | RO | I8 |
| 0x6064 | Position Actual Value | RO | I32 |
| 0x606C | Velocity Actual Value | RO | I32 |
| 0x6071 | Target Torque | RW | I16 |
| 0x607A | Target Position | RW | I32 |
| 0x60FF | Target Velocity | RW | I32 |

当前声明：

```c
#define OD_CNT_SDO_SRV 1
#define OD_CNT_RPDO 0
#define OD_CNT_TPDO 0
```

因此当前有一个 SDO Server，没有可用 PDO。

---

## 12. SDO 工作方式与当前实现

### 12.1 SDO 的作用

SDO 通过 `index/sub-index` 访问对象字典。客户端发送请求，服务器返回响应或 Abort Code。

当前节点 1：

```text
请求ID：18FF6001
响应ID：18FF5801
```

例如读取 `0x1017:00`：

```text
TX  40 17 10 00 00 00 00 00
RX  4B 17 10 00 E8 03 00 00
```

### 12.2 当前 SDO 能力

`CO_CONFIG_SDO_SRV` 启用了 segmented server，缓冲区为 32 字节。当前 OD 对象都较小，通常使用 expedited SDO 即可完成。

### 12.3 修改 SDO 的正确含义

通常不应修改 `CO_SDOserver.c`。所谓“增加一个 SDO”，实际是向对象字典增加一个可以被 SDO 访问的对象。

修改步骤：

1. 在 `OD.h` 增加变量字段和外部声明。
2. 在 `canopen_od.c` 定义变量实例和默认值。
3. 在 `ODObjs_t` 增加对象描述器。
4. 在 `ODObjs` 设置地址、属性和长度。
5. 在 `ODList[]` 按 Index 升序增加入口。
6. 更新 `OD_ENTRY_Hxxxx` 宏和列表序号。
7. 编译并用 SDO 读写验证。

例如一个可读写 U32 参数：

```c
.o_2000_example = {
    .dataOrig = &OD_APPLICATION.x2000_example,
    .attribute = ODA_SDO_RW | ODA_MB,
    .dataLength = 4,
},
```

### 12.4 写入校验和副作用

如果写入对象需要：

- 范围检查；
- 运行状态检查；
- 写后立即执行；
- Flash 保存；
- 返回特定 SDO Abort；

应使用对象字典扩展接口，而不是修改协议栈核心。对于危险电机参数，不应允许 SDO 直接无条件覆盖实际控制变量。

---

## 13. 当前 CiA 402/ODrive 桥接

当前实现是“CiA 402 风格的最小桥接”，不是完整 CiA 402 状态机。

### 13.1 支持的模式

```text
1  Profile Position
3  Profile Velocity
4  Profile Torque
8  Cyclic Synchronous Position
9  Cyclic Synchronous Velocity
10 Cyclic Synchronous Torque
```

映射到 ODrive：

```text
Position → CONTROL_MODE_POSITION_CONTROL
Velocity → CONTROL_MODE_VELOCITY_CONTROL
Torque   → CONTROL_MODE_TORQUE_CONTROL
```

Profile 模式使用 filter/ramp，Cyclic 模式使用 passthrough。

### 13.2 单位换算

```text
位置：raw / 10000 = turn
速度：raw / 10000 = turn/s
转矩：raw / 1000  = Nm
```

反馈使用相反换算。

### 13.3 控制字行为

当前简化逻辑：

```text
bit7上升沿：清除错误并请求IDLE
低4位 == 0xF：配置控制模式、应用目标、请求CLOSED_LOOP_CONTROL
低4位 != 0xF：如果正在闭环则请求IDLE
```

这不等同于标准 CiA 402 的完整 Shutdown → Switch On → Enable Operation 状态转换。

### 13.4 状态字行为

状态字根据 ODrive 错误、轴状态和电机 armed 状态组合生成。它满足基础调试，但尚未完整覆盖 CiA 402 所有状态和转换条件。

---

## 14. PDO 的设计思想

PDO 用于高频过程数据，不包含 Index/Sub-index，因此比 SDO 高效。

### 14.1 RPDO

主站发送，设备接收，通常用于：

- 控制字；
- 目标位置；
- 目标速度；
- 目标转矩。

### 14.2 TPDO

设备发送，主站接收，通常用于：

- 状态字；
- 实际位置；
- 实际速度；
- 实际转矩；
- 错误状态。

### 14.3 通信参数与映射参数

RPDO1：

```text
0x1400 通信参数
0x1600 映射参数
```

TPDO1：

```text
0x1800 通信参数
0x1A00 映射参数
```

映射值格式：

```text
Index[31:16] | Sub-index[15:8] | bit length[7:0]
```

例如：

```text
0x60400010 = 0x6040:00，16 bit
0x60FF0020 = 0x60FF:00，32 bit
```

---

## 15. 当前 PDO 状态

当前 PDO 不可用，原因有三层：

1. `CO_CONFIG_PDO` 为 0；
2. `OD_CNT_RPDO` 和 `OD_CNT_TPDO` 都为 0；
3. CMake 没有编译 `301/CO_PDO.c`；
4. OD 中没有 `0x1400/0x1600/0x1800/0x1A00`；
5. 运行任务没有调用 `CO_process_RPDO()` 和 `CO_process_TPDO()`。

底层扩展 ID 函数虽然已经预留 `18FF1801` 和 `18FF2001`，但预留 ID 不代表协议栈 PDO 已启用。

---

## 16. 启用 PDO 的完整步骤

### 16.1 增加协议栈源码

在 `CMakeLists.txt` 增加：

```cmake
Middlewares/Third_Party/CANopenNode/301/CO_PDO.c
```

需要同步 PDO 时再增加：

```cmake
Middlewares/Third_Party/CANopenNode/301/CO_SYNC.c
```

### 16.2 打开模块宏

异步 RPDO/TPDO 的起点可以是：

```c
#define CO_CONFIG_PDO \
    (CO_CONFIG_RPDO_ENABLE | \
     CO_CONFIG_TPDO_ENABLE | \
     CO_CONFIG_TPDO_TIMERS_ENABLE | \
     CO_CONFIG_PDO_OD_IO_ACCESS | \
     CO_CONFIG_FLAG_TIMERNEXT)
```

如果需要 RPDO 超时监控，再加入：

```c
CO_CONFIG_RPDO_TIMERS_ENABLE
```

如果需要同步 PDO，再加入：

```c
CO_CONFIG_PDO_SYNC_ENABLE
```

并打开 `CO_CONFIG_SYNC`。

### 16.3 修改 OD 数量

```c
#define OD_CNT_RPDO 1
#define OD_CNT_TPDO 1
```

### 16.4 增加 PDO 参数对象

增加：

```text
0x1400 RPDO1 Communication Parameter
0x1600 RPDO1 Mapping Parameter
0x1800 TPDO1 Communication Parameter
0x1A00 TPDO1 Mapping Parameter
```

同时给业务对象增加 `ODA_RPDO` 或 `ODA_TPDO` 属性。

### 16.5 推荐第一版映射

RPDO1：

```text
0x6040:00 Controlword       16 bit
0x6071:00 Target Torque     16 bit
0x60FF:00 Target Velocity   32 bit
```

总长度 64 bit。

TPDO1：

```text
0x6041:00 Statusword        16 bit
0x6061:00 Mode Display       8 bit
0x1001:00 Error Register     8 bit
0x606C:00 Velocity Actual   32 bit
```

总长度 64 bit。

### 16.6 增加实时处理调用

异步 PDO 的基本顺序：

```cpp
CO_process_RPDO(co, false, elapsed_us, nullptr);

odrive_canopen_process_odrive_bridge();

CO_process_TPDO(co, false, elapsed_us, nullptr);
```

同步 PDO：

```cpp
bool_t syncWas = CO_process_SYNC(co, elapsed_us, nullptr);
CO_process_RPDO(co, syncWas, elapsed_us, nullptr);

odrive_canopen_process_odrive_bridge();

CO_process_TPDO(co, syncWas, elapsed_us, nullptr);
```

调用参数应以当前 `CANopen.h` 声明为准。

### 16.7 第一阶段建议使用异步 PDO

推荐：

```text
RPDO：收到立即生效
TPDO：event timer = 10 ms
Transmission type = 254或255
SYNC：暂不启用
```

异步 PDO 稳定后，再启用 SYNC 和 CSP/CSV/CST。

---

## 17. 线程安全和实时性

### 17.1 当前 OD 锁是空实现

当前：

```c
#define CO_LOCK_OD(CAN_MODULE)
#define CO_UNLOCK_OD(CAN_MODULE)
```

目前 SDO 与桥接任务主要在有限上下文中访问简单对齐变量，因此基础测试可以运行。但启用 PDO、OD 回调、Flash 保存或多个任务访问后，需要认真实现临界区或采用单线程所有权。

### 17.2 不应在 CAN IRQ 中执行电机控制

IRQ 只负责接收和协议必要分发。以下操作不应直接放入 FDCAN ISR：

- 切换 Axis 状态；
- 调用复杂 Controller 配置；
- Flash 擦写；
- 分段 SDO 大量数据处理；
- 日志格式化。

### 17.3 PDO 与控制环频率

CANopen 任务目前约 1 kHz。即使总线为 1 Mbit/s，也不意味着 PDO 应直接进入数 kHz 电流环。

推荐：

```text
电流环：中断内运行
速度/位置目标更新：1 ms CANopen任务
TPDO反馈：10~20 ms
Heartbeat：1000 ms
```

---

## 18. 错误处理与诊断

当前适配层监控：

- RX FIFO overflow；
- Bus Off；
- Error Passive；
- TX overflow。

推荐调试变量：

```text
odrv_canopen_status
odrv_canopen_last_error
odrv_canopen_rx_count
odrv_canopen_tx_count
odrv_canopen_nmt_state
odrv_canopen_bridge_count
odrv_canopen_bridge_controlword
odrv_canopen_bridge_statusword
odrv_canopen_bridge_mode
odrv_canopen_bridge_target_position
odrv_canopen_bridge_target_velocity
odrv_canopen_bridge_target_torque
```

当前 EMCY 模块已编译，但 ODrive 的 axis/motor/encoder/controller 错误还没有形成完整、稳定的 EMCY 映射策略。后续应建立：

```text
ODrive error bit
→ CANopen Error Register
→ EMCY error code
→ manufacturer-specific error field
```

---

## 19. 推荐工具

### 19.1 CANopenEditor

适合维护 CANopenNode 对象字典并生成：

- OD 源码；
- EDS/XDD；
- PDO 参数和映射；
- 对象权限与默认值。

正式增加 PDO 前，建议从手写 OD 迁移到生成式 OD。先输出到临时目录，再与当前定制文件比较合并，不要直接覆盖。

### 19.2 CAN 分析工具

原始帧调试：

- PCAN-View；
- PCAN-Explorer；
- ZLG/周立功 CAN 工具；
- CANalyzer/CANoe；
- Linux can-utils。

当前自定义扩展 ID 最适合先使用原始帧工具。

### 19.3 python-can 与 canopen

适合自动化：

- Heartbeat/NMT 测试；
- SDO 批量读写；
- PDO 周期收发；
- 超时、Abort Code 和回归测试。

但 Python `canopen` 默认按标准 11 位 CANopen 工作。当前工程需要自定义适配扩展 ID，或者将固件恢复成标准 11 位 ID。

### 19.4 can-utils

SocketCAN 环境中可使用：

```text
candump
cansend
cangen
canplayer
```

适合记录、回放和压力测试。

---

## 20. 从零移植 CANopenNode 的通用步骤

若以后需要在另一块 STM32 板上重做移植，推荐顺序如下。

### 阶段 1：确认硬件 CAN

1. 配置时钟和位时序。
2. 配置 RX/TX GPIO 和收发器 EN/STB。
3. 发送、接收原始 Classic CAN 帧。
4. 验证 ACK、终端电阻和 Bus Off 恢复。

### 阶段 2：导入 CANopenNode

1. 放入第三方目录并保留许可证。
2. 只编译 NMT、EMCY、SDO、OD 等最小源码。
3. 建立 `CO_driver_target.h`。
4. 控制 RAM 和 Flash 增量。

### 阶段 3：实现 CAN 驱动适配

1. `CO_CANmodule_init()`；
2. `CO_CANrxBufferInit()`；
3. `CO_CANtxBufferInit()`；
4. `CO_CANsend()`；
5. RX IRQ 分发；
6. Bus Off/Error Passive 状态维护；
7. 临界区和内存屏障。

### 阶段 4：建立最小对象字典

至少包含：

```text
0x1000
0x1001
0x1014
0x1017
0x1018
0x1200
```

### 阶段 5：跑通协议基础功能

```text
Boot-up
Heartbeat
NMT Start/Stop/Pre-operational
SDO读取0x1000和0x1017
SDO写入一个安全测试对象
```

### 阶段 6：连接应用层

1. 先只读状态；
2. 再允许安全的参数写入；
3. 再接 Controlword；
4. 最后接目标位置、速度和转矩；
5. 所有控制入口加入范围、安全和状态检查。

### 阶段 7：增加 PDO

1. 先一个 RPDO 和一个 TPDO；
2. 先异步后同步；
3. 测量总线利用率；
4. 测量 ISR 和任务执行时间；
5. 加入丢帧、超时和故障策略。

### 阶段 8：工程化

1. 使用 CANopenEditor；
2. 生成 EDS/XDD；
3. 增加 NVM Storage；
4. 增加 EMCY 映射；
5. 完善 CiA 402 状态机；
6. 做自动化和一致性测试。

---

## 21. 当前实现已经验证的功能

截至本文档日期，实机已经验证：

- Classic CAN 1 Mbit/s；
- 29 位扩展帧；
- 上电 Boot-up：`18FF7001 00`；
- 周期 Heartbeat：`18FF7001 05`；
- NMT 状态切换；
- SDO 读写；
- 对象字典访问；
- FDCAN 双向收发；
- CANopenNode 运行任务。

未完成或未完整验证：

- RPDO/TPDO；
- SYNC；
- 标准完整 CiA 402 状态机；
- 标准 EDS/XDD；
- EMCY 与 ODrive 错误完整映射；
- CANopen 参数 Flash 保存；
- LSS；
- 标准 CANopen 主站兼容性；
- 一致性测试。

---

## 22. 推荐演进路线

### 第一阶段：巩固当前 SDO 方案

- 增加制造商自定义诊断对象；
- 为危险写入增加 OD 回调和范围检查；
- 明确所有单位、范围和默认值；
- 建立 SDO 自动化测试。

### 第二阶段：异步 PDO

- 一个 RPDO1；
- 一个 TPDO1；
- 10 ms TPDO event timer；
- RPDO 超时后安全停机；
- 测量总线利用率和任务延迟。

### 第三阶段：标准化对象字典

- 用 CANopenEditor 维护 OD；
- 生成 EDS/XDD；
- 增加版本管理；
- 避免手工维护 `OD->list[n]`。

### 第四阶段：完善 CiA 402

- 实现标准状态机；
- 明确 Quick Stop；
- 实现 Fault Reaction Active；
- 处理目标到达、限位和 Following Error；
- 使 Statusword 位定义符合标准。

### 第五阶段：标准 CANopen 兼容

评估取消 `18FFxxxx` 转换，恢复标准 11 位 COB-ID。这样可以直接使用更多 PLC、CANopen 主站、EDS 工具和一致性测试软件。

### 第六阶段：同步运动控制

- 启用 SYNC；
- 启用同步 RPDO/TPDO；
- 评估 CSP/CSV/CST；
- 确定通信周期、控制周期和插补策略；
- 加入主站丢失和同步超时保护。

---

## 23. 关键风险

1. **扩展 ID 兼容性**：当前方案不是常见标准 CANopen 总线形式。
2. **CiA 402 简化**：控制字和状态字目前只适合项目调试，不能宣称完整符合 CiA 402。
3. **手写 OD**：增加 PDO 后错误概率明显上升。
4. **OD 锁为空**：并发访问扩大后必须处理。
5. **位置阶跃**：使能位置模式前应同步当前位置并限制速度、加速度和电流。
6. **RPDO 失联**：实时控制必须定义目标超时后的安全行为。
7. **资源预算**：启用 PDO、SYNC、Storage 和更大任务栈后要重新测量 32 KB RAM。
8. **IRQ 执行时间**：高总线负载下不能让 FDCAN 回调影响电流环实时性。

---

## 24. 一句话总结

CANopen 的本质是“用对象字典统一描述设备，用 SDO 配置设备，用 PDO实时交换过程数据，用 NMT、Heartbeat 和 EMCY管理网络与故障”。

本工程的 CANopenNode 移植已经完成从 STM32G4 FDCAN、协议栈、对象字典到 ODrive CiA 402 风格桥接的最小闭环，并通过 Heartbeat、NMT 和 SDO 实机验证；当前下一项核心工作是用规范对象字典启用一个异步 RPDO 和一个异步 TPDO，同时逐步解决扩展 ID 兼容性、OD 并发安全和完整 CiA 402 状态机问题。

