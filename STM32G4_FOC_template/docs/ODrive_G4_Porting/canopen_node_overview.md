# CANopenNode 详细介绍

本文档用于说明 CANopenNode 是什么、它内部由哪些模块组成、运行时怎么调度，以及它和当前 STM32G4 ODrive 移植工程之间的关系。

当前工程已经把 CANopenNode 源码下载到：

```text
Middlewares/Third_Party/CANopenNode/
```

对应的移植实施文档见：

```text
docs/ODrive_G4_Porting/canopen_node_porting_and_usage.md
```

## 1. CANopenNode 是什么

CANopenNode 是一个开源 CANopen 协议栈。它实现的是 CANopen 上层协议，不是某一款 MCU 的 CAN 外设驱动。

它的定位可以理解为：

```text
CANopenNode
    = CANopen 协议逻辑
    + 对象字典访问框架
    + NMT / Heartbeat / SDO / PDO / EMCY / SYNC / LSS 等协议对象
    - MCU FDCAN 寄存器配置
    - 电机控制逻辑
    - 具体产品对象字典
```

也就是说，CANopenNode 不会直接知道我们用的是 STM32G431、FDCAN1、ODrive `Axis`，也不会直接知道 `input_pos_`、`vel_estimate_`、`Iq_measured_` 这些变量。

我们要做的移植工作，就是在它和当前工程之间补三层：

```text
STM32G4 FDCAN 驱动适配层
        ↓
CANopenNode 协议栈
        ↓
ODrive 应用桥接层
        ↓
Axis / Controller / Motor / Encoder
```

## 2. 为什么它适合当前项目

相对自己从零实现 CANopen，CANopenNode 的优势是：

- 协议模块完整，已经有 NMT、Heartbeat、SDO、PDO、EMCY、SYNC、LSS 等基础模块。
- 使用 ANSI C，适合嵌入式裸机或 FreeRTOS。
- 协议层和硬件驱动层分离，适合我们单独写 STM32G4 FDCAN 适配。
- 对象字典是核心入口，适合把 ODrive 的状态量和控制命令映射成 CANopen 对象。
- Apache-2.0 许可证，集成到固件里比较友好。
- 结构比 CanFestival 新，也更容易裁剪。

但它也不是“下载后直接能用”。它不包含我们板子的 FDCAN 驱动，也不包含 CiA402 电机控制对象字典，所以我们仍然要写一层适配和一层应用映射。

## 3. 源码目录结构

下载后的主要目录如下：

```text
Middlewares/Third_Party/CANopenNode/
├── CANopen.h
├── CANopen.c
├── 301/
├── 303/
├── 304/
├── 305/
├── 309/
├── storage/
├── extra/
├── example/
└── doc/
```

关键文件说明：

```text
CANopen.h / CANopen.c
```

这是 CANopenNode 的总入口，负责把 NMT、SDO、PDO、EMCY 等对象组合起来。常规移植时会调用这里的初始化和周期处理函数。

```text
301/
```

CiA 301 通信协议核心。我们最开始主要用这里的模块。

```text
301/CO_driver.h
```

CANopenNode 和底层 CAN 硬件之间的统一接口声明。这个文件属于 CANopenNode 本体，不建议改。

```text
example/CO_driver_target.h
example/CO_driver_blank.c
```

官方提供的空驱动模板。它们不能直接用于真实硬件，但可以作为我们写 STM32G4 FDCAN 适配层的参考。

```text
example/OD.h
example/OD.c
```

示例对象字典。真实项目中不能直接照搬，需要生成或手写符合我们电机控制需求的 OD。

```text
301/CO_config.h
```

协议栈裁剪配置说明。很多功能通过宏开关启用或关闭。资源紧张时，这个文件很重要。

```text
storage/
```

对象字典参数保存相关模块。后面如果要让 CANopen 的参数通过标准对象 0x1010 / 0x1011 保存和恢复，会用到这里。

## 4. CANopenNode 的核心思想：对象字典

CANopen 的核心不是“发一个 CAN ID 干一个事”，而是“所有设备参数和运行状态都放在对象字典里”。

对象字典里的每个对象都有：

- 16-bit index
- 8-bit sub-index
- 数据类型
- 访问权限
- 是否可 PDO 映射
- 默认值
- 当前值

例如：

```text
0x1000:00  Device Type
0x1001:00  Error Register
0x1017:00  Producer Heartbeat Time
0x6040:00  Controlword
0x6041:00  Statusword
0x6060:00  Modes of Operation
0x6064:00  Position Actual Value
0x607A:00  Target Position
0x60FF:00  Target Velocity
```

CANopenNode 通过对象字典把协议栈和应用层解耦：

```text
主站通过 SDO/PDO 写对象字典
        ↓
CANopenNode 更新 OD 变量
        ↓
ODrive 应用桥接层读取这些变量
        ↓
转换成 axes[0].controller_ / axes[0].requested_state_ 操作
```

反向也是一样：

```text
ODrive 产生位置、速度、电流、错误状态
        ↓
ODrive 应用桥接层写入 OD 变量
        ↓
CANopenNode 通过 SDO/PDO/Heartbeat/EMCY 发给主站
```

## 5. SDO 和 PDO 的区别

SDO 适合配置和诊断。

特点：

- 有请求和响应。
- 可以访问任意对象字典条目。
- 开销比 PDO 大。
- 适合读写参数，例如控制模式、限流、调试变量。

典型用途：

```text
读 0x6041:00 状态字
写 0x6060:00 控制模式
写 0x607A:00 目标位置
读 0x2012:00 Iq_measured
```

PDO 适合实时过程数据。

特点：

- 无协议握手，开销小。
- 数据内容由对象字典中的 PDO mapping 决定。
- 适合周期发送或事件触发。
- 常用于周期命令和周期反馈。

典型用途：

```text
RPDO1: controlword + mode + target position
TPDO1: statusword + position actual + velocity actual
```

对我们现在的阶段来说，建议顺序是：

```text
先 SDO
再固定 PDO
最后再考虑动态 PDO mapping
```

因为 SDO 更适合调试，能逐个验证对象是否正确。

## 6. NMT 和 Heartbeat

NMT 是 Network Management，用于控制节点状态。

常见状态：

```text
Initializing
Pre-operational
Operational
Stopped
```

一般流程：

```text
上电
  ↓
CANopenNode 初始化
  ↓
发送 Boot-up
  ↓
进入 Pre-operational
  ↓
主站发送 NMT Start
  ↓
进入 Operational
  ↓
允许 PDO 正常工作
```

Heartbeat 是节点周期性发出的生命信号，主站用它判断设备是否在线。

例如我们计划：

```text
Heartbeat 1000 ms
扩展帧 ID: 0x18FF7000 | node_id
```

注意：标准 CANopen 预定义连接集默认是 11-bit ID。我们要用 29-bit 扩展帧，所以后面需要在驱动适配层和对象字典通信参数里统一处理扩展 ID。

## 7. EMCY 错误上报

EMCY 是 Emergency message，用来快速报告故障。

ODrive 里面有很多错误来源：

```text
axis.error_
motor_.error_
encoder_.error_
controller_.error_
```

CANopen 侧需要把这些错误映射成：

```text
CANopen Error Register 0x1001
Pre-defined Error Field 0x1003
EMCY CAN frame
CiA402 Statusword fault bit
```

初期可以先做简单映射：

```text
任意 ODrive error != 0
    → 0x1001 generic error bit = 1
    → 0x6041 fault bit = 1
    → 发送一帧 EMCY
```

后续再细分：

```text
过流
过压 / 欠压
编码器错误
过速
Spinout
控制器配置错误
```

## 8. CANopenNode 的运行模型

CANopenNode 官方推荐把运行分成三个层次：

```text
CAN receive fast path
Timer interval thread, typically 1ms
Mainline thread
```

对应到我们当前工程，可以理解为：

```text
FDCAN RX interrupt
    只收帧、排队、快速匹配，不做电机控制

1ms background task
    处理 CANopenNode 周期逻辑
    同步 OD 和 ODrive 状态
    发送 heartbeat / TPDO

ODrive current-control ISR
    不放 CANopen 协议处理
    继续只做采样、电流环、PWM 更新
```

这点非常关键。CANopen 不能塞进电流环中断里，否则会污染控制时序。

推荐调度关系：

```text
TIM1/ADC 电流环 ISR
    高频实时控制

FreeRTOS 1ms task
    CANopen process
    ODrive 状态同步

FDCAN ISR
    RX frame 入队
    TX mailbox 空闲处理
```

## 9. CANopenNode 初始化流程

典型初始化流程如下：

```text
CO_new()
    创建 CANopenNode 主对象

CO_CANinit()
    初始化 CAN 驱动接口
    内部会调用我们实现的 CO_CANmodule_init()

CO_CANopenInit()
    初始化 NMT、Heartbeat、SDO、EMCY、SYNC 等非 PDO 对象

应用层初始化
    初始化我们自己的 OD 扩展函数
    把 OD 和 ODrive 变量关联起来

CO_CANopenInitPDO()
    初始化 RPDO / TPDO

CO_CANsetNormalMode()
    让 CAN 进入正常收发状态
```

周期运行时：

```text
CO_process()
CO_process_SYNC()
CO_process_RPDO()
CO_process_TPDO()
CO_CANmodule_process()
```

我们未必一开始全部启用。早期阶段可以只启用：

```text
NMT
Heartbeat producer
SDO server
EMCY producer
少量 TPDO/RPDO
```

## 10. 硬件适配层要实现什么

CANopenNode 的硬件适配至少需要两个文件：

```text
CO_driver_target.h
CO_driver.c
```

在我们的工程里，建议不要直接放进 CANopenNode 源码目录，而是放到：

```text
Odriver/Port/CANopen/CO_driver_target.h
Odriver/Port/CANopen/canopen_node_g4_driver.c
```

然后通过 include path 或包装头文件让 CANopenNode 找到目标定义。

硬件适配层要负责：

```text
CAN 帧结构定义
CO_CANrxMsg_readIdent()
CO_CANrxMsg_readDLC()
CO_CANrxMsg_readData()
CO_CANmodule_init()
CO_CANrxBufferInit()
CO_CANtxBufferInit()
CO_CANsend()
CO_CANmodule_process()
CO_CANsetConfigurationMode()
CO_CANsetNormalMode()
CO_CANmodule_disable()
critical section 宏
memory barrier 宏
```

对 STM32G4 来说，这些函数最终会落到：

```text
HAL_FDCAN_ConfigFilter()
HAL_FDCAN_Start()
HAL_FDCAN_AddMessageToTxFifoQ()
HAL_FDCAN_GetRxMessage()
HAL_FDCAN_ActivateNotification()
FDCAN1_IT0_IRQHandler / FIFO0 callback
```

## 11. 29-bit 扩展帧的特殊点

标准 CANopen 默认使用 11-bit 标准帧，例如：

```text
TPDO1 = 0x180 + node_id
RPDO1 = 0x200 + node_id
SDO tx = 0x580 + node_id
SDO rx = 0x600 + node_id
Heartbeat = 0x700 + node_id
```

我们计划使用 29-bit 扩展帧，例如：

```text
0x18FF0000 | function_code | node_id
```

这意味着：

- FDCAN TxHeader 必须使用 `FDCAN_EXTENDED_ID`。
- FDCAN Rx filter 必须匹配扩展 ID。
- CANopenNode 的 `ident` 字段不能再简单按 11-bit 处理。
- `CO_CANrxBufferInit()` 和 `CO_CANtxBufferInit()` 要能保存 29-bit ID。
- 主站也必须按扩展帧发送和接收。

这是我们移植里最需要小心的地方。

如果直接照官方 `example/CO_driver_blank.c`，它里面很多地方默认只保留：

```c
ident & 0x07FFU
```

这对扩展帧是不够的。我们的驱动适配层必须改成 29-bit ID。

## 12. CANopenNode 和 CiA402 的关系

CANopenNode 本身主要实现通用 CANopen 通信层。CiA402 是电机驱动设备 profile。

也就是说：

```text
CANopenNode
    提供 SDO / PDO / NMT / EMCY / OD 框架

CiA402
    定义电机驱动对象和状态机
```

CANopenNode 不会自动帮我们把 `0x6040 Controlword` 变成 ODrive 的 `AXIS_STATE_CLOSED_LOOP_CONTROL`。

这层逻辑要我们自己写：

```text
0x6040 Controlword
    bit fault reset
        → odrv.clear_errors()

    switch on + enable operation
        → axes[0].requested_state_ = AXIS_STATE_CLOSED_LOOP_CONTROL

    disable voltage / quick stop
        → axes[0].requested_state_ = AXIS_STATE_IDLE
```

模式映射也要我们自己写：

```text
Profile Position
    → CONTROL_MODE_POSITION_CONTROL
    → INPUT_MODE_TRAP_TRAJ
    → controller_.set_input_pos(target)

Profile Velocity
    → CONTROL_MODE_VELOCITY_CONTROL
    → INPUT_MODE_VEL_RAMP
    → input_vel_

Profile Torque
    → CONTROL_MODE_TORQUE_CONTROL
    → INPUT_MODE_TORQUE_RAMP
    → input_torque_
```

## 13. 和当前 ODrive 工程的接入点

当前工程里 CAN 相关状态：

```text
Odriver/Port/can_stub.cpp
```

仍然是 ODrive CAN 桩，不是真正的 CAN/FDCAN 驱动。

FDCAN 初始化相关代码目前在：

```text
Odriver/Port/Board/board.cpp
Core/Src/main.c
Core/Inc/stm32g4xx_hal_conf.h
Core/Src/stm32g4xx_it.c
```

后续要确认：

```text
HAL_FDCAN_MODULE_ENABLED 是否打开
MX_FDCAN1_Init() 是否被调用
FDCAN_Config() 是否统一到 Odriver/Port/Board/board.cpp
中断是否开启
滤波器是否接收 29-bit 扩展帧
```

CANopenNode 的工程级开关已经预留在：

```text
Odriver/Port/Configuration/odrive_g4_config.h
```

目前默认关闭：

```c
#define ODRIVE_G4_ENABLE_CANOPEN_NODE 0
```

这保证了现在下载源码不会影响已有电机控制。

## 14. 对象字典应该怎么设计

早期最小对象字典可以分三类。

### 14.1 CiA301 基础对象

```text
0x1000 Device Type
0x1001 Error Register
0x1003 Pre-defined Error Field
0x1017 Producer Heartbeat Time
0x1018 Identity Object
0x1200 SDO Server Parameter
0x1400 RPDO1 Communication Parameter
0x1600 RPDO1 Mapping Parameter
0x1800 TPDO1 Communication Parameter
0x1A00 TPDO1 Mapping Parameter
```

### 14.2 CiA402 电机对象

```text
0x6040 Controlword
0x6041 Statusword
0x6060 Modes of Operation
0x6061 Modes of Operation Display
0x6064 Position Actual Value
0x606C Velocity Actual Value
0x6071 Target Torque
0x6077 Torque Actual Value
0x607A Target Position
0x60FF Target Velocity
```

### 14.3 调试对象

```text
0x2000 axis_error
0x2001 motor_error
0x2002 encoder_error
0x2003 controller_error
0x2004 current_state
0x2005 requested_state
0x2010 pos_estimate
0x2011 vel_estimate
0x2012 iq_measured
0x2013 iq_setpoint
0x2014 vbus_voltage
```

正式版本可以关闭调试对象：

```c
#define ODRIVE_G4_CANOPEN_ENABLE_DEBUG_OD 0
```

## 15. 是否要用 CANopenEditor

CANopenNode 官方推荐用 CANopenEditor 生成对象字典文件。

原因是 OD 文件手写很容易出错，尤其是：

- sub-index 数量
- 访问权限
- PDO mapping 属性
- 通信参数对象
- 默认值
- EDS/XDD 文件一致性

但是我们当前处在移植早期，可以先手写一个最小 OD 验证链路：

```text
Heartbeat 能发
SDO 能读 0x1000
SDO 能读 0x6041
SDO 能写 0x6060
SDO 能写 0x607A
SDO 能写 0x6040
```

等链路跑通，再用 CANopenEditor 生成正式 OD 和 EDS/XDD。

## 16. 资源占用和裁剪

STM32G431 资源不算宽裕，当前固件本身已经包含 ODrive 控制、USB、FreeRTOS、编码器、FOC 等模块。

所以 CANopenNode 不应该一开始全开。

建议初期启用：

```text
NMT slave
Heartbeat producer
SDO server
EMCY producer
1 个 RPDO
1 个 TPDO
```

暂时不启用：

```text
SDO client
LSS master
Gateway ASCII
SRDO safety
TIME producer/consumer
Trace
复杂 storage
```

等基本控制通了再逐步打开。

## 17. 我们的推荐移植顺序

### Phase 1: 源码导入

当前已经完成：

```text
Middlewares/Third_Party/CANopenNode/
ODRIVE_G4_ENABLE_CANOPEN_NODE 宏开关
```

### Phase 2: 只编译协议栈

目标：

```text
把 CANopenNode 最小源文件加入 CMake
不启用真实 FDCAN
不控制电机
只保证编译通过
```

### Phase 3: FDCAN 扩展帧裸收发

目标：

```text
不接 CANopenNode
先验证 FDCAN1 能发送 29-bit classic CAN 8-byte frame
再验证能接收 29-bit frame
```

### Phase 4: CANopenNode FDCAN 驱动适配

目标：

```text
CO_CANmodule_init()
CO_CANsend()
FDCAN RX callback
CO_CANrxBufferInit()
CO_CANtxBufferInit()
```

### Phase 5: Heartbeat 和 SDO

目标：

```text
上电发 Boot-up
周期发 Heartbeat
SDO 读 0x1000
SDO 读 0x6041
```

### Phase 6: 接入 ODrive 状态

目标：

```text
OD 读取 axis/motor/encoder/controller error
OD 读取 pos_estimate / vel_estimate / Iq
只读，不使能电机
```

### Phase 7: 接入控制命令

目标：

```text
Controlword fault reset
Controlword enable operation
Modes of Operation
Target Position / Velocity / Torque
```

注意：第一次接控制命令时，必须先把目标位置同步到当前位置，避免一上来给大位置阶跃。

## 18. 关键风险

### 18.1 扩展帧不是标准默认路径

CANopenNode 和 CANopen 标准默认连接集主要按 11-bit ID 设计。我们使用 29-bit 扩展帧，驱动适配层必须明确支持。

### 18.2 不要把协议处理放进电流环

CANopen 协议处理有 SDO、PDO、对象字典访问、状态机，这些都不应该进入 TIM1/ADC 电流环 ISR。

### 18.3 位置命令要限幅

我们之前已经遇到位置阶跃导致 `ERROR_SPINOUT_DETECTED` 的情况。CANopen 接入后如果主站直接写一个很远的目标位置，也会触发类似问题。

所以位置模式建议：

```text
先同步当前位置
再使用 trap trajectory
限制 velocity / acceleration / current
```

### 18.4 对象字典线程安全

SDO 和 PDO 可能在不同调度上下文访问 OD 变量。CANopenNode 提供 `CO_LOCK_OD()` / `CO_UNLOCK_OD()` 宏，需要在 STM32G4 适配层里认真实现。

### 18.5 NVM 保存还没真正完成

当前 ODrive G4 移植里的 NVM 仍有 stub 历史。CANopen 标准对象 0x1010 / 0x1011 后面若要真正保存参数，需要先完成 Flash/NVM 参数保存。

## 19. 最小可用目标

对当前项目而言，第一版 CANopenNode 不追求完整 CiA402 一致性测试，先追求可控、可调、可观测。

第一版完成后应满足：

```text
1. 节点上电发 Boot-up
2. 周期发 Heartbeat
3. 主站可以 SDO 读取设备信息
4. 主站可以 SDO 读取 ODrive 状态和错误
5. 主站可以通过 Controlword 清错误和使能
6. 主站可以设置位置 / 速度 / 力矩目标
7. TPDO 周期回传位置、速度、电流、状态字
8. 故障时能进入 CiA402 fault 状态并发 EMCY
```

这套目标达到后，再考虑：

```text
EDS/XDD 正式生成
动态 PDO mapping
参数保存
LSS
一致性测试
多轴扩展
```

## 20. 一句话总结

CANopenNode 是一个成熟的 CANopen 协议核心，但它不是现成的电机驱动固件。

对我们来说，它负责“CANopen 协议怎么说话”；我们要补的是“STM32G4 FDCAN 怎么收发”和“CANopen 对象怎么变成 ODrive 电机控制动作”。
