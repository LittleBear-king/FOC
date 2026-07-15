# CANopenNode Porting And Usage Guide

## 0. Import Status

Read this first for the concept overview:

```text
docs/ODrive_G4_Porting/canopen_node_overview.md
```

2026-07-02 import status:

- Source: https://github.com/CANopenNode/CANopenNode
- Download method: GitHub codeload zip, because shallow `git clone` was reset by network.
- Local path: `Middlewares/Third_Party/CANopenNode/`
- License: Apache-2.0, see `Middlewares/Third_Party/CANopenNode/LICENSE`.
- Build status: downloaded only, not yet added to `CMakeLists.txt`.
- Config status: CANopenNode macros are reserved in `Odriver/Port/Configuration/odrive_g4_config.h`, with `ODRIVE_G4_ENABLE_CANOPEN_NODE` defaulting to `0`.
- Next step: add the STM32G4 FDCAN driver adapter and minimal OD files behind `ODRIVE_G4_ENABLE_CANOPEN_NODE`.

本文档说明如何在当前 STM32G4 ODrive 移植工程中接入开源 CANopen 栈，并通过扩展帧控制电机。

当前建议方案：

- 协议栈：CANopenNode
- 底层外设：STM32G4 FDCAN1
- CAN 帧格式：Classic CAN 数据帧，29-bit 扩展 ID
- 电机控制对象：复用当前 ODrive `Axis` / `Controller` / `Motor` / `Encoder`
- 实时策略：CANopen 在 1ms 后台任务中运行，不进入电流环中断

## 1. 重要结论

CANopen 标准预定义连接集默认使用 11-bit 标准帧，例如：

```text
NMT       0x000
TPDO1     0x180 + node_id
RPDO1     0x200 + node_id
SDO tx    0x580 + node_id
SDO rx    0x600 + node_id
Heartbeat 0x700 + node_id
```

如果本项目要求使用 29-bit 扩展帧，则需要把它当成：

```text
CANopenNode 协议栈 + 自定义 29-bit COB-ID 映射
```

这通常可以工作，但不是所有标准 CANopen 主站都默认支持这种配置。主站必须能配置 29-bit COB-ID，且 EDS/DCF 或上位机配置必须和固件中的 COB-ID 完全一致。

## 2. 为什么选择 CANopenNode

相对 CanFestival，当前项目更适合 CANopenNode：

- CANopenNode 仍然活跃，结构更现代。
- 使用 ANSI C，适合 STM32 裸机/FreeRTOS。
- 硬件驱动层和协议层分离，便于接 STM32G4 FDCAN。
- 对象字典、SDO、PDO、NMT、Heartbeat、EMCY、SYNC、LSS 等模块完整。
- Apache-2.0 许可证对固件集成更友好。
- 后续如果要逐步完善 CiA402，CANopenNode 的结构更容易扩展。

项目资料：

- CANopenNode: https://github.com/CANopenNode/CANopenNode
- CANopenNode documentation: https://canopennode.github.io/CANopenNode/

## 3. 当前工程现状

当前工程已经具备几块基础：

```text
App/Protocol/CANopen/Inc/co_core.h
App/Protocol/CANopen/Src/co_core.c
```

这是之前自研的最小 CANopen 核心。

ODrive 原始 CAN 框架也存在：

```text
Odriver/communication/can/odrive_can.hpp
Odriver/communication/can/odrive_can.cpp
Odriver/communication/can/can_simple.hpp
Odriver/communication/can/can_simple.cpp
Odriver/communication/can/can_helpers.hpp
Odriver/communication/can/canbus.hpp
```

但当前 G4 端口实际编译的是：

```text
Odriver/Port/can_stub.cpp
```

这个文件里的发送、订阅、启动函数目前基本都是 stub，不能真正收发 CAN。

所以 CANopenNode 移植不是简单替换一个文件，而是要完成三层连接：

```text
STM32G4 FDCAN driver
        ↓
CANopenNode driver/adaptation layer
        ↓
ODrive motor-control application bridge
```

## 4. 推荐目录结构

建议新增：

```text
Middlewares/Third_Party/CANopenNode/
Odriver/Port/CANopen/canopen_node_g4.hpp
Odriver/Port/CANopen/canopen_node_g4.cpp
Odriver/communication/canopen/odrive_canopen_app.hpp
Odriver/communication/canopen/odrive_canopen_app.cpp
Odriver/communication/canopen/odrive_canopen_od.h
Odriver/communication/canopen/odrive_canopen_od.c
```

其中：

- `canopen_node_g4.*`：只处理 CANopenNode 和 STM32G4 FDCAN 的接口。
- `odrive_canopen_app.*`：只处理 CANopen 对象和 ODrive 控制变量之间的映射。
- `odrive_canopen_od.*`：对象字典，建议由 CANopenEditor 生成后再少量手工修正。

不要把电机控制逻辑写进 FDCAN 驱动层。

## 5. 配置宏

建议所有 CANopen 移植配置集中到：

```text
Odriver/Port/Configuration/odrive_g4_config.h
```

建议新增：

```c
#define ODRIVE_G4_ENABLE_CANOPEN_NODE        1
#define ODRIVE_G4_CANOPEN_NODE_ID            1
#define ODRIVE_G4_CANOPEN_BAUDRATE           1000000UL
#define ODRIVE_G4_CANOPEN_HEARTBEAT_MS       1000U
#define ODRIVE_G4_CANOPEN_TPDO_PERIOD_MS     10U
#define ODRIVE_G4_CANOPEN_USE_EXTENDED_ID    1
#define ODRIVE_G4_CANOPEN_ENABLE_CIA402      1
#define ODRIVE_G4_CANOPEN_ENABLE_DEBUG_OD    1
```

建议调试阶段使用 1Mbps。正式产品可以根据总线长度、节点数量和线缆质量改成 500kbps 或 250kbps。

## 6. FDCAN 硬件配置

CANopenNode 使用 Classic CAN 8 字节帧即可，不需要 CAN FD 数据段。

STM32G4 FDCAN 需要确认：

```c
TxHeader.IdType = FDCAN_EXTENDED_ID;
TxHeader.TxFrameType = FDCAN_DATA_FRAME;
TxHeader.DataLength = FDCAN_DLC_BYTES_8;
TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
```

接收滤波器应接受扩展帧：

```c
sFilterConfig.IdType = FDCAN_EXTENDED_ID;
sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
sFilterConfig.FilterID1 = 0x00000000U;
sFilterConfig.FilterID2 = 0x1FFFFFFFU;
```

调试阶段可以全接收。稳定后再缩小范围。

中断建议：

```c
HAL_FDCAN_ActivateNotification(
    &hfdcan1,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
    FDCAN_IT_BUS_OFF |
    FDCAN_IT_ERROR_WARNING |
    FDCAN_IT_ERROR_PASSIVE,
    0);
```

ISR 中只做入队，不做复杂协议处理。

## 7. 扩展帧 COB-ID 设计

标准 CANopen COB-ID 是 11-bit。为了使用扩展帧，需要定义一套固定 29-bit COB-ID。

建议先采用简单、可读、便于过滤的规则：

```text
0x18FF0000 | function_code | node_id
```

例如：

```text
NMT       0x18FF0000
SYNC      0x18FF0080
EMCY      0x18FF0800 | node_id
TPDO1     0x18FF1800 | node_id
RPDO1     0x18FF2000 | node_id
SDO tx    0x18FF5800 | node_id
SDO rx    0x18FF6000 | node_id
Heartbeat 0x18FF7000 | node_id
```

示例，`node_id = 1`：

```text
Heartbeat 0x18FF7001
SDO rx    0x18FF6001
SDO tx    0x18FF5801
RPDO1     0x18FF2001
TPDO1     0x18FF1801
EMCY      0x18FF0801
```

如果主站支持 CANopen 对象字典中的 29-bit COB-ID 标志位，也可以使用 CiA 301 的 COB-ID 通信参数方式配置。但调试阶段建议固件和上位机先写死同一套 ID，减少变量。

## 8. CANopenNode 驱动层职责

`Odriver/Port/CANopen/canopen_node_g4.cpp` 负责：

- 初始化 FDCAN。
- 初始化 CANopenNode 的 CAN module。
- 配置 RX 过滤器。
- 把 FDCAN RX 帧转换为 CANopenNode RX buffer。
- 把 CANopenNode TX buffer 转成 FDCAN 发送。
- 维护总线错误状态。
- 提供 1ms tick。

不要在这个层访问：

```text
axes[0]
motors[0]
encoders[0]
controllers[0]
```

驱动层应该只关心 CAN 帧。

## 9. 接收队列策略

FDCAN RX FIFO0 中断中：

```text
1. HAL_FDCAN_GetRxMessage()
2. 转成内部 can frame
3. 放入 ring buffer
4. 退出中断
```

后台任务中：

```text
1. 从 ring buffer 取帧
2. 交给 CANopenNode 处理
3. 调用 CANopenNode process 函数
4. 执行 ODrive 应用层同步
```

这样可以避免 CAN 中断抢占电流环太久。

## 10. 调度位置

不要把 CANopen 放进：

```text
ControlLoop_IRQHandler()
Motor::current_meas_cb()
FieldOrientedController::update()
```

推荐放在：

```text
Odriver/Port/Board/board.cpp
odrive_background_task_1ms()
```

伪代码：

```cpp
void odrive_background_task_1ms(void)
{
    ...
#if ODRIVE_G4_ENABLE_CANOPEN_NODE
    odrive_canopen_process_1ms();
#endif
}
```

CANopen 的周期任务建议：

```text
Heartbeat: 1000 ms
TPDO1:     10 ms
TPDO2:     20 ms
TPDO error/status: 50 ms
SDO:       来帧即处理
RPDO:      来帧即更新目标变量
```

## 11. 最小对象字典

第一版对象字典只做能调试和能控制电机的最小集合。

### 11.1 CiA 301 基础对象

```text
0x1000:00 Device Type                 RO U32
0x1001:00 Error Register              RO U8
0x1017:00 Producer Heartbeat Time     RW U16
0x1018:01 Vendor ID                   RO U32
0x1018:02 Product Code                RO U32
0x1018:03 Revision Number             RO U32
0x1018:04 Serial Number               RO U32
```

### 11.2 CiA 402 驱动对象

```text
0x6040:00 Controlword                 RW U16
0x6041:00 Statusword                  RO U16
0x6060:00 Modes of Operation          RW I8
0x6061:00 Modes of Operation Display  RO I8
0x6064:00 Position Actual Value       RO I32
0x606C:00 Velocity Actual Value       RO I32
0x6071:00 Target Torque               RW I16
0x6077:00 Torque Actual Value         RO I16
0x607A:00 Target Position             RW I32
0x60FF:00 Target Velocity             RW I32
```

建议定标：

```text
position unit: turn * 1000000
velocity unit: turn/s * 1000000
torque unit:   Nm * 1000 或 Iq A * 1000
```

调试阶段也可以临时增加 float 对象，但正式 CANopen/CiA402 更推荐整数定标。

### 11.3 ODrive 调试对象

建议放在 manufacturer-specific 区间：

```text
0x2000:00 axis_error                  RO U32
0x2001:00 motor_error                 RO U32
0x2002:00 encoder_error               RO U32
0x2003:00 controller_error            RO U32
0x2004:00 current_state               RO U32
0x2005:00 requested_state             RW U32
0x2010:00 pos_estimate                RO I32
0x2011:00 vel_estimate                RO I32
0x2012:00 iq_measured                 RO I32
0x2013:00 iq_setpoint                 RO I32
0x2014:00 vbus_voltage                RO U32
0x2015:00 canopen_debug_counter       RO U32
```

正式版本可通过宏关闭：

```c
#define ODRIVE_G4_CANOPEN_ENABLE_DEBUG_OD 0
```

## 12. ODrive 应用层映射

`Odriver/communication/canopen/odrive_canopen_app.cpp` 负责把对象字典变量同步到 ODrive。

### 12.1 Controlword

建议先实现最小 CiA402 行为：

```text
bit 0: switch on
bit 1: enable voltage
bit 2: quick stop
bit 3: enable operation
bit 7: fault reset
```

映射：

```text
fault reset:
    odrv.clear_errors()

enable operation:
    axes[0].requested_state_ = AXIS_STATE_CLOSED_LOOP_CONTROL

disable operation:
    axes[0].requested_state_ = AXIS_STATE_IDLE

quick stop:
    axes[0].requested_state_ = AXIS_STATE_IDLE
```

进入闭环前必须检查：

```text
motors[0].is_calibrated_ == true
encoders[0].is_ready_ == true
axes[0].error_ == ERROR_NONE
motors[0].error_ == ERROR_NONE
encoders[0].error_ == ERROR_NONE
controllers[0].error_ == ERROR_NONE
```

如果不满足，不允许进入 operation enabled。

### 12.2 Modes of Operation

建议先支持：

```text
1   Profile Position
3   Profile Velocity
4   Profile Torque
8   Cyclic Synchronous Position, 可后续
9   Cyclic Synchronous Velocity, 可后续
10  Cyclic Synchronous Torque, 可后续
```

初期映射：

```cpp
Profile Position:
    controller.config.control_mode = CONTROL_MODE_POSITION_CONTROL;
    controller.config.input_mode = INPUT_MODE_TRAP_TRAJ;

Profile Velocity:
    controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL;
    controller.config.input_mode = INPUT_MODE_VEL_RAMP;

Profile Torque:
    controller.config.control_mode = CONTROL_MODE_TORQUE_CONTROL;
    controller.config.input_mode = INPUT_MODE_TORQUE_RAMP;
```

如果要直接实时控制，也可以改用：

```cpp
INPUT_MODE_PASSTHROUGH
```

但调试阶段建议优先用 ramp 或 trap trajectory，避免目标阶跃触发 `ERROR_SPINOUT_DETECTED`。

### 12.3 Target Position

非常重要：不要直接写：

```cpp
axes[0].controller_.input_pos_ = target;
```

应调用：

```cpp
axes[0].controller_.set_input_pos(target_turns);
```

原因是 `INPUT_MODE_TRAP_TRAJ` 依赖 `input_pos_updated_` 标志触发轨迹规划。如果直接改成员变量，电机可能不动。

### 12.4 Target Velocity

```cpp
axes[0].controller_.input_vel_ = target_vel_turns_per_sec;
```

注意当前 KTH7824 装在转子轴上。ODrive 内部位置/速度单位都是转子轴。

如果上位机想控制减速器输出轴：

```text
rotor_velocity = output_velocity * reducer_ratio
output_velocity = rotor_velocity / reducer_ratio
```

当前减速比为 1:9 时：

```text
rotor turns/s = output turns/s * 9
```

### 12.5 Target Torque

如果使用 ODrive 默认转矩单位：

```cpp
axes[0].controller_.input_torque_ = target_torque_Nm;
```

ODrive 再通过：

```text
Iq = torque / torque_constant
```

转换为电流指令。

如果上位机更习惯直接给电流，也可以在 manufacturer-specific 对象中增加：

```text
0x2100 target_iq_mA
```

但正式 CiA402 建议仍保留 `0x6071 Target Torque`。

## 13. PDO 设计

第一版建议固定 PDO，不急着实现动态映射。

### 13.1 RPDO1：控制命令

```text
COB-ID: 0x18FF2000 | node_id
DLC: 8

byte 0..1  controlword      U16
byte 2     mode             I8
byte 3     command_flags    U8
byte 4..7  target           I32
```

`target` 根据 mode 解释：

```text
Profile Position: target position, turns * 1000000
Profile Velocity: target velocity, turns/s * 1000000
Profile Torque:   target torque, Nm * 1000
```

### 13.2 TPDO1：状态反馈

```text
COB-ID: 0x18FF1800 | node_id
DLC: 8

byte 0..1  statusword       U16
byte 2     mode_display     I8
byte 3     axis_state       U8
byte 4..7  actual_position  I32
```

### 13.3 TPDO2：速度和电流

```text
COB-ID: 0x18FF2800 | node_id
DLC: 8

byte 0..3  actual_velocity  I32
byte 4..7  iq_measured      I32
```

### 13.4 TPDO3：错误

```text
COB-ID: 0x18FF3800 | node_id
DLC: 8

byte 0..3  axis_error       U32
byte 4..7  controller_error U32
```

## 14. Statusword 建议映射

第一版可以这样生成 `0x6041 Statusword`：

```text
bit 0 ready to switch on
bit 1 switched on
bit 2 operation enabled
bit 3 fault
bit 5 quick stop
bit 6 switch on disabled
bit 10 target reached
bit 12 set-point acknowledge
```

建议逻辑：

```text
有任何 axis/motor/encoder/controller 错误:
    fault = 1

current_state == CLOSED_LOOP_CONTROL:
    operation enabled = 1

current_state == IDLE 且无错误:
    switch on disabled = 1

abs(pos_setpoint - pos_estimate) < threshold 且 abs(vel_estimate) < threshold:
    target reached = 1
```

## 15. EMCY 错误映射

当错误从无到有时发送 EMCY：

```text
COB-ID: 0x18FF0800 | node_id
DLC: 8
byte 0..1 CANopen error code
byte 2    error register
byte 3..7 manufacturer-specific data
```

建议映射：

```text
axis_error != 0:
    error code 0xFF00

motor_error current limit / modulation / phase:
    error code 0x2310

encoder_error:
    error code 0x7300

dc bus over/under voltage:
    error code 0x3210 / 0x3220
```

manufacturer data 可以放：

```text
byte 3..6 original ODrive error bits low 32-bit
byte 7    axis state
```

## 16. 使用流程

### 16.1 上电后期望现象

上电后，节点应发送 heartbeat：

```text
ID:   0x18FF7001
DLC:  1
DATA: 0x7F 或 0x05
```

其中：

```text
0x7F = Pre-operational
0x05 = Operational
```

调试阶段建议上电先进入 Pre-operational，收到 NMT Start 后进入 Operational。

### 16.2 NMT Start

主站发送：

```text
ID:   0x18FF0000
DLC:  2
DATA: 01 01
```

含义：

```text
0x01 = start remote node
0x01 = node id
```

### 16.3 SDO 读 Device Type

主站发送到 SDO rx：

```text
ID:   0x18FF6001
DLC:  8
DATA: 40 00 10 00 00 00 00 00
```

节点回复 SDO tx：

```text
ID:   0x18FF5801
DLC:  8
DATA: 43 00 10 00 xx xx xx xx
```

### 16.4 SDO 写 Mode of Operation

例如设置 Profile Position，`0x6060 = 1`：

```text
ID:   0x18FF6001
DLC:  8
DATA: 2F 60 60 00 01 00 00 00
```

节点回复：

```text
ID:   0x18FF5801
DLC:  8
DATA: 60 60 60 00 00 00 00 00
```

### 16.5 SDO 写 Target Position

如果位置定标为 `turns * 1000000`，目标为 `0.1 turn`：

```text
target = 100000 = 0x000186A0
```

SDO download：

```text
ID:   0x18FF6001
DLC:  8
DATA: 23 7A 60 00 A0 86 01 00
```

### 16.6 Enable Operation

典型 CiA402 使能序列：

```text
0x6040 = 0x0006
0x6040 = 0x0007
0x6040 = 0x000F
```

如果电机、编码器、控制器都 ready，第三步后应进入：

```text
Axis::AXIS_STATE_CLOSED_LOOP_CONTROL
```

否则进入 fault，并通过 statusword/EMCY 报错。

### 16.7 RPDO 控制位置

进入 Operational 后，可以用 RPDO1 下发控制：

```text
ID:   0x18FF2001
DLC:  8
DATA:
  byte 0..1 controlword
  byte 2    mode
  byte 3    flags
  byte 4..7 target
```

例如：

```text
controlword = 0x000F
mode        = 1
target      = 0.1 turn = 100000
```

小端数据：

```text
0F 00 01 00 A0 86 01 00
```

## 17. 电机控制安全流程

调试时不要一上来就用 CANopen 发大位置阶跃。

推荐流程：

```text
1. 本地确认电机已完成 motor calibration。
2. 本地确认 KTH7824 encoder offset calibration 已完成。
3. 本地确认速度环/位置环可小步运行。
4. CANopen 上电只读状态，不使能电机。
5. SDO 读错误、位置、速度。
6. 设置 mode。
7. target position 设置为当前位置。
8. enable operation。
9. 小步进 0.01 turn。
10. 再逐步增加到 0.05 / 0.1 turn。
```

进入位置模式前应同步目标：

```cpp
axes[0].controller_.set_input_pos(encoders[0].pos_estimate_);
```

如果直接给大位置阶跃，可能触发：

```text
ERROR_SPINOUT_DETECTED
ERROR_OVERSPEED
ERROR_CURRENT_LIMIT_VIOLATION
```

这不一定代表 CANopen 错，而可能是命令太激进。

## 18. 验证计划

### 18.1 编译验证

加入 CANopenNode 后先只编译：

```powershell
cmake --build Build\Debug
```

关注：

```text
Flash 是否超 112KB
RAM 是否超 32KB
FreeRTOS heap 是否还够
```

STM32G431 资源紧，CANopenNode 不能一次打开所有模块。

### 18.2 裸 CAN 验证

先不跑 CANopen，只验证 FDCAN：

```text
1. 主站发扩展帧 0x18FF1234。
2. 板子 RX 计数增加。
3. 板子回扩展帧 0x18FF1235。
4. CAN 分析仪能看到。
```

### 18.3 Heartbeat 验证

期望周期看到：

```text
0x18FF7001
```

### 18.4 SDO 验证

先读：

```text
0x1000 Device Type
0x1001 Error Register
0x6041 Statusword
0x6064 Position Actual Value
```

再写：

```text
0x6060 Modes of Operation
0x607A Target Position
0x6040 Controlword
```

### 18.5 PDO 验证

先验证 RPDO 改变量，不使能电机：

```text
RPDO target position 改变
OD target_position 变量改变
controller input_pos 被正确更新
```

再使能电机，小步运行。

## 19. 常见问题

### 19.1 主站看不到节点

检查：

```text
主站是否监听扩展帧
FDCAN 是否使用 FDCAN_EXTENDED_ID
波特率是否一致
终端电阻是否存在
CANH/CANL 是否反接
过滤器是否拒收扩展帧
```

### 19.2 有 Heartbeat，但 SDO 不回复

检查：

```text
SDO rx COB-ID 是否是 0x18FF6000 | node_id
SDO tx COB-ID 是否是 0x18FF5800 | node_id
主站是否按扩展帧发送
节点是否处于 Pre-operational 或 Operational
对象字典是否包含该 index/subindex
```

### 19.3 写 Target Position 后电机不动

检查：

```text
是否已经 enable operation
axis current_state 是否 CLOSED_LOOP_CONTROL
control mode 是否 POSITION_CONTROL
input mode 是否 TRAP_TRAJ 或 PASSTHROUGH
是否调用 controller_.set_input_pos()
trajectory_done_ 是否仍为 true
input_pos_updated_ 是否被触发
```

如果直接写 `input_pos_` 成员，`TRAP_TRAJ` 可能不会规划轨迹。

### 19.4 一使能就报 SPINOUT

检查：

```text
目标位置是否等于当前位置
pos_gain / vel_gain 是否过大
encoder offset 是否重新校准
encoder direction 是否正确
pole_pairs 是否正确
相序是否正确
```

先用小步进和低增益：

```cpp
pos_gain = 1.0f;
vel_gain = 0.01f;
vel_integrator_gain = 0.0f;
```

### 19.5 位置单位不对

当前 KTH7824 在转子轴上，所以 ODrive 内部是转子轴单位。

如果外部系统要输出轴单位，需要做减速比换算：

```text
rotor_pos = output_pos * 9
rotor_vel = output_vel * 9
```

反馈给主站时也可以选择反馈输出轴：

```text
output_pos = rotor_pos / 9
output_vel = rotor_vel / 9
```

建议在对象字典中明确区分：

```text
0x6064 Position Actual Value       默认转子轴
0x2200 Output Position Actual      可选输出轴
```

## 20. 实施顺序建议

不要一次完成所有功能。推荐顺序：

```text
Phase 1: 引入 CANopenNode，能编译。
Phase 2: FDCAN 扩展帧裸收发。
Phase 3: Heartbeat 扩展帧。
Phase 4: SDO 读 0x1000 / 0x6041 / 0x6064。
Phase 5: SDO 写 0x6060 / 0x607A / 0x6040。
Phase 6: RPDO1 控制目标值。
Phase 7: TPDO1/2 状态反馈。
Phase 8: 简化 CiA402 状态机。
Phase 9: 电机小步位置控制。
Phase 10: 速度/转矩模式和错误恢复。
```

每完成一个 Phase 都应保留可验证现象，不要直接跳到电机闭环控制。

## 21. 和现有 ODrive CANSimple 的关系

ODrive 自带 CANSimple 协议已经存在于：

```text
Odriver/communication/can/can_simple.cpp
```

但它不是 CANopen，也不是 CiA402。

后续有两个选择：

1. 保留 CANSimple，用于 ODrive 调试。
2. 关闭 CANSimple，只使用 CANopenNode。

资源有限时建议只启用 CANopenNode，避免两个协议同时占用 FDCAN 和 Flash/RAM。

如果需要共存，必须在 FDCAN RX 分发层按 ID 范围区分：

```text
CANopenNode 扩展 ID: 0x18FFxxxx
ODrive CANSimple:    另一个 ID 范围
```

## 22. 最终验收标准

CANopenNode 移植完成后，应满足：

```text
1. 上电后扩展帧 Heartbeat 稳定发送。
2. NMT Start/Stop 能改变节点状态。
3. SDO 能读写基础对象。
4. Statusword 能反映 ODrive 错误和闭环状态。
5. Controlword 能清错、使能、停机。
6. Profile Position 模式能小步移动。
7. Profile Velocity 模式能稳定限速运行。
8. Profile Torque 模式能限流运行。
9. 电机错误会触发 EMCY。
10. 主站掉线或 quick stop 时电机能安全回到 IDLE。
```

达到这些以后，再考虑：

```text
动态 PDO 映射
SYNC 同步控制
CSP/CSV/CST 周期同步模式
完整 EDS/DCF
LSS 节点 ID/波特率配置
```
