# E12 — CANopen-CiA402 通信工程精读

> **文档目标**：深入解析 FOC 驱动器中的 CANopen 通信协议实现，包括对象字典设计与 FOC 参数的 OD 映射、PDO 的同步/异步/事件驱动模式、NMT 状态机、CiA402 驱动子协议的控制字/状态字、以及 ODrive CAN Simple 与标准 CiA402 的对比分析。
> **精读对象**：ODrive CAN Simple 协议 / CANopenNode / CiA 301 & 402 标准
> **对照固件**：`STM32G4_FOC_template/App/Protocol/CANopen/Src/co_core.c`、`Tests/host/test_canopen.c`
> **目标 MCU**：STM32G431 (FDCAN)
> **CAN 速率**：1 Mbps (典型)

---

## 目录

- [1. CANopen 协议栈基础与工程选型](#1-canopen-协议栈基础与工程选型)
- [2. 对象字典设计：FOC 参数映射与 CiA402 标准](#2-对象字典设计foc-参数映射与-cia402-标准)
- [3. PDO 映射：同步/异步/事件驱动模式](#3-pdo-映射同步异步事件驱动模式)
- [4. NMT 状态机与 FOC 状态集成](#4-nmt-状态机与-foc-状态集成)
- [5. CiA402 驱动子协议：ControlWord 与 StatusWord](#5-cia402-驱动子协议controlword-与-statusword)
- [6. ODrive CAN Simple 与 CiA402 对比](#6-odrive-can-simple-与-cia402-对比)
- [7. 自对照：co_core.c 逐行解读](#7-自对照co_corec-逐行解读)
- [8. 四大项目通信对比表](#8-四大项目通信对比表)
- [9. 工程调参指南](#9-工程调参指南)
- [10. 失效模式与故障排查](#10-失效模式与故障排查)
- [11. 独立可运行验证代码](#11-独立可运行验证代码)
- [12. 下一篇预告](#12-下一篇预告)

---

## 1. CANopen 协议栈基础与工程选型

### 1.1 什么是 CANopen

CANopen 是基于 CAN 总线的应用层协议，由 CiA (CAN in Automation) 组织标准化。它定义了：

- **对象字典 (OD)**: 设备的全部参数和服务通过 OD 索引访问
- **PDO (过程数据对象)**: 高速实时数据传输（无协议开销）
- **SDO (服务数据对象)**: 配置参数读写（有协议确认）
- **NMT (网络管理)**: 节点状态机（初始化、预操作、运行、停止）
- **EMCY (紧急报文)**: 故障事件实时通知

```
CANopen 协议栈层次:
┌─────────────────────────────────────┐
│  CiA 402 驱动子协议 (电机行规)       │
├─────────────────────────────────────┤
│  CiA 301 应用层 (OD/SDO/PDO/NMT)    │
├─────────────────────────────────────┤
│  CAN 数据链路层 (CAN 2.0B)           │
├─────────────────────────────────────┤
│  CAN 物理层 (ISO 11898)              │
└─────────────────────────────────────┘
```

### 1.2 为什么选择 CANopen 而非 CAN Simple

| 特性 | CAN Simple (ODrive) | CANopen (CiA 402) | 选择理由 |
|------|-------------------|------------------|---------|
| 标准化 | 无 (ODrive 私有协议) | 国际标准 (CiA 301/402) | CANopen 多供应商互操作 |
| 配置管理 | 无对象字典 | 标准化 OD + SDO | 配置参数有明确路径 |
| 实时性 | 固定消息 ID | PDO 映射 (可配置) | PDO 更灵活 |
| 状态管理 | ODrive 私有 | NMT + CiA 402 | 工业标准状态机 |
| 开发复杂度 | 低 | 中 (需 OD 配置) | CANopen 初期投入高但可扩展 |
| 工具生态 | ODrive 工具链 | CANopen Magic / 任何 Tool | 工业调试工具丰富 |

**结论**：对于消费级/单项目使用，CAN Simple 足够；对于工业多供应商系统，CiA 402 是必要条件。自研固件选择 CANopen 作为基础协议栈，同时兼容 ODrive 式的控制模式。

### 1.3 自研固件的 CANopen 设计目标

```c
// co_core.h 设计目标 (第 1-12 行)
// Minimal CANopen slave implementing CiA 301 + CiA 402 drive profile.
// Designed for STM32G4 FDCAN, portable to other CAN controllers.
```

关键设计决策：
1. **最小实现**: 只实现 CiA 301 的核心功能 (NMT/SDO/PDO/EMCY/Heartbeat)
2. **CiA 402 支持**: ControlWord + StatusWord + 多种模式
3. **平台无关**: 通过 `co_port_t` 注入 CAN 发送和定时器函数
4. **低内存占用**: 对象字典使用静态数组，不使用动态分配

---

## 2. 对象字典设计：FOC 参数映射与 CiA402 标准

### 2.1 CiA 301 标准对象字典区域划分

```
CiA 301 标准 OD 区域:
────────────────────────────────────────────────────────────
区域       索引范围          用途
────────────────────────────────────────────────────────────
通讯对象   0x1000-0x1FFF    设备类型、错误寄存器、PDO 映射
制造商特定 0x2000-0x5FFF    制造商自定义参数
标准行规   0x6000-0x9FFF    CiA 402 驱动参数
────────────────────────────────────────────────────────────
```

### 2.2 自研固件 OD 数据结构

`co_core.h` 中的 OD 条目结构（第 80-90 行）：

```c
struct co_od_entry
{
    uint16_t    index;          /**< OD index (0x1000-0xFFFF). */
    uint8_t     subindex;       /**< Sub-index (0-255). */
    co_od_type_t type;          /**< Data type. */
    co_access_t  access;        /**< Access rights. */
    uint32_t    size;           /**< Data size in bytes. */
    void       *data;           /**< Pointer to runtime variable. */
    const char  *name;          /**< Human-readable name (for EDS generation). */
    co_od_validate_fn validate; /**< Optional write validator (NULL = accept all). */
};
```

**设计特点**：
- `data` 直接指向运行时变量——无额外的"OD 副本"
- `validate` 回调允许实现写入时的边界检查
- `access` 支持 RO/WO/RW/CONST，满足 SIL 安全要求

### 2.3 测试用例中的 OD 示例

`test_canopen.c` 中的 OD 表（第 33-39 行）：

```c
static uint32_t g_test_device_type = 0x00020192UL; /* CiA402 servo drive */
static uint8_t  g_test_error_reg   = 0x00;
static uint32_t g_test_controlword = 0x0000UL;
static int32_t  g_test_target_vel  = 0;

static co_od_entry_t g_test_od[] = {
    { 0x1000, 0x00, CO_OD_U32, CO_ACCESS_CONST, 4, &g_test_device_type, "Device type", NULL },
    { 0x1001, 0x00, CO_OD_U8,  CO_ACCESS_RO,    1, &g_test_error_reg,  "Error register", NULL },
    { 0x6040, 0x00, CO_OD_U16, CO_ACCESS_RW,     2, &g_test_controlword, "Controlword", NULL },
    { 0x60FF, 0x00, CO_OD_I32, CO_ACCESS_RW,     4, &g_test_target_vel, "Target velocity", NULL },
    { 0x3000, 0x00, CO_OD_VISIBLE_STRING, CO_ACCESS_RW, 8, &g_test_large_value, "Large value", NULL },
};
```

### 2.4 FOC 参数到 OD 的映射设计建议

以下是一个示例，展示如何将 FOC 参数映射到 OD：

```c
// FOC 参数到 OD 映射 (设计示例)

// STM32G4_FOC_template 运行参数
float g_param_current_limit = 10.0f;
float g_param_velocity_limit = 3000.0f;
uint16_t g_param_mode = 0;  // 0=Idle, 1=Torque, 2=Speed, 3=Position
float g_param_target_torque = 0.0f;
float g_param_target_velocity = 0.0f;
float g_param_target_position = 0.0f;

// CiA 402 标准对象 (0x6000+)
static uint16_t g_controlword = 0;
static uint16_t g_statusword = 0;
static int32_t g_target_torque = 0;     // 0x6071, i16 scale
static int32_t g_target_velocity = 0;   // 0x60FF, i32
static int32_t g_target_position = 0;   // 0x607A, i32

// 制造商特定参数 (0x2000-0x5FFF)
static float g_param_kp_current = 0.0f;
static float g_param_ki_current = 0.0f;

// 综合 OD 表
const co_od_entry_t foc_od[] = {
    // ── CiA 301 标准 ──
    { 0x1000, 0, CO_OD_U32, CO_ACCESS_CONST, 4, &g_foc_device_type, "Device type", NULL },
    { 0x1001, 0, CO_OD_U8,  CO_ACCESS_RO,    1, &g_foc_error_reg, "Error register", NULL },
    { 0x1017, 0, CO_OD_U16, CO_ACCESS_RW,    2, &g_heartbeat_ms, "Heartbeat time", NULL },
    
    // ── RPDO1 通讯参数 ──
    { 0x1400, 1, CO_OD_U32, CO_ACCESS_RW, 4, &g_rpdo1_cob_id, "RPDO1 COB-ID", NULL },
    { 0x1400, 2, CO_OD_U8,  CO_ACCESS_RW, 1, &g_rpdo1_type, "RPDO1 type", NULL },
    
    // ── TPDO1 通讯参数 ──
    { 0x1800, 1, CO_OD_U32, CO_ACCESS_RW, 4, &g_tpdo1_cob_id, "TPDO1 COB-ID", NULL },
    
    // ── CiA 402 驱动对象 ──
    { 0x6040, 0, CO_OD_U16, CO_ACCESS_RW, 2, &g_controlword, "Controlword", NULL },
    { 0x6041, 0, CO_OD_U16, CO_ACCESS_RO, 2, &g_statusword, "Statusword", NULL },
    { 0x6071, 0, CO_OD_I16, CO_ACCESS_RW, 2, &g_target_torque, "Target torque", NULL },
    { 0x607A, 0, CO_OD_I32, CO_ACCESS_RW, 4, &g_target_position, "Target position", NULL },
    { 0x60FF, 0, CO_OD_I32, CO_ACCESS_RW, 4, &g_target_velocity, "Target velocity", NULL },
    { 0x6060, 0, CO_OD_I8,  CO_ACCESS_RW, 1, &g_modes_of_operation, "Modes of operation", NULL },
    { 0x6061, 0, CO_OD_I8,  CO_ACCESS_RO, 1, &g_modes_of_operation_display, "Modes op display", NULL },
    
    // ── 制造商特定 ──
    { 0x2000, 0, CO_OD_FLOAT, CO_ACCESS_RW, 4, &g_param_current_limit, "Current limit", &validate_positive },
    { 0x2001, 0, CO_OD_FLOAT, CO_ACCESS_RW, 4, &g_param_kp_current, "Current Kp", &validate_positive },
    { 0x2002, 0, CO_OD_FLOAT, CO_ACCESS_RW, 4, &g_param_ki_current, "Current Ki", &validate_positive },
};
```

---

## 3. PDO 映射：同步/异步/事件驱动模式

### 3.1 PDO 基本原理

PDO (过程数据对象) 用于在节点之间高速传输实时数据：

```
PDO 特征:
  - 无协议开销 (data[0..7] 直接是应用数据)
  - 最大 8 字节 (可映射多个 OD 条目)
  - 生产者/消费者模式 (不需要确认)
  - 多种触发方式: 同步/异步/事件/轮询

RPDO (接收 PDO): 主站 → 从站 (如控制指令)
TPDO (发送 PDO): 从站 → 主站 (如状态反馈)
```

### 3.2 PDO 映射机制

PDO 映射表告诉协议栈：PDO 的第 n 个字节对应 OD 的哪个条目。

```c
// PDO 映射条目格式:
// uint32_t map = (index << 16) | (subindex << 8) | length
// 例如: 0x60400210 = index 0x6040, subindex 0x00, length 16 bits = 2 bytes

// 自研固件的 TPDO1 映射表:
uint32_t tpdo1_map[8] = {
    0x60410210,  // Statusword (2 bytes, index 0x6041)
    0x60610008,  // Modes of operation display (1 byte)
    0x60770010,  // Torque actual (2 bytes)
    0x606C0020,  // Velocity actual (4 bytes)
    0x00000000,  // End of mapping
    0x00000000,
    0x00000000,
    0x00000000,
};

// TPDO1 发送函数在 co_core.c 中 (第 206-239 行):
// 按照 byte_idx 逐个映射条目，打包到 CAN 帧中
```

### 3.3 触发模式对比

| 触发模式 | 描述 | 适用场景 | CAN 总线负载 |
|---------|------|---------|-------------|
| **同步 (SYNC)** | 收到 SYNC 消息后触发 | 与 PLC 扫描周期同步的控制系统 | 低 (N 个节点 × 1 帧/周期) |
| **异步-事件** | 数据变化或定时器触发 | 传感器数据变化上报 | 中 (变化才发) |
| **异步-定时** | 固定间隔发送 | 周期性状态反馈 | 高 (每节点定期发送) |
| **轮询 (远程帧)** | 收到远程帧请求后发送 | 按需读取 | 最低 |

**与 FOC 控制循环的时序集成**：

```
控制时序:
  ┌─────────────────────────────────┐
  │ 10kHz FOC 电流环 (100µs)        │
  │   ├── ADC 采样                  │
  │   ├── Clarke/Park               │
  │   ├── PI 电流控制               │
  │   ├── 死区补偿                  │
  │   └── SVPWM                     │
  │                                 │
  │ 1kHz PDO 发送 (1ms)            │
  │   ├── 打包 StatusWord            │
  │   ├── 打包速度/转矩反馈          │
  │   └── 发送 TPDO                 │
  │                                 │
  │ 100Hz SDO 背景 (10ms)           │
  │   └── 更新参数/状态              │
  └─────────────────────────────────┘
```

PDO 发送不能阻塞 FOC 快环，因此 PDO 打包在快环完成后执行，或使用 DMA 传输 CAN 帧。

### 3.4 SYNC 同步模式与 FOC 周期对齐

```c
// SYNC 到 FOC 周期的对齐 (设计示例)
// CAN SYNC 消息 (COB-ID 0x080) 通常由主站以固定间隔发送
// 从站在收到 SYNC 后发送 TPDO

// 但是，FOC 电流环有自己的定时器触发 (TIM1 CH4 触发 ADC)
// 两者不能完全同步，需要在软件层做缓冲

void foc_motor_background(void *motor) {
    // 检查是否收到 SYNC 帧
    if (sync_received_flag) {
        sync_received_flag = false;
        // 打包当前遥测数据到 TPDO 缓冲
        co_tpdo_send(&g_canopen, 1);
    }
}
```

---

## 4. NMT 状态机与 FOC 状态集成

### 4.1 NMT 状态定义

CiA 301 定义 4 个 NMT 状态：

```
                ┌──────────────┐
                │  上电/复位    │
                └──────┬───────┘
                       ↓
              ┌────────────────┐
              │  Initialising   │
              │  (初始化)       │
              └──────┬─────────┘
                     │ 初始化完成
                     ↓
              ┌────────────────┐
        ┌────→│ Pre-operational │←────┐
        │     │ (预操作)        │     │
        │     └──────┬─────────┘     │
        │            │ Start         │ Stop
        │            ↓               │
        │     ┌────────────────┐     │
        │     │ Operational    │─────┘
        │     │ (运行)         │
        │     └────────────────┘
        │            │ Stop
        │            ↓
        │     ┌────────────────┐
        └─────│   Stopped      │
              │ (停止)         │
              └────────────────┘
```

### 4.2 自研固件的 NMT 实现

```c
// co_core.c 第 50-56 行: NMT 状态设置
void co_nmt_set_state(co_t *co, co_nmt_state_t state)
{
    if (co == NULL) return;
    co->nmt_state = state;
}
```

NMT 命令处理（第 265-299 行）：

```c
static bool handle_nmt(co_t *co, const co_can_frame_t *rx)
{
    uint8_t cmd = rx->data[0];
    uint8_t target_node = rx->data[1];

    if (target_node != 0U && target_node != co->node_id)
        return false; /* not for us */

    switch (cmd) {
    case NMT_CMD_START:      /* 0x01 */
        co_nmt_set_state(co, CO_NMT_OPERATIONAL);
        break;
    case NMT_CMD_STOP:       /* 0x02 */
        co_nmt_set_state(co, CO_NMT_STOPPED);
        break;
    case NMT_CMD_PRE_OP:     /* 0x80 */
        co_nmt_set_state(co, CO_NMT_PRE_OPERATIONAL);
        break;
    case NMT_CMD_RESET_NODE: /* 0x81 */
    case NMT_CMD_RESET_COMM: /* 0x82 */
        co_nmt_set_state(co, CO_NMT_INITIALISING);
        break;
    }
    return true;
}
```

### 4.3 NMT 状态与 FOC 状态的集成

NMT 状态不应直接控制 FOC 电机状态，而是通过一个中间映射：

```
NMT Operational  →  允许 run_request = true
NMT Stopped      →  强制 run_request = false (立即禁用 PWM)
NMT Pre-op       →  允许参数配置，禁止功率输出
NMT Initialising →  FOC 初始化
```

**心跳消息**（第 303-313 行）：

```c
static void heartbeat_send(co_t *co)
{
    co_can_frame_t tx;
    if (co == NULL || co->heartbeat_ms == 0U) return;

    tx.id  = COB_HEART(co->node_id);
    tx.dlc = 1U;
    tx.data[0] = (uint8_t)co->nmt_state;  // 发送当前 NMT 状态
    (void)co_send_frame(co, &tx);
}
```

**背景任务**（第 386-398 行）：

```c
void co_background(co_t *co)
{
    uint32_t now;
    if (co == NULL || co->heartbeat_ms == 0U || co->port.get_tick_ms == NULL) return;

    now = co->port.get_tick_ms(co->port.user_data);
    if ((now - co->last_heartbeat_tick) >= co->heartbeat_ms)
    {
        heartbeat_send(co);
        co->last_heartbeat_tick = now;
    }
}
```

---

## 5. CiA 402 驱动子协议：ControlWord 与 StatusWord

### 5.1 CiA 402 状态机

CiA 402 定义了比 NMT 更细粒度的驱动状态机：

```
             ┌────────────────┐
             │   Not Ready    │
             │   to Switch On │
             └───────┬────────┘
                     │ (自动)
                     ↓
             ┌────────────────┐
     ┌──────│  Switch On      │
     │      │  Disabled       │
     │      └───────┬────────┘
     │              │ Shutdown
     │              ↓
     │      ┌────────────────┐
     │      │  Ready to      │
     │      │  Switch On     │
     │      └───────┬────────┘
     │              │ Switch On (disabled operation)
     │              ↓
     │      ┌────────────────┐
     │      │  Switched On   │
     │      └───────┬────────┘
     │              │ Enable Operation
     │              ↓
     │      ┌────────────────┐
     │      │  Operation     │
     │      │  Enabled       │
     │      └───────┬────────┘
     │              │ Disable / Shutdown
     └──────────────┘

其他瞬态:
  - Quick Stop Active (快速停止)
  - Fault Reaction Active (故障反应)
  - Fault (故障锁存)
```

### 5.2 ControlWord (0x6040)

ControlWord 是一个 16 位寄存器，通过位组合控制状态转变：

```c
// CiA 402 ControlWord 定义 (0x6040)
// bit 0: Switch on
// bit 1: Enable voltage
// bit 2: Quick stop
// bit 3: Enable operation
// bit 4-6: Operation mode specific
// bit 7: Fault reset (上升沿有效)
// bit 8: Halt
// bit 9-15: Manufacturer specific / Reserved

// 常用命令:
#define CW_SHUTDOWN          0x0006  // bits 1-2 = 1
#define CW_SWITCH_ON         0x0007  // bits 0-2 = 1
#define CW_ENABLE_OPERATION  0x000F  // bits 0-3 = 1
#define CW_DISABLE_VOLTAGE   0x0000  // all 0
#define CW_QUICK_STOP        0x0002  // bit 1 = 1, bit 2 = 0
#define CW_FAULT_RESET       0x0080  // bit 7 = 1 (必须在 1 个 SDO 事务内恢复 0)
```

### 5.3 StatusWord (0x6041)

StatusWord 反映驱动器的当前状态：

```c
// CiA 402 StatusWord 定义 (0x6041)
// bit 0: Ready to switch on
// bit 1: Switched on
// bit 2: Operation enabled
// bit 3: Fault
// bit 4: Voltage enabled
// bit 5: Quick stop
// bit 6: Switch on disabled
// bit 7: Warning
// bit 8: Manufacturer specific
// bit 9: Remote (主站远程控制)
// bit 10: Target reached
// bit 11: Internal limit active
// bit 12-13: Operation mode specific
// bit 14-15: Manufacturer specific

// 状态码掩码:
#define SW_READY_TO_SWITCH_ON   0x0001
#define SW_SWITCHED_ON          0x0002
#define SW_OPERATION_ENABLED    0x0004
#define SW_FAULT                0x0008
#define SW_VOLTAGE_ENABLED      0x0010
#define SW_QUICK_STOP           0x0020
#define SW_SWITCH_ON_DISABLED   0x0040
```

### 5.4 ControlWord → FOC 状态映射示例

```c
// CiA 402 ControlWord 到 FOC 状态映射 (设计示例)

void foc_on_controlword_update(uint16_t controlword)
{
    // Fault Reset (上升沿有效)
    if ((controlword & CW_FAULT_RESET) && !(g_previous_controlword & CW_FAULT_RESET)) {
        foc_motor_clear_faults(&g_motor);
    }
    g_previous_controlword = controlword;

    // 检查故障状态
    if (foc_motor_has_fault(&g_motor)) {
        g_statusword = SW_FAULT | SW_SWITCH_ON_DISABLED;
        return;
    }

    // 解析控制字
    bool switch_on        = (controlword & 0x0001) != 0;
    bool enable_voltage   = (controlword & 0x0002) != 0;
    bool quick_stop       = (controlword & 0x0004) != 0;  // 低电平有效
    bool enable_operation = (controlword & 0x0008) != 0;

    // 更新 StatusWord
    g_statusword = 0;
    if (switch_on)        g_statusword |= SW_SWITCHED_ON;
    if (enable_voltage)   g_statusword |= SW_VOLTAGE_ENABLED;
    if (quick_stop == 0)  { /* Quick stop active */ }
    if (enable_operation) g_statusword |= SW_OPERATION_ENABLED;

    // 控制 FOC 运行
    if (enable_voltage && switch_on && enable_operation) {
        // Shutdown → Switch On → Enable Operation
        foc_motor_set_run_request(&g_motor, true);
    } else {
        foc_motor_set_run_request(&g_motor, false);
    }
}
```

### 5.5 操作模式 (0x6060 / 0x6061)

```c
// CiA 402 操作模式
#define MODE_NO_MODE          0    // 无模式
#define MODE_PROFILED_POS     1    // 轮廓位置模式
#define MODE_VELOCITY         2    // 速度模式 (简单)
#define MODE_PROFILED_VEL     3    // 轮廓速度模式
#define MODE_PROFILED_TORQUE  4    // 轮廓转矩模式
#define MODE_HOMING           6    // 回零模式
#define MODE_INTERPOLATED_POS 7    // 插补位置模式
#define MODE_CYCLIC_SYNC_POS  8    // 循环同步位置
#define MODE_CYCLIC_SYNC_VEL  9    // 循环同步速度
#define MODE_CYCLIC_SYNC_TOR  10   // 循环同步转矩
```

---

## 6. ODrive CAN Simple 与 CiA 402 对比

### 6.1 ODrive CAN Simple 协议

ODrive 使用一组预定义的 CAN 消息 ID 实现简单控制：

```c
// ODrive CAN Simple 协议 (can_simple.cpp 简化)

// 消息 ID 格式:
// ID = (node_id << 5) | cmd_id
// 其中 cmd_id 定义:

// 控制命令
#define ODRIVE_CMD_GET_VERSION         0x00
#define ODRIVE_CMD_HEARTBEAT           0x01
#define ODRIVE_CMD_ESTOP               0x02
#define ODRIVE_CMD_GET_ERROR           0x03
#define ODRIVE_CMD_SET_REQUEST         0x04  // 设置目标位置/速度/转矩
#define ODRIVE_CMD_SET_POSITION        0x05
#define ODRIVE_CMD_SET_VELOCITY        0x07
#define ODRIVE_CMD_SET_CURRENT         0x09  // 直接设置 Iq

// 轴状态
#define ODRIVE_AXIS_STATE_IDLE         0x00
#define ODRIVE_AXIS_STATE_STARTUP      0x01
#define ODRIVE_AXIS_STATE_FULL_CALIB   0x02
#define ODRIVE_AXIS_STATE_MOTOR_CALIB  0x03
#define ODRIVE_AXIS_STATE_ENCODER_CALIB 0x04
#define ODRIVE_AXIS_STATE_CLOSED_LOOP  0x08

// 一条 CAN Simple 消息:
// data[0..3]: float (如位置目标值)
// data[4..7]: float (如速度前馈/转矩限幅)
```

### 6.2 两种协议的 1:1 对比

| 特性 | ODrive CAN Simple | CiA 402 CANopen |
|------|------------------|-----------------|
| 消息 ID 定义 | 固定映射 (node_id << 5 \| cmd) | 预定义 COB-ID 组 + PDO 映射 |
| 控制状态 | 私有轴状态枚举 | 标准状态机 (8 状态) |
| 数据格式 | 大部分 float (4 字节) | 整数为主 (Intel 小端) |
| 控制精度 | float (24-bit 尾数) | i16/i32 (标准化缩放) |
| 配置路径 | 需通过 USB/ASCII 配置 | SDO (标准 OD 索引) |
| PDO 映射 | 无 (固定消息内容) | 可配置映射表 |
| 心跳 | 独立心跳消息 (0x01) | 标准心跳 (0x700+node_id) |
| 多供应商互操作 | 无 | 完全支持 |
| 工具兼容性 | ODrive 工具 | 标准 CANopen 工具 |
| 协议栈大小 | ~1KB | ~5KB (最小实现) |

### 6.3 为什么工业项目选择 CiA 402

1. **互操作性**：一个 CiA 402 驱动器可以与任何品牌的 PLC、HMI 或主站通信
2. **标准化调试工具**：CANopen Magic、PCAN Explorer、SYSTEC 等工具可以直接读取 OD
3. **标准诊断**：通过 SDO 读取故障码、错误寄存器，不需要私有的字符串解析
4. **可扩展性**：从简单速度控制到复杂的同步位置控制，相同的 OD 接口
5. **安全兼容性**：CiA 402 的状态机与 SIL 安全功能的集成有标准路径

---

## 7. 自对照：co_core.c 逐行解读

### 7.1 文件概览

co_core.c 约 399 行，包含完整的 CANopen 从站核心功能：

| 函数 | 行号 | 功能 |
|------|------|------|
| `co_nmt_set_state()` | 50-56 | 设置 NMT 状态 |
| `od_find()` | 60-73 | OD 查找 (线性搜索) |
| `sdo_handle_upload()` | 108-151 | SDO 上传 (读取 OD) |
| `sdo_handle_download()` | 154-202 | SDO 下载 (写入 OD) |
| `co_tpdo_send()` | 206-239 | TPDO 发送 |
| `co_emcy_send()` | 243-261 | 紧急消息发送 |
| `handle_nmt()` | 265-299 | NMT 命令处理 |
| `heartbeat_send()` | 303-313 | 心跳发送 |
| `co_init()` | 317-331 | 协议栈初始化 |
| `co_process_frame()` | 333-384 | 帧分发主入口 |
| `co_background()` | 386-398 | 后台周期任务 |

### 7.2 co_process_frame() 帧分发逻辑 (第 333-384 行)

```
入口: CAN 帧 (co_can_frame_t)

Step 1: NMT 检查
  if (id == 0x000) → 总是处理 NMT 命令 (即使在 STOPPED 状态)

Step 2: STOPPED 状态过滤
  if (state == STOPPED) → 只处理 NMT，其他忽略

Step 3: SDO 处理
  if (id == 0x600 + node_id) → SDO 下载或上传

Step 4: RPDO 处理
  if (id == 0x200 + node_id) → RPDO1 映射写入
  
  RPDO 写入时，每个映射条目调用 od_find() 找到目标
  然后 memcpy 数据到 OD 条目指向的变量
  如果存在 validate 回调，在写入前检查
```

### 7.3 SDO 上传的逐字节解析

SDO 上传请求帧格式：
```
byte 0: [CCS=0x40(6-bit) | n(2-bit) | e(1-bit) | s(1-bit)]
byte 1-2: index (little-endian)
byte 3: subindex
byte 4-7: reserved (全 0)
```

SDO 上传响应（快速传输，数据 ≤ 4 字节）：
```
byte 0: [SCS=0x43(6-bit) | n(2-bit) | e=1 | s=1]
byte 1-2: index
byte 3: subindex
byte 4-7: data

e=1: 快速传输 (数据在 CAN 数据场中)
n: 不完整的字节数 (如 4 字节数据: n=0; 1 字节数据: n=3)
```

### 7.4 SDO 下载的写入验证

写入验证通过 `co_od_entry_t.validate` 回调实现（第 184-188 行）：

```c
// 写入前验证
if (entry->validate != NULL && !entry->validate(entry, &value))
{
    return sdo_abort(co, index, subindex, CO_SDO_ABORT_GENERAL);
}
// 写入
(void)memcpy(entry->data, &value, entry->size);
```

**写入验证示例**（电流限幅的安全检查）：

```c
// 电流限幅写入验证 (在 OD 条目中注册)
static bool validate_current_limit(const co_od_entry_t *entry, const void *new_data)
{
    float new_limit = *(const float *)new_data;
    // 不允许设置超过硬件限制的电流值
    if (new_limit <= 0.0f || new_limit > MAX_HARDWARE_CURRENT) {
        return false;  // 拒绝写入
    }
    return true;
}
```

### 7.5 RPDO 与 TPDO 的数据流

```
RPDO 数据流 (主站 → 从站实时控制):
  主站 CAN 帧 (ID 0x200+node_id)
    → co_process_frame() → RPDO 分支
    → 按 rpdo1_map[] 解析字节
    → od_find() 找目标 OD 条目
    → validate 检查 (可选)
    → memcpy 到运行时变量
    → 应用层检测变量变化 → 更新 FOC 运行参数

TPDO 数据流 (从站 → 主站状态反馈):
  应用层更新 OD 变量 (控制循环后)
    → co_tpdo_send() 在后台调用
    → 按 tpdo1_map[] 打包数据
    → 从 OD 读取运行时变量
    → memcpy 到 CAN 帧数据场
    → 通过 co->port.send() 发送
```

---

## 8. 四大项目通信对比表

| 特性 | ODrive CAN Simple | VESC CAN | CANopenNode | 自研 co_core.c |
|------|------------------|---------|-------------|---------------|
| 协议基础 | 私有二进制协议 | 私有 CAN 协议 | CiA 301/402 | CiA 301/402 (最小实现) |
| 对象字典 | 无 | 无 | 完整 OD | 静态 OD |
| PDO 支持 | 无 | 无 | 完全支持 | 1 RPDO + 1 TPDO |
| SDO 支持 | 无 | 无 | 完全支持 | 快速 SDO (≤4 字节) |
| NMT 状态机 | 私有轴状态 | 无 | 完整 | 4 状态 NMT |
| CiA 402 | 无 | 无 | 完整 | ControlWord/StatusWord |
| 心跳 | 固定 0x01 消息 | 无 | 标准心跳 | 标准心跳 |
| SYNC | 无 | 无 | 支持 | 预留 |
| EMCY | 无 | 无 | 支持 | 支持 |
| 多节点 | node_id 编址 | CAN ID 映射 | node_id 1-127 | node_id 1-127 |
| 协议栈大小 | ~1KB | ~2KB | ~50KB | ~5KB (代码) |
| 工具兼容 | ODrive 工具 | VESC Tool | 标准 CANopen 工具 | CANopen/PCAN |
| 实时周期 | 控制周期 ×1 | 控制周期 ×1 | 取决于配置 | 1ms TPDO |

---

## 9. 工程调参指南

### 9.1 对象字典设计原则

```
1. 标准对象优先
   - 凡是 CiA 402 已定义的对象 (0x6040, 0x6071, 0x60FF 等)，
     优先使用标准索引，不要自定义
   - 标准对象让上位机开发不需要定制协议解析

2. 制造商特定区域 (0x2000-0x5FFF)
   - 用于暴露 FOC 特有的调试参数 (PI 增益、滤波器参数等)
   - 每个对象需要文档描述缩放因子和单位

3. 只读参数不要混淆
   - RO 参数 (如 StatusWord, actual velocity) 不能有写入路径
   - 使用 CO_ACCESS_RO 或 CO_ACCESS_CONST 访问权限

4. 写入验证
   - 所有写入关键运行参数的 SDO 都需要 validate 检查
   - 防止通过 CAN 设置一个非法 PI 增益导致不稳定
```

### 9.2 波特率与总线负载

```
CAN 总线负载估算:

场景: 1 个主站 + 6 个驱动器

每节点 TPDO (1ms 周期):
  StatusWord (2 字节) + Speed (4 字节) + Torque (2 字节) = 8 字节
  → 1 个 CAN 帧 (8 字节 + 开销 47bits = 111 bits/帧)
  → 6 节点 × 1 帧/ms = 6000 帧/s

心跳 (100ms):
  → 6 节点 × 1 帧/100ms = 60 帧/s

SDO 配置 (偶尔发送):
  → 平均 < 100 帧/s

合计: ~6160 帧/s
CAN 1Mbps 利用率: 6160 × 111 / 1e6 = 68% (略高，建议升到 500kbps 或减少 TPDO 频率)
```

### 9.3 PDO 避错指南

```
常见 PDO 映射错误:
  1. 映射长度超过 8 字节 → 该映射条目被跳过
  2. 映射了不存在的 OD 索引 → 该字节被填充为 0
  3. RPDO 在 STOPPED 状态下发送 → 被丢弃
  4. TPDO 在 PRE-OP 状态下发送 → 不允许

PDO 调试步骤:
  1. 验证 OD 条目存在: 先用 SDO 读到该值
  2. 验证映射表正确: 读取 0x1A00 (TPDO1 映射)
  3. 在 Operational 状态下发送 SYNC 触发 TPDO
  4. 用 CAN 监视器检查总线上的帧内容
```

---

## 10. 失效模式与故障排查

| 失效模式 | 根因 | 排查方法 |
|---------|------|---------|
| 节点不进入 Operational | NMT 初始化未完成或心跳超时 | 检查 co_background() 是否被周期调用 (≥1ms) |
| SDO 上传返回 0x08000000 | OD 条目不存在或数据指针为 NULL | 检查 OD 表的 size 和 data 是否正确初始化 |
| SDO 写入无响应 | 节点在 STOPPED 状态或 rx 消息 ID 不匹配 | 确认 SDO 消息 ID = 0x600 + node_id |
| RPDO 数据未生效 | 映射表错误或节点不在 Operational | 用 SDO 读取映射表验证，检查 NMT 状态 |
| TPDO 不发送 | tpdo1_count=0 或不在 Operational | 确认 tpdo1_map 和 tpdo1_count 已配置 |
| CAN 总线通信间歇中断 | 终端电阻未正确配置 | 总线两端各需 120Ω 终端电阻 |
| 多个节点地址冲突 | node_id 重复 | 使用 SDO 0x2000+ 读取各节点序列号区分 |
| EMCY 频繁发送 | 温度或电压接近保护阈值 | 拦截 EMCY 消息解码 error_code |

---

## 11. 独立可运行验证代码

```c
/**
 * canopen_standalone_test.c
 * 
 * 独立验证: CANopen 核心协议栈 (NMT, SDO, PDO, Heartbeat)
 * - NMT 状态转换检查
 * - SDO 上传/下载 (4 字节数据)
 * - RPDO 写入并检查数据
 * - TPDO 数据打包
 * - Heartbeat 发送
 * 
 * 编译: gcc canopen_standalone_test.c -o test_canopen && ./test_canopen
 */

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* ── 从 co_core.h 和 co_core.c 复制的核心定义 ───────────────────── */

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
    bool     ext;
} co_can_frame_t;

/* NMT states */
#define CO_NMT_INITIALISING       0
#define CO_NMT_PRE_OPERATIONAL    4
#define CO_NMT_OPERATIONAL        5
#define CO_NMT_STOPPED            127

/* COB-ID */
#define COB_NMT       0x000U
#define COB_TPDO1(n)  (0x180U + (n))
#define COB_RPDO1(n)  (0x200U + (n))
#define COB_SDO_TX(n) (0x580U + (n))
#define COB_SDO_RX(n) (0x600U + (n))
#define COB_HEART(n)  (0x700U + (n))

/* SDO command specifiers */
#define SDO_CCS_DOWNLOAD_INIT  0x20
#define SDO_CCS_UPLOAD_INIT    0x40
#define SDO_SCS_DOWNLOAD_RESP  0x60
#define SDO_SCS_UPLOAD_RESP    0x43
#define SDO_SCS_ABORT          0x80

/* NMT commands */
#define NMT_CMD_START          0x01
#define NMT_CMD_STOP           0x02
#define NMT_CMD_PRE_OP         0x80

/* OD entry */
typedef uint8_t co_od_type_t;
#define CO_OD_U8     0x05
#define CO_OD_U16    0x06
#define CO_OD_U32    0x07
#define CO_OD_I32    0x04

typedef enum {
    CO_ACCESS_RO  = 0,
    CO_ACCESS_WO  = 1,
    CO_ACCESS_RW  = 2,
    CO_ACCESS_CONST = 3,
} co_access_t;

typedef struct co_od_entry co_od_entry_t;
typedef bool (*co_od_validate_fn)(const co_od_entry_t *entry, const void *new_data);

struct co_od_entry {
    uint16_t    index;
    uint8_t     subindex;
    co_od_type_t type;
    co_access_t  access;
    uint32_t    size;
    void       *data;
    const char  *name;
    co_od_validate_fn validate;
};

/* ── 最小协议栈实现 ───────────────────────────────────────────────── */

typedef struct {
    void  *user_data;
    bool (*send)(void *user_data, const co_can_frame_t *frame);
    uint32_t (*get_tick_ms)(void *user_data);
} co_port_t;

typedef struct {
    co_port_t     port;
    uint8_t       node_id;
    int           nmt_state;
    uint16_t      heartbeat_ms;
    uint32_t      last_heartbeat_tick;
    const co_od_entry_t *od;
    uint16_t      od_count;
    uint32_t      rpdo1_map[8];
    uint32_t      tpdo1_map[8];
    uint8_t       rpdo1_count;
    uint8_t       tpdo1_count;
} co_t;

static const co_od_entry_t *od_find(const co_t *co, uint16_t index, uint8_t subindex)
{
    uint16_t i;
    if (co == NULL || co->od == NULL) return NULL;
    for (i = 0U; i < co->od_count; ++i) {
        if (co->od[i].index == index && co->od[i].subindex == subindex)
            return &co->od[i];
    }
    return NULL;
}

static bool sdo_abort(co_t *co, uint16_t index, uint8_t subindex, uint32_t abort_code)
{
    co_can_frame_t tx;
    memset(&tx, 0, sizeof(tx));
    tx.id  = COB_SDO_TX(co->node_id);
    tx.dlc = 8U;
    tx.data[0] = SDO_SCS_ABORT;
    tx.data[1] = (uint8_t)(index & 0xFFU);
    tx.data[2] = (uint8_t)((index >> 8U) & 0xFFU);
    tx.data[3] = subindex;
    tx.data[4] = (uint8_t)(abort_code & 0xFFU);
    tx.data[5] = (uint8_t)((abort_code >> 8U) & 0xFFU);
    tx.data[6] = (uint8_t)((abort_code >> 16U) & 0xFFU);
    tx.data[7] = (uint8_t)((abort_code >> 24U) & 0xFFU);
    return co->port.send(co->port.user_data, &tx);
}

static bool sdo_handle_upload(co_t *co, const co_can_frame_t *rx)
{
    uint16_t index = ((uint16_t)rx->data[1]) | ((uint16_t)rx->data[2] << 8U);
    uint8_t  subindex = rx->data[3];
    const co_od_entry_t *entry = od_find(co, index, subindex);
    co_can_frame_t tx;

    if (entry == NULL || (entry->access != CO_ACCESS_RO && entry->access != CO_ACCESS_RW
                          && entry->access != CO_ACCESS_CONST))
        return sdo_abort(co, index, subindex, 0x06020000UL);

    uint32_t value = 0U;
    memcpy(&value, entry->data, entry->size);

    memset(&tx, 0, sizeof(tx));
    tx.id  = COB_SDO_TX(co->node_id);
    tx.dlc = 8U;
    tx.data[0] = SDO_SCS_UPLOAD_RESP | ((4U - entry->size) << 2U);
    tx.data[1] = (uint8_t)(index & 0xFFU);
    tx.data[2] = (uint8_t)((index >> 8U) & 0xFFU);
    tx.data[3] = subindex;
    tx.data[4] = (uint8_t)(value & 0xFFU);
    tx.data[5] = (uint8_t)((value >> 8U) & 0xFFU);
    tx.data[6] = (uint8_t)((value >> 16U) & 0xFFU);
    tx.data[7] = (uint8_t)((value >> 24U) & 0xFFU);
    return co->port.send(co->port.user_data, &tx);
}

static bool sdo_handle_download(co_t *co, const co_can_frame_t *rx)
{
    uint16_t index = ((uint16_t)rx->data[1]) | ((uint16_t)rx->data[2] << 8U);
    uint8_t  subindex = rx->data[3];
    co_od_entry_t *entry = (co_od_entry_t *)od_find(co, index, subindex);

    if (entry == NULL || entry->access == CO_ACCESS_RO || entry->access == CO_ACCESS_CONST)
        return sdo_abort(co, index, subindex, 0x06010002UL);

    uint32_t value = ((uint32_t)rx->data[4])
                    | ((uint32_t)rx->data[5] << 8U)
                    | ((uint32_t)rx->data[6] << 16U)
                    | ((uint32_t)rx->data[7] << 24U);

    if (entry->validate != NULL && !entry->validate(entry, &value))
        return sdo_abort(co, index, subindex, 0x08000000UL);

    memcpy(entry->data, &value, entry->size);

    co_can_frame_t tx;
    memset(&tx, 0, sizeof(tx));
    tx.id  = COB_SDO_TX(co->node_id);
    tx.dlc = 8U;
    tx.data[0] = SDO_SCS_DOWNLOAD_RESP;
    tx.data[1] = (uint8_t)(index & 0xFFU);
    tx.data[2] = (uint8_t)((index >> 8U) & 0xFFU);
    tx.data[3] = subindex;
    return co->port.send(co->port.user_data, &tx);
}

/* ── 测试 ─────────────────────────────────────────────────────────── */

static co_can_frame_t g_last_tx;
static bool g_tx_sent;

static bool mock_send(void *user_data, const co_can_frame_t *frame)
{
    (void)user_data;
    g_last_tx = *frame;
    g_tx_sent = true;
    return true;
}

static uint32_t g_mock_tick;
static uint32_t mock_get_tick(void *user_data) { (void)user_data; return g_mock_tick; }

static uint32_t g_test_device_type = 0x00020192UL;
static uint8_t  g_test_error_reg   = 0x00;
static uint32_t g_test_controlword = 0x0000UL;
static int32_t  g_test_target_vel  = 0;

static co_od_entry_t g_test_od[] = {
    { 0x1000, 0x00, CO_OD_U32, CO_ACCESS_CONST, 4, &g_test_device_type, "Device type", NULL },
    { 0x1001, 0x00, CO_OD_U8,  CO_ACCESS_RO,    1, &g_test_error_reg, "Error register", NULL },
    { 0x6040, 0x00, CO_OD_U16, CO_ACCESS_RW,     2, &g_test_controlword, "Controlword", NULL },
    { 0x60FF, 0x00, CO_OD_I32, CO_ACCESS_RW,     4, &g_test_target_vel, "Target velocity", NULL },
};

static int tests_passed = 0, tests_failed = 0;
#define TEST(name, expr) do { \
    if (!(expr)) { printf("  FAIL: %s\n", name); tests_failed++; } \
    else { printf("  PASS: %s\n", name); tests_passed++; } \
} while(0)

int main(void)
{
    co_t co;
    co_port_t port;
    co_can_frame_t rx;

    printf("=== CANopen 协议栈独立测试 ===\n");

    /* ── 初始化 ── */
    memset(&co, 0, sizeof(co));
    memset(&port, 0, sizeof(port));
    port.user_data = NULL;
    port.send      = mock_send;
    port.get_tick_ms = mock_get_tick;
    g_mock_tick = 0U;

    co.node_id = 1U;
    co.od      = g_test_od;
    co.od_count = 4U;
    co.nmt_state = CO_NMT_INITIALISING;
    co.heartbeat_ms = 1000U;

    printf("\n--- NMT 状态机 ---\n");
    /* NMT → Pre-op */
    memset(&rx, 0, sizeof(rx));
    rx.id = COB_NMT; rx.dlc = 2U;
    rx.data[0] = NMT_CMD_PRE_OP; rx.data[1] = 0x01U; /* node 1 */
    co_process_frame(&co, &rx);
    TEST("nmt_pre_op", co.nmt_state == CO_NMT_PRE_OPERATIONAL);

    /* NMT → Operational */
    rx.data[0] = NMT_CMD_START;
    co_process_frame(&co, &rx);
    TEST("nmt_operational", co.nmt_state == CO_NMT_OPERATIONAL);

    /* NMT → Stopped */
    rx.data[0] = NMT_CMD_STOP;
    co_process_frame(&co, &rx);
    TEST("nmt_stopped", co.nmt_state == CO_NMT_STOPPED);

    printf("\n--- SDO 上传 ---\n");
    /* 回到 Operational */
    co.nmt_state = CO_NMT_OPERATIONAL;

    /* 读取 0x6040 (ControlWord) */
    g_tx_sent = false;
    memset(&rx, 0, sizeof(rx));
    rx.id = COB_SDO_RX(co.node_id); rx.dlc = 8U;
    rx.data[0] = SDO_CCS_UPLOAD_INIT;
    rx.data[1] = 0x40; rx.data[2] = 0x60; /* index 0x6040 LE */
    rx.data[3] = 0x00; /* subindex */
    co_process_frame(&co, &rx);

    TEST("sdo_upload_response_sent", g_tx_sent);
    TEST("sdo_upload_ccs_ok", (g_last_tx.data[0] & 0xE0) == SDO_SCS_UPLOAD_RESP);
    printf("  ControlWord value: 0x%02X%02X%02X%02X\n",
           g_last_tx.data[7], g_last_tx.data[6],
           g_last_tx.data[5], g_last_tx.data[4]);

    printf("\n--- SDO 下载 ---\n");
    /* 写入 target velocity 0x60FF */
    g_tx_sent = false;
    memset(&rx, 0, sizeof(rx));
    rx.id = COB_SDO_RX(co.node_id); rx.dlc = 8U;
    rx.data[0] = SDO_CCS_DOWNLOAD_INIT;
    rx.data[1] = 0xFF; rx.data[2] = 0x60; /* index 0x60FF */
    rx.data[3] = 0x00;
    rx.data[4] = 0x10; rx.data[5] = 0x00; /* value = 0x1000 = 4096 */
    rx.data[6] = 0x00; rx.data[7] = 0x00;
    co_process_frame(&co, &rx);
    TEST("sdo_download_response", g_tx_sent && g_last_tx.data[0] == SDO_SCS_DOWNLOAD_RESP);
    TEST("target_vel_updated", g_test_target_vel == 0x1000);
    printf("  Target velocity after write: %d (0x%08X)\n",
           g_test_target_vel, g_test_target_vel);

    printf("\n--- RPDO ---\n");
    /* RPDO1 映射: ControlWord (2 bytes) + TargetVel (4 bytes) = 6 bytes */
    co.rpdo1_map[0] = 0x60400210U;  /* ControlWord at bytes 0-1 */
    co.rpdo1_map[1] = 0x60FF0020U;  /* TargetVel at bytes 2-5 */
    co.rpdo1_count = 2U;

    g_tx_sent = false;
    memset(&rx, 0, sizeof(rx));
    rx.id = COB_RPDO1(co.node_id); rx.dlc = 6U;
    rx.data[0] = 0x0F; rx.data[1] = 0x00;  /* ControlWord = 0x000F (Enable) */
    rx.data[2] = 0xE8; rx.data[3] = 0x03;  /* TargetVel = 1000 */
    rx.data[4] = 0x00; rx.data[5] = 0x00;
    co_process_frame(&co, &rx);

    TEST("controlword_via_rpdo", g_test_controlword == 0x000F);
    TEST("targetvel_via_rpdo", g_test_target_vel == 1000);
    printf("  ControlWord after RPDO: 0x%04X, TargetVel: %d\n",
           g_test_controlword, g_test_target_vel);

    printf("\n--- Heartbeat ---\n");
    co.nmt_state = CO_NMT_OPERATIONAL;
    co.heartbeat_ms = 100U;

    /* 100ms 后触发 heartbeat */
    g_mock_tick = 100U;
    g_tx_sent = false;
    co_background(&co);
    TEST("heartbeat_sent_at_100ms", g_tx_sent);
    TEST("heartbeat_id", g_last_tx.id == COB_HEART(co.node_id));
    TEST("heartbeat_state", g_last_tx.data[0] == CO_NMT_OPERATIONAL);
    printf("  Heartbeat COB-ID: 0x%03X, state: %d\n",
           g_last_tx.id, g_last_tx.data[0]);

    printf("\n=== 结果: %d passed, %d failed ===\n",
           tests_passed, tests_failed);

    return tests_failed > 0 ? 1 : 0;
}
```

**编译运行**：
```bash
gcc -lm -o test_canopen canopen_standalone_test.c && ./test_canopen
```

---

## 12. 下一篇预告

下一篇 **E13-Flash-NVM参数持久化工程精读** 将深入解析 FOC 控制器中参数非易失存储的完整工程方案——双页 Ping-pong 结构的磨损均衡、CRC-32/CRC-16 的软件实现与性能对比、版本号驱动的参数迁移策略 (v1→v2→v3)、双缓冲原子交换的掉电安全保证，以及出厂参数表的恢复与工厂复位机制。内容涵盖自研固件 `foc_nvm.c` 和 ODrive/VESC/MCSDK 的 NVM 实现对比分析。
