# ODrive Fibre RPC 协议文档

## 目录

1. [架构概述](#1-架构概述)
2. [协议分层](#2-协议分层)
3. [底层包协议 (Packet Layer)](#3-底层包协议-packet-layer)
4. [遗留端点协议 (Legacy Endpoint Protocol v0.1)](#4-遗留端点协议-legacy-endpoint-protocol-v01)
5. [端点系统](#5-端点系统)
6. [JSON Schema 定义](#6-json-schema-定义)
7. [Property 系统](#7-property-系统)
8. [传输层支持](#8-传输层支持)
9. [代码生成](#9-代码生成)
10. [服务端请求处理流程](#10-服务端请求处理流程)
11. [客户端操作](#11-客户端操作)
12. [实际使用示例](#12-实际使用示例)
13. [相关源文件索引](#13-相关源文件索引)

---

## 1. 架构概述

ODrive 使用的 RPC（Remote Procedure Call，远程过程调用）协议称为 **Fibre**，最初为 ODrive v3 设计，当前项目（STM32G4 FOC 模板）移植了其 **v0.1 遗留协议（Legacy Protocol）**。

### 核心设计理念

Fibre 协议的设计目标：
- **异步事件驱动** — 所有操作都是异步的，基于事件循环
- **传输层无关** — 可在 UART、USB CDC、CAN 等多种物理传输层上运行
- **自描述** — 设备端嵌入 JSON 格式的接口定义，客户端可据此发现所有可用的属性和函数
- **端点导向** — v0.1 版本基于扁平的数字端点 ID 访问属性/函数；v0.2 版本（未在此项目中实现）计划转向面向函数的对象模型

### 协议版本

| 协议版本 | 状态 | 说明 |
|---------|------|------|
| Fibre v0.1 | **当前使用** | 基于数字端点 ID 的扁平命名空间，使用 JSON CRC 校验兼容性 |
| Fibre v0.2 | 计划中 | 面向函数的对象模型，更强大的自省（introspection）能力 |

### 本项目的实际状态

在本 STM32G4 移植中：
- **服务端** 已完整实现（设备响应外部请求）
- **客户端** 能力已编译但 CAN/UART/USB 服务器是桩（stub），当前`start_*_server()` 函数为空
- 端点定义通过代码生成器自动生成，位于 `Odriver/autogen/endpoints.hpp`
- 接口定义位于 `Odriver/autogen/interfaces.hpp`

---

## 2. 协议分层

Fibre 协议栈分为三层：

```
┌──────────────────────────────────────────────┐
│          应用层 (Application)                  │
│  Properties / Functions / JSON Schema        │
├──────────────────────────────────────────────┤
│      遗留端点协议 (Legacy Endpoint Protocol)    │
│  端点请求/响应、序列号、流控管理                  │
├──────────────────────────────────────────────┤
│        包层 (Packet Layer)                    │
│  帧定界、CRC校验、分包/组包                      │
├──────────────────────────────────────────────┤
│      传输层 (Transport)                        │
│  UART / USB CDC / CAN / TCP                   │
└──────────────────────────────────────────────┘
```

---

## 3. 底层包协议 (Packet Layer)

### 3.1 包格式

底层使用简单的帧格式对数据进行打包。每帧最多携带 127 字节有效载荷。

```
┌──────────┬──────────┬──────────┬───────────┬──────────┬──────────┐
│  Prefix  │  Length  │  CRC8    │  Payload  │  CRC16_H │  CRC16_L │
│  1 byte  │  1 byte  │  1 byte  │  0~127 B  │  1 byte  │  1 byte  │
│  0xAA    │          │          │           │          │          │
└──────────┴──────────┴──────────┴───────────┴──────────┴──────────┘
```

| 字段 | 大小 | 说明 |
|------|------|------|
| Prefix | 1 byte | 固定为 `0xAA`（规范前导字节） |
| Length | 1 byte | 有效载荷长度（bit 7 为 0 表示 ≤127 字节） |
| CRC8 | 1 byte | 前两个字节的 CRC-8 校验 |
| Payload | 0~127 bytes | 有效载荷数据 |
| CRC16 | 2 bytes | 整个 payload 的 CRC-16 校验（大端序） |

### 3.2 CRC 参数

**CRC-8（包头校验）：**
- 多项式：`0x37`（x^8 + x^5 + x^4 + x^2 + x + 1）
- 初始值：`0x42`
- 保护能力：在 4 字节有效载荷下最多可防止 5 位跳变
- 来源：Koopman CRC 研究

**CRC-16（payload 校验）：**
- 多项式：`0x3d65`（x^16 + x^13 + x^12 + x^11 + x^10 + x^8 + x^6 + x^5 + x^2 + 1）
- 初始值：`0x1337`
- 保护能力：在 135 字节有效载荷下最多可防止 5 位跳变
- 也称为 CRC-16-DNP

### 3.3 包处理状态机

代码中通过 `PacketWrapper` 和 `PacketUnwrapper` 两个类实现包的发送和接收。

**发送过程（PacketWrapper）：**
1. `kStateIdle` → 准备数据，计算 CRC，进入 `kStateSendingHeader`
2. `kStateSendingHeader` → 发送 `[Prefix, Length, CRC8]` 三个字节
3. `kStateSendingPayload` → 发送有效载荷
4. `kStateSendingTrailer` → 发送 CRC16（2 字节）
5. 回到 `kStateIdle`，调用完成回调

**接收过程（PacketUnwrapper）：**
1. `kStateIdle` → 进入 `kStateReceivingHeader`
2. `kStateReceivingHeader` → 接收 3 字节头部：
   - 检查 Prefix 是否为 `0xAA`
   - 检查 Length 的 bit 7 是否为 0（不支持 >127 字节）
   - 验证 CRC8
   - 任何校验失败 → 丢弃对应字节，重新同步
3. `kStateReceivingPayload` → 接收 `Length` 字节的有效载荷
4. `kStateReceivingTrailer` → 接收并验证 CRC16
   - CRC 错误 → 返回头部状态，重新同步
   - CRC 正确 → 返回 `kStateIdle`，交付数据

---

## 4. 遗留端点协议 (Legacy Endpoint Protocol v0.1)

### 4.1 协议概述

在包层之上，遗留端点协议实现了一个基于 **端点 ID** 的请求/响应机制。每个端点（endpoint）都有一个 15 位的数字 ID（0x0000 ~ 0x7FFF），用于访问设备上的特定属性或函数。

### 4.2 请求格式

```
┌────────────────┬──────────────────┬──────────────────┬───────────────┬─────────────────┐
│   SeqNo (2B)   │  EndpointID (2B) │ RespLength (2B)  │  Payload      │  Trailer (2B)   │
│   little-endian│  little-endian   │  little-endian    │  variable     │  little-endian  │
└────────────────┴──────────────────┴──────────────────┴───────────────┴─────────────────┘
```

| 字段 | 大小 | 说明 |
|------|------|------|
| SeqNo | 2 bytes | 序列号。bit 15 为 0 表示请求，bit 15 为 1 表示响应 |
| EndpointID | 2 bytes | bit 15 = 1 表示期望响应（expect_response）；bit 14~0 = 实际端点 ID |
| RespLength | 2 bytes | 期望的响应最大长度 |
| Payload | 可变 | 请求数据（取决于端点类型） |
| Trailer | 2 bytes | 端点 0 时 = 协议版本号；其他端点 = JSON CRC |

**序列号规则：**
- 请求的序列号 bit 15 = 0，递增（在 0x0000~0x7FFF 范围内）
- 本项目中硬连线 bit 7 = 1（`0x0080`），以避免与 ODrive ASCII 协议冲突
- 响应的序列号 = 请求序列号 bit 15 置 1（`seqno | 0x8000`）

### 4.3 端点 0 的特殊作用

端点 ID = 0 是一个特殊的 **元数据端点（JSON schema endpoint）**：

- 请求中发送一个 32 位偏移量（little-endian）
- 偏移量 `0xFFFFFFFF` → 返回 JSON 版本 ID（32 位）
- 其他偏移量 → 返回该偏移量开始的 JSON 接口定义片段
- Trailer 值为 `PROTOCOL_VERSION`（当前 = 1）而非 JSON CRC

客户端通过多次请求端点 0 来发现设备支持的所有属性。

### 4.4 Trailer 机制与兼容性保证

对于端点 1~0x7FFF，trailer 值是 **整个 JSON 接口定义的 CRC-16**（`json_crc_`），存储在固件中。

这保证了：
- 如果固件的 JSON schema 发生变化（属性增删、类型变更），CRC 会改变
- 客户端在发起请求时会持有之前协商的 `json_crc_`
- 如果客户端持有的 CRC 与设备不匹配，设备会拒绝请求
- 客户端需要先通过端点 0 重新获取 JSON schema，更新本地 CRC

**`endpoint_ref_t` 结构体：**
```cpp
typedef struct {
    uint16_t json_crc;      // JSON schema 的 CRC16
    uint16_t endpoint_id;   // 端点 ID
} endpoint_ref_t;
```

### 4.5 服务端请求处理流程

服务端接收请求的完整流程（`LegacyProtocolPacketBased::on_read_finished`）：

```
接收包
  │
  ├── 解析 SeqNo
  │     │
  │     ├── bit 15 = 1 (ACK) ──→ 将数据拷贝到对应请求的 rx_buf
  │     │                         标记 rx_done = true
  │     │                         若 tx_done 也为 true → 完成操作
  │     │
  │     └── bit 15 = 0 (请求) ──→ 解析 EndpointID
  │           │
  │           ├── expect_response = EndpointID bit 15
  │           ├── endpoint_id = EndpointID & 0x7FFF
  │           │
  │           ├── 验证 Trailer
  │           │   ├── endpoint_id = 0 → 期望 PROTOCOL_VERSION
  │           │   └── endpoint_id > 0 → 期望 json_crc_
  │           │   若验证失败 → 继续等待下一个包
  │           │
  │           └── 调用 endpoint_handler(endpoint_id, input, output)
  │                 │
  │                 └── 若 expect_response = true
  │                        └─→ 发送响应包 (SeqNo | 0x8000)
```

### 4.6 TX/RX 流控

- TX 和 RX 操作是**互斥的**：同一时间只能有一个操作在进行（单工）
- 如果收到一个期望响应的请求但 TX 通道正忙 → 阻塞 RX，等待 TX 完成后再处理
- 如果 TX 失败 → 立即终止对应的端点操作
- 未发送的操作排队在 `pending_operations_` 中
- 已发送等待 ACK 的操作存储在 `expected_acks_` 映射中

---

## 5. 端点系统

### 5.1 端点类型

每个端点 ID 对应以下类型之一：

| 类型 | 说明 | 示例端点 ID |
|------|------|------------|
| `json` | 根节点，端点 0 | 0 |
| `bool` | 布尔值（1 byte） | 13 (brake_resistor_armed) |
| `uint8` | 8 位无符号整数 | 1 (error) |
| `int8` | — | — |
| `uint16` | 16 位无符号整数 | 147 (step_gpio_pin) |
| `uint32` | 32 位无符号整数 | 16 (n_evt_sampling) |
| `uint64` | 64 位无符号整数 | 5 (serial_number) |
| `int32` | 32 位有符号整数 | 49 (prio_axis) |
| `int64` | 64 位有符号整数 | 133 (steps) |
| `float` | 32 位 IEEE 754 浮点数 | 2 (vbus_voltage) |
| `endpoint_ref` | 端点引用 (json_crc + endpoint_id) | 96 (gpio3_analog_mapping.endpoint) |
| `object` | 嵌套对象（无直接端点 ID） | N/A |
| `function` | 函数调用端点 | 65 (oscilloscope.get_val) |

### 5.2 属性访问模式

每个端点属性有以下访问权限：

| Access | 含义 | Wire 操作 |
|--------|------|----------|
| `r` | 只读 | 忽略 input，在 output 中返回值 |
| `rw` | 读写 | 若 input 非空 → 写入；总是返回当前值 |
| （无标记） | object 的子节点 | 通过父 object 访问 |

### 5.3 端点 handler 分发

核心分发函数 `endpoint_handler()` 是一个巨大的 `switch` 语句，位于自动生成的 `endpoints.hpp`：

```cpp
bool endpoint_handler(int idx, cbufptr_t* input_buffer, bufptr_t* output_buffer) {
    switch (idx) {
        case 0:  return endpoint0_handler(input_buffer, output_buffer);
        case 1:  return fibre_property_uint8_readwrite_exchange(...);
        case 2:  return fibre_property_float32_readonly_read(...);
        // ... 每个端点 ID 一个 case
        case 130: return fibre_property_odrive_axis_error_readwrite_exchange(...);
        // ... 当前约有 300+ 个端点
        default: return false;
    }
}
```

每种类型/访问组合有对应的处理函数：

| 函数前缀 | 类型 | 访问 |
|---------|------|------|
| `fibre_property_bool_readonly_read` | bool | r |
| `fibre_property_bool_readwrite_exchange` | bool | rw |
| `fibre_property_float32_readonly_read` | float | r |
| `fibre_property_float32_readwrite_exchange` | float | rw |
| `fibre_property_uint32_readonly_read` | uint32 | r |
| `fibre_property_uint32_readwrite_exchange` | uint32 | rw |
| `fibre_property_int32_readonly_read` | int32 | r |
| `fibre_property_uint16_readwrite_exchange` | uint16 | rw |
| `fibre_property_uint8_readonly_read` | uint8 | r |
| `fibre_property_endpoint_ref_readwrite_exchange` | endpoint_ref | rw |
| `fibre_property_odrive_axis_error_readwrite_exchange` | enum (AxisError) | rw |
| `fibre_property_odrive_motor_error_readwrite_exchange` | enum (MotorError) | rw |

### 5.4 Read/Write Exchange 协议

普通属性的 wire 格式非常简单：

**读操作（input_buffer = 空）：**
- output 直接返回该属性的二进制编码值（little-endian）

**写操作（input_buffer 非空）：**
- 从 input 解码新值
- 调用 setter 设置新值
- output 返回写入后的值

**Exchange 操作（读写同时）：**
- 先从 input 解码新值（如果有）
- 写入前保存旧值
- 设置新值（如果有）
- output 返回旧值

格式完全由 Codec 模板特化决定（见 [7.3 Codec 系统](#73-codec-序列化系统)）。

### 5.5 函数端点

函数端点（如 `oscilloscope.get_val`）的处理不同于简单属性：

```cpp
// endpoints.hpp 中的函数端点调用模式
case 65: {  // oscilloscope.get_val
    return odrive_oscilloscope_get_val(
        static_cast<ODriveIntf::OscilloscopeIntf*>(ODrive3Intf::get_oscilloscope(&ep_root)),
        static_cast<uint32_t>((ODrive3Intf::get_oscilloscope(&ep_root))->get_val_in_index_),
        static_cast<float*>(&(ODrive3Intf::get_oscilloscope(&ep_root))->get_val_out_val_),
        input_buffer,
        output_buffer
    );
}
```

函数端点使用**辅助端点**来传递参数和返回值：
- 端点 66：`get_val_in_index_`（输入参数：写入要查询的 index）
- 端点 67：`get_val_out_val_`（输出结果：读取返回值）
- 端点 65：实际函数触发（先写 66，再读 65 触发执行，再读 67 得到结果）

---

## 6. JSON Schema 定义

### 6.1 嵌入式 JSON

完整的接口定义以 JSON 字符串形式嵌入固件，存储在 `embedded_json[]` 数组中。运行时通过端点 0 分段获取。

### 6.2 JSON 格式

```json
[
    {
        "name": "",
        "id": 0,
        "type": "json",
        "access": "r"
    },
    {
        "name": "vbus_voltage",
        "id": 2,
        "type": "float",
        "access": "r"
    },
    {
        "name": "requested_state",
        "id": 135,
        "type": "uint8",
        "access": "rw"
    },
    {
        "name": "axis0",
        "type": "object",
        "members": [
            {
                "name": "error",
                "id": 130,
                "type": "uint32",
                "access": "rw"
            },
            {
                "name": "config",
                "type": "object",
                "members": [
                    {
                        "name": "watchdog_timeout",
                        "id": 145,
                        "type": "float",
                        "access": "rw"
                    }
                ]
            }
        ]
    },
    {
        "name": "oscilloscope",
        "type": "object",
        "members": [
            {
                "name": "size",
                "id": 64,
                "type": "uint32",
                "access": "r"
            },
            {
                "name": "get_val",
                "id": 65,
                "type": "function",
                "inputs": [
                    {
                        "name": "index",
                        "id": 66,
                        "type": "uint32",
                        "access": "rw"
                    }
                ],
                "outputs": [
                    {
                        "name": "val",
                        "id": 67,
                        "type": "float",
                        "access": "r"
                    }
                ]
            }
        ]
    }
]
```

### 6.3 端点 ID 分配

端点 ID 在 JSON 中按顺序从 0 开始分配，每个叶子属性（leaf property）获得一个唯一的 ID。嵌套对象（object）和函数（function）本身需要 ID，但其内部成员也各自需要 ID。

**目前本项目分配了约 300+ 个端点 ID**，涵盖：
- 0: JSON schema 端点
- 1~129: 系统级属性（电压、电流、序列号、版本、配置、GPIO 等）
- 130~300+: Axis 0 的属性（错误、状态、配置、电机、控制器、编码器、传感器等）

### 6.4 JSON CRC 与版本

```cpp
// 自动生成于 endpoints.hpp
const uint32_t json_version_id_;   // JSON 版本 ID
const uint16_t json_crc_;          // 整个 embedded_json 的 CRC16
```

客户端获取 JSON 流程：
1. 发送端点 0 请求，偏移量 = `0xFFFFFFFF` → 获取 `json_version_id_`
2. 若版本 ID 变更 → 通过多次端点 0 请求获取完整 JSON
3. 计算本地 `json_crc_`，用于后续所有端点请求的 trailer 校验

---

## 7. Property 系统

### 7.1 `Property<T>` 模板

Property 是 Fibre 协议中访问 C++ 对象成员的核心抽象。它封装了 getter/setter 函数对。

```cpp
template<typename T>
struct Property {
    Property(void* ctx, T(*getter)(void*), void(*setter)(void*, T))
        : ctx_(ctx), getter_(getter), setter_(setter) {}
    Property(T* ctx)  // 简单成员指针构造
        : ctx_(ctx), getter_([](void* ctx){ return *(T*)ctx; }),
          setter_([](void* ctx, T val){ *(T*)ctx = val; }) {}

    T read() const;
    T exchange(std::optional<T> value) const;  // 可选写入，总是返回旧值

    void* ctx_;
    T(*getter_)(void*);
    void(*setter_)(void*, T);
};
```

**两种构造方式：**

1. **直接成员指针**（简单属性）：
```cpp
// 属性直接映射到结构体成员
Property<float>{&obj->vbus_voltage}
// getter → return *(float*)ctx
// setter → *(float*)ctx = val
```

2. **Lambda 函数**（计算属性）：
```cpp
// 通过函数访问，可能需要转换或复杂逻辑
Property<uint32_t>{obj,
    [](void* ctx){ return (uint32_t)((T*)ctx)->baud_rate; },
    [](void* ctx, uint32_t value){ ((T*)ctx)->set_baud_rate(value); }
}
```

### 7.2 Read-Only Property

```cpp
template<typename T>
struct Property<const T> {
    // 只有 getter，没有 setter
    Property(const T* ctx);
    T read() const;
};
```

### 7.3 Codec 序列化系统

二进制数据的编码/解码由 `Codec<T>` 模板特化完成：

| 类型 | 编码方式 | 字节数 |
|------|---------|--------|
| `bool` | 0/1 | 1 |
| `int8_t`/`uint8_t` | 原始值 | 1 |
| `int16_t`/`uint16_t` | little-endian | 2 |
| `int32_t`/`uint32_t` | little-endian | 4 |
| `int64_t`/`uint64_t` | little-endian | 8 |
| `float` | IEEE 754 (通过 uint32 LE) | 4 |
| `enum` | 底层整型 LE | 依定义 |
| `endpoint_ref_t` | `[json_crc: uint16 LE] [endpoint_id: uint16 LE]` | 4 |

### 7.4 类型自省 (Introspection)

`introspection.hpp` 定义了运行时类型信息（RTTI）系统：

- **`TypeInfo`**：包含属性表，支持按名称查找子属性
- **`Introspectable`**：封装对象引用 + 类型信息，支持通过路径字符串（如 `"config.watchdog_timeout"`）访问嵌套属性
- **`PropertyInfo`**：属性描述（名称 + TypeInfo 指针）

这些用于字符串到属性的映射，例如 ASCII 协议支持（通过名称而非端点 ID 访问属性）。

```cpp
Introspectable obj = /* ... */;
Introspectable child = obj.get_child("config.watchdog_timeout", strlen("config.watchdog_timeout"));
// child 现在指向 watchdog_timeout 属性
```

---

## 8. 传输层支持

### 8.1 当前支持的传输方式

根据本项目配置，理论上支持以下传输方式：

| 传输方式 | 配置宏 | 当前状态 |
|---------|--------|---------|
| USB CDC | `FIBRE_ENABLE_LIBUSB_BACKEND` | 桩（stub） |
| UART | — | 桩（stub） |
| TCP Client | `FIBRE_ENABLE_TCP_CLIENT_BACKEND` | 桩（stub） |
| TCP Server | `FIBRE_ENABLE_TCP_SERVER_BACKEND` | 桩（stub） |
| CAN | — | 桩 + CANopenNode 独立实现 |

### 8.2 USART3 基础配置

`board.cpp` 中 UART3 已初始化：
```cpp
UART_HandleTypeDef* uart_a = &huart3;
// 引脚：GPIO1 (PA9, AF7), GPIO2 (PA10, AF7)
// 波特率：115200 8N1
```

当 `start_uart_server()` 完成实现后，将通过此 UART 提供 Fibre 协议接入。

### 8.3 通道发现机制

Fibre 使用 `ChannelDiscoverer` 抽象来支持多种传输后端：
- 每种传输后端（USB、UART、TCP）实现 `ChannelDiscoverer` 接口
- 通过 `Context::register_backend()` 注册
- `Domain` 管理发现过程，查找匹配的通道

---

## 9. 代码生成

### 9.1 从接口定义到 C++ 代码

ODrive 使用接口定义文件（.yaml/json）驱动代码生成：

```
接口定义 (interface.yml)
        │
        ▼
   代码生成器 (interface_generator.py)
        │
        ├──▶ interfaces.hpp  — 接口基类定义 (ODriveIntf, MotorIntf, ...)
        │                       每个属性有 getter 模板方法
        │
        └──▶ endpoints.hpp   — 端点 handler 实现
                                embedded_json[] 嵌入的 JSON schema
                                endpoint_handler() 分发函数
                                各种 fibre_property_* 函数
```

### 9.2 `interfaces.hpp` 结构

```cpp
class ODriveIntf {             // 顶层接口
public:
    class ConfigIntf { ... };  // 嵌套配置接口
    class AxisIntf { ... };    // 轴接口
    class MotorIntf { ... };   // 电机接口
    class ControllerIntf { ... }; // 控制器接口
    // ...
};

// 每个接口定义两类 getter：
// 1. 内联 getter：Property<T>{&obj->field}
// 2. placement-new getter：new (ptr) Property<T>{&obj->field}
//    （用于在栈上构造 Property 对象）
```

### 9.3 `ODrive3Intf` — 实现适配器

`endpoints.hpp` 中还定义了 `ODrive3Intf` 类，它继承 `ODriveIntf` 的各子接口，将接口定义的 getter 方法绑定到实际的 C++ 对象实例 `ep_root`。

每个 getter 从 `interfaces.hpp` 的模板方法实例化，传入实际对象指针：

```cpp
// endpoints.hpp 中的示例
class ODrive3Intf : public ODriveIntf::ConfigIntf,
                    public ODriveIntf::CanIntf,
                    public ODriveIntf::AxisIntf,
                    // ...
{
    // 每个 getter 使用 placement-new 在传入的 ptr 位置构造 Property
    static inline void get_vbus_voltage(Odrive* obj, void* ptr) {
        new (ptr) Property<const float>{&obj->vbus_voltage};
    }
};
```

---

## 10. 服务端请求处理流程

### 10.1 完整请求生命周期

```
1. 客户端构造请求包
   ├── 分配 seqno (bit 15 = 0)
   ├── 指定 endpoint_id + expect_response 标志
   ├── 指定期望响应长度
   ├── 填充请求 payload
   └── 填入 trailer (json_crc)

2. 包层发送
   ├── PacketWrapper 添加 0xAA prefix
   ├── 添加 length + CRC8 header
   └── 添加 CRC16 trailer

3. 传输层传输 (UART/USB/CAN)

4. 服务端接收
   ├── PacketUnwrapper 接收并验证包
   ├── LegacyProtocolPacketBased::on_read_finished()
   │   ├── 解析 seqno
   │   ├── 解析 endpoint_id, expect_response
   │   └── 验证 trailer (json_crc 匹配)
   ├── endpoint_handler(endpoint_id, input, output)
   │   └── switch-case 分发到具体处理函数
   │       ├── 读属性：从 C++ 对象读取 → 编码到 output
   │       ├── 写属性：从 input 解码 → 写入 C++ 对象 → 编码新值到 output
   │       ├── Exchange：读取旧值 → 可选写入新值 → 返回旧值到 output
   │       └── 函数调用：写入输入参数端点 → 触发执行 → 读取输出参数端点

5. 服务端发送响应（若 expect_response）
   ├── seqno | 0x8000 (标记为响应)
   ├── 填充响应数据
   └── PacketWrapper 打包发送

6. 客户端接收响应
   ├── PacketUnwrapper 解包
   ├── 匹配 seqno → 找到等待的请求
   ├── 拷贝数据到 rx_buf
   └── 完成回调
```

### 10.2 错误处理

- **Checksum 错误** → 丢弃数据，重新同步（不发送错误响应）
- **端点不存在** → `endpoint_handler()` 返回 false（不崩溃）
- **TX 通道忙** → 暂存 rx，等待 tx 完成再处理
- **协议关闭** → 取消所有 pending/等待中的操作，通知客户端

---

## 11. 客户端操作

### 11.1 客户端发现流程

```
1. 建立物理连接 (UART/USB)
2. 通过端点 0 获取 JSON schema
   ├── offset=0xFFFFFFFF → 获取 json_version_id_
   ├── offset=0 → 获取前 N 字节 JSON
   ├── offset=N → 获取下一段 JSON
   └── ... 直到获取完整 JSON
3. 解析 JSON → 建立本地端点表
4. 计算本地 json_crc（用于后续请求 trailer）
5. 可以开始读/写属性
```

### 11.2 客户端 API（C API / libfibre）

`libfibre.h` 提供了完整的 C API：

```c
// 核心流程
LibFibreCtx* ctx = libfibre_open(event_loop);
LibFibreDomain* domain = libfibre_open_domain(ctx, "serial:COM3", ...);
libfibre_start_discovery(domain, &handle, on_found_object, on_lost_object, on_stopped, cb_ctx);

// 在回调中获取对象后
libfibre_subscribe_to_interface(interface, ...);  // 获取属性/函数列表
libfibre_get_attribute(parent_obj, attr, &child_obj);  // 获取嵌套对象
libfibre_call(func, &call_ctx, ...);  // 调用远程函数
```

对于 v0.1 遗留协议，客户端使用更简单的接口：
```cpp
// LegacyProtocolPacketBased 客户端 API
protocol.start_endpoint_operation(endpoint_id, tx_buf, rx_buf, &handle, callback);
```

### 11.3 C++ 客户端接口（Fibre v0.2 风格，未在主固件中使用）

```cpp
// Domain 管理
Domain* domain = ctx->create_domain("serial:COM3");
domain->start_discovery(on_found_object, on_lost_object);

// 对象和接口
Object* obj;
Interface* interface;
// 通过 discovery 回调获取

// 异步流
EventLoop* loop;
// 所有操作在事件循环上运行
```

---

## 12. 实际使用示例

### 12.1 读取 vbus_voltage（端点 ID = 2）

**请求包构造：**
```
字节 0-1:  SeqNo = 0x0081 (bit 7 = 1 用于 ASCII 协议避让)
字节 2-3:  EndpointID = 0x8002 (bit 15 = 1 期望响应, ID = 2)
字节 4-5:  RespLength = 0x0004 (期望 4 字节 float)
字节 6-...: Payload = 空 (读操作不需要 payload)
字节 N-1,N: Trailer = json_crc (2 bytes LE)
```

**响应包解析：**
```
字节 0-1:  SeqNo = 0x8081 (bit 15 = 1, 响应标记)
字节 2-5:  Payload = vbus_voltage 的 float32 LE 编码
```

### 12.2 写入 requested_state（端点 ID = 135）

**请求包：**
```
SeqNo = 0x0082
EndpointID = 0x8087 (bit 15 = 1, ID = 135 = 0x87)
RespLength = 4
Payload = [0x08, 0x00, 0x00, 0x00]  // AXIS_STATE_CLOSED_LOOP_CONTROL = 8
Trailer = json_crc
```

**响应包：**
```
SeqNo = 0x8082
Payload = [0x08, 0x00, 0x00, 0x00]  // 返回写入后的值
```

### 12.3 读取 JSON Schema（端点 0）

**第一次请求（获取版本）：**
```
SeqNo = 0x0083
EndpointID = 0x0000 (不期望响应)
RespLength = 4
Payload = [0xFF, 0xFF, 0xFF, 0xFF]  // 0xFFFFFFFF offset
Trailer = PROTOCOL_VERSION = 1
```

**获取 JSON 内容：**
```
SeqNo = 0x0084
EndpointID = 0x8000
RespLength = 128  (最大包大小)
Payload = [0x00, 0x00, 0x00, 0x00]  // offset = 0
Trailer = PROTOCOL_VERSION
→ 响应：前 128 字节 JSON 内容
```

### 12.4 使用 oscilloscope 函数

**步骤：**

1. 通过端点 0 获取 JSON → 发现 `oscilloscope.get_val` 函数
   - 端点 ID 65：函数触发点
   - 端点 ID 66：输入参数 `index`
   - 端点 ID 67：输出结果 `val`

2. 写端点 64（size）获取缓冲区大小
3. 写端点 66（index）= 要读取的位置
4. 读端点 65 → 触发 `get_val(index)` 执行
5. 读端点 67（val） → 获取浮点结果

### 12.5 使用 endpoint_ref 进行映射

`endpoint_ref` 类型允许将 GPIO 的模拟/PWM 引脚映射到任意其他端点：

```
// 例如：将 GPIO3 的模拟输入映射到 vbus_voltage (端点 2)
写 gpio3_analog_mapping.endpoint (ID 96):
  json_crc = <当前固件的 json_crc>
  endpoint_id = 2

// 示例 JSON 配置
{
    "name": "gpio3_analog_mapping",
    "type": "object",
    "members": [
        {"name": "endpoint", "id": 96, "type": "endpoint_ref", "access": "rw"},
        {"name": "min",       "id": 97, "type": "float", "access": "rw"},
        {"name": "max",       "id": 98, "type": "float", "access": "rw"}
    ]
}
```

---

## 13. 相关源文件索引

### 核心协议实现

| 文件 | 说明 |
|------|------|
| [`Odriver/fibre-cpp/protocol.hpp`](../Odriver/fibre-cpp/protocol.hpp) | Property 模板、Codec 序列化、endpoint_ref_t 定义 |
| [`Odriver/fibre-cpp/legacy_protocol.hpp`](../Odriver/fibre-cpp/legacy_protocol.hpp) | PacketWrapper/Unwrapper、LegacyProtocolPacketBased 声明 |
| [`Odriver/fibre-cpp/legacy_protocol.cpp`](../Odriver/fibre-cpp/legacy_protocol.cpp) | 包处理状态机、端点请求/响应处理、流控 |
| [`Odriver/fibre-cpp/crc.hpp`](../Odriver/fibre-cpp/crc.hpp) | CRC8/CRC16 计算 |
| [`Odriver/fibre-cpp/include/fibre/simple_serdes.hpp`](../Odriver/fibre-cpp/include/fibre/simple_serdes.hpp) | Little/Big-endian 序列化 |

### 类型自省

| 文件 | 说明 |
|------|------|
| [`Odriver/fibre-cpp/include/fibre/introspection.hpp`](../Odriver/fibre-cpp/include/fibre/introspection.hpp) | TypeInfo、Introspectable、FibrePropertyTypeInfo |

### 自动生成代码

| 文件 | 说明 |
|------|------|
| [`Odriver/autogen/interfaces.hpp`](../Odriver/autogen/interfaces.hpp) | 接口基类（ODriveIntf、MotorIntf、…），~1200 行 |
| [`Odriver/autogen/endpoints.hpp`](../Odriver/autogen/endpoints.hpp) | 嵌入式 JSON schema、endpoint_handler() 分发、~300+ 端点处理 |

### C API

| 文件 | 说明 |
|------|------|
| [`Odriver/fibre-cpp/include/fibre/libfibre.h`](../Odriver/fibre-cpp/include/fibre/libfibre.h) | 完整 C API 头文件 (~600 行注释) |

### Fibre 公共接口

| 文件 | 说明 |
|------|------|
| [`Odriver/fibre-cpp/include/fibre/fibre.hpp`](../Odriver/fibre-cpp/include/fibre/fibre.hpp) | Context、Domain、EventLoop、Function、Object 定义 |
| [`Odriver/fibre-cpp/include/fibre/async_stream.hpp`](../Odriver/fibre-cpp/include/fibre/async_stream.hpp) | 异步流抽象 |
| [`Odriver/fibre-cpp/include/fibre/callback.hpp`](../Odriver/fibre-cpp/include/fibre/callback.hpp) | 回调工具 |
| [`Odriver/fibre-cpp/include/fibre/bufptr.hpp`](../Odriver/fibre-cpp/include/fibre/bufptr.hpp) | Buffer 指针包装 |
| [`Odriver/fibre-cpp/include/fibre/event_loop.hpp`](../Odriver/fibre-cpp/include/fibre/event_loop.hpp) | 事件循环抽象 |
| [`Odriver/fibre-cpp/include/fibre/channel_discoverer.hpp`](../Odriver/fibre-cpp/include/fibre/channel_discoverer.hpp) | 通道发现抽象 |

### 应用层集成

| 文件 | 说明 |
|------|------|
| [`Odriver/Port/Board/board.cpp`](../Odriver/Port/Board/board.cpp) | 硬件初始化（UART、GPIO） |
| [`Odriver/Port/Application/product_main.cpp`](../Odriver/Port/Application/product_main.cpp) | `rtos_main()` 入口，ODrive 对象初始化 |
| [`Odriver/Port/Application/odrive_application.hpp`](../Odriver/Port/Application/odrive_application.hpp) | ODrive 全局对象声明、BoardConfig_t |

---

## 附录 A：端点 ID 速查表

以下是关键端点 ID：

| ID | 路径 | 类型 | 访问 |
|----|------|------|------|
| 0 | （JSON schema） | json | r |
| 1 | error | uint8 | rw |
| 2 | vbus_voltage | float | r |
| 3 | ibus | float | r |
| 4 | ibus_report_filter_k | float | rw |
| 5 | serial_number | uint64 | r |
| 13 | brake_resistor_armed | bool | r |
| 16 | n_evt_sampling | uint32 | r |
| 17 | n_evt_control_loop | uint32 | r |
| 35 | system_stats.uptime | uint32 | r |
| 64 | oscilloscope.size | uint32 | r |
| 65 | oscilloscope.get_val | function | — |
| 68 | can.error | uint8 | rw |
| 69 | can.config.baud_rate | uint32 | rw |
| 73 | config.enable_uart_a | bool | rw |
| 81 | config.usb_cdc_protocol | uint8 | rw |
| 85 | config.max_regen_current | float | rw |
| 130 | axis0.error | uint32 | rw |
| 134 | axis0.current_state | uint8 | r |
| 135 | axis0.requested_state | uint8 | rw |
| 137 | axis0.config.startup_motor_calibration | bool | rw |
| 184 | axis0.motor.last_error_time | float | rw |
| 185 | axis0.motor.error | uint32 | rw |
| 186 | axis0.motor.is_armed | bool | r |

完整列表见 `embedded_json[]` 数组（[endpoints.hpp](../Odriver/autogen/endpoints.hpp#L31)）。

---

## 附录 B：Axis State 枚举值

| 值 | 状态 | 说明 |
|----|------|------|
| 0 | UNDEFINED | 未定义 |
| 1 | IDLE | 空闲 |
| 2 | STARTUP_SEQUENCE | 启动序列 |
| 3 | FULL_CALIBRATION_SEQUENCE | 完全校准流程 |
| 4 | MOTOR_CALIBRATION | 电机校准（电阻/电感测量） |
| 6 | ENCODER_INDEX_SEARCH | 编码器索引搜索 |
| 7 | ENCODER_OFFSET_CALIBRATION | 编码器偏移校准 |
| 8 | CLOSED_LOOP_CONTROL | 闭环控制（正常运行状态） |
| 9 | LOCKIN_SPIN | Lockin 旋转 |
| 10 | ENCODER_DIR_FIND | 编码器方向检测 |
| 11 | HOMING | 回零 |
| 12 | ENCODER_HALL_POLARITY_CALIBRATION | Hall 极性校准 |
| 13 | ENCODER_HALL_PHASE_CALIBRATION | Hall 相位校准 |

## 附录 C：Control Mode 枚举值

| 值 | 模式 | 说明 |
|----|------|------|
| 0 | VOLTAGE_CONTROL | 电压控制 |
| 1 | TORQUE_CONTROL | 力矩控制 |
| 2 | VELOCITY_CONTROL | 速度控制 |
| 3 | POSITION_CONTROL | 位置控制 |

## 附录 D：与 ODrive v3 的差异

| 方面 | ODrive v3 | 本 G4 移植 |
|------|-----------|-----------|
| 协议版本 | Fibre v0.1 + 部分 v0.2 | Fibre v0.1（仅遗留协议） |
| 端点数量 | ~500+ | ~300+（单轴，无 CAN 服务） |
| ASCII 协议 | 支持 | 支持（format_traits 保留） |
| USB/UART 服务 | 完整实现 | 桩（stub），待实现 |
| CAN 服务 | 通过 Fibre CAN 后端 | 独立 CANopenNode 实现 |
| 对象模型 | 完整的 Domain/Object/Interface | 仅 LegacyProtocol |
| 内存占用 | 128KB+ RAM | 32KB RAM（需精简） |
