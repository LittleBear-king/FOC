# CANopen 当前实现与测试指南

本文档只描述当前工程中已经接入的 CANopenNode、FDCAN 适配和对象字典。协议栈源码位于 `Middlewares/Third_Party/CANopenNode`，适配层位于 `Odriver/Platform/CANopen`，对象字典生成文件位于 `Tools/CANopenOD/generated`。

## 1. 当前配置

| 项目 | 当前值 |
|---|---:|
| Node-ID | `1` |
| 波特率 | `1 Mbit/s` |
| 帧类型 | Classic CAN，扩展 29 位 ID |
| Heartbeat | `1000 ms` |
| TPDO 周期 | `10 ms` |
| MIT 命令超时 | `100 ms` |
| CiA 402/ODrive bridge | 已启用 |

配置定义在 `Odriver/Platform/product_config.h`。

## 2. 扩展 ID 映射

扩展 ID 基础为 `0x18FF0000`，Node-ID 为 1 时：

| 功能 | 方向 | 扩展 ID |
|---|---|---:|
| NMT | 主站 -> 驱动器 | `0x18FF0000` |
| EMCY | 驱动器 -> 主站 | `0x18FF0801` |
| TPDO1 | 驱动器 -> 主站 | `0x18FF1801` |
| RPDO1 | 主站 -> 驱动器 | `0x18FF2001` |
| SDO 响应 | 驱动器 -> 主站 | `0x18FF5801` |
| SDO 请求 | 主站 -> 驱动器 | `0x18FF6001` |
| Heartbeat | 驱动器 -> 主站 | `0x18FF7001` |

映射代码位于 [`canopen_driver.c:14`](../Odriver/Platform/CANopen/canopen_driver.c:14)。主站必须发送扩展帧；当前不会接收标准 11 位 `0x601`、`0x201` 等帧。

## 3. 对象字典分组

当前生成对象字典中的主要厂商对象：

| 索引 | 用途 |
|---:|---|
| `0x2000` | 设备命令、故障复位、配置控制 |
| `0x2100` | MIT 原始命令桥接 |
| `0x2110` | 解码后的控制命令 |
| `0x2120` | MIT 量程配置 |
| `0x2121` | 反馈量程配置 |
| `0x2140` | 实时状态 |
| `0x2141` | 错误状态 |
| `0x2210` | 编码器参数 |
| `0x2300` | 校准和回零状态 |
| `0x2400` | 配置存储和复位 |

`0x2141` 的字段在 [`canopen.cpp:161`](../Odriver/Platform/CANopen/canopen.cpp:161) 同步，错误码详情见 [`ERROR_CODE_REFERENCE_CN.md`](ERROR_CODE_REFERENCE_CN.md)。

## 4. 推荐测试流程

```text
确认 Heartbeat
  -> 读取 0x2141 错误
  -> 清除错误
  -> 读取 Axis State
  -> 执行编码器/电机校准
  -> 设置控制模式和量程
  -> 发送零力矩 MIT 帧
  -> 请求闭环
  -> 检查 0x2101/0x2140 状态反馈
  -> 小步增加 Kp、Kd 或目标力矩
```

SDO 使用标准小端格式：`0x40` 读、`0x2F` 写 1 字节、`0x2B` 写 2 字节、`0x23` 写 4 字节。SDO 请求 ID 为 `0x18FF6001`，响应 ID 为 `0x18FF5801`。

## 5. MIT 命令

启用 ODrive bridge 后，`0x2100` 的 8 字节命令由 `apply_mit_command()` 解包到 `0x2110`。位置、速度、Kp、Kd 和力矩均依据 `0x2120` 的量程线性解码。实现位置：[`canopen.cpp:42`](../Odriver/Platform/CANopen/canopen.cpp:42)。

发送 MIT 命令前必须：

- 确认编码器位置和速度估计有效。
- 先发送零力矩、低增益帧。
- 控制命令必须周期发送，避免超过 `100 ms` 命令超时。
- 发生错误时先停机、清错，再重新使能。

## 6. 状态与错误

实时状态 `0x2140` 包含位置、速度、力矩、电流、母线电压、轴状态、状态字和最后命令年龄。`0x2141` 包含系统、轴、电机、编码器、控制器和 CANopen 错误。

节点是否有错误通过 `0x1001` 的通用错误寄存器反映。CANopen 初始化失败会写入 `odrv_canopen_last_error`，编码位置为 [`canopen.cpp:317`](../Odriver/Platform/CANopen/canopen.cpp:317)。

## 7. 当前限制

- 当前使用扩展帧自定义映射，不是标准默认 11 位 COB-ID。
- 对象字典是生成文件，修改后必须重新检查 `OD.h/.c` 和运行时字段映射。
- CANopen 线程不能承担电流环和 PWM 实时工作。
- NVM 保存/擦除需要电机停机，不能在 armed 状态执行。
- 旧文档中“建议实现”的 PDO、EMCY 或 CiA 402 功能，只有在当前源码存在对应路径时才视为已交付。
