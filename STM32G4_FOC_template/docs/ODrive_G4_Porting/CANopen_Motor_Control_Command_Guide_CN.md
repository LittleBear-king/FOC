# ODrive G4 CANopen 电机控制命令指南

## 1. 当前固件通信参数

本工程使用 CANopenNode，并将标准 CANopen 11 位 COB-ID 映射到自定义 29 位扩展帧。

| 参数 | 当前值 |
|---|---:|
| Node ID | 1 |
| 波特率 | 1 Mbps |
| CAN帧格式 | Classic CAN |
| 标识符格式 | 29位扩展帧 |
| SDO请求 | `0x18FF6001` |
| SDO响应 | `0x18FF5801` |
| RPDO1命令 | `0x18FF2001` |
| TPDO1反馈 | `0x18FF1801` |
| Heartbeat | `0x18FF7001` |
| NMT | `0x18FF0000` |

所有多字节数据均采用小端格式，即低字节在前。

> 注意：CAN工具发送时必须选择 Extended ID。使用标准帧 `0x601`、`0x201` 无法被当前固件接收。

## 2. 当前支持的 CiA402模式

对象 `0x6060:00` 用于选择工作模式。

| `0x6060`值 | 模式 | ODrive内部控制模式 | ODrive输入模式 |
|---:|---|---|---|
| 1 | Profile Position | Position | Position Filter |
| 3 | Profile Velocity | Velocity | Velocity Ramp |
| 4 | Profile Torque | Torque | Torque Ramp |
| 8 | Cyclic Synchronous Position | Position | Passthrough |
| 9 | Cyclic Synchronous Velocity | Velocity | Passthrough |
| 10 | Cyclic Synchronous Torque | Torque | Passthrough |

`0x6060=9` 是 CiA402同步速度模式，不是 ODrive内部的 MIT输入模式。两者只是枚举数值相同。

当前 CANopen桥尚未提供完整 MIT PDO，因为现有 RPDO没有映射 MIT的 `kp`、`kd` 和目标速度。后续应通过制造商自定义对象实现 MIT命令。

## 3. SDO基本格式

SDO请求 CAN ID：

```text
0x18FF6001
```

SDO成功响应 CAN ID：

```text
0x18FF5801
```

常用命令字：

| 命令字 | 操作 |
|---:|---|
| `0x2F` | 写入1字节 |
| `0x2B` | 写入2字节 |
| `0x23` | 写入4字节 |
| `0x40` | 读取对象 |
| `0x60` | 写入成功响应 |

## 4. RPDO1命令格式

RPDO1 CAN ID：

```text
0x18FF2001
```

当前 RPDO1固定为8字节：

| 字节 | 对象 | 类型 | 换算 |
|---|---|---|---|
| 0～1 | `0x6040 Controlword` | `uint16` | 原始值 |
| 2～3 | `0x6071 Target Torque` | `int16` | `raw / 1000 = Nm` |
| 4～7 | `0x607A Target Position` | `int32` | `raw / 10000 = turn` |

通用格式：

```text
Byte 0  Byte 1  Byte 2  Byte 3  Byte 4  Byte 5  Byte 6  Byte 7
CW_L    CW_H    TQ_L    TQ_H    POS0    POS1    POS2    POS3
```

使能运行使用：

```text
Controlword = 0x000F
```

## 5. TPDO1反馈格式

TPDO1 CAN ID：

```text
0x18FF1801
```

| 字节 | 对象 | 类型 | 换算 |
|---|---|---|---|
| 0～3 | `0x6064 Position Actual` | `int32` | `raw / 10000 = turn` |
| 4～7 | `0x606C Velocity Actual` | `int32` | `raw / 10000 = turn/s` |

例如：

```text
10 27 00 00 00 00 00 00
```

位置原始值为 `0x00002710 = 10000`，因此实际位置为 `1.0 turn`。

## 6. 最低风险的零转矩闭环测试

### 6.1 设置同步转矩模式

写入 `0x6060:00 = 10`：

```text
CAN ID: 0x18FF6001
DATA:   2F 60 60 00 0A 00 00 00
```

正常响应：

```text
CAN ID: 0x18FF5801
DATA:   60 60 60 00 00 00 00 00
```

### 6.2 零转矩使能

```text
CAN ID: 0x18FF2001
DATA:   0F 00 00 00 00 00 00 00
```

含义：

```text
Controlword    = 0x000F
Target Torque  = 0 Nm
Target Position = 0 turn（转矩模式下不使用）
```

设备正常时应满足：

```text
axis.current_state = CLOSED_LOOP_CONTROL (8)
motor.is_armed     = true
motor.error        = 0
```

## 7. 转矩控制命令

转矩换算：

```text
raw_torque = torque_Nm × 1000
```

### 7.1 正向0.1 Nm

```text
0.1 × 1000 = 100 = 0x0064
```

```text
CAN ID: 0x18FF2001
DATA:   0F 00 64 00 00 00 00 00
```

### 7.2 正向0.3 Nm

```text
0.3 × 1000 = 300 = 0x012C
```

```text
CAN ID: 0x18FF2001
DATA:   0F 00 2C 01 00 00 00 00
```

### 7.3 反向0.3 Nm

`-300`的16位补码为 `0xFED4`：

```text
CAN ID: 0x18FF2001
DATA:   0F 00 D4 FE 00 00 00 00
```

### 7.4 转矩归零

```text
CAN ID: 0x18FF2001
DATA:   0F 00 00 00 00 00 00 00
```

首次测试建议从 `±0.1 Nm`开始，确认方向、电流采样和机械负载正常后再逐步增加。

## 8. 速度控制命令

速度目标 `0x60FF` 当前没有映射到 RPDO1，需要通过 SDO写入。

速度换算：

```text
raw_velocity = velocity_turn_per_second × 10000
```

### 8.1 设置同步速度模式

```text
CAN ID: 0x18FF6001
DATA:   2F 60 60 00 09 00 00 00
```

### 8.2 设置1 turn/s

`1 × 10000 = 10000 = 0x00002710`：

```text
CAN ID: 0x18FF6001
DATA:   23 FF 60 00 10 27 00 00
```

### 8.3 使能闭环

可以使用 RPDO发送控制字：

```text
CAN ID: 0x18FF2001
DATA:   0F 00 00 00 00 00 00 00
```

### 8.4 速度归零

```text
CAN ID: 0x18FF6001
DATA:   23 FF 60 00 00 00 00 00
```

## 9. 位置控制命令

位置换算：

```text
raw_position = position_turn × 10000
```

位置控制前应先读取当前位置，再将初始目标设置为当前位置，防止使能瞬间跳动。

### 9.1 读取实际位置

读取 `0x6064:00`：

```text
CAN ID: 0x18FF6001
DATA:   40 64 60 00 00 00 00 00
```

响应中的 Byte 4～7 是位置原始值。

### 9.2 设置同步位置模式

```text
CAN ID: 0x18FF6001
DATA:   2F 60 60 00 08 00 00 00
```

### 9.3 设置目标位置并使能

例如目标位置为 `1.0 turn`：

```text
1.0 × 10000 = 10000 = 0x00002710
```

```text
CAN ID: 0x18FF2001
DATA:   0F 00 00 00 10 27 00 00
```

转矩字段在位置模式下作为前馈转矩参与控制。首次测试应保持为零。

## 10. 清除错误

当前桥通过 Controlword bit 7的上升沿执行：

```cpp
odrv.clear_errors();
axis.requested_state = IDLE;
```

为了确保产生上升沿，建议先写零，再写 `0x0080`。

### 10.1 Controlword清零

```text
CAN ID: 0x18FF6001
DATA:   2B 40 60 00 00 00 00 00
```

### 10.2 触发故障复位

```text
CAN ID: 0x18FF6001
DATA:   2B 40 60 00 80 00 00 00
```

### 10.3 清除复位位

```text
CAN ID: 0x18FF6001
DATA:   2B 40 60 00 00 00 00 00
```

清错完成后重新选择模式、设置安全目标，再发送 `Controlword=0x000F`。

## 11. 状态字读取

读取 `0x6041:00`：

```text
CAN ID: 0x18FF6001
DATA:   40 41 60 00 00 00 00 00
```

常用状态位：

| Bit | 含义 |
|---:|---|
| 0 | Ready to switch on |
| 1 | Switched on |
| 2 | Operation enabled |
| 3 | Fault |
| 5 | Quick stop inactive |
| 6 | Switch on disabled |

正常闭环运行时典型状态字为：

```text
0x0027
```

## 12. 停止与安全注意事项

停止电机时应先将目标转矩或目标速度归零，再退出闭环。

当前 `canopen_node_g4.cpp` 中“Controlword低四位不是 `0xF` 时请求 IDLE”的代码曾为调试被注释。如果当前版本仍保持注释状态，则仅发送 `Controlword=0` 不会让轴自动退出闭环。

产品版本应恢复以下逻辑：

```cpp
if ((controlword & 0x000FU) != 0x000FU) {
    if (axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL) {
        axis.requested_state_ = Axis::AXIS_STATE_IDLE;
    }
}
```

同时应增加 RPDO通信看门狗：

```text
普通控制建议超时：50～200 ms
MIT控制建议超时：10～50 ms
```

超时后至少执行：

```text
目标转矩归零
请求进入IDLE
上报通信故障
```

## 13. 推荐调试顺序

1. 确认 Heartbeat `0x18FF7001`存在。
2. 用 SDO读取 `0x6041`，确认 SDO通信正常。
3. 设置 `0x6060=10`同步转矩模式。
4. RPDO发送零转矩和 `Controlword=0x000F`。
5. 确认状态字 bit 2置位。
6. 发送 `+0.1 Nm`。
7. 发送零转矩。
8. 发送 `-0.1 Nm`。
9. 再测试 `±0.3 Nm`。
10. 验证故障复位和安全退出。
11. 最后测试速度和位置模式。

## 14. 常用帧速查表

| 操作 | CAN ID | DATA |
|---|---|---|
| 同步转矩模式 | `0x18FF6001` | `2F 60 60 00 0A 00 00 00` |
| 零转矩使能 | `0x18FF2001` | `0F 00 00 00 00 00 00 00` |
| `+0.1 Nm` | `0x18FF2001` | `0F 00 64 00 00 00 00 00` |
| `+0.3 Nm` | `0x18FF2001` | `0F 00 2C 01 00 00 00 00` |
| `-0.3 Nm` | `0x18FF2001` | `0F 00 D4 FE 00 00 00 00` |
| 同步速度模式 | `0x18FF6001` | `2F 60 60 00 09 00 00 00` |
| `1 turn/s` | `0x18FF6001` | `23 FF 60 00 10 27 00 00` |
| 同步位置模式 | `0x18FF6001` | `2F 60 60 00 08 00 00 00` |
| `1 turn`位置目标 | `0x18FF2001` | `0F 00 00 00 10 27 00 00` |
| 读取状态字 | `0x18FF6001` | `40 41 60 00 00 00 00 00` |
| 读取实际位置 | `0x18FF6001` | `40 64 60 00 00 00 00 00` |
| Controlword清零 | `0x18FF6001` | `2B 40 60 00 00 00 00 00` |
| 故障复位 | `0x18FF6001` | `2B 40 60 00 80 00 00 00` |

