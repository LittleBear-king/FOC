# 机器人关节驱动 CANopen 对象字典设计

## 1. 文档目的

本文档定义一套面向单轴机器人关节驱动器的 CANopen 对象字典。它不是对当前 CiA 402 对象的简单扩充，而是一套适合本工程长期使用的新协议。

设计目标：

- 一帧 RPDO 完整携带 MIT 控制命令；
- 一帧 TPDO 同时返回位置、速度、输出力矩和状态；
- 实时控制帧固定为 8 字节，适用于 Classic CAN；
- 参数、校准、诊断和 Flash 保存通过 SDO 完成；
- 支持通信看门狗，主站掉线后自动退出闭环；
- 对象的物理单位、缩放和权限清晰；
- CANopenEditor 重新生成 OD 后，只需在固件桥接层实现对象与 MotorControl 的转换。

本文档按单轴设备设计。多个关节使用不同 Node-ID，不在一个节点内复制多套轴对象。

---

## 2. 总体通信模型

### 2.1 通信通道

| 通道 | 用途 | 推荐方式 |
|---|---|---|
| NMT | 节点启动、停止、复位 | CANopen 标准服务 |
| Heartbeat | 节点在线状态 | 100～1000 ms |
| RPDO1 | MIT 实时命令 | 1 kHz 或控制器需要的周期 |
| TPDO1 | 关节实时反馈 | 与 RPDO1 同频或降频发送 |
| RPDO2 | 非 MIT 的简单运行命令，可选 | 事件触发 |
| TPDO2 | 电气与诊断快速反馈，可选 | 10～100 ms |
| SDO | 配置、校准、错误详情和保存 | 非实时访问 |
| EMCY | 严重故障主动上报 | 故障发生时发送 |

### 2.2 推荐 COB-ID

如果使用标准 11 位 CANopen ID：

| 功能 | COB-ID |
|---|---:|
| NMT | `0x000` |
| SYNC | `0x080` |
| EMCY | `0x080 + Node-ID` |
| TPDO1 | `0x180 + Node-ID` |
| RPDO1 | `0x200 + Node-ID` |
| TPDO2 | `0x280 + Node-ID` |
| RPDO2 | `0x300 + Node-ID` |
| SDO响应 | `0x580 + Node-ID` |
| SDO请求 | `0x600 + Node-ID` |
| Heartbeat | `0x700 + Node-ID` |

如果项目继续使用29位扩展ID，应只在底层驱动中进行ID转换，对象字典和PDO内容保持不变。

---

## 3. 数据表示规则

### 3.1 字节序

- 普通 CANopen 多字节对象使用小端序；
- MIT 打包对象按本文规定的 Byte 0～Byte 7 解析；
- 不允许直接依赖 C/C++ 位域结构体布局；
- 固件必须使用移位和掩码显式打包、解包。

### 3.2 基本物理单位

| 物理量 | 内部单位 |
|---|---|
| 机械位置 | turn，机械转数 |
| 机械速度 | turn/s |
| 力矩 | N·m |
| 电流 | A |
| 电压 | V |
| 温度 | ℃ |
| 时间 | ms |
| MIT Kp | N·m/turn |
| MIT Kd | N·m/(turn/s) |

### 3.3 MIT线性量化公式

浮点数转换到无符号整数：

```text
raw = round((value - min) × (2^bits - 1) / (max - min))
```

无符号整数恢复到浮点数：

```text
value = raw × (max - min) / (2^bits - 1) + min
```

发送前必须将 `value` 限制到 `[min, max]`。

---

## 4. 实时 MIT 命令帧：RPDO1

## 4.1 PDO映射对象

在 CANopenEditor 中创建：

| 索引 | 子索引 | 名称 | 数据类型 | 属性 | PDO映射 |
|---|---:|---|---|---|---|
| `0x2100` | `00` | MIT Command Packed | UNSIGNED64 | rw | 是，RPDO |

RPDO1映射参数 `0x1600`：

| 子索引 | 值 | 含义 |
|---:|---:|---|
| `00` | `1` | 一个映射对象 |
| `01` | `0x21000040` | `0x2100:00`，长度64位 |

RPDO1通信参数 `0x1400`建议：

| 子索引 | 建议值 | 含义 |
|---:|---:|---|
| `01` | `0x200 + Node-ID` | COB-ID |
| `02` | `1`或`255` | 同步或异步 |
| `05` | `0` | 事件定时器不用于控制超时 |

推荐首版使用异步RPDO，收到一帧立即更新目标。系统稳定后可以改成同步RPDO，在SYNC到来时统一生效。

## 4.2 MIT帧布局

MIT命令采用标准的 `16 + 12 + 12 + 12 + 12 = 64 bit`布局：

| 字节 | 位 | 内容 |
|---:|---|---|
| Byte 0 | 7:0 | Position[15:8] |
| Byte 1 | 7:0 | Position[7:0] |
| Byte 2 | 7:0 | Velocity[11:4] |
| Byte 3 | 7:4 | Velocity[3:0] |
| Byte 3 | 3:0 | Kp[11:8] |
| Byte 4 | 7:0 | Kp[7:0] |
| Byte 5 | 7:0 | Kd[11:4] |
| Byte 6 | 7:4 | Kd[3:0] |
| Byte 6 | 3:0 | TorqueFF[11:8] |
| Byte 7 | 7:0 | TorqueFF[7:0] |

解包伪代码：

```cpp
uint16_t p_raw  = (data[0] << 8) | data[1];
uint16_t v_raw  = (data[2] << 4) | (data[3] >> 4);
uint16_t kp_raw = ((data[3] & 0x0f) << 8) | data[4];
uint16_t kd_raw = (data[5] << 4) | (data[6] >> 4);
uint16_t t_raw  = ((data[6] & 0x0f) << 8) | data[7];
```

解包后映射到当前控制器：

```text
axis.controller_.config_.control_mode = POSITION_CONTROL
axis.controller_.config_.input_mode   = INPUT_MODE_MIT
axis.controller_.input_pos_           = position_turn
axis.controller_.input_vel_           = velocity_turn_s
axis.controller_.input_kp_            = kp
axis.controller_.input_kd_            = kd
axis.controller_.input_torque_        = torque_ff_nm
```

每次收到合法MIT帧后必须刷新通信看门狗。

## 4.3 MIT默认量程

量程不写死在帧格式中，由对象 `0x2120`配置。

推荐机器人关节初始值：

| 参数 | 最小值 | 最大值 | 位数 | 典型分辨率 |
|---|---:|---:|---:|---:|
| Position | -12.5 turn | +12.5 turn | 16 | 0.000381 turn |
| Velocity | -20 turn/s | +20 turn/s | 12 | 0.00977 turn/s |
| Kp | 0 | 25 N·m/turn | 12 | 0.00611 |
| Kd | 0 | 5 N·m/(turn/s) | 12 | 0.00122 |
| TorqueFF | -5 N·m | +5 N·m | 12 | 0.00244 N·m |

实际范围必须同时受MotorControl内部限幅约束。PDO量程大于内部安全限制，不代表驱动器允许输出更大力矩。

---

## 5. 实时反馈帧：TPDO1

## 5.1 PDO映射对象

在 CANopenEditor 中创建：

| 索引 | 子索引 | 名称 | 数据类型 | 属性 | PDO映射 |
|---|---:|---|---|---|---|
| `0x2101` | `00` | Joint Feedback Packed | UNSIGNED64 | ro | 是，TPDO |

TPDO1映射参数 `0x1A00`：

| 子索引 | 值 | 含义 |
|---:|---:|---|
| `00` | `1` | 一个映射对象 |
| `01` | `0x21010040` | `0x2101:00`，长度64位 |

## 5.2 反馈帧布局

反馈帧采用四个16位字段：

| 字节 | 对象 | 类型 | 说明 |
|---|---|---|---|
| Byte 0～1 | Position | int16 | 量化机械位置 |
| Byte 2～3 | Velocity | int16 | 量化机械速度 |
| Byte 4～5 | Torque | int16 | 估算输出力矩 |
| Byte 6～7 | Status | uint16 | 实时状态位 |

所有16位字段在CAN帧中使用小端序。

位置、速度和力矩使用对称有符号量化：

```text
position_raw = clamp(position / position_feedback_range × 32767)
velocity_raw = clamp(velocity / velocity_feedback_range × 32767)
torque_raw   = clamp(torque   / torque_feedback_range   × 32767)
```

恢复公式：

```text
position = position_raw × position_feedback_range / 32767
velocity = velocity_raw × velocity_feedback_range / 32767
torque   = torque_raw   × torque_feedback_range   / 32767
```

推荐力矩反馈来源：

```text
torque_estimate = motor.current_control_.Iq_measured_ × motor.config_.torque_constant
```

如果需要反馈“控制器最终命令力矩”，可另通过SDO对象读取，不应与实际估算力矩混为一谈。

## 5.3 Status状态位

| Bit | 名称 | 置位条件 |
|---:|---|---|
| 0 | READY | 初始化完成，可接受命令 |
| 1 | ENABLED | 当前处于闭环控制 |
| 2 | ARMED | PWM功率级已使能 |
| 3 | FAULT | 存在系统、轴、电机、编码器或控制器错误 |
| 4 | WARNING | 存在非致命警告 |
| 5 | WATCHDOG_OK | MIT通信未超时 |
| 6 | POSITION_VALID | 位置估计有效 |
| 7 | VELOCITY_VALID | 速度估计有效 |
| 8 | CALIBRATED | 电机和编码器校准有效 |
| 9 | TARGET_REACHED | 轨迹或位置目标到达 |
| 10 | CURRENT_LIMIT | 输出受到电流/力矩限制 |
| 11 | VOLTAGE_LIMIT | 输出受到母线电压或调制限制 |
| 12 | OVER_TEMP | 过温或温度限制活动 |
| 13 | ESTOP | 急停状态 |
| 14 | STO | 安全转矩关闭状态，若硬件支持 |
| 15 | RESERVED | 保留，发送0 |

状态位只表达高频摘要；详细状态和错误通过 `0x2140`～`0x2143`读取。

---

## 6. 厂商自定义对象规划

建议厂商对象统一放在 `0x2000～0x5FFF`。

## 6.1 设备命令对象 `0x2000`

对象类型：RECORD。

| 子索引 | 名称 | 类型 | 权限 | 默认值 | 说明 |
|---:|---|---|---|---:|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | 8 | 子项数量 |
| 01 | Device Command | UNSIGNED16 | rw | 0 | 写命令触发操作 |
| 02 | Command Sequence | UNSIGNED16 | rw | 0 | 主站递增序号 |
| 03 | Last Accepted Sequence | UNSIGNED16 | ro | 0 | 最后接受的序号 |
| 04 | Command Result | UNSIGNED16 | ro | 0 | 命令结果 |
| 05 | Requested Axis State | UNSIGNED8 | rw | 1 | 请求轴状态 |
| 06 | Control Profile | UNSIGNED8 | rw | 0 | 当前控制协议 |
| 07 | Enable Request | BOOLEAN | rw | 0 | 请求进入闭环 |
| 08 | Fault Reset | BOOLEAN | rw | 0 | 上升沿清错 |

Device Command建议值：

| 值 | 命令 |
|---:|---|
| 0 | 无操作 |
| 1 | 进入IDLE |
| 2 | 进入闭环 |
| 3 | 全校准 |
| 4 | 电机校准 |
| 5 | 编码器校准 |
| 6 | Homing |
| 7 | 清除错误 |
| 8 | 保存配置 |
| 9 | 恢复产品默认配置 |
| 10 | 重启 |
| 11 | 进入Bootloader |
| 12 | 急停 |

危险命令建议要求 `Command Sequence`发生变化才执行，防止SDO重传造成重复动作。

Control Profile建议值：

| 值 | 模式 |
|---:|---|
| 0 | Disabled |
| 1 | Torque |
| 2 | Velocity |
| 3 | Position |
| 4 | MIT Impedance |
| 5 | Homing |

## 6.2 普通运动命令 `0x2110`

对象类型：RECORD，主要用于SDO调试或可选RPDO2。

| 子索引 | 名称 | 类型 | 权限 | 单位 |
|---:|---|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | - |
| 01 | Target Position | REAL32 | rw | turn |
| 02 | Target Velocity | REAL32 | rw | turn/s |
| 03 | Target Torque | REAL32 | rw | N·m |
| 04 | MIT Kp | REAL32 | rw | N·m/turn |
| 05 | MIT Kd | REAL32 | rw | N·m/(turn/s) |
| 06 | Command Timestamp | UNSIGNED32 | rw | ms |
| 07 | Command Sequence | UNSIGNED16 | rw | - |

这些对象是MIT打包命令的“可读镜像”。收到RPDO1后固件应更新镜像，方便调试器和上位机通过SDO查看最近一次命令。

## 6.3 MIT量程配置 `0x2120`

对象类型：RECORD，保存到Flash。

| 子索引 | 名称 | 类型 | 权限 | 默认值 |
|---:|---|---|---|---:|
| 00 | Highest sub-index | UNSIGNED8 | ro | 10 |
| 01 | Position Min | REAL32 | rw | -12.5 turn |
| 02 | Position Max | REAL32 | rw | +12.5 turn |
| 03 | Velocity Min | REAL32 | rw | -20 turn/s |
| 04 | Velocity Max | REAL32 | rw | +20 turn/s |
| 05 | Kp Min | REAL32 | rw | 0 |
| 06 | Kp Max | REAL32 | rw | 25 |
| 07 | Kd Min | REAL32 | rw | 0 |
| 08 | Kd Max | REAL32 | rw | 5 |
| 09 | Torque Min | REAL32 | rw | -5 N·m |
| 0A | Torque Max | REAL32 | rw | +5 N·m |

写入时必须校验 `max > min`、数值有限且不超出产品安全范围。

## 6.4 反馈量程配置 `0x2121`

| 子索引 | 名称 | 类型 | 权限 | 默认值 |
|---:|---|---|---|---:|
| 00 | Highest sub-index | UNSIGNED8 | ro | 3 |
| 01 | Position Feedback Range | REAL32 | rw | 12.5 turn |
| 02 | Velocity Feedback Range | REAL32 | rw | 20 turn/s |
| 03 | Torque Feedback Range | REAL32 | rw | 5 N·m |

三项均表示对称范围，例如位置范围12.5表示`-12.5～+12.5 turn`。

## 6.5 安全与看门狗 `0x2130`

| 子索引 | 名称 | 类型 | 权限 | 默认值 | 说明 |
|---:|---|---|---|---:|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | 10 | - |
| 01 | Command Watchdog Enable | BOOLEAN | rw | 1 | 启用命令超时保护 |
| 02 | Command Watchdog Timeout | UNSIGNED16 | rw | 20 ms | MIT命令超时 |
| 03 | Timeout Action | UNSIGNED8 | rw | 2 | 超时动作 |
| 04 | Position Limit Min | REAL32 | rw | 产品定义 | 软件下限 |
| 05 | Position Limit Max | REAL32 | rw | 产品定义 | 软件上限 |
| 06 | Velocity Limit | REAL32 | rw | 2 turn/s | 绝对速度限制 |
| 07 | Torque Limit | REAL32 | rw | 5 N·m | 绝对力矩限制 |
| 08 | Current Limit | REAL32 | rw | 5 A | 电机电流限制 |
| 09 | DC Under Voltage | REAL32 | rw | 8 V | 欠压阈值 |
| 0A | DC Over Voltage | REAL32 | rw | 产品定义 | 过压阈值 |

Timeout Action：

| 值 | 动作 |
|---:|---|
| 0 | 保持最后命令，不推荐 |
| 1 | 力矩命令清零，保持闭环 |
| 2 | 力矩清零并请求IDLE，推荐 |
| 3 | 急停并锁存通信故障 |

对于机器人关节，推荐MIT命令周期1 ms，看门狗设置为10～20 ms。

## 6.6 实时状态镜像 `0x2140`

| 子索引 | 名称 | 类型 | 权限 | 单位 |
|---:|---|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | - |
| 01 | Position Estimate | REAL32 | ro | turn |
| 02 | Velocity Estimate | REAL32 | ro | turn/s |
| 03 | Torque Estimate | REAL32 | ro | N·m |
| 04 | Torque Command | REAL32 | ro | N·m |
| 05 | Iq Measured | REAL32 | ro | A |
| 06 | Id Measured | REAL32 | ro | A |
| 07 | Bus Voltage | REAL32 | ro | V |
| 08 | Bus Current | REAL32 | ro | A |
| 09 | Axis State | UNSIGNED8 | ro | - |
| 0A | Status Word | UNSIGNED16 | ro | - |
| 0B | Control Profile Active | UNSIGNED8 | ro | - |
| 0C | Last Command Age | UNSIGNED16 | ro | ms |

## 6.7 错误对象 `0x2141`

| 子索引 | 名称 | 类型 | 权限 |
|---:|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro |
| 01 | System Error | UNSIGNED32 | ro |
| 02 | Axis Error | UNSIGNED32 | ro |
| 03 | Motor Error Low | UNSIGNED32 | ro |
| 04 | Motor Error High | UNSIGNED32 | ro |
| 05 | Encoder Error | UNSIGNED32 | ro |
| 06 | Controller Error | UNSIGNED32 | ro |
| 07 | CANopen Error | UNSIGNED32 | ro |
| 08 | Last EMCY Code | UNSIGNED16 | ro |
| 09 | Fault Reset Counter | UNSIGNED32 | ro |

Motor错误当前可能超过32位，因此拆成Low和High，避免丢失高位错误。

## 6.8 电机参数 `0x2200`

对象类型：RECORD，保存到Flash。

| 子索引 | 名称 | 类型 | 权限 | 单位 |
|---:|---|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | - |
| 01 | Pole Pairs | UNSIGNED16 | rw | - |
| 02 | Torque Constant | REAL32 | rw | N·m/A |
| 03 | Phase Resistance | REAL32 | rw | Ω |
| 04 | Phase Inductance | REAL32 | rw | H |
| 05 | Calibration Current | REAL32 | rw | A |
| 06 | Current Limit | REAL32 | rw | A |
| 07 | Current Limit Margin | REAL32 | rw | A |
| 08 | Requested Current Range | REAL32 | rw | A |
| 09 | Current Control Bandwidth | REAL32 | rw | rad/s |
| 0A | Motor Pre-calibrated | BOOLEAN | rw | - |

运行中不应直接应用会改变电流环参数的对象。推荐只允许在IDLE写入，保存并重新应用配置。

## 6.9 编码器参数 `0x2210`

| 子索引 | 名称 | 类型 | 权限 | 单位 |
|---:|---|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | - |
| 01 | Encoder Mode | UNSIGNED16 | rw | - |
| 02 | CPR | UNSIGNED32 | rw | count/turn |
| 03 | Direction | INTEGER8 | rw | ±1 |
| 04 | Phase Offset | INTEGER32 | rw | count |
| 05 | Phase Offset Float | REAL32 | rw | count |
| 06 | Bandwidth | REAL32 | rw | rad/s |
| 07 | Calibration Range | REAL32 | rw | - |
| 08 | Pre-calibrated | BOOLEAN | rw | - |
| 09 | SPI Error Rate | REAL32 | ro | 0～1 |
| 0A | Raw Angle | UNSIGNED16 | ro | raw |

## 6.10 控制器参数 `0x2220`

| 子索引 | 名称 | 类型 | 权限 | 单位 |
|---:|---|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | - |
| 01 | Control Mode | UNSIGNED8 | rw | - |
| 02 | Input Mode | UNSIGNED8 | rw | - |
| 03 | Position Gain | REAL32 | rw | (turn/s)/turn |
| 04 | Velocity Gain | REAL32 | rw | N·m/(turn/s) |
| 05 | Velocity Integrator Gain | REAL32 | rw | N·m/(turn/s·s) |
| 06 | Velocity Limit | REAL32 | rw | turn/s |
| 07 | Velocity Ramp Rate | REAL32 | rw | turn/s² |
| 08 | Torque Ramp Rate | REAL32 | rw | N·m/s |
| 09 | MIT Kp Limit | REAL32 | rw | N·m/turn |
| 0A | MIT Kd Limit | REAL32 | rw | N·m/(turn/s) |
| 0B | MIT Torque Limit | REAL32 | rw | N·m |
| 0C | Circular Setpoints | BOOLEAN | rw | - |
| 0D | Circular Range | REAL32 | rw | turn |

## 6.11 校准与Homing `0x2300`

| 子索引 | 名称 | 类型 | 权限 | 说明 |
|---:|---|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | - |
| 01 | Calibration Command | UNSIGNED8 | rw | 写入触发 |
| 02 | Calibration State | UNSIGNED8 | ro | 当前步骤 |
| 03 | Calibration Progress | UNSIGNED8 | ro | 0～100% |
| 04 | Calibration Result | UNSIGNED16 | ro | 结果码 |
| 05 | Homing Command | UNSIGNED8 | rw | 写入触发 |
| 06 | Homing State | UNSIGNED8 | ro | 状态 |
| 07 | Home Offset | REAL32 | rw | turn |
| 08 | Set Current Position | REAL32 | rw | turn |
| 09 | Apply Current Position | BOOLEAN | rw | 上升沿应用 |

Calibration Command：

| 值 | 操作 |
|---:|---|
| 0 | 无操作 |
| 1 | 全校准 |
| 2 | 电机校准 |
| 3 | 编码器方向和偏置校准 |
| 4 | 仅编码器偏置校准 |
| 5 | 取消校准并进入IDLE |

## 6.12 配置存储 `0x2400`

| 子索引 | 名称 | 类型 | 权限 | 说明 |
|---:|---|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro | - |
| 01 | Save Configuration | UNSIGNED32 | rw | 写签名保存 |
| 02 | Restore Defaults | UNSIGNED32 | rw | 写签名恢复默认值 |
| 03 | Erase Configuration | UNSIGNED32 | rw | 写签名擦除 |
| 04 | Reboot | UNSIGNED32 | rw | 写签名重启 |
| 05 | Enter Bootloader | UNSIGNED32 | rw | 写签名进入Bootloader |
| 06 | Configuration Valid | BOOLEAN | ro | Flash配置有效 |
| 07 | Configuration Size | UNSIGNED32 | ro | 字节数 |
| 08 | Configuration Version | UNSIGNED32 | ro | 格式版本 |

建议使用CANopen标准签名：

```text
Save Configuration    = 0x65766173  // "save"
Restore/Load Defaults = 0x64616F6C  // "load"
```

擦除、重启和Bootloader应定义不同魔数，避免普通写操作误触发。

## 6.13 固件与身份 `0x2500`

| 子索引 | 名称 | 类型 | 权限 |
|---:|---|---|---|
| 00 | Highest sub-index | UNSIGNED8 | ro |
| 01 | Firmware Major | UNSIGNED8 | ro |
| 02 | Firmware Minor | UNSIGNED8 | ro |
| 03 | Firmware Patch | UNSIGNED8 | ro |
| 04 | Hardware Major | UNSIGNED8 | ro |
| 05 | Hardware Minor | UNSIGNED8 | ro |
| 06 | Product Code | UNSIGNED32 | ro |
| 07 | Serial Number Low | UNSIGNED32 | ro |
| 08 | Serial Number High | UNSIGNED32 | ro |
| 09 | Build Timestamp | UNSIGNED32 | ro |
| 0A | Git Revision | VISIBLE_STRING | ro |

---

## 7. 可选PDO2设计

## 7.1 RPDO2：设备控制

如果需要不用SDO即可使能、停机和清错，可配置RPDO2：

| 顺序 | 对象 | 长度 |
|---:|---|---:|
| 1 | `0x2000:01 Device Command` | 16 bit |
| 2 | `0x2000:02 Command Sequence` | 16 bit |
| 3 | `0x2000:05 Requested Axis State` | 8 bit |
| 4 | `0x2000:06 Control Profile` | 8 bit |
| 5 | `0x2000:07 Enable Request` | 8 bit |
| 6 | `0x2000:08 Fault Reset` | 8 bit |

总长度64位。

## 7.2 TPDO2：电气状态

推荐TPDO2：

| 顺序 | 内容 | 类型 | 缩放 |
|---:|---|---|---|
| 1 | Bus Voltage | uint16 | 0.01 V/LSB |
| 2 | Bus Current | int16 | 0.01 A/LSB |
| 3 | Iq Measured | int16 | 0.01 A/LSB |
| 4 | Error Summary | uint16 | 摘要位 |

总长度64位，建议10～100 ms发送一次。

---

## 8. CANopen标准对象建议

应保留以下标准对象：

| 索引 | 名称 | 建议 |
|---|---|---|
| `0x1000` | Device Type | 厂商自定义设备类型 |
| `0x1001` | Error Register | 根据当前故障更新 |
| `0x1003` | Pre-defined Error Field | 保存最近EMCY错误 |
| `0x1005` | COB-ID SYNC | 使用同步PDO时启用 |
| `0x1006` | Communication Cycle Period | SYNC周期，单位µs |
| `0x1010` | Store Parameters | 支持`save`签名 |
| `0x1011` | Restore Default Parameters | 支持`load`签名 |
| `0x1014` | COB-ID EMCY | 标准EMCY ID |
| `0x1017` | Producer Heartbeat Time | 推荐100～1000 ms |
| `0x1018` | Identity Object | Vendor/Product/Revision/Serial |
| `0x1029` | Error Behavior | 通信错误进入安全状态 |

即使使用自定义 `0x2400`，也建议实现标准 `0x1010/0x1011`，方便通用CANopen工具操作。

---

## 9. EMCY错误编码建议

| EMCY Code | 含义 |
|---:|---|
| `0x2310` | 电流持续过大 |
| `0x3110` | 母线过压 |
| `0x3120` | 母线欠压 |
| `0x4210` | 设备过温 |
| `0x5441` | 编码器故障 |
| `0x5442` | Gate Driver故障 |
| `0x6100` | 内部软件错误 |
| `0x7300` | 传感器错误 |
| `0x7500` | CAN通信错误 |
| `0x8110` | CAN溢出/丢帧 |
| `0x8130` | Heartbeat或命令超时 |
| `0xFF01` | 控制周期超时 |

EMCY Manufacturer Specific Error Field建议携带：

```text
Byte 0: Axis State
Byte 1: Status低8位
Byte 2～5: Axis或Motor错误摘要
```

---

## 10. 状态机与安全规则

## 10.1 上电状态

1. 节点进入Pre-operational；
2. 读取Flash配置；
3. 检查电机和编码器配置；
4. 功率级保持关闭；
5. Heartbeat开始发送；
6. 主站完成配置后发送NMT Start；
7. 主站发送零力矩MIT帧；
8. 主站通过设备命令请求闭环；
9. 状态反馈中READY、ENABLED、ARMED、WATCHDOG_OK置位后才允许发送非零命令。

## 10.2 MIT控制使能规则

进入MIT闭环必须同时满足：

```text
NMT == Operational
Control Profile == MIT
Enable Request == true
无锁存故障
编码器位置和速度有效
校准有效
最近收到合法MIT命令
```

第一次使能前，主站应将MIT目标位置设置为当前反馈位置，速度和前馈力矩设置为零，避免使能瞬间跳动。

## 10.3 停止规则

正常停止：

1. 连续发送目标力矩趋近零的MIT帧；
2. 清除Enable Request或发送进入IDLE命令；
3. 确认TPDO状态中的ARMED清零。

异常停止：

- MIT命令超时；
- NMT进入Stopped；
- CAN Bus-Off；
- 编码器失效；
- 电流、母线电压或温度越限；
- 急停输入有效。

异常停止至少执行：目标力矩清零、PWM关闭、请求IDLE、设置故障状态，并在适用时发送EMCY。

---

## 11. CANopenEditor录入顺序

推荐按以下顺序操作：

1. 保留通信对象 `0x1000～0x1FFF`；
2. 新建VAR对象 `0x2100:00`，类型UNSIGNED64，允许RPDO映射；
3. 新建VAR对象 `0x2101:00`，类型UNSIGNED64，只读，允许TPDO映射；
4. 新建设备命令、运动镜像、量程、安全、状态、错误和参数RECORD；
5. 配置 `0x1600`只映射`0x2100:00`共64位；
6. 配置 `0x1A00`只映射`0x2101:00`共64位；
7. 根据需要配置RPDO2和TPDO2；
8. 将持久参数放到PERSIST_COMM或自定义持久区；
9. 将运行状态和PDO打包对象放到RAM区；
10. 重新生成 `OD.h`和`OD.c`；
11. 修改固件桥接代码适配新成员名；
12. 编译后先验证SDO，再验证零力矩MIT帧，最后逐渐增加力矩。

如果生成工具不支持UNSIGNED64映射，可以把`0x2100`和`0x2101`分别定义为包含8个UNSIGNED8子项的RECORD，并将8个字节依次映射到PDO。固件仍按相同Byte 0～Byte 7布局解析。

---

## 12. 固件桥接层实现建议

桥接层建议只承担四类工作：

```text
RPDO对象 → 解包和单位转换 → MotorControl输入
MotorControl状态 → 单位转换和打包 → TPDO对象
SDO参数对象 ↔ 配置结构
故障状态 → Error Register、EMCY和错误对象
```

不要在CANopen线程中执行耗时校准或Flash擦写。对象写入只产生请求，实际操作由应用线程或轴状态机执行。

RPDO处理流程：

```text
检查NMT状态
检查帧是否更新
解包MIT字段
检查数值和量程
更新Controller输入
刷新看门狗时间
增加命令序号
```

TPDO更新流程：

```text
读取位置估计
读取速度估计
计算实际力矩
生成状态位
饱和并量化
打包64位反馈对象
触发TPDO发送
```

---

## 13. 最小首版对象集合

如果希望先快速完成第一版，只需要生成以下对象：

| 对象 | 必需性 |
|---|---|
| `0x1001` Error Register | 必需 |
| `0x1017` Heartbeat | 必需 |
| `0x1018` Identity | 必需 |
| `0x1400/0x1600` RPDO1 | 必需 |
| `0x1800/0x1A00` TPDO1 | 必需 |
| `0x2000` Device Command | 必需 |
| `0x2100` MIT Command Packed | 必需 |
| `0x2101` Joint Feedback Packed | 必需 |
| `0x2120` MIT Range | 必需 |
| `0x2121` Feedback Range | 必需 |
| `0x2130` Safety and Watchdog | 必需 |
| `0x2140` Runtime Status | 推荐 |
| `0x2141` Error Detail | 必需 |
| `0x2200` Motor Config | 推荐 |
| `0x2210` Encoder Config | 推荐 |
| `0x2220` Controller Config | 推荐 |
| `0x2300` Calibration | 推荐 |
| `0x2400` Storage | 推荐 |
| `0x2500` Identity Extension | 可选 |

第一版应优先确保MIT控制、反馈、看门狗、停机和错误上报可靠，再增加在线参数调整功能。

