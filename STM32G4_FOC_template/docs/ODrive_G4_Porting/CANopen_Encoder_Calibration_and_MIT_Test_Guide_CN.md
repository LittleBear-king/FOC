# CANopen编码器校准与MIT控制逐帧测试指南

## 1. 适用范围

本文档对应当前工程的以下配置：

| 项目 | 当前值 |
|---|---:|
| Node-ID | 1 |
| CAN波特率 | 1 Mbit/s |
| 帧格式 | Classic CAN，8字节 |
| CAN标识符 | 29位扩展ID |
| 编码器 | KTH7824绝对值编码器 |
| RPDO1 | `0x2100 MIT Command` |
| TPDO1 | `0x2101 Joint Feedback` |
| MIT命令看门狗 | 默认20 ms |
| TPDO发送周期 | 默认10 ms |
| Heartbeat周期 | 默认1000 ms |

本文档采用“每次重新上电先执行一次编码器偏置校准，再进入MIT控制”的操作流程。

---

## 2. 当前扩展CAN ID

固件把标准11位CANopen COB-ID转换成厂商29位扩展ID。

Node-ID为1时：

| 功能 | 发送方向 | 扩展CAN ID |
|---|---|---:|
| NMT | 主站→驱动器 | `0x18FF0000` |
| EMCY | 驱动器→主站 | `0x18FF0801` |
| TPDO1反馈 | 驱动器→主站 | `0x18FF1801` |
| RPDO1 MIT命令 | 主站→驱动器 | `0x18FF2001` |
| SDO响应 | 驱动器→主站 | `0x18FF5801` |
| SDO请求 | 主站→驱动器 | `0x18FF6001` |
| Heartbeat | 驱动器→主站 | `0x18FF7001` |

CAN工具中必须选择：

```text
Extended ID
Data Frame
Classic CAN
DLC = 8
```

不要发送标准ID `0x601`、`0x201`，当前驱动不会接收这些标准帧。

---

## 3. SDO基本格式

所有示例均发送到：

```text
CAN ID: 0x18FF6001
```

正常响应来自：

```text
CAN ID: 0x18FF5801
```

常用SDO命令字：

| 命令字 | 操作 |
|---:|---|
| `0x2F` | 写1字节 |
| `0x2B` | 写2字节 |
| `0x23` | 写4字节 |
| `0x40` | 读对象 |
| `0x60` | 写入成功响应 |
| `0x4F` | 读取1字节响应 |
| `0x4B` | 读取2字节响应 |
| `0x43` | 读取4字节响应 |
| `0x80` | SDO错误响应 |

SDO数据采用小端序。

---

## 4. 上电后预期接收的帧

驱动器正常启动后，应周期收到Heartbeat：

```text
CAN ID: 0x18FF7001
DLC:    1
```

Heartbeat数据含义：

| Data[0] | NMT状态 |
|---:|---|
| `0x00` | Boot-up |
| `0x04` | Stopped |
| `0x05` | Operational |
| `0x7F` | Pre-operational |

当前固件配置了自动进入Operational，正常情况下最终应周期收到：

```text
ID:   0x18FF7001
DATA: 05
```

如果只收到一次`00`，之后没有Heartbeat，应检查CANopen线程、FDCAN波特率和总线终端电阻。

---

## 5. 推荐完整上电流程

```text
上电
  ↓
确认Heartbeat
  ↓
读取错误状态
  ↓
清除历史错误
  ↓
请求编码器偏置校准
  ↓
等待Axis State从7回到1
  ↓
确认编码器无错误
  ↓
设置MIT控制模式
  ↓
周期发送安全MIT帧
  ↓
请求闭环使能
  ↓
检查TPDO状态
  ↓
逐渐增加Kp、Kd或前馈力矩
```

---

## 6. 第一步：读取系统状态

### 6.1 读取Axis State

对象：

```text
0x2140:09 Axis State，UNSIGNED8
```

发送：

```text
ID:   0x18FF6001
DATA: 40 40 21 09 00 00 00 00
```

预期响应：

```text
ID:   0x18FF5801
DATA: 4F 40 21 09 XX 00 00 00
```

其中`XX`为当前状态：

| 值 | 状态 |
|---:|---|
| `01` | IDLE |
| `03` | Full Calibration |
| `04` | Motor Calibration |
| `07` | Encoder Offset Calibration |
| `08` | Closed Loop Control |
| `0B` | Homing |

正常上电稳定后一般应为：

```text
DATA: 4F 40 21 09 01 00 00 00
```

### 6.2 读取Axis Error

对象：

```text
0x2141:02 Axis Error，UNSIGNED32
```

发送：

```text
ID:   0x18FF6001
DATA: 40 41 21 02 00 00 00 00
```

无错误预期响应：

```text
ID:   0x18FF5801
DATA: 43 41 21 02 00 00 00 00
```

### 6.3 读取Encoder Error

对象：

```text
0x2141:05 Encoder Error，UNSIGNED32
```

发送：

```text
ID:   0x18FF6001
DATA: 40 41 21 05 00 00 00 00
```

无错误预期响应：

```text
ID:   0x18FF5801
DATA: 43 41 21 05 00 00 00 00
```

---

## 7. 第二步：清除错误

对象：

```text
0x2000:08 Fault Reset，BOOLEAN
```

发送：

```text
ID:   0x18FF6001
DATA: 2F 00 20 08 01 00 00 00
```

预期响应：

```text
ID:   0x18FF5801
DATA: 60 00 20 08 00 00 00 00
```

固件处理后会自动把该对象清零。随后重新读取`0x2141:02`和`0x2141:05`确认错误为0。

---

## 8. 第三步：执行编码器偏置校准

当前`Device Command`使用命令序号触发。必须先写命令，再改变序号。

### 8.1 写入编码器校准命令

对象：

```text
0x2000:01 Device Command，UNSIGNED16
命令值5 = Encoder Offset Calibration
```

发送：

```text
ID:   0x18FF6001
DATA: 2B 00 20 01 05 00 00 00
```

预期响应：

```text
ID:   0x18FF5801
DATA: 60 00 20 01 00 00 00 00
```

### 8.2 改变命令序号

对象：

```text
0x2000:02 Command Sequence，UNSIGNED16
```

第一次命令写1：

```text
ID:   0x18FF6001
DATA: 2B 00 20 02 01 00 00 00
```

预期响应：

```text
ID:   0x18FF5801
DATA: 60 00 20 02 00 00 00 00
```

以后每执行一次命令，序号必须递增：

```text
1 → 2 → 3 → 4 ...
```

重复写相同序号不会再次执行命令。

### 8.3 观察校准状态

读取：

```text
0x2300:02 Calibration State
```

发送：

```text
ID:   0x18FF6001
DATA: 40 00 23 02 00 00 00 00
```

校准过程中预期：

```text
ID:   0x18FF5801
DATA: 4F 00 23 02 07 00 00 00
```

其中`07`表示编码器偏置校准。

校准成功结束后，轴回到IDLE：

```text
ID:   0x18FF5801
DATA: 4F 00 23 02 01 00 00 00
```

也可以读取`0x2140:09`，判断方式相同。

### 8.4 判断校准是否成功

校准结束后依次确认：

```text
Axis State    = 1
Axis Error    = 0
Encoder Error = 0
```

读取编码器方向：

```text
对象: 0x2210:03 Direction，INTEGER8
```

发送：

```text
ID:   0x18FF6001
DATA: 40 10 22 03 00 00 00 00
```

成功时应返回`01`或`FF`：

```text
01 = 正方向
FF = -1，反方向
00 = 方向仍未校准
```

读取相位偏置：

```text
对象: 0x2210:04 Phase Offset，INTEGER32
```

发送：

```text
ID:   0x18FF6001
DATA: 40 10 22 04 00 00 00 00
```

预期收到一个通常非零的32位数：

```text
ID:   0x18FF5801
DATA: 43 10 22 04 XX XX XX XX
```

注意：当前OD参数对象还没有自动从MotorControl配置同步，因此`0x2210`配置镜像将在后续适配中完善。当前判断校准是否成功，应优先依据Axis State和错误对象。

---

## 9. 第四步：设置MIT控制模式

对象：

```text
0x2000:06 Control Profile
4 = MIT Impedance
```

发送：

```text
ID:   0x18FF6001
DATA: 2F 00 20 06 04 00 00 00
```

预期响应：

```text
ID:   0x18FF5801
DATA: 60 00 20 06 00 00 00 00
```

---

## 10. 第五步：发送安全MIT命令

RPDO1发送ID：

```text
0x18FF2001
```

MIT布局：

```text
Position16 + Velocity12 + Kp12 + Kd12 + Torque12
```

当前默认量程：

| 参数 | 最小值 | 最大值 |
|---|---:|---:|
| Position | -12.5 turn | +12.5 turn |
| Velocity | -20 turn/s | +20 turn/s |
| Kp | 0 | 25 |
| Kd | 0 | 5 |
| Torque | -5 N·m | +5 N·m |

### 10.1 零位置、零速度、零增益、零力矩示例

```text
Position = 0
Velocity = 0
Kp       = 0
Kd       = 0
Torque   = 0
```

对应帧：

```text
ID:   0x18FF2001
DATA: 80 00 80 00 00 00 08 00
```

注意：位置为0不一定等于当前机械位置。如果当前反馈位置不是0，在使能前应使用当前反馈位置重新计算Position字段。

### 10.2 MIT浮点转整数公式

```text
raw = round((value - min) × (2^bits - 1) / (max - min))
```

打包：

```cpp
data[0] = p >> 8;
data[1] = p;
data[2] = v >> 4;
data[3] = ((v & 0x0f) << 4) | (kp >> 8);
data[4] = kp;
data[5] = kd >> 4;
data[6] = ((kd & 0x0f) << 4) | (torque >> 8);
data[7] = torque;
```

MIT帧必须持续周期发送，建议周期：

```text
1 ms
```

默认通信看门狗为20 ms。只发送一帧后停下，驱动会自动退出闭环。

---

## 11. 第六步：请求闭环使能

必须先开始周期发送MIT帧，然后再使能。

对象：

```text
0x2000:07 Enable Request
```

发送：

```text
ID:   0x18FF6001
DATA: 2F 00 20 07 01 00 00 00
```

预期响应：

```text
ID:   0x18FF5801
DATA: 60 00 20 07 00 00 00 00
```

正常情况下Axis State将变为：

```text
8 = Closed Loop Control
```

---

## 12. TPDO1反馈帧

驱动器周期发送：

```text
CAN ID: 0x18FF1801
DLC:    8
```

数据布局：

| 字节 | 内容 | 类型 |
|---|---|---|
| 0～1 | Position | int16，小端 |
| 2～3 | Velocity | int16，小端 |
| 4～5 | Torque | int16，小端 |
| 6～7 | Status | uint16，小端 |

解码：

```text
position = position_raw × 12.5 / 32767
velocity = velocity_raw × 20.0 / 32767
torque   = torque_raw   × 5.0 / 32767
```

Status状态位：

| Bit | 含义 |
|---:|---|
| 0 | READY |
| 1 | ENABLED，闭环状态 |
| 2 | ARMED，PWM已使能 |
| 3 | FAULT |
| 5 | WATCHDOG_OK |
| 6 | POSITION_VALID |
| 7 | VELOCITY_VALID |
| 8 | CALIBRATED |
| 9 | TARGET_REACHED |

进入MIT闭环后，至少应看到：

```text
Bit 0 = 1
Bit 1 = 1
Bit 2 = 1
Bit 3 = 0
Bit 5 = 1
Bit 6 = 1
Bit 7 = 1
Bit 8 = 1
```

典型状态摘要可能为：

```text
READY | ENABLED | ARMED | WATCHDOG_OK |
POSITION_VALID | VELOCITY_VALID | CALIBRATED
```

---

## 13. 增加Kp和Kd

首次测试不要直接使用较大Kp。

建议顺序：

```text
Kp = 0，Kd = 0，Torque = 0
Kp = 0，Kd = 0.1
Kp = 0.5，Kd = 0.1
Kp = 1.0，Kd = 0.1
根据关节表现逐渐增加
```

如果电机剧烈振动、啸叫或快速发热：

1. 立即把MIT帧中的Kp、Kd和Torque设为0；
2. 清除Enable Request；
3. 检查编码器方向、相位偏置和力矩方向。

---

## 14. 正常停止

先持续发送零增益、零力矩或柔和减小命令，然后清除使能：

```text
ID:   0x18FF6001
DATA: 2F 00 20 07 00 00 00 00
```

预期响应：

```text
ID:   0x18FF5801
DATA: 60 00 20 07 00 00 00 00
```

随后确认：

```text
Axis State = 1
Status ENABLED = 0
Status ARMED = 0
```

---

## 15. NMT命令

### 15.1 启动节点

```text
ID:   0x18FF0000
DATA: 01 01
```

含义：

```text
01 = Start Remote Node
01 = Node-ID 1
```

启动后Heartbeat应为：

```text
ID:   0x18FF7001
DATA: 05
```

### 15.2 停止节点

```text
ID:   0x18FF0000
DATA: 02 01
```

预期Heartbeat：

```text
ID:   0x18FF7001
DATA: 04
```

### 15.3 进入Pre-operational

```text
ID:   0x18FF0000
DATA: 80 01
```

预期Heartbeat：

```text
ID:   0x18FF7001
DATA: 7F
```

### 15.4 复位节点

```text
ID:   0x18FF0000
DATA: 81 01
```

复位后应先收到Boot-up，再收到新的Heartbeat：

```text
ID:   0x18FF7001
DATA: 00
```

---

## 16. 常用命令速查表

| 操作 | 发送ID | DATA | 预期响应ID |
|---|---:|---|---:|
| 读取Axis State | `0x18FF6001` | `40 40 21 09 00 00 00 00` | `0x18FF5801` |
| 读取Axis Error | `0x18FF6001` | `40 41 21 02 00 00 00 00` | `0x18FF5801` |
| 读取Encoder Error | `0x18FF6001` | `40 41 21 05 00 00 00 00` | `0x18FF5801` |
| 清除错误 | `0x18FF6001` | `2F 00 20 08 01 00 00 00` | `0x18FF5801` |
| 设置编码器校准命令 | `0x18FF6001` | `2B 00 20 01 05 00 00 00` | `0x18FF5801` |
| 触发命令序号1 | `0x18FF6001` | `2B 00 20 02 01 00 00 00` | `0x18FF5801` |
| 读取校准状态 | `0x18FF6001` | `40 00 23 02 00 00 00 00` | `0x18FF5801` |
| 设置MIT模式 | `0x18FF6001` | `2F 00 20 06 04 00 00 00` | `0x18FF5801` |
| 零MIT命令 | `0x18FF2001` | `80 00 80 00 00 00 08 00` | TPDO `0x18FF1801` |
| 使能闭环 | `0x18FF6001` | `2F 00 20 07 01 00 00 00` | `0x18FF5801` |
| 退出闭环 | `0x18FF6001` | `2F 00 20 07 00 00 00 00` | `0x18FF5801` |
| NMT启动 | `0x18FF0000` | `01 01` | Heartbeat `0x18FF7001:05` |
| NMT停止 | `0x18FF0000` | `02 01` | Heartbeat `0x18FF7001:04` |

---

## 17. 首次调试检查清单

1. CAN工具选择29位扩展帧。
2. 波特率为1 Mbit/s。
3. 总线两端各有120 Ω终端电阻。
4. 能收到`0x18FF7001` Heartbeat。
5. SDO读取Axis State成功。
6. 清除错误后错误对象为0。
7. 编码器校准时电机能平稳旋转。
8. 校准结束后Axis State回到1。
9. MIT帧以1 ms周期持续发送。
10. 使能前MIT目标位置接近当前反馈位置。
11. TPDO状态中FAULT为0、WATCHDOG_OK为1。
12. 从很小的Kp、Kd和力矩开始测试。
---

## 18. 重新上电后如何保存配置到Flash

这一节只讲一件事：

```text
你重新上电后，在调试器里改好的参数，怎样通过CANopen真正写进Flash
```

例如你已经在调试器里改了：

```text
axes[0].controller_.config_.vel_limit = 20.0f
axes[0].controller_.config_.vel_limit_tolerance = 1.2f
odrv.config_.dc_max_negative_current = -1.0f
```

这些改动目前只在RAM里。
如果不执行保存，下一次重新上电它们就会丢失。

### 18.1 保存前必须满足的条件

保存前先确认：

- Axis State = `IDLE`
- 电机没有`armed`
- 当前没有正在运行的闭环动作

先读Axis State：

```text
ID:   0x18FF6001
DATA: 40 40 21 09 00 00 00 00
```

期望返回：

```text
ID:   0x18FF5801
DATA: 4F 40 21 09 01 00 00 00
```

这里的`01`表示`IDLE`。

### 18.2 一定要分清两个“序号”对象

当前这版对象里：

```text
0x2000:02 = Command Sequence
0x2000:03 = Last Accepted Sequence
```

它们不是一回事。

- `0x2000:02`：你要写进去、用来触发新命令的序号
- `0x2000:03`：固件已经执行过的最后一个序号

所以：

```text
查询当前序号，看 0x2000:03
触发新命令，写 0x2000:02
```

### 18.3 第一步：先查询当前最后已接受序号

发送：

```text
ID:   0x18FF6001
DATA: 40 00 20 03 00 00 00 00
```

例如返回：

```text
ID:   0x18FF5801
DATA: 4B 00 20 03 00 00 00 00
```

这表示：

```text
0x2000:03 = 0
```

如果返回的是：

```text
DATA: 4B 00 20 03 02 00 00 00
```

那就表示当前最后已接受序号是`2`。

### 18.4 第二步：计算这次要写的新序号

规则非常简单：

```text
新序号 = 当前 0x2000:03 的值 + 1
```

例如：

- 如果查到`0x2000:03 = 0`，那这次写`1`
- 如果查到`0x2000:03 = 2`，那这次写`3`

注意：

```text
不能重复写旧序号
```

如果序号没变，固件不会把它当成一个新命令。

### 18.5 第三步：先写保存命令

`Save Configuration` 的命令值是 `8`，先写到 `0x2000:01`：

```text
ID:   0x18FF6001
DATA: 2B 00 20 01 08 00 00 00
```

期望返回：

```text
ID:   0x18FF5801
DATA: 60 00 20 01 00 00 00 00
```

这一步只是把“要执行的命令”写进去，还没有真正触发。

### 18.6 第四步：再写新的命令序号，真正触发保存

如果你刚才查到`0x2000:03 = 0`，那么这次就把`1`写到`0x2000:02`：

```text
ID:   0x18FF6001
DATA: 2B 00 20 02 01 00 00 00
```

期望返回：

```text
ID:   0x18FF5801
DATA: 60 00 20 02 00 00 00 00
```

这一帧发出去之后，固件才会真正执行：

```text
Device Command 8
-> odrv.save_configuration()
-> 写Flash
-> NVIC_SystemReset()
```

### 18.7 保存成功后会看到什么现象

正常现象一般是：

1. 先收到`0x2000:01`写成功响应
2. 再收到`0x2000:02`写成功响应
3. 节点短暂掉线，Heartbeat中断
4. 单片机自动复位
5. 重新启动后再次出现Heartbeat

所以：

```text
保存后自动重启是正常现象，不是异常
```

### 18.8 一个你现在就能照着发的完整例子

假设你刚刚查询到了：

```text
ID:   0x18FF5801
DATA: 4B 00 20 03 00 00 00 00
```

这说明当前：

```text
Last Accepted Sequence = 0
```

那你接下来就按这个顺序发：

```text
1. 写保存命令
ID:   0x18FF6001
DATA: 2B 00 20 01 08 00 00 00

2. 写新的命令序号 = 1
ID:   0x18FF6001
DATA: 2B 00 20 02 01 00 00 00
```

如果以后你再次保存，不要再写`1`。
要先重新读`0x2000:03`，然后写一个更大的新值。

### 18.9 保存后怎么验证真的写进去了

重启后，可以再次查看这些值：

```text
axes[0].controller_.config_.vel_limit
axes[0].controller_.config_.vel_limit_tolerance
odrv.config_.dc_max_negative_current
odrv.user_config_loaded_
```

如果它们还是你刚才设定的值，就说明：

```text
Flash保存成功
并且启动时已经重新加载成功
```

也可以读对象字典里的运行状态和配置镜像做辅助确认。

### 18.10 常见错误

- 只写了`0x2000:01`，没写`0x2000:02`
  结果：不会真正执行保存。

- 把`0x2000:03`当成触发入口去写
  结果：不会触发新命令。

- `0x2000:02`写成和上次一样的旧值
  结果：固件认为这不是新命令，不会执行。

- 保存时电机还在闭环或仍然armed
  结果：保存可能失败，或者行为不符合预期。
---

## 19. 常用MIT指令清单

下面这些帧都是基于当前工程这一版MIT映射整理的，可直接发送到：

```text
ID:   0x18FF2001
DLC:  8
帧格式: 扩展帧
协议: Classic CAN
```

除非特别说明，下列帧都默认：

```text
velocity = 0
kd       = 0.1
torque   = 0
```

### 19.1 零刚性安全帧

用途：

- 上电后先验证MIT通信是否正常
- 不希望电机主动发力
- 退出前先发这帧做缓和

```text
ID:   0x18FF2001
DATA: 80 00 80 00 00 05 28 00
```

含义：

```text
position = 0 turn
kp       = 0
kd       = 0.1
torque   = 0
```

### 19.2 当前附近的安全保持帧

这是当前工程调试时最常用的“先别乱动”帧：

```text
ID:   0x18FF2001
DATA: 80 08 80 00 10 05 28 00
```

含义：

```text
position 约为当前附近
kp       = 0.1
kd       = 0.1
torque   = 0
```

用途：

- 先持续发送这帧
- 再发送使能
- 观察TPDO反馈和状态位

### 19.3 4.5圈，Kp = 0.1

适合最柔和地尝试4.5圈目标：

```text
ID:   0x18FF2001
DATA: AE 14 80 00 10 05 28 00
```

含义：

```text
position = 4.5 turn
kp       = 0.1
kd       = 0.1
torque   = 0
```

### 19.4 4.5圈，Kp = 0.2

这是目前建议优先测试的一档：

```text
ID:   0x18FF2001
DATA: AE 14 80 00 21 05 28 00
```

含义：

```text
position = 4.5 turn
kp       = 0.2
kd       = 0.1
torque   = 0
```

用途：

- 比0.4更柔和
- 适合验证“是不是刚性太大导致容易报错”

### 19.5 4.5圈，Kp = 0.4

```text
ID:   0x18FF2001
DATA: AE 14 80 00 42 05 28 00
```

含义：

```text
position = 4.5 turn
kp       = 0.4
kd       = 0.1
torque   = 0
```

说明：

- 这帧刚性更大
- 更容易在手动扰动、速度冲击或回馈能量较大时触发保护

### 19.6 发送建议

推荐发送周期：

```text
1 ms ~ 8 ms
```

你当前已经验证：

```text
8 ms 周期可以正常发并驱动到目标位置
```

但要注意：

- 使能前，先开始周期发送MIT帧
- 停止前，先切回零刚性或安全保持帧
- 不要先停帧、后停使能

### 19.7 推荐测试顺序

建议按下面顺序逐步测试：

```text
1. 先发“当前附近的安全保持帧”
2. 使能闭环
3. 观察状态是否稳定
4. 再试 4.5圈，Kp = 0.1
5. 再试 4.5圈，Kp = 0.2
6. 最后再试 4.5圈，Kp = 0.4
```

### 19.8 如果出现异常

如果电机抖动、回到IDLE、报超速或回馈错误，优先做这几件事：

1. 先切回零刚性安全帧
2. 取消闭环使能
3. 检查 `vel_limit`
4. 检查 `dc_max_negative_current`
5. 检查编码器是否仍为 ready / pre_calibrated
