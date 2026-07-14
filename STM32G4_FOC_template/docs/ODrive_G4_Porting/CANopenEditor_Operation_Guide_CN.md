# CANopenEditor 对象字典与 PDO 配置逐步操作指南

> 适用软件：Object Dictionary Editor / CANopenEditor v4.2.x  
> 适用工程：STM32G4 ODrive CANopenNode  
> 第一阶段目标：1 个 SDO Server、1 个 RPDO、1 个 TPDO、异步 PDO  
> 当前固件节点号：1

## 1. 最终目标

完成后对象字典应包含：

```text
CiA 301通信对象
0x1000 deviceType
0x1001 errorRegister
0x1003 preDefinedErrorField
0x1014 COB_ID_EMCY
0x1017 producerHeartbeatTime
0x1018 identity
0x1200 SDOServerParameter
0x1400 RPDOCommunicationParameter
0x1600 RPDOMappingParameter
0x1800 TPDOCommunicationParameter
0x1A00 TPDOMappingParameter

CiA 402业务对象
0x6040 controlword
0x6041 statusword
0x6060 modesOfOperation
0x6061 modesOfOperationDisplay
0x6064 positionActualValue
0x606C velocityActualValue
0x6071 targetTorque
0x607A targetPosition
0x60FF targetVelocity
```

第一版 PDO 映射：

```text
RPDO1，8字节：
Byte 0~1  0x6040 controlword
Byte 2~3  0x6071 targetTorque
Byte 4~7  0x60FF targetVelocity

TPDO1，8字节：
Byte 0~1  0x6041 statusword
Byte 2    0x6061 modesOfOperationDisplay
Byte 3    0x1001 errorRegister
Byte 4~7  0x606C velocityActualValue
```

---

## 2. 创建并保存工程

### 2.1 打开模板

在 CANopenEditor 中选择：

```text
File → Open
```

打开：

```text
Middlewares/Third_Party/CANopenNode/example/DS301_profile.xpd
```

### 2.2 另存为项目文件

选择：

```text
File → Save As
```

保存为：

```text
Tools/CANopenOD/ODrive_G4_CANopen.xpd
```

不要覆盖 CANopenNode 自带的 `DS301_profile.xpd`。

---

## 3. 填写 Device Info

点击顶部：

```text
Device Info
```

建议填写：

| 字段 | 值 |
|---|---|
| Product Name | STM32G4 ODrive CANopen |
| Product ID | `0x00000431` |
| Vendor Name | 项目或公司名称 |
| Vendor ID | 暂无正式编号时填 `0` |
| Revision | `0x00000001` |
| Hardware Version | `1.0` |
| Software Version | `1.0` |

点击：

```text
Save Changes
```

---

## 4. 对象类型和 PDO 权限规则

### 4.1 Object Type

```text
VAR：单个数值，例如0x6040、0x60FF
ARRAY：同类型数组，例如0x1003错误历史
RECORD：不同类型的多个Sub-index，例如0x1018、0x1600
```

所有本文新增的 CiA 402 业务对象都选择：

```text
VAR
```

### 4.2 Access PDO

CANopenEditor 常见选项：

```text
no：不能映射PDO
r：允许设备通过RPDO接收
t：允许设备通过TPDO发送
tr：同时允许RPDO和TPDO
```

目标值和控制字使用 `r`，状态值和反馈值使用 `t`。

### 4.3 Storage Group

运行时控制量选择：

```text
RAM
```

如果软件模板没有名为 `RAM` 的组，选择非持久化的运行时组。不要把控制字、状态字和实时目标放进 `PERSIST_COMM`。

---

## 5. 检查并配置现有 CiA 301 对象

进入：

```text
Object Dictionary
```

### 5.1 0x1000 Device type

```text
Object Type：VAR
Data Type：UNSIGNED32
Access SDO：ro
Access PDO：no
Default value：0x00000000
Storage Group：PERSIST_COMM
Enabled：勾选
Count Label：NMT
```

### 5.2 0x1001 Error register

```text
Object Type：VAR
Data Type：UNSIGNED8
Access SDO：ro
Access PDO：t
Default value：0x00
Storage Group：RAM
Enabled：勾选
Count Label：EM
```

这里必须设置 `Access PDO = t`，因为它要进入 TPDO1。

### 5.3 0x1003 Pre-defined error field

保持模板默认配置。第一版只需要保证对象启用，不需要映射到 PDO。

### 5.4 0x1014 COB-ID EMCY

保持模板默认值：

```text
0x00000080
```

### 5.5 0x1017 Producer heartbeat time

```text
Data Type：UNSIGNED16
Access SDO：rw
Access PDO：no
Default value：1000或0x03E8
Storage Group：PERSIST_COMM
Enabled：勾选
Count Label：HB_PROD
```

### 5.6 0x1018 Identity object

保持 `RECORD`，至少包含：

```text
Sub 0  Highest sub-index             U8
Sub 1  Vendor ID                     U32
Sub 2  Product code                  U32
Sub 3  Revision number               U32
Sub 4  Serial number                 U32
```

### 5.7 0x1200 SDO server parameter

保持模板配置：

```text
Sub 0 = 2
Sub 1 = 0x00000600
Sub 2 = 0x00000580
Count Label = SDO_SRV
```

当前驱动会将内部 `0x600+n/0x580+n` 转换成扩展 ID。

---

## 6. 添加 CiA 402 业务对象

在左下 `Device Profile Specific Parameters` 空白区域右键，选择类似：

```text
Add Object / New Object / Add Variable
```

在创建窗口输入 Index、Name，选择 `VAR`，点击 `Create`。Index 只输入十六进制数字，不输入 `0x`。

### 6.1 添加 0x6040 controlword

创建窗口：

```text
Index：6040
Name：controlword
Object Type：VAR
```

创建后配置：

```text
Data Type：UNSIGNED16
Access SDO：rw
Access PDO：r
Access SRDO：no
Default value：0x0000
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

点击 `Save Changes`。

### 6.2 添加 0x6041 statusword

```text
Index：6041
Name：statusword
Object Type：VAR
Data Type：UNSIGNED16
Access SDO：ro
Access PDO：t
Default value：0x0000
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

### 6.3 添加 0x6060 modesOfOperation

```text
Index：6060
Name：modesOfOperation
Object Type：VAR
Data Type：INTEGER8
Access SDO：rw
Access PDO：r
Default value：0
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

### 6.4 添加 0x6061 modesOfOperationDisplay

```text
Index：6061
Name：modesOfOperationDisplay
Object Type：VAR
Data Type：INTEGER8
Access SDO：ro
Access PDO：t
Default value：0
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

### 6.5 添加 0x6064 positionActualValue

```text
Index：6064
Name：positionActualValue
Object Type：VAR
Data Type：INTEGER32
Access SDO：ro
Access PDO：t
Default value：0
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

第一版 TPDO1 不映射这个对象，但保留 `t` 权限便于以后放入 TPDO2。

### 6.6 添加 0x606C velocityActualValue

```text
Index：606C
Name：velocityActualValue
Object Type：VAR
Data Type：INTEGER32
Access SDO：ro
Access PDO：t
Default value：0
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

### 6.7 添加 0x6071 targetTorque

```text
Index：6071
Name：targetTorque
Object Type：VAR
Data Type：INTEGER16
Access SDO：rw
Access PDO：r
Default value：0
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

### 6.8 添加 0x607A targetPosition

```text
Index：607A
Name：targetPosition
Object Type：VAR
Data Type：INTEGER32
Access SDO：rw
Access PDO：r
Default value：0
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

第一版 RPDO1 不映射这个对象，但保留 `r` 权限便于以后放入 RPDO2。

### 6.9 添加 0x60FF targetVelocity

```text
Index：60FF
Name：targetVelocity
Object Type：VAR
Data Type：INTEGER32
Access SDO：rw
Access PDO：r
Default value：0
Storage Group：RAM
Enabled：勾选
Count Label：空/None
```

---

## 7. 业务对象配置汇总表

| Index | Name | Type | Data Type | SDO | PDO | Storage |
|---:|---|---|---|---|---|---|
| 0x6040 | controlword | VAR | UNSIGNED16 | rw | r | RAM |
| 0x6041 | statusword | VAR | UNSIGNED16 | ro | t | RAM |
| 0x6060 | modesOfOperation | VAR | INTEGER8 | rw | r | RAM |
| 0x6061 | modesOfOperationDisplay | VAR | INTEGER8 | ro | t | RAM |
| 0x6064 | positionActualValue | VAR | INTEGER32 | ro | t | RAM |
| 0x606C | velocityActualValue | VAR | INTEGER32 | ro | t | RAM |
| 0x6071 | targetTorque | VAR | INTEGER16 | rw | r | RAM |
| 0x607A | targetPosition | VAR | INTEGER32 | rw | r | RAM |
| 0x60FF | targetVelocity | VAR | INTEGER32 | rw | r | RAM |

---

## 8. 配置 RPDO1 通信参数

进入：

```text
RX PDO Mapping
```

### 8.1 删除多余 RPDO

模板通常包含 4 个 RPDO：

```text
0x1400/0x1600
0x1401/0x1601
0x1402/0x1602
0x1403/0x1603
```

第一版只保留第一行。依次选中后点击 `Delete PDO`：

```text
1403
1402
1401
```

保留：

```text
1400 + 1600
```

### 8.2 填写 RPDO1 参数

选中第一行，填写：

```text
Communication：0x1400
Mapping：0x1600
COB：0x00000200
Type：254
Event Timer：0
Invalid：取消勾选
```

灰色字段保持默认：

```text
Inhibit：0
Sync start：0
```

点击 `Save`。

说明：

```text
0x80000200 = bit31为1，RPDO无效
0x00000200 = RPDO有效
```

此处填内部 CANopen 基础 COB-ID `0x200`，不要填 `18FF2001`。

---

## 9. 配置 RPDO1 映射

返回或保持在 `RX PDO Mapping` 页面。

左上 `Available Objects for PDO` 应出现：

```text
0x6040 controlword
0x6060 modesOfOperation
0x6071 targetTorque
0x607A targetPosition
0x60FF targetVelocity
```

如果没有出现，返回对象字典检查该对象：

```text
Access PDO = r
Enabled = true
Save Changes
```

### 9.1 加入映射

选中 RPDO1 第一行，将对象通过拖拽、双击或右键加入下方 `Empty` 区域，顺序必须为：

```text
1. 0x6040:00 controlword       16 bit
2. 0x6071:00 targetTorque      16 bit
3. 0x60FF:00 targetVelocity    32 bit
```

不要加入 `0x1200/0x1280` 的 SDO COB-ID 对象。

### 9.2 映射结果

```text
0x1600:00 = 3
0x1600:01 = 0x60400010
0x1600:02 = 0x60710010
0x1600:03 = 0x60FF0020
```

字节布局：

```text
Byte 0~1：Controlword
Byte 2~3：Target torque
Byte 4~7：Target velocity
```

总长度必须是：

```text
64 bit / 8 byte
```

---

## 10. 配置 TPDO1 通信参数

进入：

```text
TX PDO Mapping
```

### 10.1 删除多余 TPDO

依次删除：

```text
1803
1802
1801
```

只保留：

```text
1800 + 1A00
```

### 10.2 填写 TPDO1 参数

选中第一行，填写：

```text
Communication：0x1800
Mapping：0x1A00
COB：0x40000180
Type：254
Inhibit：0
Event Timer：10
Sync start：0
Invalid：取消勾选
```

点击 `Save`。

说明：

```text
bit31 = 0：PDO有效
bit30 = 1：不允许RTR
低位0x180：TPDO1基础COB-ID
```

此处不要填 `18FF1801`。

---

## 11. 配置 TPDO1 映射

左上 `Available Objects for PDO` 应出现：

```text
0x1001 Error register
0x6041 statusword
0x6061 modesOfOperationDisplay
0x6064 positionActualValue
0x606C velocityActualValue
```

如果对象未出现，检查：

```text
Access PDO = t
Enabled = true
Save Changes
```

### 11.1 加入映射

按顺序加入：

```text
1. 0x6041:00 statusword               16 bit
2. 0x6061:00 modesOfOperationDisplay   8 bit
3. 0x1001:00 errorRegister              8 bit
4. 0x606C:00 velocityActualValue       32 bit
```

### 11.2 映射结果

```text
0x1A00:00 = 4
0x1A00:01 = 0x60410010
0x1A00:02 = 0x60610008
0x1A00:03 = 0x10010008
0x1A00:04 = 0x606C0020
```

字节布局：

```text
Byte 0~1：Statusword
Byte 2：Modes display
Byte 3：Error register
Byte 4~7：Velocity actual value
```

总长度必须是：

```text
64 bit / 8 byte
```

---

## 12. 保存并导出

### 12.1 保存 XPD

```text
File → Save
```

确认项目保存于：

```text
Tools/CANopenOD/ODrive_G4_CANopen.xpd
```

### 12.2 导出 CANopenNode V4 文件

在软件菜单中寻找：

```text
Tools → Export CANopenNode
```

或：

```text
File → Export
```

选择：

```text
CANopenNode V4
```

输出目录：

```text
Tools/CANopenOD/generated/
```

应生成：

```text
OD.h
OD.c
ODrive_G4_CANopen.eds
```

---

## 13. 生成文件检查清单

打开生成的 `OD.h`，确认：

```c
#define OD_CNT_SDO_SRV 1
#define OD_CNT_RPDO 1
#define OD_CNT_TPDO 1
```

搜索业务变量：

```text
x6040_controlword
x6041_statusword
x6060_modesOfOperation
x6061_modesOfOperationDisplay
x6064_positionActualValue
x606C_velocityActualValue
x6071_targetTorque
x607A_targetPosition
x60FF_targetVelocity
```

搜索 PDO 对象：

```text
x1400_RPDOCommunicationParameter
x1600_RPDOMappingParameter
x1800_TPDOCommunicationParameter
x1A00_TPDOMappingParameter
```

检查映射值和总长度正确。

在这些检查通过前，不要覆盖当前：

```text
Odriver/Port/OD.h
Odriver/Port/canopen_od.c
```

---

## 14. 软件生成后固件还要修改的内容

CANopenEditor 只负责 OD 和 EDS，不能自动完成 STM32 固件的 PDO 启用。

还需要：

1. CMake 增加 `Middlewares/Third_Party/CANopenNode/301/CO_PDO.c`。
2. `CO_driver_target.h` 打开 RPDO、TPDO 和 TPDO timer。
3. 将生成的 OD 接入 `CMakeLists.txt`。
4. 调整 `canopen_node_g4.cpp` 对生成变量结构的访问。
5. 在 1 ms 任务中调用 `CO_process_RPDO()`。
6. 更新 ODrive 状态后调用 `CO_process_TPDO()`。
7. 编译并检查 RAM/Flash。
8. 实机测试 `18FF2001` 和 `18FF1801`。

---

## 15. 常见问题

### 15.1 对象没有出现在 RX PDO Mapping

检查：

```text
Access PDO = r
Enabled = true
Save Changes
```

### 15.2 对象没有出现在 TX PDO Mapping

检查：

```text
Access PDO = t
Enabled = true
Save Changes
```

### 15.3 PDO 总长度超过 8 字节

Classic CAN PDO 最大 64 bit。删除部分对象或创建第二个 PDO。

### 15.4 生成后 OD_CNT_RPDO/TPDO 仍为 4

说明 `1401~1403/1801~1803` 仍然启用。删除或禁用多余 PDO。

### 15.5 COB-ID 是否填写 18FFxxxx

不填写。当前工程 CANopenNode 内部仍使用标准 11 位语义：

```text
RPDO1基础值 = 0x200
TPDO1基础值 = 0x180
```

FDCAN 适配层再转换为 `18FF2001/18FF1801`。

### 15.6 Controlword 为什么是 VAR

`0x6040` 本身只有一个 U16 值，因此是 VAR。把多个 VAR 组合进 PDO 的是 `0x1600/0x1A00` 映射 RECORD。

---

## 16. 最终核对表

完成软件操作后逐项确认：

```text
[ ] XPD已另存到Tools/CANopenOD
[ ] 0x1001允许TPDO
[ ] 0x6040为VAR/U16/rw/r
[ ] 0x6041为VAR/U16/ro/t
[ ] 0x6060为VAR/I8/rw/r
[ ] 0x6061为VAR/I8/ro/t
[ ] 0x6064为VAR/I32/ro/t
[ ] 0x606C为VAR/I32/ro/t
[ ] 0x6071为VAR/I16/rw/r
[ ] 0x607A为VAR/I32/rw/r
[ ] 0x60FF为VAR/I32/rw/r
[ ] 只保留1个RPDO
[ ] 只保留1个TPDO
[ ] RPDO COB为0x00000200且Invalid未勾选
[ ] TPDO COB为0x40000180且Invalid未勾选
[ ] RPDO Type为254
[ ] TPDO Type为254
[ ] TPDO Event Timer为10ms
[ ] RPDO映射总长64bit
[ ] TPDO映射总长64bit
[ ] OD_CNT_RPDO为1
[ ] OD_CNT_TPDO为1
[ ] 输出已生成到generated目录
[ ] 尚未直接覆盖当前运行OD
```
