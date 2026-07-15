# ODrive核心固件移植到新芯片或新电路板：逐步实施教程

## 1. 教程目标

本文面向当前工程，说明如何把已经能运行的单轴机器人关节控制固件移植到：

- 同一STM32G4芯片、不同功率板；
- 同系列不同型号MCU；
- 不同STM32系列；
- 其他Cortex-M MCU；
- 使用不同编码器、Gate Driver、电流采样和CAN引脚的新硬件。

本文不是简单的文件复制清单。移植完成必须满足：

```text
MotorControl不包含目标MCU代码
PWM和ADC严格同步
电流方向及比例正确
编码器方向及电角度正确
保护链能够关闭功率级
CANopen可以稳定控制
NVM和Bootloader区域不会冲突
```

当前产品假设：

```text
单轴机器人关节
PMSM/BLDC高电流电机
14极对
FOC电流环
KTH7824 SPI绝对值编码器
CANopen/CiA 402/MIT控制
FreeRTOS
无ACIM异步电机支持
当前没有热敏电阻
```

---

## 2. 先判断你属于哪种移植

### 2.1 只换电路板，MCU不变

例如仍然使用STM32G431，但修改了：

- PWM引脚；
- ADC通道；
- 运放增益；
- 采样电阻；
- Gate Driver；
- 编码器CS引脚；
- CAN引脚；
- 母线分压比。

这种情况主要修改：

```text
Core/Src和Core/Inc中的CubeMX外设配置
Odriver/Port/Board
Odriver/Port/STM32G4
Odriver/Port/Configuration/odrive_g4_config.h
链接脚本中的Flash布局
```

原则上不修改：

```text
Odriver/MotorControl
CANopenNode协议栈
Tools/CANopenOD/generated对象字典
```

### 2.2 更换MCU，电机板功能相同

例如从STM32G431移植到STM32G474、STM32H7或其他MCU。

除了板级资源，还必须重写：

- 启动文件和链接脚本；
- 时钟树；
- PWM与ADC同步机制；
- 中断和DMA；
- Flash擦写驱动；
- 操作系统时间和临界区实现；
- CAN控制器适配；
- 快速数学函数实现。

### 2.3 同时更换MCU和功率板

按完整移植处理。不要一次打开闭环，应按本文的阶段逐层验证。

---

## 3. 当前工程的依赖边界

### 3.1 平台无关算法

目录：

```text
Odriver/MotorControl/
```

主要内容：

| 文件 | 作用 | 新平台处理 |
|---|---|---|
| `axis.cpp/.hpp` | 状态机、校准、闭环进入退出 | 原样保留 |
| `controller.cpp/.hpp` | 位置、速度、转矩控制 | 原样保留 |
| `motor.cpp/.hpp` | 电机校准、电流限制、控制数据流 | 原样保留 |
| `foc.cpp/.hpp` | Clarke/Park、电流PI、SVPWM | 原样保留 |
| `encoder.cpp/.hpp` | 编码器估算、校准、电角度 | 原样保留 |
| `sensorless_estimator.*` | PMSM无感估算 | 按产品需求保留 |
| `open_loop_controller.*` | 开环旋转磁场 | 保留，用于校准和启动 |
| `trapTraj.*` | 梯形轨迹 | 保留 |
| `thermistor.*` | 温度保护 | 当前产品禁用，接口仍保留 |
| `odrive_types.hpp` | 公共枚举、错误码和配置类型 | 保留 |

移植后运行检查：

```powershell
rg -n "stm32|HAL_|TIM_|ADC_|GPIO_|FDCAN|cmsis_os|FreeRTOS" Odriver/MotorControl
```

不得新增目标MCU寄存器、HAL句柄或具体引脚依赖。

### 3.2 平台接口

目录：

```text
Odriver/Port/Interfaces/
```

这是MotorControl允许看到的平台边界：

```text
Motor/motor_hardware.hpp
Encoder/encoder_hardware.hpp
IO/gpio_and_analog_io.hpp
OperatingSystem/critical_section.hpp
OperatingSystem/thread_service.hpp
OperatingSystem/time_service.hpp
Power/brake_control.hpp
System/axis_registry.hpp
```

更换平台时优先保持接口不变，实现新的平台后端。

### 3.3 产品组装层

目录：

```text
Odriver/Port/Application/
```

职责：

- 创建Motor、Encoder、Axis对象；
- 加载和应用配置；
- 按顺序启动硬件和任务；
- 运行一拍控制算法；
- 启动CANopen；
- 聚合系统错误。

关键文件：

```text
product_objects.cpp       产品对象图
product_objects.hpp       产品对象声明
product_main.cpp          启动和运行流程
odrive_application.hpp    产品级ODrive状态
```

### 3.4 当前STM32G4实现

目录：

```text
Odriver/Port/STM32G4/
```

包含：

```text
Motor/            PWM和Gate Driver适配
Encoder/          编码器硬件适配
IO/               GPIO和模拟输入
OperatingSystem/  时间、线程、临界区
Power/            机械制动及功率相关接口
Math/             CMSIS-DSP快速三角函数
Diagnostics/      控制运行诊断
System/           Axis注册
```

### 3.5 当前Board实现

目录：

```text
Odriver/Port/Board/
```

当前仍负责：

- 板级对象和GPIO资源；
- CubeMX外设初始化协调；
- TIM1/ADC控制中断链；
- KTH7824的SPI底层回调；
- 母线电压轮询；
- 硬件Break检查；
- 状态LED和后台1ms任务。

它实际是STM32G4板级实现，移植新MCU时应复制到新平台目录并重写。

---

## 4. 建立新平台目录

假设新平台叫`STM32H7`：

```text
Odriver/Port/STM32H7/
├─ Board/
│  ├─ board_stm32h7.cpp
│  ├─ board_stm32h7.hpp
│  └─ control_interrupts_stm32h7.cpp
├─ Motor/
│  ├─ motor_hardware_stm32h7.cpp
│  └─ motor_hardware_stm32h7.hpp
├─ Encoder/
│  ├─ encoder_hardware_stm32h7.cpp
│  └─ encoder_hardware_stm32h7.hpp
├─ IO/
│  ├─ gpio_and_analog_io_stm32h7.cpp
│  └─ gpio_and_analog_io_stm32h7.hpp
├─ OperatingSystem/
├─ Power/
├─ Math/
├─ Diagnostics/
├─ System/
└─ CAN/
```

不要在G4实现中不断加入：

```cpp
#if STM32G4
// ...
#elif STM32H7
// ...
#endif
```

不同平台应使用独立源文件，由CMake选择编译。

---

## 5. 移植前必须收集的硬件参数

在修改代码前填写：

| 项目 | 参数 |
|---|---|
| MCU型号 | |
| CPU和定时器时钟 | |
| FPU类型 | |
| Flash/RAM容量 | |
| PWM定时器 | |
| PWM高低桥引脚 | |
| PWM频率 | |
| 死区 | |
| Break输入来源 | |
| ADC数量和分辨率 | |
| ADC触发源 | |
| 电流采样拓扑 | 三电阻/双电阻/单电阻 |
| 采样电阻 | |
| 运放增益 | |
| 零电流偏置电压 | |
| 母线分压比 | |
| Gate Driver型号 | |
| Gate Driver使能/故障接口 | |
| 编码器型号 | |
| 编码器通信接口 | |
| 电机极对数 | |
| 相间电阻和相间电感 | |
| CAN控制器 | |
| CAN RX/TX引脚 | |
| Flash页/扇区大小 | |
| Bootloader大小 | |
| NVM预留空间 | |

如果这些数据不明确，不要直接复制旧板参数。

---

## 6. 第一步：建立最小MCU工程

先不要加入ODrive控制算法，完成：

1. 启动文件；
2. 链接脚本；
3. 系统时钟；
4. FPU；
5. SysTick或RTOS时基；
6. 调试串口或SWO；
7. 一个LED；
8. FreeRTOS最小线程。

验收：

```text
系统时钟正确
1ms时基正确
线程可以稳定运行
栈和heap没有溢出
HardFault能够定位
```

不要在最小工程不稳定时接入FOC。

---

## 7. 第二步：移植操作系统服务

参考接口：

```text
Odriver/Port/Interfaces/OperatingSystem/
```

参考实现：

```text
Odriver/Port/STM32G4/OperatingSystem/operating_system_services_stm32g4.cpp
```

需要实现：

- 单调递增毫秒时间；
- 高精度控制时间戳；
- 临界区；
- 创建Axis线程；
- 等待和发送线程信号；
- 线程优先级映射。

关键要求：

- 中断中不能调用阻塞线程API；
- 时间戳溢出时减法仍需正确；
- 控制时间戳必须与PWM定时器时钟一致；
- 临界区不能长时间关闭高优先级控制中断。

---

## 8. 第三步：PWM和Gate Driver

接口：

```text
Odriver/Port/Interfaces/Motor/motor_hardware.hpp
```

参考实现：

```text
Odriver/Port/STM32G4/Motor/motor_hardware_stm32g4.cpp
```

### 8.1 PWM基本配置

推荐：

- 高级定时器；
- 中心对齐PWM；
- 三路互补输出；
- CCR预装载；
- 硬件死区；
- Break输入；
- 主输出使能MOE；
- 关闭时三相进入安全状态。

中心对齐PWM频率：

```text
PWM频率 = TimerClock / (2 × ARR)
```

当前G4示例：

```text
TimerClock = 160 MHz
ARR = 8000
PWM = 160 MHz / (2 × 8000) = 10 kHz
```

新平台必须按实际定时器时钟重算。

### 8.2 Gate Driver接口

需要提供：

- 初始化；
- 使能和关闭；
- 故障读取；
- 故障清除；
- 电流放大器增益配置；
- 是否准备完成。

安全规则：任何未知故障都应关闭PWM，而不是继续输出。

### 8.3 验证方法

不接电机，用示波器检查：

- 三相频率一致；
- 高低桥互补；
- 死区正确；
- CCR变化在周期边界生效；
- Break触发后MOE立即关闭；
- 软件disarm后所有功率输出关闭。

---

## 9. 第四步：电流ADC与PWM同步

这是整个移植中风险最高的一步。

目标链路：

```text
TIM中心对齐运行
    ↓
指定计数位置触发ADC注入组
    ↓
三相电流同步采样
    ↓
ADC完成或控制软件中断
    ↓
current_meas_cb()
    ↓
control_loop_cb()
    ↓
pwm_update_cb()
    ↓
下一PWM周期应用CCR
```

### 9.1 电流换算

必须从原理图重新计算：

```text
ADC电压 = raw / ADC满量程 × Vref
运放输入差分电压 = ADC电压 - 零电流偏置
采样电阻电压 = 运放输入差分电压 / 运放增益
相电流 = 采样电阻电压 / 采样电阻
```

确认正方向：

```text
正电流是否得到正ADC差值
Ia/Ib/Ic是否与PWM相序对应
```

电流符号错误会使PI电流环变成正反馈。

### 9.2 ADC采样位置

采样应避开：

- MOSFET开关边沿；
- 死区切换；
- 运放尚未建立稳定的时间段；
- 低侧电流不可观测区间。

用示波器同时观察：

- PWM；
- ADC触发测试GPIO；
- 控制ISR开始测试GPIO；
- 控制ISR结束测试GPIO。

### 9.3 Deadline

必须满足：

```text
最坏控制执行时间 < 下一PWM更新Deadline
```

超时必须产生：

```text
ERROR_CONTROL_DEADLINE_MISSED
```

高频中断中禁止：

- `printf`；
- Flash写入；
- 动态内存分配；
- `osDelay`；
- 阻塞SPI；
- 长时间轮询外设。

---

## 10. 第五步：母线电压和普通模拟输入

平台接口：

```text
Odriver/Port/Interfaces/IO/gpio_and_analog_io.hpp
```

当前STM32G4实现：

```text
Odriver/Port/STM32G4/IO/gpio_and_analog_io_stm32g4.cpp
```

当前设计：

```text
Board采样ADC
→ store_analog_sample(channel, raw)
→ STM32G4 IO层保存缓存
→ read_analog_relative(channel)
→ Thermistor或Encoder读取
```

新平台不要让IO实现反向调用Board辅助函数。IO实现本身就是平台底层。

母线换算：

```text
Vbus = raw / ADC满量程 × Vref × 分压比
```

用万用表验证至少三个电压点，不要只校准一个点。

当前产品没有热敏电阻，Application强制关闭FET和电机热敏电阻。新板增加传感器时才恢复：

1. 配置真实ADC通道；
2. 定期更新采样缓存；
3. 设置多项式或查表参数；
4. 启用配置；
5. 验证开路、短路和超温行为。

---

## 11. 第六步：编码器

接口：

```text
Odriver/Port/Interfaces/Encoder/encoder_hardware.hpp
```

参考实现：

```text
Odriver/Port/STM32G4/Encoder/encoder_hardware_stm32g4.cpp
```

### 11.1 KTH7824 SPI编码器

需要实现：

- SPI事务；
- CS控制；
- 采样触发；
- 超时和错误返回；
- 原始位置读取；
- 方向；
- 机械角到电角换算。

初始化统一由：

```cpp
axis.encoder_.setup();
```

完成，不要在Application中提前重复初始化CS。

### 11.2 验证顺序

电机不使能，手动转轴观察：

- 原始码值连续；
- 一圈变化量正确；
- 正反方向正确；
- 跨零点连续；
- 静止噪声；
- 通信错误计数；
- 速度估算符号。

电角度：

```text
electrical_angle = mechanical_angle × pole_pairs + offset
```

14极对意味着机械转一圈，电角度旋转14圈。

---

## 12. 第七步：产品对象组装

文件：

```text
Odriver/Port/Application/product_objects.cpp
```

这里创建：

```cpp
Motor motors[];
Encoder encoders[];
Axis axes[];
Controller controllers[];
SensorlessEstimator sensorless_estimators[];
```

新平台需要把新的硬件实现对象传入：

```cpp
MotorHardwareNewPlatform motor_hardware[];
EncoderHardwareNewPlatform encoder_hardware[];
```

然后组装：

```text
MotorHardware → Motor
EncoderHardware → Encoder
Motor + Encoder + Controller → Axis
```

对象构造顺序非常重要。被引用对象必须先构造，并拥有静态生命周期。

不要在线程启动后动态创建Motor或Axis。

---

## 13. 第八步：配置和NVM

配置管理：

```text
Odriver/Port/Configuration/nvm_config.hpp
```

STM32G4 Flash后端：

```text
Odriver/Port/Storage/nvm_g4_flash.c
```

旧配置迁移：

```text
legacy_config_v1.hpp
legacy_config_v1.cpp
```

### 13.1 新MCU必须重写

- Flash解锁和上锁；
- 页/扇区擦除；
- 最小写入单位；
- 对齐要求；
- 写后校验；
- 双槽切换；
- 掉电保护。

### 13.2 Flash区域规划

建议：

```text
Flash起始
├─ Bootloader
├─ Application
├─ 升级暂存区（如需要）
└─ NVM双槽
Flash结束
```

必须同时修改：

- 链接脚本；
- Bootloader链接地址；
- Application起始地址；
- NVM驱动地址；
- 中断向量偏移；
- 固件升级最大长度。

绝对不能只修改NVM驱动而忘记链接脚本。

### 13.3 配置版本

删除或改变配置结构字段时，应升级NVM格式版本。否则旧Flash可能按错误偏移读取。

旧结构中即使某些字段不再使用，也不能随意删除，因为它们决定旧二进制布局。

---

## 14. 第九步：CANopen

可以复用：

```text
Middlewares/Third_Party/CANopenNode
Tools/CANopenOD/generated
Odriver/Port/CANopen中的应用桥接逻辑
```

必须适配：

- CAN外设初始化；
- 波特率；
- 接收过滤器；
- RX FIFO；
- TX FIFO/队列；
- 中断；
- 1ms协议时基；
- Bus-Off恢复；
- CANopen线程唤醒。

正式通信路径只能有一套。不要同时保留CubeMX CAN测试发送代码和CANopen驱动。

验证顺序：

1. 总线上能看到Heartbeat；
2. NMT状态切换正确；
3. SDO可以读写对象字典；
4. PDO周期正确；
5. CiA 402控制字和状态字正确；
6. MIT指令单位和限幅正确；
7. Bus-Off后能够安全停机并恢复。

---

## 15. 第十步：分阶段电机调试

### 阶段A：不接功率

验证：

- RTOS；
- 时间戳；
- CANopen；
- 编码器；
- ADC静态输入；
- NVM。

### 阶段B：接功率但不接电机

验证：

- PWM；
- 死区；
- Gate Driver；
- Break；
- 母线电压；
- 三相电流零点。

### 阶段C：接电机，限制电流

建议：

```text
低母线电压
低校准电流
低电流限制
低开环速度
空载
急停可用
```

依次执行：

1. 电流零偏校准；
2. 相电阻校准；
3. 相电感校准；
4. 开环旋转；
5. 编码器方向；
6. 极对数；
7. 编码器偏置；
8. 电流闭环；
9. 速度闭环；
10. 位置闭环；
11. MIT控制。

任何一步报错都不要通过清除错误强行进入下一步。

---

## 16. MIT模式首次参数建议

首次闭环时：

```text
目标位置 = 当前附近
Kp = 小
Kd = 小
转矩前馈 = 0
电流上限 = 低
速度上限 = 低
```

确认：

- 正位置误差产生正确方向转矩；
- 正速度对应正确方向；
- 编码器方向与电机方向一致；
- 电流Iq符号与转矩方向一致；
- 松手或通信超时后能够安全停机。

再逐步提高刚度和阻尼。

---

## 17. Bootloader接入注意事项

Bootloader至少需要：

- 校验Application有效性；
- 设置MSP；
- 设置VTOR；
- 跳转Reset Handler；
- 关闭Bootloader使用的中断和外设；
- 固件CRC或签名；
- 升级失败回滚策略。

Application需要：

- 使用新的Flash起始地址链接；
- 中断向量位于Application起始位置；
- 不覆盖Bootloader和NVM；
- 提供安全进入升级模式的方法；
- 升级前先关闭电机功率级。

不要在电机保持使能时擦写应用Flash。

---

## 18. CMake迁移清单

新平台构建目标只加入对应实现：

```text
MotorControl公共源文件
Application公共源文件
Interfaces头文件
新平台实现源文件
新平台Cube/HAL源文件
CANopen公共源文件
对象字典
新平台NVM后端
```

移除旧平台：

```text
STM32G4专用Board
STM32G4专用MotorHardware
STM32G4专用EncoderHardware
G4 Flash驱动
G4启动文件
G4链接脚本
```

不要同时编译两个平台对同一接口的实现，否则会出现重复符号或错误硬件访问。

---

## 19. 常见失败及定位方法

### 19.1 电机只响不转

检查：

- 相序；
- 电流符号；
- 编码器方向；
- 极对数；
- 电角度偏置；
- PWM是否真正使能；
- Gate Driver是否故障。

### 19.2 校准立刻失败

检查：

- 相电流ADC是否有效；
- 零偏是否完成；
- 母线电压是否真实；
- 电阻校准最大电压；
- 电流限制；
- Break是否误触发。

### 19.3 进入闭环马上回IDLE

读取完整错误链：

```text
axis.error_
motor.error_
encoder.error_
controller.error_
sensorless_estimator.error_
```

不要只观察`current_state_`。

### 19.4 `ERROR_CONTROL_DEADLINE_MISSED`

检查：

- PWM/控制频率；
- RCR；
- ADC等待；
- 中断优先级；
- 高频ISR中的阻塞调用；
- 编译优化级别；
- Cache/FPU配置。

### 19.5 电流显示正常但控制发散

静态电流数值正常不代表符号和相序正确。需要逐相注入和验证：

```text
PWM A相 → ADC Ia
PWM B相 → ADC Ib
PWM C相 → ADC Ic
```

---

## 20. 最终验收表

### 平台边界

- [ ] MotorControl无目标MCU依赖
- [ ] Board不包含无关协议测试代码
- [ ] 每个平台接口只有一个实现
- [ ] Application对象组装集中在`product_objects.cpp`

### 实时控制

- [ ] PWM频率正确
- [ ] 死区正确
- [ ] ADC触发位置正确
- [ ] 电流采样同步
- [ ] 控制最坏执行时间满足Deadline
- [ ] PWM更新使用预装载

### 测量

- [ ] 母线电压经过多点校准
- [ ] 三相零电流偏置稳定
- [ ] 相电流比例正确
- [ ] 电流方向正确
- [ ] 无传感器通道明确禁用，不返回伪数据

### 编码器

- [ ] 原始位置连续
- [ ] 方向正确
- [ ] CPR正确
- [ ] 极对数正确
- [ ] 电角度偏置正确
- [ ] 通信错误能够检测

### 安全

- [ ] 硬件Break有效
- [ ] Gate Driver故障会停机
- [ ] 母线过压/欠压有效
- [ ] 过流限制有效
- [ ] CAN超时策略有效
- [ ] Bootloader升级前会关闭功率级

### 存储和通信

- [ ] NVM地址与链接脚本一致
- [ ] 双槽掉电恢复有效
- [ ] 配置版本迁移有效
- [ ] CANopen Heartbeat正常
- [ ] SDO/PDO正常
- [ ] CiA 402状态机正常
- [ ] MIT单位和限幅正确

---

## 21. 推荐的实际执行顺序

```text
收集原理图和硬件参数
→ 建立最小MCU工程
→ 操作系统服务
→ GPIO和调试输出
→ PWM和Gate Driver
→ ADC静态采样
→ PWM/ADC同步
→ 电流换算
→ 编码器
→ 产品对象组装
→ 校准
→ 电流闭环
→ 速度/位置闭环
→ MIT模式
→ CANopen
→ NVM
→ Bootloader
→ 长时间和故障注入测试
```

每完成一个阶段都保存：

- 固件版本；
- 配置参数；
- 示波器截图；
- 错误码；
- 测试电压和负载；
- Flash/RAM占用；
- 最坏控制执行时间。

这样后续出现问题时才能确定是哪一层引入了变化。
