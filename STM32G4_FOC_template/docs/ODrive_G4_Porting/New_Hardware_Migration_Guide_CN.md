# ODrive 核心算法新硬件移植实施指南

## 1. 文档目的

本文说明如何把当前工程中的 ODrive 核心控制算法移植到新的 MCU、功率板或编码器硬件上。

移植目标不是把整个 STM32G4 工程直接复制过去，而是：

1. 保留平台无关的 `Odriver/MotorControl`。
2. 保留稳定的平台接口 `Odriver/Port/Interfaces`。
3. 为新硬件重新实现 PWM、ADC、编码器、操作系统、Flash 和通信驱动。
4. 按由底层到闭环的顺序完成上板验证。

基本依赖关系如下：

```text
应用层 / CANopen / 产品配置
              |
              v
       MotorControl 核心算法
              |
              v
        Port/Interfaces
              |
              v
       新硬件平台实现层
              |
              v
PWM / ADC / Gate Driver / Encoder / GPIO / Flash / CAN / RTOS
```

核心原则：新平台适配硬件，不能让硬件细节反向进入 `MotorControl`。

---

## 2. 可以直接复用的核心算法

平台无关代码位于：

```text
Odriver/MotorControl/
```

主要文件职责如下：

| 文件 | 职责 | 新平台处理方式 |
|---|---|---|
| `axis.cpp/.hpp` | Axis 状态机、校准和闭环状态切换 | 原样复用 |
| `controller.cpp/.hpp` | 位置环、速度环和转矩指令 | 原样复用 |
| `motor.cpp/.hpp` | 电机校准、电流测量处理和功率级控制流程 | 原样复用 |
| `foc.cpp/.hpp` | Clarke/Park 变换、电流环、反变换和调制计算 | 原样复用 |
| `encoder.cpp/.hpp` | 编码器估算、偏置校准和电角度生成 | 原样复用 |
| `sensorless_estimator.cpp/.hpp` | 无感估算器 | 按产品需求保留 |
| `trapTraj.cpp/.hpp` | 梯形轨迹规划 | 原样复用 |
| `open_loop_controller.cpp/.hpp` | 开环控制 | 原样复用 |
| `thermistor.cpp/.hpp` | 温度换算和温度限制 | 原样复用 |
| `endstop.cpp/.hpp` | 限位输入逻辑 | 原样复用 |
| `odrive_types.hpp` | 状态、配置、错误码和公共类型 | 原样复用 |

移植过程中应定期检查平台依赖是否重新进入核心目录：

```powershell
rg -n "stm32|HAL_|TIM_|ADC_|GPIO_|cmsis_os|FreeRTOS|FDCAN|ODRIVE_G4_" Odriver/MotorControl
```

除平台接口名称或必要注释外，理想结果应为空。

---

## 3. 新平台目录建议

假设新平台为 `STM32H7`，建议建立独立目录：

```text
Odriver/
├─ MotorControl/                    # 平台无关，原则上不修改
└─ Port/
   ├─ Interfaces/                  # 平台边界，尽量保持稳定
   ├─ Application/                 # 产品启动和对象组装
   ├─ Configuration/               # 配置序列化
   ├─ Storage/
   │  └─ nvm_h7_flash.c
   └─ STM32H7/
      ├─ Board/
      ├─ Motor/
      ├─ Encoder/
      ├─ OperatingSystem/
      ├─ IO/
      ├─ Power/
      ├─ Math/
      ├─ Diagnostics/
      ├─ System/
      └─ CAN/
```

不要长期在 STM32G4 文件中堆叠大量平台条件分支：

```cpp
#if defined(STM32G4)
// ...
#elif defined(STM32H7)
// ...
#endif
```

独立平台目录能明确代码所有权，也便于分别编译和验证。

---

## 4. 新硬件必须实现的平台接口

### 4.1 电机功率级接口

接口：

```text
Odriver/Port/Interfaces/Motor/motor_hardware.hpp
```

STM32G4 参考实现：

```text
Odriver/Port/STM32G4/Motor/motor_hardware_stm32g4.cpp
```

新平台至少需要提供：

- 三相 PWM 更新。
- PWM 输出使能和关闭。
- Gate Driver 使能、复位和故障读取。
- 相电流 ADC 原始值到安培值的转换。
- 电流采样零偏校准。
- PWM/控制周期时间戳。
- 硬件 Break 和软件紧急停机。
- 电机失控时立即关闭功率输出的安全路径。

FOC 输出的主要结果是三相 PWM 时刻：

```text
FOC
  -> pwm_timings[3]
  -> Motor Hardware 接口
  -> 定时器 CCR1 / CCR2 / CCR3
  -> 下一 PWM 周期生效
```

CCR 应使用预装载，避免在一个 PWM 周期中途改变输出比较值。

### 4.2 编码器接口

接口：

```text
Odriver/Port/Interfaces/Encoder/encoder_hardware.hpp
```

STM32G4 参考实现：

```text
Odriver/Port/STM32G4/Encoder/encoder_hardware_stm32g4.cpp
```

根据实际传感器实现：

- ABI 增量编码器定时器计数。
- Hall 状态读取。
- SPI/SSI 绝对值编码器事务。
- Sin/Cos 编码器同步 ADC 采样。
- 计数器溢出处理。
- 编码器采样时间戳。
- 通信超时和非法数据检测。

当前 KTH7824 方案移植时还需要确认：

- Sin/Cos ADC通道及触发源。
- 两路信号是否在同一时刻采样。
- 零偏、幅值和正交误差校正。
- `atan2` 角度计算实现。
- 机械角度、电角度和极对数之间的关系。
- 编码器采样与电流控制周期的时间关系。

### 4.3 操作系统接口

接口目录：

```text
Odriver/Port/Interfaces/OperatingSystem/
```

需要实现：

- 临界区进入和退出。
- 系统时间和高精度时间戳。
- 延时服务。
- 线程创建和销毁。
- 线程通知、事件或同步机制。

如果新平台仍使用 FreeRTOS，可复用上层线程组织方式；如果使用裸机，需要把 Axis 线程改造成可周期调用的状态机调度，同时保证高频 FOC 仍在确定性的中断上下文运行。

### 4.4 GPIO和模拟量接口

接口：

```text
Odriver/Port/Interfaces/IO/gpio_and_analog_io.hpp
```

需要实现：

- 数字输入读取。
- 数字输出设置。
- 限位开关输入。
- 热敏电阻和其他慢速模拟量。
- 必要的输入滤波及非法引脚检查。

### 4.5 制动与母线功率接口

接口：

```text
Odriver/Port/Interfaces/Power/brake_control.hpp
```

需要实现：

- 制动电阻 PWM。
- 制动输出使能和安全关闭。
- 母线回馈电流处理。
- 过压时的快速保护策略。

如果新硬件没有制动电阻，也应提供明确的空实现，并限制允许的回馈工况，不能简单忽略母线过压风险。

### 4.6 快速数学函数

STM32G4 当前实现：

```text
Odriver/Port/STM32G4/Math/fast_trigonometry_stm32g4.cpp
```

新平台可以使用：

- CMSIS-DSP。
- MCU 数学加速器。
- 标准库 `sinf()`、`cosf()`。
- 精度经过验证的查表实现。

保持平台接口不变，不要在 `MotorControl` 中直接包含新平台的 DSP 或 HAL 头文件。

### 4.7 诊断和系统注册接口

接口目录：

```text
Odriver/Port/Interfaces/System/
```

用于：

- Axis对象注册和查找。
- 控制中断运行时间统计。
- Deadline Missed诊断。
- 将关键状态提供给调试器或上位机。

这些接口不直接产生转矩，但在新硬件移植初期非常重要，不应过早删除。

---

## 5. 实时控制链移植

移植的核心不是复制 FOC 数学公式，而是建立确定性的 PWM、ADC 和控制计算时序。

新平台需要形成如下链路：

```text
中心对齐 PWM 定时器
        |
        v
在指定计数位置硬件触发 ADC
        |
        v
ADC/DMA 完成相电流同步采样
        |
        v
电流采样完成中断
        |
        v
Motor::current_meas_cb()
        |
        v
ODrive::control_loop_cb()
        |
        v
FOC 计算下一拍 PWM
        |
        v
Motor::pwm_update_cb()
        |
        v
写入定时器预装载寄存器
```

必须保证：

1. ADC在开关噪声较低且电流可观测的位置采样。
2. 多相电流属于同一个采样时刻。
3. ADC触发由PWM硬件产生，不能依赖普通线程延时。
4. 控制计算在下一个PWM更新点之前结束。
5. 高频中断中不写Flash、不打印日志、不动态分配内存、不调用阻塞API。
6. 控制超时必须置位 `ERROR_CONTROL_DEADLINE_MISSED` 或等价故障。
7. Gate Driver故障和硬件Break必须能够绕过软件，直接关闭功率级。

### 5.1 PWM参数检查

需要重新计算：

```text
PWM频率 = 定时器时钟 / 中心对齐计数周期
死区时间 = DTG编码对应的实际时间
最小脉宽 = 功率管和Gate Driver允许的最小导通时间
```

不能直接复制G4的ARR、PSC、RCR和DTG值，因为不同MCU的定时器时钟和编码方式可能不同。

### 5.2 ADC和电流换算

新硬件必须重新确认：

```text
ADC码值
 -> ADC引脚电压
 -> 减去零电流偏置
 -> 除以运放增益
 -> 除以采样电阻
 -> 相电流[A]
```

关键参数包括：

- ADC分辨率和参考电压。
- 采样电阻值及误差。
- 运放增益和输入极性。
- ADC采样时间。
- 运放和ADC建立时间。
- 相电流正方向定义。

电流方向错误会直接导致电流环正反馈，属于高风险问题。

---

## 6. NVM移植

当前G4 Flash后端：

```text
Odriver/Port/Storage/nvm_g4_flash.c
```

配置序列化逻辑和Flash硬件操作应保持分离：

```text
ConfigManager
    -> NVM后端接口
    -> 新MCU Flash / EEPROM / 外部存储器
```

新平台需要重新实现并验证：

- 存储区域起止地址。
- 页或扇区擦除。
- 最小写入粒度和地址对齐。
- 写入后校验。
- 双槽或等效的掉电保护。
- 配置版本检查和迁移。
- Bootloader、应用程序和NVM区域隔离。
- 链接脚本不得使用NVM保留区域。

移植前必须查阅目标MCU Flash手册，不能直接复制STM32G4的地址、页大小和写入单位。

---

## 7. CANopen和通信移植

可以复用的部分：

- CANopenNode协议栈。
- 对象字典。
- CiA 402控制字和状态字处理。
- PDO和SDO应用映射。
- MIT命令到控制器输入的转换。

需要重新实现的部分：

- CAN外设初始化。
- 波特率和采样点。
- 接收过滤器。
- RX中断或DMA。
- TX队列和发送完成处理。
- CANopen周期时基。
- 中断与协议线程之间的同步。

推荐先关闭CANopen完成电机底层验证，再接入通信。否则无法快速区分问题来自实时控制链还是通信状态机。

---

## 8. 分阶段上板计划

### 阶段1：最小系统

完成并验证：

- 时钟树。
- 启动文件和链接脚本。
- FPU和Cache设置。
- 中断向量。
- RTOS或裸机调度。
- 微秒时间基准。
- 串口、SWO或调试器基本诊断。

验收：系统能够长时间运行，时间基准和线程调度稳定。

### 阶段2：PWM和Gate Driver

不接电机或保持功率级禁止，验证：

- 三相PWM频率。
- 中心对齐模式。
- 互补输出和极性。
- 死区。
- CCR预装载。
- Break输入。
- Gate Driver故障和紧急关闭。

验收：用示波器确认波形，不能只依赖寄存器观察。

### 阶段3：ADC静态测量

保持PWM关闭，验证：

- 母线电压。
- 三相电流零点。
- 温度输入。
- 编码器模拟量。
- ADC参考电压和换算比例。
- DMA缓冲区及更新频率。

验收：测量值与万用表或已知输入基本一致，零电流噪声在允许范围内。

### 阶段4：PWM与ADC同步

通过测试GPIO或示波器观察：

- PWM计数方向。
- ADC触发位置。
- ADC转换完成位置。
- 控制中断开始和结束。
- 下一拍CCR生效位置。

验收：最坏情况下控制计算仍能在Deadline之前完成。

### 阶段5：编码器

手动转动电机，观察：

- 原始编码器数据。
- 机械位置连续性。
- 正反转方向。
- 速度估算噪声。
- 跨零点行为。
- 丢样、超时和非法状态。

验收：位置连续、方向正确、静止噪声可接受。

### 阶段6：电流零偏校准

保持功率级关闭：

- 多次采样求平均。
- 检查三相偏置范围。
- 检查ADC和运放饱和。
- 检查换算后的零电流。

验收：三相电流接近0 A，噪声和偏置重复性满足控制要求。

### 阶段7：低风险开环

拆除机械负载，并限制：

- 母线电压。
- 最大占空比。
- 电流上限。
- 校准电流。
- 开环速度和加速度。

验收：电机能够以正确方向平滑转动，不出现异常发热或过流。

### 阶段8：校准

依次验证：

1. 相电阻。
2. 相电感。
3. 编码器方向。
4. 电机极对数。
5. 编码器偏置。
6. 电流闭环。

任何一步失败都应先定位原因，不能屏蔽错误后强行进入闭环。

### 阶段9：闭环与MIT模式

初始参数应保守：

- 目标位置靠近当前位置。
- `Kp`和`Kd`较小。
- 转矩限制较低。
- 速度和电流限制较低。
- 空载或轻载测试。

先确认位置、速度、电流和转矩的方向定义一致，再逐步提高带宽和限制。

### 阶段10：CANopen、NVM和Bootloader

电机底层稳定后再接入：

- CANopen NMT、SDO和PDO。
- CiA 402状态机。
- MIT控制命令。
- NVM保存和掉电恢复。
- Bootloader跳转和固件更新。
- 上位机协议。

---

## 9. 移植前硬件信息表

开始编码前应记录：

| 项目 | 新硬件参数 |
|---|---|
| MCU型号、主频、FPU | 待填写 |
| Flash/RAM容量 | 待填写 |
| PWM定时器及其时钟 | 待填写 |
| PWM目标频率 | 待填写 |
| ADC数量、分辨率和触发能力 | 待填写 |
| 电流采样拓扑 | 待填写 |
| 采样电阻 | 待填写 |
| 运放型号和增益 | 待填写 |
| 母线分压比 | 待填写 |
| Gate Driver型号 | 待填写 |
| 编码器类型 | 待填写 |
| 电机极对数 | 待填写 |
| CAN控制器类型 | 待填写 |
| RTOS或裸机 | 待填写 |
| Flash页/扇区和编程粒度 | 待填写 |
| Bootloader预留空间 | 待填写 |

这些信息未确定前，不应直接复制ADC、电流、PWM和NVM参数。

---

## 10. 最终验收标准

只有同时满足以下条件，才算完成核心算法移植：

- `MotorControl`没有新增目标MCU、HAL、RTOS或通信协议依赖。
- PWM频率、极性、死区和预装载正确。
- ADC采样时刻与PWM严格同步。
- 相电流比例、偏置和方向正确。
- 母线电压测量及过欠压保护正确。
- 编码器位置连续，方向和电角度正确。
- 电阻、电感和编码器校准完整通过。
- 控制中断最坏运行时间低于Deadline。
- 硬件Break、Gate Driver故障和软件停机有效。
- 电流环、速度环、位置环和MIT模式稳定。
- CANopen控制和状态反馈稳定。
- NVM掉电保存、版本检查和恢复可靠。
- Bootloader、应用程序和配置区域互不覆盖。

“能够编译”只说明接口基本连接；“电机偶尔能转”也不代表实时控制和保护已经可靠。

---

## 11. 推荐执行顺序总结

```text
整理新硬件参数
    -> 建立新平台目录
    -> 实现时间和操作系统接口
    -> PWM/Gate Driver
    -> ADC静态采样
    -> PWM/ADC同步
    -> 编码器
    -> 电流零偏
    -> 低压开环
    -> 电机和编码器校准
    -> 闭环FOC
    -> MIT模式
    -> CANopen
    -> NVM
    -> Bootloader和上位机
```

每完成一个阶段都应保存示波器结果、关键配置、错误码和测试条件，避免后续问题发生时无法判断是哪一层引入了变化。
