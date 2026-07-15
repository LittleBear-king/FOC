# ODrive MotorControl 平台解耦与移植架构

## 1. 最终目标

`Odriver/MotorControl` 只负责电机控制领域逻辑，不直接包含或调用：

- STM32G4 HAL、CubeMX 外设句柄和寄存器
- FreeRTOS/CMSIS-RTOS 类型与 API
- CANopenNode、FDCAN 或对象字典
- STM32 Flash NVM 驱动
- 板级 GPIO、ADC、PWM、SPI 具体实现

平台相关声明和实现统一放在 `Odriver/Port`。接口仅隔离真实的平台边界，不增加无意义的中间层。

依赖方向固定为：

```text
Application / CANopen / Board
             |
             v
Port/Interfaces <----- Port/STM32G4
             ^
             |
       MotorControl
```

MotorControl 可以使用 `Port/Interfaces` 中的最小接口，但不能包含 `Port/STM32G4`、HAL、RTOS 或 CANopen 头文件。

## 2. 当前目录职责

```text
Odriver/
├─ MotorControl/                  # 平台无关控制算法和领域对象
│  ├─ axis.*
│  ├─ motor.*
│  ├─ controller.*
│  ├─ encoder.*
│  ├─ foc.*
│  ├─ sensorless_estimator.*
│  ├─ acim_estimator.*
│  ├─ open_loop_controller.*
│  ├─ thermistor.*
│  ├─ endstop.*
│  ├─ mechanical_brake.*
│  └─ 通用数学、轨迹、类型和组件
│
├─ Port/
│  ├─ Application/                # 产品入口、ODrive 应用对象、版本信息
│  ├─ Board/                      # 板级对象装配、ADC/PWM ISR、外设启动
│  ├─ CANopen/                    # CANopenNode 驱动和电机协议映射
│  ├─ Configuration/              # G4 产品配置、控制时序、NVM 配置管理
│  ├─ Storage/                    # STM32G4 Flash NVM 后端
│  ├─ Interfaces/                 # MotorControl 可见的平台边界
│  │  ├─ Encoder/
│  │  ├─ Motor/
│  │  ├─ IO/
│  │  ├─ OperatingSystem/
│  │  ├─ Power/
│  │  └─ System/
│  └─ STM32G4/                    # 上述接口的 STM32G4 实现
│     ├─ Encoder/
│     ├─ Motor/
│     ├─ IO/
│     ├─ OperatingSystem/
│     ├─ Power/
│     ├─ System/
│     └─ Diagnostics/
│
├─ Drivers/KTH7824/               # KTH7824 芯片驱动
└─ Drivers/STM32/                 # STM32 通用驱动，仅 Port 使用
```

## 3. 已建立的平台边界

### 3.1 电机硬件

接口：

```text
Odriver/Port/Interfaces/Motor/motor_hardware.hpp
```

STM32G4 实现：

```text
Odriver/Port/STM32G4/Motor/motor_hardware_stm32g4.*
```

负责 PWM 启停和比较值、电流采样有效范围、栅极驱动初始化及故障读取。`Motor` 不再保存 `TIM_HandleTypeDef`、栅极驱动或 OPAMP 平台对象。

### 3.2 编码器硬件

接口：

```text
Odriver/Port/Interfaces/Encoder/encoder_hardware.hpp
```

STM32G4 实现：

```text
Odriver/Port/STM32G4/Encoder/encoder_hardware_stm32g4.*
```

负责增量编码器、Index、Hall、SinCos ADC、绝对值 SPI 和 KTH7824 硬件访问。`Encoder` 不再保存 STM32 定时器、GPIO 或 SPI arbiter。

### 3.3 操作系统与时间

接口按功能拆分：

```text
Odriver/Port/Interfaces/OperatingSystem/critical_section.hpp
Odriver/Port/Interfaces/OperatingSystem/time_service.hpp
Odriver/Port/Interfaces/OperatingSystem/thread_service.hpp
```

实现：

```text
Odriver/Port/STM32G4/OperatingSystem/operating_system_services_stm32g4.cpp
```

`Axis` 不再暴露 `osThreadId` 或 `osPriority` 类型；延时、时间戳、线程创建、信号等待和临界区均只有一层平台调用。

### 3.4 GPIO、模拟量和制动

```text
Odriver/Port/Interfaces/IO/gpio_and_analog_io.hpp
Odriver/Port/Interfaces/Power/brake_control.hpp
```

用于 Step/Dir、限位开关、热敏电阻 ADC、机械制动和制动电阻状态。机械制动写入仍保留 GPIO 模式检查，避免错误配置时驱动普通 GPIO。

### 3.5 多轴引用和诊断

```text
Odriver/Port/Interfaces/System/axis_registry.hpp
```

轴镜像和负载编码器通过轴注册表获取对象；控制诊断数据由 Port 写入板级调试结构，MotorControl 不接触板级调试变量。

## 4. CANopen、NVM 和产品入口

- CANopen 全部位于 `Odriver/Port/CANopen`。
- 唯一对象字典来源仍是 `Tools/CANopenOD/generated/OD.h/.c`。
- Flash 后端位于 `Odriver/Port/Storage/nvm_g4_flash.c`。
- 配置序列化管理位于 `Odriver/Port/Configuration/nvm_config.hpp`，没有为 MotorControl 增加无用 NVM 抽象。
- 产品入口位于 `Odriver/Port/Application/product_main.cpp`。
- 产品级 `ODrive`、`BoardConfig_t` 和全局对象声明位于 `Odriver/Port/Application/odrive_application.hpp`。

## 5. 新平台移植清单

移植到新 MCU/RTOS 时，MotorControl 原则上不修改。需要提供：

1. `MotorHardware` 实现：PWM、电流采样边界、栅极驱动。
2. `EncoderHardware` 实现：增量、Index、Hall、模拟量和绝对值 SPI。
3. 操作系统实现：临界区、毫秒延时、单调时间、线程和信号。
4. GPIO/模拟量实现：数字输入、边沿订阅、ADC 通道映射。
5. 制动实现：机械制动 GPIO、制动电阻状态和母线制动电流更新。
6. 板级对象装配和 ADC/PWM 中断调度。
7. 产品配置、Flash NVM 后端和链接脚本保留区。
8. 如需 CANopen，移植 CAN 驱动并复用生成的对象字典。

## 6. 验收规则

MotorControl 中不得出现以下依赖：

```text
board.h
stm32*
HAL_*
cmsis_os
FreeRTOS
TIM_HandleTypeDef
Stm32Gpio
FDCAN
CANopen
ODRIVE_G4_*
```

每次结构修改后必须执行：

```powershell
cmake --preset Debug
cmake --build Build/Debug --parallel
```

并检查：

```powershell
rg -n "board.h|cmsis_os|stm32|HAL_|osThread|osDelay|Stm32Gpio|TIM_HandleTypeDef|canopen|fdcan|ODRIVE_G4_" Odriver/MotorControl
```

搜索应无结果。最终还需在目标板验证：启动、校准、MIT 闭环、编码器、CANopen PDO/SDO、故障停机、机械制动和 NVM 保存/恢复。

## 7. 本次静态验收结果

2026-07-14 使用全新 CMake 配置完成 Debug 全量构建：

```text
RAM:   21,424 / 32,768 bytes  (65.38%)
FLASH: 80,716 / 114,688 bytes (70.38%)
```

MotorControl 平台禁用词搜索无结果。固件已通过编译和链接；电机带载、制动、CANopen 总线及掉电保存仍属于目标板运行验证，不应由静态构建结果替代。
