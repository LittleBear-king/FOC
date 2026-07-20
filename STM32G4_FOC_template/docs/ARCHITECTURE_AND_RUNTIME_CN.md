# 系统架构与运行流程

## 1. 代码边界

```text
Core/Src + Drivers
        |
        v
Odriver/Platform  <---->  CANopen / Storage
        |
        v
Odriver/MotorControl
```

`Odriver/MotorControl` 包含轴、电机、编码器、控制器、FOC 和无感估算等领域逻辑。平台层负责 STM32 HAL、FreeRTOS、ADC/PWM、GPIO、SPI、Flash 和 CANopen。

## 2. 硬件资源

| 功能 | 当前实现 |
|---|---|
| MCU | STM32G431，128 KiB Flash，32 KiB RAM |
| 轴数 | `AXIS_COUNT = 1` |
| 三相 PWM | TIM1 互补 PWM |
| 电流采样 | ADC1/ADC2 injected conversion |
| 电流前端 | OPAMP1/2/3 |
| 硬件过流 | COMP1 + DAC3，连接 TIM1 Break |
| Hall/增量输入 | TIM4 |
| 绝对编码器 | SPI3，当前支持 KTH7824 路径 |
| 母线采样 | ADC2 regular channel，1 ms 后台轮询 |
| 通信 | FDCAN CANopen；USART3 仅保留底层输出能力 |
| 配置存储 | 片内 Flash 最后 16 KiB，双槽 |

硬件初始化集中在 [`stm32g431.cpp:682`](../Odriver/Platform/stm32g431.cpp:682) 的 `system_init()`、`board_init()` 和 `start_adc_pwm()`。

## 3. 启动流程

```text
main()
  -> system_init()
  -> board_init()
  -> 配置/读取 NVM
  -> 创建 rtos_main
  -> osKernelStart()

rtos_main()
  -> Motor::setup()
  -> Encoder::setup()
  -> start_adc_pwm()
  -> 等待电流测量稳定
  -> 启动 Axis 状态机线程
  -> 启动 CANopen 线程
```

主入口位于 [`application.cpp:798`](../Odriver/Platform/application.cpp:798)，RTOS 启动线程位于 [`application.cpp:695`](../Odriver/Platform/application.cpp:695)。

## 4. 快速控制链

当前配置由 `Odriver/Platform/product_config.h` 提供：控制时钟 160 MHz、PWM 周期计数 8000、重复计数器 2，因此 PWM 载波约 10 kHz，电流/控制环约 3.33 kHz，控制周期约 300 us。

```text
TIM1 update IRQ
  -> 判断 counting direction
  -> 有效采样半周期调用 sampling_cb()
  -> 软件触发 ControlLoop_IRQHandler()
  -> 读取 ADC 电流
  -> ODrive::control_loop_cb()
       -> 轴检查
       -> 编码器 update
       -> 无感估算 update
       -> 控制器 update
       -> Motor::update
       -> FOC current control update
  -> Motor::pwm_update_cb()
  -> 写入 TIM1 CCR
```

实现位置：[`stm32g431.cpp:790`](../Odriver/Platform/stm32g431.cpp:790)、[`stm32g431.cpp:839`](../Odriver/Platform/stm32g431.cpp:839)、[`application.cpp:621`](../Odriver/Platform/application.cpp:621)。

采样时序异常会产生 `ERROR_TIMER_UPDATE_MISSED` 或 `ERROR_BAD_TIMING`；控制循环超时会产生 `ERROR_CONTROL_DEADLINE_MISSED`。

## 5. 错误传播

组件错误保存在各自的 `error_` 位掩码中。`ODrive::any_error()` 汇总系统、轴、电机、编码器、控制器和无感估算器错误：[ `application.cpp:497`](../Odriver/Platform/application.cpp:497)。清除入口为 `ODrive::clear_errors()`：[ `application.cpp:518`](../Odriver/Platform/application.cpp:518)。

电机严重错误通过 `Motor::disarm_with_error()` 关闭电机并置位轴级 `ERROR_MOTOR_FAILED`。系统级错误会关闭所有电机和制动电阻，并置位电机级 `ERROR_SYSTEM_LEVEL`。

## 6. 当前边界

- CANopen 是当前对外控制和诊断入口。
- Fibre/ASCII/USB 相关接口不是当前交付控制路径。
- `Core/Src/main.c` 提供 CubeMX/HAL 入口支持；产品 `main()` 位于 `Odriver/Platform/application.cpp`。
- 栅极驱动当前以平台状态接口为主，真实硬件使能和故障链路仍需按目标板验证。
