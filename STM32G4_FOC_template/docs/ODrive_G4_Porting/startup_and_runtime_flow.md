# Startup And Runtime Flow

> 路径说明：当前产品入口为 `Odriver/Port/Application/product_main.cpp`，旧 `App/FOC` 已删除。最终目录和平台边界以 `Portable_MotorControl_and_Porting_Architecture_CN.md` 为准。

本文档记录当前 ODrive STM32G4 移植版本的启动流程、任务结构、通信、NVM 和故障路径。

## 当前主入口

当前使用:

```cpp
Odriver/Port/Application/product_main.cpp
```

其中:

```cpp
#define ODRIVE_USE_FULL_MAIN 1
```

因此真正入口是:

```cpp
extern "C" int main(void)
```

旧的 `Core/Src/main.c` 仍在工程中，但主要旧 FOC runtime 变量和逻辑被 `#if 0` 包住。后续调试时应避免同时恢复两套 main/FOC 路径。

## 早期启动

ODrive main 做:

1. 读取 UID，生成 USB serial number。
2. `system_init()`:
   - `HAL_Init()`
   - `SystemClock_Config()`
   - enable DWT cycle counter
3. `ConfigManager` 从 NVM 尝试加载配置。
4. 如果加载失败:
   - `config_clear_all()`
   - `config_apply_all()`
5. `board_init()` 初始化底层外设。
6. 按 ODrive GPIO mode 重配 GPIO。
7. 创建 USB/UART/CAN 相关 semaphore/queue。
8. 创建 `defaultTask`，入口 `rtos_main()`。
9. `osKernelStart()`。

## board_init()

文件: `Odriver/Port/Board/board.cpp`

初始化顺序:

1. GPIO。
2. DMA。
3. ADC1/ADC2。
4. OPAMP1/2/3。
5. TIM1。
6. COMP1。
7. DAC1/DAC3。
8. USART3。
9. SPI3。
10. TIM4。
11. FDCAN1，如果启用。
12. 配置并使能 ControlLoop IRQ。
13. Debug freeze TIM1。
14. OPAMP self calibration + start。
15. ADC calibration。
16. DAC3 threshold set/start。
17. DAC1 start。
18. COMP1 start。
19. TIM4 Hall start interrupt。
20. 清硬件 fault。
21. 轮询一次 regular ADC。

如果任一步失败，`board_init()` 返回 false，ODrive main 进入死循环。

## rtos_main()

`defaultTask` 运行 `rtos_main()`，完成运行时初始化:

1. `MX_USB_DEVICE_Init()`。
2. `start_general_purpose_adc()`。
3. `init_communication()`。
4. `pwm0_input.init()`。
5. 若 encoder 是 ABS mode，初始化 SPI CS。
6. `axis.motor_.setup()`。
7. `axis.encoder_.setup()`。
8. ACIM estimator 连接输入源。
9. `start_adc_pwm()`。
10. `start_analog_thread()`。
11. 等待最多 2 秒 current measurement ready。
12. 清 sensorless unknown-current 错误。
13. 启动 axis state machine thread。
14. `odrv.system_stats_.fully_booted = true`。
15. 删除 defaultTask。

Watch:

```cpp
odrv.system_stats_.fully_booted
```

若一直为 false，说明启动卡在 `rtos_main()` 的前半段。

## FreeRTOS 资源

当前:

```c
configTOTAL_HEAP_SIZE = 12 * 1024
```

主要任务栈:

| 任务 | 栈大小 |
|---|---:|
| defaultTask / rtos_main | 2048 B |
| axis thread | 2048 B |
| analog thread | 1024 B |
| usb thread | 1024 B, 当前未真正创建 |
| uart thread | 512 B, 当前未真正创建 |
| can thread | 1024 B, 当前 stub |

之前 3KB heap 会导致 scheduler 创建 idle task 时触发:

```c
configASSERT(xReturn != errCOULD_NOT_ALLOCATE_REQUIRED_MEMORY)
```

现在已调到 12KB，但后续恢复 USB/CAN/通信任务后还要看:

```cpp
odrv.system_stats_.min_heap_space
```

## 通信状态

### USART3

`_write()` 和 `fputc()` 都会阻塞式写 USART3 TDR，可用于 printf/stdout。

当前 `start_uart_server()` 和 `uart_poll()` 是 stub，所以 ODrive ASCII/Fibre UART 协议没有真正恢复。

### USB CDC

USB device init 会启动 CDC 类，但 ODrive USB server 是 stub:

```cpp
void start_usb_server(void) {}
```

`usb_rx_process_packet()` 只统计 rx count。USB CDC 枚举路径曾出现 HardFault，应单独验证。

### CAN

当前工程使用 `Odriver/Port/can_stub.cpp`。ODrive CAN object 存在，但真实 CAN/FDCAN server 未恢复。

### I2C

当前使用 `Odriver/Port/i2c_stub.cpp`，未恢复。

## NVM / 配置保存

`ConfigManager` 使用 `NVM_*` 接口。当前实现文件:

```text
Odriver/Port/Storage/nvm_g4_flash.c
```

虽然文件名仍带 stub，但函数已经是真实 STM32G4 Flash backend。

Flash 布局:

- App: 112KB。
- NVM: 最后 16KB，两槽。
- Slot 0: `0x0801C000`。
- Slot 1: `0x0801E000`。

保存流程:

1. `config_manager.prepare_store()`
2. `config_write_all()` 计算大小和 CRC。
3. `NVM_start_write()`
4. `config_write_all()` 写 payload。
5. `config_manager.finish_store()`
6. `NVM_commit()` 写 magic。
7. `NVIC_SystemReset()`

注意:

- `save_configuration()` 要求 motor 未 armed。
- Flash erase/program 会暂停 CPU，不能在控制运行时随意写配置。

## 故障路径

### 系统级错误

`ODrive::do_fast_checks()` 每个 current measurement 后执行:

```cpp
vbus_voltage < dc_bus_undervoltage_trip_level -> ERROR_DC_BUS_UNDER_VOLTAGE
vbus_voltage > dc_bus_overvoltage_trip_level  -> ERROR_DC_BUS_OVER_VOLTAGE
```

未接母线时欠压是预期现象。

### 硬件 break/fault

COMP1 输出进入 TIM1 break。软件 1ms background 检查:

```cpp
hardware_fault_active() -> Motor::ERROR_DRV_FAULT
```

Button3 EXTI 会:

```cpp
odrv.clear_errors();
clear_hardware_fault();
```

### 电流采样错误

常见错误:

- `ERROR_BAD_TIMING`: 控制环中没等到 ADC JEOC。
- `ERROR_CURRENT_SENSE_SATURATION`: ADC raw 接近硬件上下限。
- `ERROR_UNKNOWN_CURRENT_MEASUREMENT`: 电机 armed 但 current_meas_ 无效。
- `ERROR_CURRENT_LIMIT_VIOLATION`: 三相电流 norm 超限。

### 定时器时序错误

常见错误:

- `ERROR_TIMER_UPDATE_MISSED`: TIM1 counting direction 未按预期切换。
- `ERROR_CONTROL_DEADLINE_MISSED`: 控制环未在下一次 update 前完成。

## 当前运行状态判断

基本 watch:

```cpp
odrv.system_stats_.fully_booted
odrv.error_
axes[0].error_
motors[0].error_
vbus_voltage
odrive_board_adc_debug
```

若 `fully_booted == true`，说明:

- RTOS 已启动。
- `rtos_main()` 已跑完。
- PWM/ADC 快速环和 axis thread 至少已启动过。
