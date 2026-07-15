# Hardware Inventory

本文档记录当前 ODrive STM32G4 移植路径实际使用到的硬件外设。来源主要是 `Core/Src/*.c` 的 CubeMX 初始化文件、`Odriver/Port/Board/board.cpp` 和 `Odriver/Port/Board/board.h`。

## 时钟

系统时钟由 `SystemClock_Config()` 配置:

- HSI + PLL。
- SYSCLK/HCLK/PCLK1/PCLK2: 160MHz。
- ADC12 clock source: SYSCLK。
- USB clock source: HSI48。
- USART3 clock source: PCLK1。

ODrive board 层常量:

```c
#define TIM_1_8_CLOCK_HZ        160000000UL
#define TIM_APB1_CLOCK_HZ       160000000UL
#define TIM_1_8_PERIOD_CLOCKS   8000UL
#define TIM_1_8_RCR             1UL
```

这些常量必须和 `Core/Src/tim.c` 的 TIM1 配置保持一致。

## TIM1: 三相 PWM 与 ADC injected 触发

文件: `Core/Src/tim.c`, `Odriver/Port/Board/board.cpp`, `Odriver/Port/Board/motor_control_peripherals_stm32g4.cpp`

TIM1 配置:

- Prescaler: `0`，计数时钟 160MHz。
- Counter mode: center-aligned mode 1。
- Period/ARR: `7999`。
- RepetitionCounter: `1`。
- CH1/CH2/CH3: 三相高边 PWM。
- CH1N/CH2N/CH3N: 三相低边互补 PWM。
- CH4: `PWM2`, pulse `7998`，TIM1 TRGO 使用 `OC4REF`，用于 ADC injected external trigger。
- Deadtime: `120` timer ticks。
- Break input: COMP1, active high。
- AutomaticOutput: disabled，ODrive 在 `apply_pwm_timings()` 中通过 AOE 控制重新使能。

PWM 引脚:

| 功能 | 引脚 | 复用 |
|---|---:|---|
| TIM1_CH1 | PA8 | AF6 |
| TIM1_CH2 | PA9 | AF6 |
| TIM1_CH3 | PA10 | AF6 |
| TIM1_CH1N | PB13 | AF6 |
| TIM1_CH2N | PB14 | AF6 |
| TIM1_CH3N | PB15 | AF4 |

中断:

- `TIM1_UP_TIM16_IRQHandler()` 被改为先调用 `odrive_tim1_update_irqhandler()` 并直接 return。
- `TIM1_BRK_TIM15_IRQHandler()` 仍走 HAL，用于 break 相关处理。
- `TIM1_CC_IRQHandler()` 仍走 HAL。

## TIM8_UP: 软件触发控制环 IRQ

文件: `Odriver/Port/Board/board.cpp`

当前没有把 TIM8 作为真实硬件时基使用，而是定义:

```c
#define ControlLoop_IRQHandler TIM8_UP_IRQHandler
#define ControlLoop_IRQn TIM8_UP_IRQn
```

TIM1 update ISR 在 counting-up 事件中执行:

```c
NVIC->STIR = static_cast<uint32_t>(ControlLoop_IRQn) & 0x1FFUL;
```

因此 `TIM8_UP_IRQHandler()` 在当前工程中相当于 ODrive 的 control loop interrupt。

注意: 这是移植适配层，不是 STM32G4 硬件 TIM8 真的在跑。

## ADC1/ADC2: 三相电流和慢速采样

文件: `Core/Src/adc.c`, `Odriver/Port/Board/board.cpp`, `Odriver/Port/Board/motor_control_peripherals_stm32g4.cpp`

ADC 基本配置:

- Resolution: 12 bit。
- ADC clock prescaler: async div4。
- External injected trigger: `ADC_EXTERNALTRIGINJEC_T1_CC4`。
- Injected trigger edge: rising。
- Injected sampling time: 6.5 cycles。
- Regular sampling time: 2.5 cycles。

### 三相电流 injected 通道

| 逻辑相 | ADC 数据寄存器 | ADC 通道 | 引脚 | 前端 |
|---|---|---|---|---|
| Phase A | ADC1 JDR1 | ADC1_IN3 | PA2 | OPAMP1 output |
| Phase B | ADC2 JDR1 | ADC2_IN3 | PA6 | OPAMP2 output |
| Phase C | ADC1 JDR2 | ADC1_IN12 | PB1 | OPAMP3 output |

当前 `fetch_and_reset_adcs()` 读取:

```cpp
raw_a = hadc1.Instance->JDR1;
raw_b = hadc2.Instance->JDR1;
raw_c = hadc1.Instance->JDR2;
```

ADC injected 完成中断:

- `ADC1_2_IRQHandler()` 调用 HAL ADC IRQ。
- `HAL_ADCEx_InjectedConvCpltCallback()` 只在 `hadc1` 完成时记录 `odrive_adc_injected_callback()`。
- 实际控制环不依赖 ADC callback 直接执行，而是在 TIM1 update/control loop 路径里主动读 JDR。

### Regular ADC 通道

| 用途 | ADC | 通道 | 引脚 | 读取方式 |
|---|---|---|---|---|
| 命令/模拟输入 | ADC1 | ADC1_IN11 | PB12 | `poll_regular_channels()` 软件轮询 |
| 母线电压 | ADC2 | ADC2_IN1 | PA0 | `poll_regular_channels()` 软件轮询 |

母线电压换算:

```cpp
vbus_voltage = adc_value * 3.3f * VBUS_S_DIVIDER_RATIO / 4096.0f;
VBUS_S_DIVIDER_RATIO = 25.390625f;
```

近似关系:

- 8V -> raw 约 391。
- 12V -> raw 约 587。
- 24V -> raw 约 1174。

## OPAMP1/2/3: 电流采样前端

文件: `Core/Src/opamp.c`

当前三个 OPAMP 都是 standalone mode，由板级模拟前端决定实际增益。

| OPAMP | VINP | VINM | VOUT | 当前用途 |
|---|---|---|---|---|
| OPAMP1 | PA1 | PA3 | PA2 | Phase A current to ADC1_IN3 |
| OPAMP2 | PA7 | PA5 | PA6 | Phase B current to ADC2_IN3 |
| OPAMP3 | PB0 | PB2 | PB1 | Phase C current to ADC1_IN12 / COMP1_INP |

`board_init()` 中会先 self-calibrate，再 start 三个 OPAMP。

## COMP1 + DAC3: 硬件过流/故障保护

文件: `Core/Src/comp.c`, `Core/Src/dac.c`, `Core/Src/tim.c`, `Odriver/Port/Board/board.cpp`

COMP1:

- InputPlus: `COMP_INPUT_PLUS_IO2`，PB1。
- InputMinus: `COMP_INPUT_MINUS_DAC3_CH1`。
- TriggerMode: rising interrupt。
- Output polarity: non-inverted。

DAC3:

- DAC3_CH1 internal connection。
- `board_init()` 设置 DAC3_CH1 = `3000`。
- 近似阈值: `3000 / 4095 * 3.3V = 2.42V`。

TIM1:

- Break input source: COMP1。
- Break polarity: high。
- Break filter: 2。

软件检查:

- `clear_hardware_fault()` 要求 COMP1 output 不是 high，并清 TIM1 break flag。
- `odrive_background_task_1ms()` 发现 TIM1 break active 时给 `Motor::ERROR_DRV_FAULT`。

## DAC1

文件: `Core/Src/dac.c`

DAC1_CH1 在 PA4，外部输出 buffer enable。当前 `board_init()` 会 start DAC1_CH1，但 ODrive board 层没有继续使用该输出。保留为硬件资源或后续调试输出。

## TIM4: Hall/编码器输入

文件: `Core/Src/tim.c`, `Odriver/Port/Board/board.cpp`

TIM4 配置:

- Prescaler: `15`，计数时钟约 10MHz。
- Period: 65535。
- Hall sensor mode。
- IC1 rising, filter 10。
- Commutation delay 5。

引脚:

| 功能 | 引脚 | 复用 |
|---|---:|---|
| TIM4_CH1 | PB6 | AF2 |
| TIM4_CH2 | PB7 | AF2 |
| TIM4_CH3 | PB8 | AF2 |

ODrive 对象:

```cpp
Encoder encoders[0] = { &htim4, ..., PB6, PB7, PB8, &spi3_arbiter };
```

中断:

- `TIM4_IRQHandler()` 走 HAL。
- `HAL_TIM_IC_CaptureCallback()` 中如果 `htim == &htim4`，调用 `encoders[0].sample_now()`。

## SPI3: 绝对编码器预留/仲裁器

文件: `Core/Src/spi.c`, `Odriver/Port/Board/board.cpp`

SPI3 配置:

- Master。
- 1-line direction。
- DataSize: 4 bit。
- CPOL low, CPHA first edge。
- Prescaler 4。
- NSS software。

引脚:

| 功能 | 引脚 |
|---|---:|
| SPI3_SCK | PB3 |
| SPI3_MOSI | PB5 |

当前 ODrive 层建立了:

```cpp
Stm32SpiArbiter spi3_arbiter{&hspi3};
Stm32SpiArbiter& ext_spi_arbiter = spi3_arbiter;
```

但当前硬件配置没有 MISO，也未完整恢复绝对编码器通信。SPI3 应视为预留/待验证。

## USART3

文件: `Core/Src/usart.c`, `Odriver/communication/communication.cpp`, `Odriver/communication/interface_uart.cpp`

USART3 配置:

- Baudrate: 115200。
- 8N1。
- TX/RX。
- No hardware flow control。

引脚:

| 功能 | 引脚 |
|---|---:|
| USART3_TX | PB10 |
| USART3_RX | PB11 |

当前状态:

- `_write()` 和 `fputc()` 都可以阻塞式写 USART3。
- ODrive UART server 目前是 stub，`start_uart_server()` 不创建协议任务。
- `uart_poll()` 当前为空。

## USB CDC

文件: `USB_Device/*`, `Odriver/communication/interface_usb.cpp`

硬件 USB Device 和 CDC 类文件已在构建中。`MX_USB_DEVICE_Init()` 会执行:

1. `USBD_Init()`
2. `USBD_RegisterClass()`
3. `USBD_CDC_RegisterInterface()`
4. `USBD_Start()`

当前状态:

- USB CDC 外设存在。
- `start_usb_server()` 仍是 stub。
- `usb_rx_process_packet()` 只统计接收包数量。
- 此路径曾在 `USBD_CDC_Setup()` 附近触发 HardFault，需要单独恢复和验证。

## CORDIC/FMAC/CRC/DMA

CubeMX 初始化中包含 CORDIC、FMAC、CRC、DMA。当前 ODrive 主控制路径没有直接依赖这些模块。

- DMA1_Channel1 当前关联 `hdma_cordic_read`。
- `DMA1_Channel1_IRQHandler()` 走 HAL DMA。
- FOC 算法当前仍主要使用 C++/软件数学路径。

## Flash NVM

文件: `Odriver/Port/Storage/nvm_g4_flash.c`, `STM32G431XX_FLASH.ld`

当前使用内部 Flash 最后 16KB:

| 区域 | 地址 | 大小 |
|---|---:|---:|
| Application Flash | `0x08000000 - 0x0801BFFF` | 112KB |
| NVM Slot 0 | `0x0801C000 - 0x0801DFFF` | 8KB |
| NVM Slot 1 | `0x0801E000 - 0x0801FFFF` | 8KB |

写入方式:

- STM32G4 page erase。
- doubleword program。
- payload 先写，slot magic 最后写，作为 commit marker。
- `ConfigManager` 仍负责 payload CRC16。

## LED 和按钮

文件: `Core/Src/gpio.c`, `Odriver/Port/Board/board.cpp`

- LED1/LED2: GPIOC output。
- Button1/Button2/Button3: GPIOC EXTI rising。
- `HAL_GPIO_EXTI_Callback()` 中 Button3 会清 ODrive errors 并尝试清硬件 fault。

当前 `set_status_led()`:

- 有 error 或 motor armed 时点亮/切换 LED。
