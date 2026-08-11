# AT32M412 移植说明（分支 port/at32m412）

将 `Odriver`（ODrive 风格 FOC）算法移植到雅特力 **AT32M412-LV-Motor-EV V1.0**
评估板（芯片 AT32M412CBT7）。本分支保留 STM32G4 平台不变，二者共用
`Odriver/MotorControl` 算法与 `Middlewares/Third_Party/FreeRTOS`。

## 1. 硬件差异

| 项目 | STM32G4 板 | AT32M412-LV-Motor-EV |
|---|---|---|
| MCU | STM32G431 | AT32M412CBT7（Cortex-M4F） |
| RAM | 32 KB | **16 KB** |
| Flash | 128 KB（应用区 112 KB） | 128 KB |
| 系统时钟 | 170 MHz | 180 MHz |
| 控制定时器 | TIM1（160MHz，8000 ticks，RCR=2） | TMR1（180MHz，9000 ticks，RCR=2） |
| 电流环频率 | ≈3333 Hz | ≈3333 Hz（与 G4 保持一致） |
| PWM | 3 采样电阻 + OPAMP | **TWO_SHUNT (U/V) + MOSFET RDS(ON)** |
| 过流保护 | COMP + TIM1 Break | CMP1 + DAC1 阈值 → TMR1 Break |
| 编码器 | KTH7824（SPI3, CS=PB9） | KTH7824（**SPI2**, CS=PA15, PB13/14/15） |
| 调试串口 | USART3 | USART1（PB6 TX / PB7 RX） |
| 通信 | FDCAN（CANopen） | CAN1（阶段 G） |
| LED | 板载 | ERROR=PC14，STATUS1=PC15（低有效） |

## 2. 当前状态（阶段 A-C）

### 已完成

- **分支**：`port/at32m412`（基于 `odriver`）
- **固件库 vendor**：`ThirdParty/AT32/FirmwareLibrary` + `BSP`（见 ThirdParty/AT32/README.md）
- **平台实现**：`Odriver/Platform/at32m412.hpp/.cpp`
  - 系统时钟 180MHz（复用 BSP `system_clock_config`）
  - GPIO（基础映射 + `gpio_configure`/`gpio_write` 平台接口）
  - PWM：TMR1 中心对齐 + 互补输出 + 400ns 死区 + CMP1 Break
  - 电流采样：ADC1/ADC2 注入（TWO_SHUNT U/V），C 相重构 C=-(A+B)
  - KTH7824：SPI2（模式3，16 位帧，分频 32），CS=PA15
  - 时间/临界区/线程（FreeRTOS + TMR10 1MHz 微秒时基）
  - 调试串口 USART1 + `at32_debug_printf`
  - 过流：CMP1 + DAC1（50A 阈值）→ TMR1 Break ISR
- **骨架主程序**：`Odriver/Platform/at32_main.cpp`
  - 硬件 Bring-up：时钟 → GPIO → PWM → ADC → SPI → UART
  - 串口每秒打印更新/控制环/ADC 计数与母线电压
  - LED 闪烁
- **构建**：`cmake/at32/CMakeLists.txt` + 预设 `Debug-AT32` / `Release-AT32`
- **最小重构（共享代码）**：
  - `application.hpp` 改为通过 `board_config.hpp` 选择板卡头文件（平台中立化）
  - GPIO 初始化循环从 `application.cpp` 抽到 `motorcontrol_platform::gpio_configure()`
  - 新增 `motorcontrol_platform::gpio_write()` 接口

### 构建验证

```powershell
# AT32（本分支）
cmake --preset Debug-AT32
cmake --build build/Debug-AT32 --parallel
# 产物：build/Debug-AT32/AT32M412_FOC.elf
#   FLASH: 26788 B / 128 KB (20.4%)
#   RAM:   10872 B / 16 KB  (66.4%)

# STM32G4（回归，确保未破坏）
cmake --preset Debug
cmake --build build/Debug --parallel
#   RAM:   21720 B / 32 KB (66.3%)
#   FLASH: 81676 B / 112 KB (71.2%)
```

### 烧录

AT32M412 支持 AT-Link / SWD。可用雅特力工具或 OpenOCD（如配置好 AT32 目标）烧录
`AT32M412_FOC.elf`。当前工程未包含烧录脚本（STM32 侧 `Tools/flash_tool.py` 为 STM32 专用）。

## 3. 待完成（阶段 D-G）

按 `docs/PORTING_GUIDE_CN.md` 的移植顺序：

- **阶段 D（控制链闭合）**：在 `TMR1_OVF_TMR10_IRQHandler` 中接通
  `odrv.sampling_cb()` / `odrv.do_fast_checks()` / `motors[0].current_meas_cb()`，
  闭合 PWM 更新 ↔ ADC 注入 ↔ 控制 ISR 链路；验证 `ERROR_BAD_TIMING`、
  `ERROR_TIMER_UPDATE_MISSED` 路径与每周期时间预算。
- **阶段 E（编码器）**：
  - KTH7824 SPI 联调（当前 SPI2 后端已就绪，需在板上验证读数）
  - 增量编码器 TMR3 已初始化；Index（EXINT3）与 `gpio_subscribe` 尚未实现
  - `encoder_spi_configure` / `encoder_spi_start` 异步 SPI 尚为占位
- **阶段 F（电机校准与闭环）**：低电流相电阻/电感/编码器校准，当前环增益
  （`ODRIVE_AT32_CURRENT_LSB_TO_AMP`）需在硬件上标定
- **阶段 G（存储与通信）**：
  - NVM：`at32_main.cpp` 中 `save_configuration` 等为占位，需实现 AT32 Flash 双槽存储
  - CANopen：CAN1 驱动 + `Odriver/Platform/CANopen` 适配（当前 AT32 构建未包含）

## 4. 硬件 Bring-up 检查表（阶段 A-C 验证）

- [ ] 上电后 PC14 LED 闪烁（时钟正常）
- [ ] 串口 115200 输出 bring-up 信息（USART1 正常）
- [ ] 示波器观察六路 PWM：PA8/9/10 + PC13/PB8/PB9，10kHz、50% 占空、有死区
- [ ] 断开功率级，观察 ADC 注入计数增长、`adc_bad_timing` 不增长
- [ ] 母线电压读数（PA0 分压）合理
- [ ] KTH7824 通过 SPI2 读到绝对角（阶段 E 细化）

## 5. 关键配置（product_config_at32.h）

- 控制环：180MHz / 9000 ticks / RCR=2 → 10kHz PWM，3333Hz 控制环
- 电机：WGG6013-9（14 对极，0.074Ω L-L，0.046mH L-L）——与 STM32 板相同
- 电流：RDS(ON) 采样，`CURRENT_LSB_TO_AMP ≈ 0.02875 A/LSB`（需硬件标定）
- CANopen：默认关闭（阶段 G 打开）

## 6. RAM 预算注意

AT32M412xB 仅 **16 KB RAM**（STM32G431 的一半）。当前骨架占用 10.9KB。
完整装配（轴线程 2KB×2 + CANopen 1KB + NVM + 堆 6KB）后必须重新核算：

- FreeRTOS 堆已降至 6KB（`Odriver/Platform/at32/FreeRTOSConfig.h`）
- 必要时缩减线程栈、裁剪 CANopen 功能或优化数据结构
