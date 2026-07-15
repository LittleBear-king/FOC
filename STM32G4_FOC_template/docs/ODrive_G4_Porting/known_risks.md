# Known Risks And Restore Plan

> 本文包含历史风险记录；涉及旧 `App/FOC`、旧 `MotorControl/main.cpp` 或旧 Port 路径的条目已经由当前解耦结构取代。请以 `Portable_MotorControl_and_Porting_Architecture_CN.md` 和当前源码为准。

本文档记录当前 ODrive STM32G4 移植版本的风险项和后续恢复建议。

## 1. Gate driver 是软件 stub

文件:

```text
Odriver/Port/g4_gate_driver.hpp
```

当前 `G4GateDriver` 只维护软件状态:

- `config()` 直接接受 requested gain。
- `init()` 只把 ready 设置为 configured。
- `set_enabled()` 不控制真实 EN 引脚。
- `do_checks()` 为空。

风险:

- `phase_current_rev_gain_` 未必等于真实模拟前端增益。
- gate enable/disable 没有控制真实硬件引脚。
- DRV fault 只通过 TIM1 break/COMP1 间接判断。

后续:

1. 明确硬件 gate driver/enable/fault 引脚。
2. 把 `set_enabled()` 接到真实 GPIO 或驱动芯片。
3. 把真实 opamp/current-sense gain 写入 `actual_gain`。
4. 把 fault 引脚状态接入 `do_checks()`。

## 2. 电流采样比例需要上板校准

当前公式假设:

```cpp
current = (ADC - 2048) * 3.3 / 4096 / gain / Rshunt
```

其中:

- `Rshunt = 1mOhm`
- `gain = requested_current_range` 相关 stub 值

风险:

- 如果硬件 OPAMP 增益不同，所有电流值都会错。
- 如果 ADC 中点不是 2048，offset 校准前可能触发 saturation。
- `CURRENT_SENSE_MIN_VOLT/MAX_VOLT` 是 ODrive 风格阈值，未必适配当前板。

后续:

1. 不上母线时记录三相 raw offset。
2. 用已知小电流校验 A/B/C 三相方向和比例。
3. 确认相序映射 `raw_a/raw_b/raw_c`。

## 3. 控制环 IRQ 复用 TIM8_UP

当前用:

```cpp
#define ControlLoop_IRQHandler TIM8_UP_IRQHandler
#define ControlLoop_IRQn TIM8_UP_IRQn
```

并由 TIM1 update ISR 软件触发:

```cpp
NVIC->STIR = ControlLoop_IRQn;
```

风险:

- 如果未来启用真实 TIM8，会冲突。
- 中断优先级和 FreeRTOS syscall 限制需要重新检查。
- Debugger 中看到 TIM8_UP 可能误以为 TIM8 硬件在跑。

后续:

1. 保持文档说明，或改成更明确的自定义 IRQ 映射。
2. 固定 control loop priority，并和 `configMAX_SYSCALL_INTERRUPT_PRIORITY` 对齐。

## 4. USB CDC 曾触发 HardFault

USB CDC 外设已启用，但 ODrive USB server 是 stub。之前 HardFault 地址落在:

```text
USBD_CDC_Setup()
```

风险:

- USB descriptor/class data/state 可能和 ODrive stub server 不完整匹配。
- USB 中断和 FreeRTOS 资源可能还没完全接好。

后续:

1. 先使用 USART3/调试器完成电机底层验证。
2. 单独恢复 USB CDC/Fibre。
3. 恢复前可临时关闭 `MX_USB_DEVICE_Init()` 以排除枚举干扰。

## 5. UART/Fibre/ASCII 通信未真正恢复

当前:

- `_write()` 可阻塞输出 USART3。
- `init_communication()` 为空。
- `start_uart_server()` 为空。
- `uart_poll()` 为空。

风险:

- 无法通过 ODrive Tool/ASCII 命令完整配置。
- 当前主要依赖调试器 watch/modify。

后续:

1. 先恢复最小 ASCII UART 命令。
2. 再恢复 Fibre endpoint。
3. 最后恢复 USB/CAN。

## 6. CAN/I2C 是 stub

当前 CAN/I2C 只保留接口，不提供完整通信。

后续按需求恢复:

1. FDCAN 外设初始化。
2. CAN filter/rx/tx。
3. ODrive CANSimple service。
4. I2C 如果硬件需要，再恢复。

## 7. NVM 已实现但需要掉电测试

当前使用双 slot Flash:

- Slot 0: `0x0801C000`
- Slot 1: `0x0801E000`

风险:

- 尚未做真实掉电中断测试。
- Flash erase/program 会暂停 CPU，不应在 motor armed 时保存。
- 若未来应用超过 112KB，会覆盖 NVM。

后续:

1. 测 `save_configuration()` 后 reset reload。
2. 测损坏 CRC 后回默认配置。
3. 测保存中断电是否保留旧 slot。

## 8. 原 FOC 工程残留

旧 `App/FOC` 路径已经删除，当前仅保留 ODrive MotorControl 主控制路径。`Core/Src/main.c` 只承担 CubeMX 入口配合，不再包含旧 FOC 业务逻辑。

风险:

- 后续修改时可能误恢复旧 ADC callback 或旧 main 流程。
- 同名概念如 FOC motor、NVM、platform 容易和 ODrive 路径混淆。

建议:

- ODrive 路径只使用 `Odriver/Port/Board/board.cpp` 中的 ISR 和 board init。
- 不要同时启用旧 `foc_platform_stm32g4_*` 快速环。

## 9. RAM/Flash 压力

当前已把 oscilloscope buffer 从 4096 float 裁掉。FreeRTOS heap 提到 12KB 后 RAM 仍可运行，但恢复 USB/CAN/Fibre 后需要继续观察。

建议 watch:

```cpp
odrv.system_stats_.min_heap_space
odrv.system_stats_.max_stack_usage_axis
odrv.system_stats_.max_stack_usage_analog
```

## 10. 首次带电机运行前必须确认

在真正让电机输出前，必须确认:

- `vbus_voltage` 正确。
- 三相 `phase_raw` 中点合理。
- 三相 `phase_current_a` 在无电流时接近 0。
- `TIM1->BDTR` 的 break/MOE 行为正确。
- `motors[0].is_armed_` 和实际 gate enable 一致。
- `odrv.error_ / axes[0].error_ / motors[0].error_` 可清除且不立即复发。
