# Debug Checklist

本文档给出当前移植版本的推荐上板调试顺序。

## 阶段 0: 烧录前检查

确认编译通过，并检查内存:

```text
RAM should have visible headroom.
FLASH must be below 112KB app region.
```

当前链接脚本保留最后 16KB Flash 给 NVM，不要让应用超过 112KB。

## 阶段 1: 不接母线，只确认系统启动

只接 ST-Link/逻辑电源，不接电机母线。

Watch:

```cpp
odrv.system_stats_.fully_booted
odrv.error_
axes[0].error_
motors[0].error_
vbus_voltage
odrive_board_adc_debug.vbus_raw
```

预期:

- `fully_booted` 最终为 true。
- `ERROR_DC_BUS_UNDER_VOLTAGE` 可能出现，这是正常的。
- `vbus_raw` 很低或 0。

如果卡在 FreeRTOS assert:

- 先看 `configTOTAL_HEAP_SIZE`。
- 当前应为 `12 * 1024`。

## 阶段 2: 验证快速时基在跑

Watch:

```cpp
timestamp_
counting_down_
odrv.n_evt_sampling_
odrv.n_evt_control_loop_
odrive_board_adc_debug.timer_update_count
odrive_board_adc_debug.control_loop_count
odrive_board_adc_debug.injected_count
```

预期:

- `timer_update_count` 持续增加。
- `control_loop_count` 持续增加。
- `counting_down` 来回变化。
- `timer_update_missed_count` 不持续增加。
- `adc_bad_timing_count` 不持续增加。

若 `timer_update_count` 不动:

- 查 `start_adc_pwm()` 是否执行。
- 查 TIM1 是否 start。
- 查 `TIM1_UP_TIM16_IRQHandler()` 是否进入。

若 `control_loop_count` 不动:

- 查 `NVIC->STIR` 触发的 `TIM8_UP_IRQHandler` 是否存在。
- 查 `ControlLoop_IRQn` 是否使能。

## 阶段 3: 验证三相 ADC 原始值

Watch:

```cpp
odrive_board_adc_debug.phase_raw[0]
odrive_board_adc_debug.phase_raw[1]
odrive_board_adc_debug.phase_raw[2]
odrive_board_adc_debug.phase_current_a[0]
odrive_board_adc_debug.phase_current_a[1]
odrive_board_adc_debug.phase_current_a[2]
odrive_board_adc_debug.current_valid_count
odrive_board_adc_debug.current_invalid_count
```

未上功率时，raw 通常应在中点附近:

```text
phase_raw ~= 2048
```

如果 raw 接近 0 或 4095:

- 查 OPAMP 是否启动。
- 查 ADC injected 通道是否对应正确相。
- 查模拟前端供电和偏置。
- 查 `CURRENT_SENSE_MIN_VOLT/CURRENT_SENSE_MAX_VOLT` 是否和硬件匹配。

## 阶段 4: 验证 DC offset 校准

Watch:

```cpp
motors[0].DC_calib_.phA
motors[0].DC_calib_.phB
motors[0].DC_calib_.phC
motors[0].current_meas_
```

预期:

- `DC_calib_` 收敛到当前偏置对应的电流值。
- 校准有效后 `current_meas_` 有值。
- 未接电机电流时 `current_meas_` 接近 0。

## 阶段 5: 接低压母线，只验证 VBUS

不接电机或不使能输出，先接安全低压母线，比如 12V。

Watch:

```cpp
vbus_voltage
odrive_board_adc_debug.vbus_raw
odrive_board_adc_debug.vbus_voltage_v
```

预期:

```text
12V raw ~= 587
24V raw ~= 1174
```

如果实际母线已上电但 `vbus_voltage` 仍低:

- 查 PA0 / ADC2_IN1。
- 查 `VBUS_S_DIVIDER_RATIO`。
- 查 `poll_regular_channels()` 是否在 1ms background 中运行。

## 阶段 6: 清错误并确认无立即复发

在母线电压高于欠压阈值后:

```cpp
odrv.clear_errors()
```

Watch:

```cpp
odrv.error_
axes[0].error_
motors[0].error_
```

如果立刻复发:

- 欠压: 看 `vbus_voltage`。
- DRV fault: 看 TIM1 break 和 COMP1 output。
- current sense saturation: 看 phase raw 是否靠近边界。
- bad timing: 看 ADC JEOC 和 TIM1 trigger。

## 阶段 7: 验证 PWM 不误使能

未请求 arm 前:

```cpp
motors[0].is_armed_
TIM1->BDTR
TIM1->CCR1
TIM1->CCR2
TIM1->CCR3
```

预期:

- `is_armed_ == false`。
- TIM1 MOE 不应开启。
- CCR 可为 50% fallback，但没有 MOE 时功率输出不应使能。

## 阶段 8: 低电流校准

确认电流采样、母线电压、fault 都正常后，才尝试校准。

建议先降低参数:

```cpp
motors[0].config_.calibration_current = 1.0f
motors[0].config_.resistance_calib_max_voltage = 2.0f
motors[0].config_.current_lim = 2.0f
```

然后再请求电阻/电感测量。测量前确认电机固定安全，电源限流合理。

## 阶段 9: 保存配置

确认 motor 未 armed 后再调用:

```cpp
odrv.save_configuration()
```

保存会擦写内部 Flash 并 reset。不要在电机运行时保存配置。

## 常用 Watch 组合

### 启动状态

```cpp
odrv.system_stats_.fully_booted
odrv.system_stats_.min_heap_space
odrv.system_stats_.uptime
```

### 错误状态

```cpp
odrv.error_
axes[0].error_
motors[0].error_
encoders[0].error_
controllers[0].error_
sensorless_estimators[0].error_
```

### 快速环

```cpp
odrv.n_evt_sampling_
odrv.n_evt_control_loop_
motors[0].n_evt_current_measurement_
motors[0].n_evt_pwm_update_
```

### ADC

```cpp
odrive_board_adc_debug.phase_raw[0..2]
odrive_board_adc_debug.phase_current_a[0..2]
odrive_board_adc_debug.vbus_raw
odrive_board_adc_debug.vbus_voltage_v
odrive_board_adc_debug.adc_bad_timing_count
```

### PWM

```cpp
motors[0].is_armed_
TIM1->BDTR
TIM1->CCR1
TIM1->CCR2
TIM1->CCR3
```

