# Sampling And Control Timing

本文档描述当前移植版本的采样、PWM 更新和控制环时序。

## 总览

当前快速环路不是在 ADC injected callback 中直接运行，而是采用 ODrive 风格的两级中断:

1. TIM1 update interrupt 是硬件时基。
2. TIM1 update ISR 在合适的计数方向上执行 ODrive sampling callback。
3. TIM1 update ISR 使用 `NVIC->STIR` 软件触发 `TIM8_UP_IRQHandler()`。
4. `TIM8_UP_IRQHandler()` 作为 control loop IRQ，读取 ADC injected 数据、执行控制环、更新下一周期 PWM。

核心文件:

- `Odriver/Port/board.cpp`
- `Odriver/MotorControl/main.cpp`
- `Odriver/MotorControl/motor.cpp`
- `Odriver/MotorControl/foc.cpp`

## 定时器频率推导

当前常量:

```c
TIM_1_8_CLOCK_HZ      = 160000000
TIM_1_8_PERIOD_CLOCKS = 8000
TIM_1_8_RCR           = 1
```

TIM1 CubeMX 配置:

```c
Prescaler = 0
CounterMode = CENTERALIGNED1
Period = 7999
RepetitionCounter = 1
```

当前移植层使用:

```c
kCurrentSampleTicks = TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1)
                    = 8000 * 2
                    = 16000 ticks
                    = 100 us

CONTROL_TIMER_PERIOD_TICKS = 2 * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1)
                           = 32000 ticks
                           = 200 us
```

因此当前 ODrive 软件认为:

- TIM1 update event 间隔: 100us。
- ODrive control/current period: 200us。
- `current_meas_hz`: 5kHz。

注意: 这里依赖 TIM1 center-aligned + RCR + counting direction 的组合行为。后续如果修改 TIM1 ARR/RCR/center mode，必须同步 `board.h` 中所有 timing constants。

## ADC injected 触发

ADC injected trigger:

```c
ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_CC4
ExternalTrigInjecConvEdge = RISING
```

TIM1 CH4:

```c
OCMode = PWM2
Pulse = 7998
MasterOutputTrigger = TIM_TRGO_OC4REF
```

`start_timers()` 中:

```cpp
HAL_ADCEx_InjectedStart(&hadc1);
HAL_ADCEx_InjectedStart(&hadc2);
TIM1->CCR4 = TIM_1_8_PERIOD_CLOCKS - 1;
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
HAL_TIM_Base_Start_IT(&htim1);
```

效果:

- TIM1 CC4 产生 ADC injected trigger。
- ADC1 injected 采两路，ADC2 injected 采一路。
- 控制环读取 JDR，而不是等待 HAL callback 传数据。

## 三相电流采样顺序

`fetch_and_reset_adcs()` 做三件事:

1. 检查 ADC1/ADC2 的 JEOC flag。
2. 从 JDR 读三相 raw。
3. raw 转电流并写调试结构。

当前读取:

```cpp
raw_a = ADC1->JDR1; // ADC1_IN3 / PA2 / OPAMP1
raw_b = ADC2->JDR1; // ADC2_IN3 / PA6 / OPAMP2
raw_c = ADC1->JDR2; // ADC1_IN12 / PB1 / OPAMP3
```

调试变量:

```cpp
odrive_board_adc_debug.phase_raw[0..2]
odrive_board_adc_debug.phase_current_a[0..2]
odrive_board_adc_debug.current_alpha_beta_a[0..1]
odrive_board_adc_debug.current_valid_count
odrive_board_adc_debug.current_invalid_count
odrive_board_adc_debug.adc_bad_timing_count
```

## ADC raw 到相电流

换算函数:

```cpp
Motor::phase_current_from_adcval(uint32_t ADCValue)
```

逻辑:

1. 检查 ADC raw 是否在允许范围内。
2. 以 2048 为中点做有符号偏移。
3. raw 转 OPAMP 输出电压。
4. 除以放大倍数得到 shunt voltage。
5. 乘以 shunt conductance 得到电流。

公式:

```cpp
adcval_bal = ADCValue - 2048
amp_out_volt = 3.3 / 4096 * adcval_bal
shunt_volt = amp_out_volt * phase_current_rev_gain_
current = shunt_volt * shunt_conductance_
```

其中:

- `shunt_conductance_ = 1.0f / SHUNT_RESISTANCE`
- `SHUNT_RESISTANCE = 0.001f`
- `phase_current_rev_gain_` 来自 gate driver/opamp config，目前 G4 stub 会把 actual gain 设为 requested gain。

注意: 当前 `G4GateDriver` 只是软件 stub。实际运放增益、offset、最大摆幅需要按硬件重新验证。

## DC offset 校准

控制环中每次会做两次电流相关处理:

1. 第一次 `current_meas_cb()` 用于主电流测量。
2. 第二次 `dc_calib_cb()` 用于偏置校准。

控制路径:

```cpp
motors[0].current_meas_cb(timestamp, current0);
odrv.control_loop_cb(timestamp);
...
motors[0].dc_calib_cb(timestamp + kCurrentSampleTicks, current0);
motors[0].pwm_update_cb(timestamp + 3 * kCurrentSampleTicks);
```

`dc_calib_cb()` 用一阶滤波更新:

```cpp
DC_calib_.phA += (current.phA - DC_calib_.phA) * calib_filter_k;
```

校准有效条件在 `current_meas_cb()`:

```cpp
dc_calib_running_since_ >= config_.dc_calib_tau * 7.5
abs(DC_calib_.phase) < max_dc_calib_
```

若校准未有效，则 `current_meas_ = std::nullopt`。若电机已 armed 且电流未知，会触发 `ERROR_UNKNOWN_CURRENT_MEASUREMENT`。

## TIM1 update ISR

入口:

```c
TIM1_UP_TIM16_IRQHandler()
  -> odrive_tim1_update_irqhandler()
```

主要逻辑:

1. 检查并清 TIM update flag。
2. 读取 TIM1 counting direction。
3. 检查 direction 是否重复，重复则认为 missed update。
4. 更新时间戳 `timestamp_ += kCurrentSampleTicks`。
5. 如果不是 counting down:
   - 执行 `odrv.sampling_cb()`。
   - 软件触发 ControlLoop IRQ。
6. 如果是 counting down:
   - 先把 TIM1 CCR1/2/3 临时重置为 50% duty。
   - 如果控制环及时完成，稍后会覆盖这些 fallback duty。

关键错误:

- `Motor::ERROR_TIMER_UPDATE_MISSED`

## ODrive sampling callback

入口:

```cpp
ODrive::sampling_cb()
```

当前主要采样:

```cpp
axis.encoder_.sample_now();
```

设计意图:

- 采样动作尽量短。
- 不调用 FreeRTOS。
- 给 encoder 等真实世界信号最低 jitter 的采样点。

## Control loop IRQ

入口:

```cpp
ControlLoop_IRQHandler() // 实际符号为 TIM8_UP_IRQHandler
```

当前顺序:

1. `fetch_and_reset_adcs()` 读取第一组三相电流。
2. 如果 TIM1 MOE 未开，强制 current = 0。
3. `motors[0].current_meas_cb()`:
   - 扣 DC offset。
   - 做母线电压检查。
   - 做电流限幅检查。
   - 把电流送入 control law。
4. `odrv.control_loop_cb()`:
   - UART poll。
   - encoder/controller/motor/current controller 更新。
   - signal axis thread。
5. 等待 ADC2 JEOC，读取第二组电流。
6. `dc_calib_cb()` 更新 offset。
7. `pwm_update_cb()` 计算下一次 PWM timings。
8. 检查 deadline，若时间戳不符合预期，报 `ERROR_CONTROL_DEADLINE_MISSED`。

## PWM 更新

`Motor::pwm_update_cb()` 调用当前 control law:

```cpp
control_law_->get_output(output_timestamp, pwm_timings, &i_bus)
```

如果 armed 且控制输出有效:

```cpp
next_timings[i] = pwm_timings[i] * TIM_1_8_PERIOD_CLOCKS;
apply_pwm_timings(next_timings, false);
```

`apply_pwm_timings()`:

1. 写 TIM1 CCR1/CCR2/CCR3。
2. 如果 motor armed，设置 TIM1 BDTR AOE。
3. TIM1 下一次 update event 时硬件自动打开 MOE 并装载新占空比。

如果 motor disarmed:

- `disarm()` 清 `is_armed_`。
- 禁 gate driver。
- 清 `armed_state_`。
- 清 TIM1 AOE。
- 强制关闭 MOE。
- 清 control law。

## 1ms background

当前 `odrive_background_task_1ms()` 做:

1. `poll_regular_channels()`:
   - ADC1 regular command raw。
   - ADC2 regular vbus raw。
   - 更新 `vbus_voltage`。
2. 检查 TIM1 break fault。
3. 更新 LED 状态。

旧 `app_freertos.c` 里也有 1ms background 逻辑，但当前 ODrive full main 下主要关注 `rtos_main()` 创建的 ODrive 任务体系。

## 关键调试变量

建议 watch:

```cpp
timestamp_
counting_down_
odrv.n_evt_sampling_
odrv.n_evt_control_loop_
odrive_board_adc_debug.timer_update_count
odrive_board_adc_debug.control_loop_count
odrive_board_adc_debug.injected_count
odrive_board_adc_debug.adc_bad_timing_count
odrive_board_adc_debug.timer_update_missed_count
odrive_board_adc_debug.pwm_fallback_count
motors[0].n_evt_current_measurement_
motors[0].n_evt_pwm_update_
motors[0].current_meas_
motors[0].DC_calib_
```

