# ODrive Sampling And Control Timing

本文档记录 ODrive 原版 v3 固件的采样/控制时序，并对比当前 STM32G4 移植工程的实际状态。这里的“当前”指本工程 `Odriver/Port/Configuration/odrive_g4_config.h`、`Odriver/Port/Board/board.cpp`、`Core/Src/tim.c`、`Core/Src/adc.c` 中的配置。

## 1. 总体结论

ODrive 的快速环路不是普通 FreeRTOS 任务，而是由电机 PWM 定时器驱动的硬实时中断链：

1. TIM1/TIM8 产生中心对齐 PWM。
2. PWM 定时器在固定边沿触发 ADC injected conversion。
3. TIM update interrupt 读取当前计数方向，判断这次采样是不是有效低侧采样窗口。
4. 有效采样窗口时，先执行 `odrv.sampling_cb()`，再软件触发 `ControlLoop_IRQHandler()`。
5. `ControlLoop_IRQHandler()` 读取 ADC 电流、更新编码器/控制器/FOC、计算下一次 PWM CCR。

当前 G4 移植的核心现状：

| 项目 | 原版 ODrive v3 | 当前 STM32G4 移植 |
| --- | --- | --- |
| MCU 主频/定时器时钟 | 168 MHz | 160 MHz |
| 电机 PWM 定时器 | TIM1 + TIM8，双轴 | TIM1，单轴 |
| PWM 模式 | 原版硬件对应的互补 PWM 配置 | TIM1 CH1/2/3 使用 PWM1 |
| `TIM_1_8_PERIOD_CLOCKS` | 3500 | 8000 |
| `TIM_1_8_RCR` | 2 | 2 |
| PWM 载波频率 | 24 kHz | 10 kHz |
| 控制/电流采样频率 | 8 kHz | 约 3.333 kHz |
| 控制周期 | 125 us | 300 us |
| 低侧有效采样边沿 | 原版 counting up 为真实电流 | 当前 counting down 为真实电流 |
| 电流采样 ADC | ADC1/2/3 | ADC1/2 |
| 母线/普通 ADC | DMA 后台扫描 | 当前 1ms 软件轮询 |

当前电机已经验证过的状态：

- 电压开环可以平稳转动。
- 开环电角度 + 电流闭环可以转动。
- 相电阻/相电感识别结果稳定。
- Hall 校准结果可用。
- 降低速度环增益后，速度闭环可运行。

这说明硬件链路基本可用；后续主要是频率、采样边沿、PI 参数和正式配置收敛。

## 2. 频率计算公式

ODrive 使用中心对齐 PWM。软件中统一用下面公式计算控制周期：

```c
CONTROL_TIMER_PERIOD_TICKS =
    2 * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1)

current_meas_period =
    CONTROL_TIMER_PERIOD_TICKS / TIM_1_8_CLOCK_HZ

current_meas_hz =
    TIM_1_8_CLOCK_HZ / CONTROL_TIMER_PERIOD_TICKS
```

PWM 载波频率为：

```text
f_pwm = TIM_1_8_CLOCK_HZ / (2 * TIM_1_8_PERIOD_CLOCKS)
```

所以：

```text
f_control = f_pwm / (TIM_1_8_RCR + 1)
```

`RCR = 2` 表示每 3 个 PWM 周期运行一次电流/控制环。

## 3. 原版 ODrive v3 时序

原版关键定义来自 `ODrive-master/Firmware/Board/v3/Inc/main.h` 和 `board.h`：

```c
#define TIM_1_8_CLOCK_HZ        168000000
#define TIM_1_8_PERIOD_CLOCKS   3500
#define TIM_1_8_RCR             2

#define CONTROL_TIMER_PERIOD_TICKS \
    (2 * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1))
```

计算：

```text
PWM carrier = 168 MHz / (2 * 3500)
            = 24 kHz

Control/current loop = 168 MHz / (2 * 3500 * 3)
                     = 8 kHz

Control period = 125 us
```

原版 ODrive v3 是双轴结构：

- M0 使用 TIM1。
- M1 使用 TIM8。
- Control loop 由 TIM8 update IRQ 触发。
- TIM1 和 TIM8 有一个相位错开，用于让两个轴的采样/更新不会完全重叠。

原版 `odrive_tim8_update_irqhandler()` 的核心逻辑是：

```cpp
counting_down = TIM8->CR1 & TIM_CR1_DIR;
timestamp_ += TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1);

if (!counting_down) {
    odrv.sampling_cb();
    NVIC->STIR = ControlLoop_IRQn;
} else {
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = TIM_1_8_PERIOD_CLOCKS / 2;
    TIM8->CCR1 = TIM8->CCR2 = TIM8->CCR3 = TIM_1_8_PERIOD_CLOCKS / 2;
}
```

原版注释说明：

- counting up 时，刚采到 SVM vector 0，对低侧采样来说是真实相电流。
- counting down 时，刚采到 SVM vector 7，电流近似为 0，更适合 DC offset 校准。

所以原版的思想不是“随便找一个 PWM 点采样”，而是严格区分：

- 一半周期用于真实电流。
- 另一半周期用于偏置/零电流更新。

这也是为什么低侧采样必须非常重视 PWM 极性和采样边沿。

## 4. 当前 STM32G4 定时器配置

当前移植配置来自 `Odriver/Port/Configuration/odrive_g4_config.h`：

```c
#define ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS 8000UL
#define ODRIVE_G4_TIM_1_8_RCR           2UL
```

`Odriver/Port/Board/board.h` 中：

```c
#define TIM_1_8_CLOCK_HZ        160000000UL
#define TIM_1_8_PERIOD_CLOCKS   ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS
#define TIM_1_8_RCR             ODRIVE_G4_TIM_1_8_RCR

#define CONTROL_TIMER_PERIOD_TICKS \
    (2UL * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1UL))
```

`Core/Src/tim.c` 中 TIM1：

```c
htim1.Init.Prescaler = 1 - 1;
htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED3;
htim1.Init.Period = ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS - 1U;
htim1.Init.RepetitionCounter = ODRIVE_G4_TIM_1_8_RCR;

sConfigOC.OCMode = TIM_OCMODE_PWM1; // CH1/2/3
sConfigOC.Pulse = 0;

sConfigOC.OCMode = TIM_OCMODE_PWM2; // CH4
sConfigOC.Pulse = ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS - 2U;

sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
```

当前计算：

```text
PWM carrier = 160 MHz / (2 * 8000)
            = 10 kHz

Control/current loop = 160 MHz / (2 * 8000 * 3)
                     = 3333.333 Hz

Control period = 300 us
```

当前 `board.cpp` 还定义了：

```cpp
constexpr uint32_t kCurrentSampleTicks =
    TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1U);
```

当前值为：

```text
kCurrentSampleTicks = 8000 * 3
                    = 24000 timer ticks
                    = 150 us @ 160 MHz
```

在当前中断模型里，TIM1 update IRQ 每进一次，`timestamp_` 推进 `150 us`。真实电流采样和 offset 采样交替出现，所以完整电流控制周期是两次 update 间隔：

```text
2 * kCurrentSampleTicks = 300 us
```

这与 `current_meas_period = 300 us` 一致。

## 5. 为什么 RCR 必须是偶数

当前配置中有编译期检查：

```c
#if ((ODRIVE_G4_TIM_1_8_RCR % 2UL) != 0UL)
#error "ODRIVE_G4_TIM_1_8_RCR must be even..."
#endif
```

原因是当前 TIM1 是中心对齐，update 事件会落在不同计数方向对应的边沿上。我们依靠 `TIM1->CR1 & TIM_CR1_DIR` 来判断当前是：

- counting down：当前板子的真实电流采样窗口。
- counting up：当前板子的 offset/无效采样窗口。

如果 `RCR` 取奇数，比如 1，则 `(RCR + 1)` 为偶数，update 事件会一直落在同一种方向上，真实采样和 offset 采样不再交替。结果就是：

- 可能一直采到错误窗口。
- `counting_down_ == counting_down` 检查可能报 `ERROR_TIMER_UPDATE_MISSED`。
- 电流波形会看起来像采样反了，或者 DC offset 里混入正弦波。

当前建议：

```text
RCR = 0  -> 控制频率 10 kHz，压力最大，之前容易 deadline missed。
RCR = 2  -> 控制频率 3.33 kHz，当前可用且稳定。
RCR = 4  -> 控制频率 2 kHz，更慢，一般不建议除非 CPU 压力很大。
RCR = 1/3/5... -> 不建议，采样边沿会出问题。
```

## 6. 当前 ADC injected 采样

当前 ADC injected 触发来自 TIM1 TRGO：

```c
sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
```

ADC 时钟：

```c
PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
```

因此当前 ADC12 时钟约为：

```text
160 MHz / 4 = 40 MHz
```

采样时间：

```c
sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_6CYCLES_5;
```

12-bit ADC 一次转换大约需要：

```text
6.5 sample cycles + 12.5 conversion cycles = 19 ADC cycles
19 / 40 MHz = 0.475 us
```

当前 injected 通道分配：

```cpp
raw_a = hadc1.Instance->JDR1; // ADC1 injected rank 1, ADC_CHANNEL_3
raw_b = hadc2.Instance->JDR1; // ADC2 injected rank 1, ADC_CHANNEL_3
raw_c = hadc1.Instance->JDR2; // ADC1 injected rank 2, ADC_CHANNEL_12
```

ADC1 有两个 injected rank，因此 ADC1 完成 A/C 大约需要 0.95 us；ADC2 只有一个 injected rank，因此 B 大约 0.475 us。这个时间远小于 150 us 的采样边沿间隔，所以 ADC 本身转换时间不是当前瓶颈。

## 7. 当前低侧采样窗口

当前板子是低侧采样：只有对应下管导通时，采样电阻上的电流才可信。

当前功率级和驱动极性已经验证出：

```c
#define ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN 1
#define ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT 0
```

含义：

- counting down 半周期采到的 `sample0` 更像真实相电流。
- 另一半周期采到的 `sample1` 更接近 offset/零电流窗口。
- 控制环使用 `sample0` 做 `current_meas_cb()`。
- `sample1` 用于 `dc_calib_cb()`。

当前 `odrive_tim1_update_irqhandler()`：

```cpp
const bool counting_down = (TIM1->CR1 & TIM_CR1_DIR) != 0U;

const bool real_current_sample_half_cycle =
#if ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN
    counting_down;
#else
    !counting_down;
#endif

if (real_current_sample_half_cycle) {
    odrv.sampling_cb();
    NVIC->STIR = ControlLoop_IRQn;
} else {
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 =
        TIM_1_8_PERIOD_CLOCKS / 2U;
}
```

这就是你之前“采样反了”的根源：原版 ODrive 的硬件/PWM 极性下，真实电流窗口在 counting up；当前 G4 板子使用 PWM1 且低侧采样窗口相反，所以真实电流窗口必须切到 counting down。

## 8. 当前 ControlLoop 顺序

当前 `ControlLoop_IRQHandler()` 顺序如下：

```cpp
timestamp = timestamp_;

fetch_and_reset_adcs(&current0, 0U);

if (!(TIM1->BDTR & TIM_BDTR_MOE_Msk)) {
    current0 = Iph_ABC_t{0.0f, 0.0f, 0.0f};
}

motors[0].current_meas_cb(timestamp, current0);
odrv.control_loop_cb(timestamp);

while (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS) == 0U) {
}

fetch_and_reset_adcs(&current1, 1U);
motors[0].dc_calib_cb(timestamp + kCurrentSampleTicks, current1);

motors[0].pwm_update_cb(timestamp + 3U * kCurrentSampleTicks);

if (timestamp_ != timestamp + kCurrentSampleTicks) {
    motors[0].disarm_with_error(Motor::ERROR_CONTROL_DEADLINE_MISSED);
}
```

分解来看：

1. 读取第一组 ADC injected 数据。
2. 如果 PWM 还没真正打开，则强制电流为 0，避免刚启动时报未知电流。
3. `current_meas_cb()`：
   - raw ADC 转三相电流。
   - 扣 DC offset。
   - 检查电流是否饱和。
   - 把电流和母线电压送入 FOC control law。
4. `odrv.control_loop_cb()`：
   - 更新 encoder。
   - 更新 sensorless estimator。
   - 更新 controller。
   - 更新 motor。
   - 更新 FOC 的输入端口。
5. 等待下一组 ADC injected 完成。
6. `dc_calib_cb()` 用第二组数据更新 offset。
7. `pwm_update_cb()` 从 control law 取输出，计算下一次 PWM CCR。
8. deadline 检查：如果控制环运行期间没有恰好跨过预期的一个 update 步长，则报 `ERROR_CONTROL_DEADLINE_MISSED`。

## 9. FOC 内部时序补偿

FOC 不只是简单用“当前角度”计算 PWM。它会用 timestamp 做相位外推。

电流 Park 变换时：

```cpp
I_phase = phase + phase_vel *
    ((i_timestamp_ - ctrl_timestamp_) / TIM_1_8_CLOCK_HZ);
```

PWM 输出反 Park 时：

```cpp
pwm_phase = phase + phase_vel *
    ((output_timestamp - ctrl_timestamp_) / TIM_1_8_CLOCK_HZ);
```

这两个 timestamp 很关键：

- `i_timestamp_` 是电流采样发生的时间。
- `ctrl_timestamp_` 是控制环更新输入端口的时间。
- `output_timestamp` 是 PWM 预计真正生效的时间。

如果这些时间戳和实际硬件事件错位，电角度越快，FOC 相位误差越大，表现为：

- 电流有杂音。
- Iq/Id 互相串扰。
- 速度越高越不稳。
- 电机有抖动或啸叫。

当前 G4 频率较低，`300 us` 控制周期带来的相位外推更重要。

## 10. 当前控制频率对 PI 参数的影响

电流环 PI 参数由电机参数和带宽生成：

```cpp
p_gain = current_control_bandwidth * phase_inductance;
i_gain = phase_resistance / phase_inductance * p_gain;
```

积分项每拍更新：

```cpp
integral += Ierr * (i_gain * current_meas_period);
```

当前参数：

```c
phase_resistance = 0.756 ohm
phase_inductance = 0.00038 H
current_control_bandwidth = 600 rad/s
current_meas_period = 300 us
```

估算：

```text
p_gain = 600 * 0.00038 = 0.228 V/A
i_gain = 600 * 0.756 = 453.6 V/(A*s)
i_gain * dt = 453.6 * 0.0003 = 0.13608 V/A per control tick
```

这个电流带宽约为：

```text
600 rad/s / (2*pi) = 95.5 Hz
```

相对于 3.33 kHz 控制频率是比较保守的，适合当前 bring-up。

原版默认常见电流带宽为 1000 rad/s 量级，在原版 8 kHz 控制频率下余量更大。当前如果直接把带宽拉高，可能会遇到：

- 控制环积分更激进。
- 采样延迟比例变大。
- 低侧采样窗口误差被放大。
- debug/J-Scope 下更容易 deadline missed。

所以当前先用 `600 rad/s` 是合理的。

## 11. 当前外环频率与 Hall 编码器

ODrive 的位置环、速度环、力矩指令更新都在 `odrv.control_loop_cb()` 中执行，因此当前也是 `3.33 kHz`。

当前 Hall 配置：

```c
#define ODRIVE_G4_MOTOR_POLE_PAIRS 2
#define ODRIVE_G4_HALL_ENCODER_CPR (6 * ODRIVE_G4_MOTOR_POLE_PAIRS) // 12
```

Hall 一机械圈只有 12 个边沿/状态计数，分辨率非常低。低分辨率 Hall + 3.33 kHz 控制周期会导致速度估计呈阶梯状。表现为：

- 速度环增益稍高就抖。
- 位置环增益稍高会来回震。
- 电流模式能跑很快，但速度/位置模式需要限速和低增益。

当前 bring-up 宏中速度环增益仍偏向保守调试：

```c
#define ODRIVE_G4_HALL_BRINGUP_POS_GAIN 1.0f
#define ODRIVE_G4_HALL_BRINGUP_VEL_GAIN 0.02f
#define ODRIVE_G4_HALL_BRINGUP_VEL_INTEGRATOR_GAIN 0.05f
```

你实际测试中降低速度环增益后速度控制正常，这符合 Hall 低分辨率的特征。后续如果要做位置环，建议继续从很小的速度环增益开始调。

## 12. 当前 1ms 后台任务

当前快速电流环不依赖 FreeRTOS 1ms 任务。1ms 后台主要做低速维护：

```cpp
poll_regular_channels();
hardware_fault_active();
set_status_led();
```

`poll_regular_channels()` 当前会软件触发 regular ADC：

- ADC1 regular：command raw。
- ADC2 regular：vbus raw，并更新 `vbus_voltage`。

这和三相电流 injected ADC 是两套路径：

- 三相电流：TIM1 TRGO 同步 injected 采样。
- vbus/command：1ms 轮询，不与 PWM 严格同步。

后续正式化时，母线电压可以继续 1ms 采样；但如果要做更精确的母线电压前馈或过压保护，建议恢复更接近原版的同步/后台 DMA 方案。

## 13. 当前与原版差异的实际影响

### 13.1 控制频率更低

原版 8 kHz，当前 3.33 kHz。影响：

- 电流环相位裕度更小。
- 电角速度高时相位外推误差更明显。
- 外环调参必须更保守。
- 同样电机参数下，不建议直接照搬原版高带宽配置。

### 13.2 PWM 载波更低

原版 24 kHz，当前 10 kHz。影响：

- 可闻噪声更明显。
- 电流纹波更大。
- 低电感电机更容易听到杂音。
- 但 MCU 压力更小，适合 bring-up。

### 13.3 低侧采样边沿相反

原版硬件对应 counting up 真实电流；当前 G4 板子是 counting down 真实电流。这个差异来自：

- 当前 CH1/2/3 使用 PWM1。
- 当前功率级极性和原版不同。
- 低侧采样只能在下管导通窗口有效。

这就是为什么只改 ODrive 逻辑不够，必须把 `ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN` 和 ADC/TIM 配置一起对齐。

### 13.4 ADC 数量不同

原版 ODrive v3 使用 ADC1/ADC2/ADC3，双轴分别取相电流；当前 G4 使用 ADC1/ADC2，单轴三相电流中有两相在 ADC1 injected sequence 上。

当前 ADC 时间足够，但要注意：

- ADC1 的两个 rank 不是完全同时采样。
- A/C 之间有约 0.475 us 的采样时间差。
- 对当前 10 kHz PWM 和 3.33 kHz 控制来说通常可接受。

如果将来提升 PWM/控制频率，这个相间采样延迟需要重新评估。

### 13.5 当前 debug 宏会影响正式行为

当前 `ODRIVE_G4_BRINGUP_MODE = 1`，带来：

- 降低/放宽母线限制。
- 使用预校准参数。
- 打开 J-Scope 调试变量。
- 允许某些 open-loop bring-up 行为。

正式使用前应该逐项关闭或迁移到真实配置保存。

## 14. 推荐调试观察变量

用于确认时序是否正常：

```cpp
timestamp_
counting_down_
odrv.n_evt_sampling_
odrv.n_evt_control_loop_

odrive_board_adc_debug.timer_update_count
odrive_board_adc_debug.control_loop_count
odrive_board_adc_debug.injected_count
odrive_board_adc_debug.timer_update_missed_count
odrive_board_adc_debug.adc_bad_timing_count
odrive_board_adc_debug.pwm_fallback_count
odrive_board_adc_debug.pwm_applied_count
odrive_board_adc_debug.pwm_error_count
```

用于确认采样是否正确：

```cpp
odrv_dbg_sample0_ia
odrv_dbg_sample0_ib
odrv_dbg_sample0_ic
odrv_dbg_sample0_isum

odrv_dbg_sample1_ia
odrv_dbg_sample1_ib
odrv_dbg_sample1_ic
odrv_dbg_sample1_isum

odrv_dbg_current_ia
odrv_dbg_current_ib
odrv_dbg_current_ic
odrv_dbg_current_isum
```

当前期望：

- `sample0` 是真实三相电流。
- `sample1` 更接近 offset/零电流。
- `current_isum` 应接近 0，允许有噪声和 offset 残差。
- offset 不应跟着电机相位呈明显正弦变化。

用于确认 FOC 是否正常：

```cpp
motors[0].current_control_.Id_measured_
motors[0].current_control_.Iq_measured_
motors[0].current_control_.final_v_alpha_
motors[0].current_control_.final_v_beta_
motors[0].current_meas_
motors[0].DC_calib_
```

速度/位置环调试：

```cpp
encoders[0].pos_estimate_
encoders[0].vel_estimate_
encoders[0].phase_
encoders[0].phase_vel_

axes[0].controller_.input_pos_
axes[0].controller_.input_vel_
axes[0].controller_.vel_setpoint_
axes[0].controller_.torque_output_
```

## 15. 当前建议

当前阶段建议保持：

```c
ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS = 8000
ODRIVE_G4_TIM_1_8_RCR = 2
ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN = 1
ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT = 0
ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S = 600
```

原因：

- 当前采样时序已经验证正常。
- 电压开环、电流闭环、参数识别、Hall 校准、速度控制都已经走通。
- `RCR = 0` 虽然能到 10 kHz 控制，但之前出现过 `ERROR_CONTROL_DEADLINE_MISSED`，说明 debug/当前代码路径余量不足。
- `RCR = 1` 不适合当前采样边沿交替逻辑。

后续如果要提高性能，建议按这个顺序推进：

1. 先关闭不必要的 J-Scope/debug 变量，减少 ISR 压力。
2. 测量 `odrv.task_times_` 中各阶段耗时。
3. 尝试 `RCR = 0`，确认不再 deadline missed。
4. 如果 10 kHz 控制稳定，再考虑提高 PWM 载波或调整 ARR。
5. 提高电流环带宽前，先确认 `Id/Iq` 波形和相电流波形干净。

## 16. 一句话模型

当前这套 G4 移植可以理解成：

```text
TIM1 10kHz PWM
    -> 每 3 个 PWM 周期运行一次 ODrive 快速环
    -> counting down 采真实低侧电流
    -> counting up 采 offset/备用样本
    -> 电流环/速度环/位置环实际都是 3.33kHz
```

这和原版 ODrive 的架构一致，但频率、PWM 极性、采样边沿和 ADC 资源不同。后续调参和正式化时，不能直接照搬原版频率假设，需要以当前 `current_meas_period = 300 us` 为准。
