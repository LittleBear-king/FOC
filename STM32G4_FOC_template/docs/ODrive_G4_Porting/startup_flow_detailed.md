# ODrive G4 启动流程详细说明

> 路径说明：本文保留部分历史调试叙述。当前产品入口已迁移到 `Odriver/Port/Application/product_main.cpp`，最终目录和依赖关系以 `Portable_MotorControl_and_Porting_Architecture_CN.md` 为准。

本文记录当前 STM32G4 工程移植 ODrive 后，从复位、硬件初始化、FreeRTOS 启动，到 ADC/PWM 时序、控制环、状态机和开环 SVPWM 输出的完整运行链路。

目标是回答一个核心问题：代码到底是怎么一步一步跑起来的。

## 1. 当前真正入口

当前工程里有两个可能让人混淆的入口：

- `Core/Src/main.c`
- `Odriver/Port/Application/product_main.cpp`

现在真正使用的是 ODrive 主流程：

```cpp
Odriver/Port/Application/product_main.cpp
```

文件顶部当前配置为：

```cpp
#ifndef ODRIVE_USE_FULL_MAIN
#define ODRIVE_USE_FULL_MAIN 1
#endif
```

所以编译走的是 `#else` 分支里的 ODrive full main：

```cpp
extern "C" int main(void)
```

`Core/Src/main.c` 仍在工程中，但当前主启动路径不是旧的 STM32CubeMX `main.c` FOC runtime，而是 `Odriver/Port/Application/product_main.cpp`。

## 2. 复位后的总体顺序

当前运行可以粗略看成这几条线同时存在：

1. C/C++ 运行环境建立，全局对象构造。
2. `main()` 做系统、配置、板级硬件、RTOS 对象初始化。
3. `rtos_main()` 作为启动任务继续初始化通信、电机、编码器、ADC/PWM。
4. TIM1 update 中断成为 ODrive 风格的主时基。
5. TIM1 update 中断触发采样和控制环软件中断。
6. Axis 状态机线程等待用户请求，比如 `LOCKIN_SPIN`、闭环、校准。
7. 控制环每次运行时刷新 open loop/controller/motor/current_control。
8. PWM 更新回调把 FOC/SVPWM 算出来的占空比写入 TIM1 CCR。

简化流程图：

```text
Reset
  |
  v
C/C++ runtime, global objects
  |
  v
main.cpp::main()
  |
  +--> system_init()
  +--> ConfigManager load/apply
  +--> board_init()
  +--> GPIO mode apply
  +--> create RTOS semaphores/queues
  +--> create defaultTask = rtos_main()
  +--> osKernelStart()
          |
          v
      rtos_main()
          |
          +--> USB/ADC/communication
          +--> motor.setup(), encoder.setup()
          +--> start_adc_pwm()
          +--> start_analog_thread()
          +--> wait current measurement ready
          +--> axes[i].start_thread()
          +--> fully_booted = true
          +--> delete defaultTask

TIM1 update IRQ:
  TIM1_UP_TIM16_IRQHandler()
      -> odrive_tim1_update_irqhandler()
          -> odrv.sampling_cb()
          -> trigger ControlLoop IRQ

ControlLoop IRQ:
  ControlLoop_IRQHandler()
      -> fetch ADC currents
      -> motor.current_meas_cb()
      -> odrv.control_loop_cb()
      -> dc calibration sample
      -> motor.dc_calib_cb()
      -> motor.pwm_update_cb()
      -> write TIM1 CCR1/CCR2/CCR3
```

## 3. 全局对象先于 main 存在

ODrive 的架构不是在 `main()` 里临时创建电机和轴，而是大量核心对象是全局对象。

关键位置：

```cpp
Odriver/Port/Board/board.cpp
```

当前单轴对象包括：

```cpp
Motor motors[AXIS_COUNT];
Encoder encoders[AXIS_COUNT];
SensorlessEstimator sensorless_estimators[AXIS_COUNT];
Controller controllers[AXIS_COUNT];
TrapezoidalTrajectory trap[AXIS_COUNT];
std::array<Axis, AXIS_COUNT> axes;
```

还有全局 ODrive 对象：

```cpp
Odriver/Port/Application/product_main.cpp
ODrive odrv{};
ConfigManager config_manager;
```

因此进入 `main()` 前，`odrv`、`motors[0]`、`axes[0]` 等对象已经存在。`main()` 的工作主要是给这些对象加载配置、初始化硬件、创建任务，然后让它们开始跑。

## 4. main() 第一阶段：系统初始化

入口：

```cpp
Odriver/Port/Application/product_main.cpp
extern "C" int main(void)
```

主要顺序：

1. 读取 MCU UID，生成 USB serial number。
2. 调用 `system_init()`。
3. 从 NVM 读取配置。
4. 应用配置到 `odrv`、`axis`、`motor`、`encoder` 等对象。
5. 调用 `board_init()` 初始化板级硬件。
6. 根据 `odrv.config_.gpio_modes[]` 重新配置 GPIO 模式。
7. 创建 USB/UART/CAN 用的 semaphore 和 queue。
8. 创建 `defaultTask`，入口是 `rtos_main()`。
9. 调用 `osKernelStart()` 启动 FreeRTOS 调度。

`system_init()` 在：

```cpp
Odriver/Port/Board/board.cpp
```

当前内容是：

```cpp
HAL_Init();
SystemClock_Config();
enable_cycle_counter();
```

这里完成 HAL tick、系统时钟、DWT cycle counter 初始化。后面的 `MEASURE_TIME()`、`TaskTimer` 等计时都依赖 DWT 计数器。

## 5. main() 第二阶段：NVM 配置加载

配置读取发生在 `board_init()` 之前：

```cpp
config_manager.start_load()
config_read_all()
config_manager.finish_load(&config_size)
config_apply_all()
```

这样做的原因是：板级初始化可能依赖配置，比如 UART 是否启用、GPIO 模式、编码器模式、电机参数等。

如果 NVM 读取失败，会走：

```cpp
config_clear_all();
config_apply_all();
```

也就是恢复默认配置并应用。

当前 G4 移植里 NVM 后端已经改成 STM32G4 内部 Flash，最后 16KB Flash 作为配置存储区。这个点和启动流程有关，因为配置加载失败时，很多默认参数会回到 ODrive 原始默认值，调试时看到某些配置“又变回去”，要优先怀疑 NVM 是否生效。

## 6. board_init()：板级硬件初始化

入口：

```cpp
Odriver/Port/Board/board.cpp
bool board_init(void)
```

当前初始化顺序：

```cpp
MX_GPIO_Init();
MX_DMA_Init();
MX_ADC1_Init();
MX_ADC2_Init();
MX_OPAMP1_Init();
MX_OPAMP2_Init();
MX_OPAMP3_Init();
MX_TIM1_Init();
MX_COMP1_Init();
MX_DAC1_Init();
MX_DAC3_Init();
MX_USART3_UART_Init();
MX_SPI3_Init();
MX_TIM4_Init();
MX_FDCAN1_Init(); // 如果启用 FDCAN
```

然后配置控制环中断：

```cpp
#define ControlLoop_IRQHandler TIM8_UP_IRQHandler
#define ControlLoop_IRQn TIM8_UP_IRQn

HAL_NVIC_SetPriority(ControlLoop_IRQn, 6U, 0U);
HAL_NVIC_EnableIRQ(ControlLoop_IRQn);
```

这里复用了 `TIM8_UP_IRQHandler` 作为软件触发控制环中断。也就是说 TIM8 不一定真的作为硬件时基使用，它更像 ODrive 里的 `ControlLoop_IRQn` 占位中断。

接着进行模拟前端和保护初始化：

1. OPAMP 自校准并启动。
2. ADC1/ADC2 校准。
3. DAC3_CH1 设置比较器阈值。
4. DAC1_CH1 启动。
5. COMP1 启动。
6. TIM4 Hall sensor interrupt 启动。
7. 检查并清除 TIM1 break 硬件故障。
8. 软件轮询一次普通 ADC 通道，得到初始命令输入和母线电压。

这一步如果失败，`main()` 会卡在：

```cpp
if (!board_init()) {
    for (;;);
}
```

所以如果程序很早不进 RTOS，要先看 `board_init()` 哪一步返回 false。

## 7. GPIO 模式应用

`board_init()` 后，`main()` 会遍历：

```cpp
for (size_t i = 0; i < GPIO_COUNT; ++i)
```

并根据：

```cpp
odrv.config_.gpio_modes[i]
```

给 GPIO 重新设置输入、输出、模拟、UART、CAN、PWM、ENC0 等模式。

注意：这一段会覆盖 CubeMX 初始化后的部分 GPIO 配置。所以调试外设时，不能只看 `MX_GPIO_Init()`，还要看 `odrv.config_.gpio_modes[]` 最终把这个 pin 改成了什么。

当前 `board.h` 里默认 GPIO 模式由：

```cpp
DEFAULT_GPIO_MODES
```

定义。

## 8. FreeRTOS 启动前创建的对象

`main()` 在启动调度器前创建：

```cpp
sem_usb_irq
uart_event_queue
usb_event_queue
sem_can
defaultTaskHandle
```

其中最关键的是：

```cpp
osThreadDef(defaultTask, rtos_main, osPriorityNormal, 0,
            stack_size_default_task / sizeof(StackType_t));
defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);
```

然后：

```cpp
osKernelStart();
```

从这一刻开始，CPU 不再顺序执行 `main()` 后面的代码，而是由 FreeRTOS 在任务和中断之间切换。

调试器停在 idle task 不一定是卡死。很多时候只是当前没有更高优先级任务在跑，或者系统主要工作已经转移到中断和 Axis 线程。

## 9. rtos_main()：启动任务

入口：

```cpp
Odriver/Port/Application/product_main.cpp
static void rtos_main(void const*)
```

这个任务负责 ODrive 运行期真正启动。

当前顺序：

1. `MX_USB_DEVICE_Init()`
2. `start_general_purpose_adc()`
3. `init_communication()`
4. `pwm0_input.init()`
5. 如果编码器是绝对值 SPI 模式，则初始化 CS pin。
6. 对每个 axis 调用 `axis.motor_.setup()`。
7. 对每个 axis 调用 `axis.encoder_.setup()`。
8. 连接 ACIM estimator 输入端口。
9. 调用 `start_adc_pwm()`。
10. 启动 analog thread。
11. 最多等待 2 秒，让电流采样变成 ready。
12. 清除 sensorless estimator 的未知电流错误。
13. 启动每个 Axis 状态机线程。
14. 设置 `odrv.system_stats_.fully_booted = true`。
15. 删除自己：`vTaskDelete(defaultTaskHandle)`。

`fully_booted` 就是在这里被置 true 的。它不是启动一开始就 true，而是 ADC/PWM、通信、motor/encoder setup、Axis 线程都创建完成以后才 true。

## 10. start_adc_pwm() 和 start_timers()

`rtos_main()` 里调用：

```cpp
start_adc_pwm();
```

ODrive 原版名字叫 `start_adc_pwm()`，当前 G4 板级真正硬件启动逻辑落在：

```cpp
Odriver/Port/Board/board.cpp
void start_timers(void)
```

核心动作：

1. 启动 ADC1/ADC2 injected conversion。
2. 设置 TIM1 CCR4。
3. 清 ADC injected/regular/overrun 标志。
4. 清 TIM1 update interrupt 标志。
5. 开 TIM1 update interrupt。
6. 启动 TIM1 CH4 PWM。
7. 启动 TIM1 base interrupt。

当前关键代码：

```cpp
HAL_ADCEx_InjectedStart(&hadc1);
HAL_ADCEx_InjectedStart(&hadc2);

TIM1->CCR4 = TIM_1_8_PERIOD_CLOCKS - 1U;

__HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);

HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
HAL_TIM_Base_Start_IT(&htim1);
```

当前 ADC injected 触发已经按 ODrive 思路改到 TIM1 update/TRGO 路径。也就是说，TIM1 不只是 PWM 定时器，还是 ADC 采样和控制环的主时基。

## 11. TIM1 是当前主时基

当前定时常量在：

```cpp
Odriver/Port/Board/board.h
```

关键值：

```cpp
#define TIM_1_8_CLOCK_HZ        160000000UL
#define TIM_1_8_PERIOD_CLOCKS   8000UL
#define TIM_1_8_RCR             2UL
```

TIM1 使用中心对齐模式：

```cpp
TIM_COUNTERMODE_CENTERALIGNED3
```

在中心对齐 PWM 下，计数器先向上数到 ARR，再向下数到 0。一次完整 PWM 周期包含上数和下数两个半周期。

当前控制/电流采样周期按代码里的定义：

```cpp
CONTROL_TIMER_PERIOD_TICKS =
    2 * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1)
```

代入当前值：

```text
2 * 8000 * (2 + 1) = 48000 ticks
```

160MHz 时钟下：

```text
160000000 / 48000 = 3333.33 Hz
```

所以当前控制环频率约 3.33kHz。这个频率目前是调试阶段的现状，后面是否改到更接近 ODrive 原版 8kHz，需要结合 ADC 采样、PWM 频率、CPU 占用和功率级硬件一起决定。

## 12. TIM1 update 中断如何进入 ODrive 时序

中断入口在：

```cpp
Core/Src/stm32g4xx_it.c
void TIM1_UP_TIM16_IRQHandler(void)
```

当前代码第一时间调用：

```cpp
odrive_tim1_update_irqhandler();
return;
```

这意味着 TIM1 update 中断不再走默认 HAL `HAL_TIM_IRQHandler()` 主路径，而是直接进入 ODrive 板级 ISR。

ODrive 板级 ISR 在：

```cpp
Odriver/Port/Board/board.cpp
void odrive_tim1_update_irqhandler(void)
```

它做几件关键事：

1. 检查 TIM1 update flag 和 interrupt source。
2. 清 TIM1 update interrupt。
3. 更新 `odrive_board_adc_debug.timer_update_count`。
4. 读取 TIM1 当前方向：`counting_down = TIM1->CR1 & TIM_CR1_DIR`。
5. 检测是否漏了 update。
6. 更新时间戳 `timestamp_`。
7. 如果不是 counting down，则执行采样并触发控制环。
8. 如果是 counting down，则先把 CCR1/2/3 临时置回 50%。

关键逻辑：

```cpp
if (!counting_down) {
    TaskTimer::enabled = odrv.task_timers_armed_;
    odrv.sampling_cb();
    NVIC->STIR = ControlLoop_IRQn;
} else {
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 =
        TIM_1_8_PERIOD_CLOCKS / 2U;
}
```

这个结构基本对应 ODrive 原版思路：

- 一个 TIM update 半周期用于真实采样和启动控制环。
- 另一个 TIM update 半周期先写 50% fallback，防止控制环超时没写新 PWM 时继续输出旧值。

## 13. sampling_cb()：高优先级采样阶段

入口：

```cpp
Odriver/Port/Application/product_main.cpp
void ODrive::sampling_cb()
```

当前做的事比较少：

```cpp
for (auto& axis: axes) {
    axis.encoder_.sample_now();
}
```

它运行在 TIM1 update ISR 内，优先级高，应该保持非常短。ODrive 的原则是：

- 抖动敏感、需要准时采样的东西放这里。
- 复杂计算不要放这里。
- 不能随便调用 FreeRTOS API。

当前主要是同步采样编码器/Hall 状态。

## 14. ControlLoop IRQ：控制环软件中断

TIM1 update ISR 里通过：

```cpp
NVIC->STIR = ControlLoop_IRQn;
```

触发：

```cpp
ControlLoop_IRQHandler()
```

当前映射为：

```cpp
#define ControlLoop_IRQHandler TIM8_UP_IRQHandler
#define ControlLoop_IRQn TIM8_UP_IRQn
```

也就是代码上看是 `TIM8_UP_IRQHandler`，但它实际承担的是 ODrive 的控制环中断角色。

入口在：

```cpp
Odriver/Port/Board/board.cpp
void ControlLoop_IRQHandler(void)
```

当前顺序：

1. 记录 `timestamp = timestamp_`。
2. `fetch_and_reset_adcs(&current0)` 读取 ADC injected 电流。
3. 如果 TIM1 MOE 没开，强制 current0 为 0。
4. `motors[0].current_meas_cb(timestamp, current0)`。
5. `odrv.control_loop_cb(timestamp)`。
6. 等待 ADC2 injected sequence 完成，也就是 `ADC_FLAG_JEOS`。
7. 再读一次 ADC injected。
8. `motors[0].dc_calib_cb(...)`。
9. `motors[0].pwm_update_cb(...)`。
10. 检查控制环是否超时。
11. 关闭 TaskTimer。

核心链路是：

```text
ADC current sample
  -> current_meas_cb()
  -> control_loop_cb()
  -> dc_calib_cb()
  -> pwm_update_cb()
  -> TIM1 CCR update
```

## 15. fetch_and_reset_adcs()：三相电流读取

入口：

```cpp
Odriver/Port/Board/board.cpp
static bool fetch_and_reset_adcs(std::optional<Iph_ABC_t>* current0)
```

当前判断 injected sequence 是否完成：

```cpp
ADC_FLAG_JEOS
```

而不是只看 `JEOC`。原因是当前需要确认整个 injected sequence 完成，而不只是某一个 injected channel 完成。

读取映射：

```cpp
raw_a = hadc1.Instance->JDR1;
raw_b = hadc2.Instance->JDR1;
raw_c = hadc1.Instance->JDR2;
```

然后写入调试变量：

```cpp
odrive_board_adc_debug.phase_raw[0..2]
odrive_board_adc_debug.phase_current_a[0..2]
odrive_board_adc_debug.current_alpha_beta_a[0..1]
```

如果 gate driver ready，并且 ADC 值能转换成合法电流，就返回：

```cpp
Iph_ABC_t{phA, phB, phC}
```

如果没有 ready 或 ADC 值越界，`current0` 可能为空。

这会影响后面：

- `current_meas_cb()`
- FOC 电流控制
- 是否报 `ERROR_UNKNOWN_CURRENT_MEASUREMENT`

## 16. current_meas_cb()：电流测量进入 Motor

入口：

```cpp
Odriver/MotorControl/motor.cpp
void Motor::current_meas_cb(uint32_t timestamp, std::optional<Iph_ABC_t> current)
```

它做几件事：

1. 更新电流采样事件计数。
2. 判断 DC calibration 是否已经稳定。
3. 如果刚 arm 的前几个周期，强制电流为 0。
4. 如果有有效电流且 DC calibration 有效，则减去 DC offset。
5. 调用 `odrv.do_fast_checks()` 做母线电压快速检查。
6. 如果有电流，检查电流限幅。
7. 如果 motor 已 armed 但没有有效电流，报错并 disarm。
8. 如果存在 control law，则调用：

```cpp
control_law_->on_measurement(vbus_voltage, currents, timestamp)
```

这里的 `control_law_` 在开环/闭环时通常指向：

```cpp
motor_.current_control_
```

也就是 FOC 控制器。

## 17. control_loop_cb()：ODrive 主控制计算

入口：

```cpp
Odriver/Port/Application/product_main.cpp
void ODrive::control_loop_cb(uint32_t timestamp)
```

这是 ODrive 周期控制的核心。

当前顺序：

1. 更新时间戳和控制环事件计数。
2. reset 所有 OutputPort，避免使用旧数据。
3. `uart_poll()`。
4. `oscilloscope_.update()`。
5. endstop update。
6. axis/motor/controller/encoder/sensorless 错误检查。
7. thermistor update。
8. encoder update。
9. sensorless estimator update。
10. controller update。
11. open loop controller update。
12. motor update。
13. current controller update。
14. 给 Axis 线程发信号。
15. 更新 error GPIO。

核心顺序可以看成：

```text
encoder/update estimates
  -> controller.update()
  -> open_loop_controller.update()
  -> motor.update()
  -> current_control.update()
  -> signal axis thread
```

调试开环时尤其要看：

```cpp
axes[0].open_loop_controller_.phase_
axes[0].open_loop_controller_.phase_vel_
axes[0].open_loop_controller_.Vdq_setpoint_
axes[0].open_loop_controller_.Idq_setpoint_
motors[0].current_control_.enable_current_control_
```

## 18. dc_calib_cb()：电流零偏校准

入口：

```cpp
Odriver/MotorControl/motor.cpp
void Motor::dc_calib_cb(uint32_t timestamp, std::optional<Iph_ABC_t> current)
```

它使用低通滤波更新三相电流零偏：

```cpp
DC_calib_.phA
DC_calib_.phB
DC_calib_.phC
```

如果本次没有有效电流，则清零 DC calibration 状态。

`current_meas_cb()` 只有在 DC calibration 稳定后才会把采样电流作为有效测量。否则电机 armed 时容易报未知电流。

## 19. pwm_update_cb()：把控制律输出写进 TIM1

入口：

```cpp
Odriver/MotorControl/motor.cpp
void Motor::pwm_update_cb(uint32_t output_timestamp)
```

它是 PWM 输出的最后一步。

当前顺序：

1. 调用 control law：

```cpp
control_law_->get_output(output_timestamp, pwm_timings, &i_bus)
```

2. 如果 motor armed 且 control law 返回 `ERROR_NONE`，把 `pwm_timings[0..2]` 转换成 TIM1 CCR：

```cpp
next_timings[0] = pwm_timings[0] * TIM_1_8_PERIOD_CLOCKS;
next_timings[1] = pwm_timings[1] * TIM_1_8_PERIOD_CLOCKS;
next_timings[2] = pwm_timings[2] * TIM_1_8_PERIOD_CLOCKS;
```

3. 调用：

```cpp
apply_pwm_timings(next_timings, false);
```

4. 更新调试变量：

```cpp
odrive_board_adc_debug.pwm_timings[0..2]
odrive_board_adc_debug.pwm_ccr[0..2]
odrive_board_adc_debug.pwm_applied_count
odrive_board_adc_debug.pwm_error_count
```

如果你看到 `phase_` 在变，但 TIM1 CCR 不变，一般要检查：

- `motors[0].is_armed_`
- `motors[0].control_law_`
- `odrive_board_adc_debug.pwm_control_law_status`
- `odrive_board_adc_debug.pwm_timings[0..2]`
- `odrive_board_adc_debug.pwm_applied_count`
- `odrive_board_adc_debug.pwm_error_count`
- TIM1 是否被 fallback 半周期写回 50%
- TIM1 BDTR.MOE 是否打开

## 20. FOC/SVPWM 怎么生成马鞍波

FOC 入口：

```cpp
Odriver/MotorControl/foc.cpp
```

`FieldOrientedController::update()` 从各个 OutputPort 读取：

- `Idq_setpoint_`
- `Vdq_setpoint_`
- `phase_`
- `phase_vel_`

`get_alpha_beta_output()` 根据当前模式分两种：

### 电流控制模式

如果：

```cpp
enable_current_control_ = true
```

则使用电流 PI，根据 `Idq_setpoint_` 和测量电流计算 `mod_d/mod_q`。

### 电压控制模式

如果：

```cpp
enable_current_control_ = false
```

则直接用 `Vdq_setpoint_` 得到 `mod_d/mod_q`。

GIMBAL 模式下开环通常走电压模式，这对“不接母线，只先看 PWM 波形”更友好。

之后执行 inverse Park：

```cpp
mod_alpha = cos(phase) * mod_d - sin(phase) * mod_q;
mod_beta  = cos(phase) * mod_q + sin(phase) * mod_d;
```

再进入：

```cpp
SVM(mod_alpha, mod_beta)
```

输出：

```cpp
tA, tB, tC
```

这三个 0 到 1 之间的占空比经过中心对齐 PWM 显示出来，就是你在 J-Scope 里看到的三相马鞍波形。

## 21. Axis 状态机如何启动动作

Axis 状态机线程启动位置：

```cpp
rtos_main()
axes[i].start_thread();
```

入口：

```cpp
Odriver/MotorControl/axis.cpp
void Axis::run_state_machine_loop()
```

它是一个无限循环。

平时没有请求时，处于：

```cpp
AXIS_STATE_IDLE
```

在 idle 中会反复：

```cpp
motor_.setup();
osDelay(1);
```

当你写：

```cpp
axes[0].requested_state_ = Axis::AXIS_STATE_LOCKIN_SPIN;
```

状态机下一轮会把请求塞进 `task_chain_`：

```text
LOCKIN_SPIN -> IDLE -> UNDEFINED
```

然后马上把：

```cpp
requested_state_ = AXIS_STATE_UNDEFINED;
```

所以调试时 `requested_state_` 变回 undefined 是正常的。真正要看的是：

```cpp
axes[0].current_state_
```

## 22. LOCKIN_SPIN 开环流程

入口：

```cpp
Odriver/MotorControl/axis.cpp
bool Axis::run_lockin_spin(...)
```

开环运行前，它会连接数据通道：

```cpp
open_loop_controller_.Idq_setpoint_
open_loop_controller_.Vdq_setpoint_
open_loop_controller_.phase_
open_loop_controller_.phase_vel_
```

到：

```cpp
motor_.current_control_
```

关键逻辑：

```cpp
motor_.current_control_.enable_current_control_src_ =
    motor_.config_.motor_type != Motor::MOTOR_TYPE_GIMBAL;
```

也就是说：

- 普通电机类型：开环 lockin 使用电流模式。
- GIMBAL 类型：开环 lockin 使用电压模式。

然后：

```cpp
wait_for_control_iteration();
motor_.arm(&motor_.current_control_);
```

进入循环后，open loop controller 每个控制周期更新：

```cpp
phase_
phase_vel_
Idq_setpoint_
Vdq_setpoint_
total_distance_
```

当达到结束条件，比如速度、距离、index，或者外部请求改变，开环退出，并根据 `remain_armed` 决定是否 disarm。

当前你观察到“相位在跑、J-Scope 基本是马鞍波”，说明这条链路大体已经通了：

```text
LOCKIN_SPIN
  -> OpenLoopController::update()
  -> FieldOrientedController::update()
  -> FieldOrientedController::get_output()
  -> SVM()
  -> Motor::pwm_update_cb()
  -> TIM1 CCR
```

## 23. 当前临时调试设置

当前为了不接母线先看波形，工程里有临时设置。

### 23.1 最小母线电压

位置：

```cpp
Odriver/Port/Board/board.h
```

当前：

```cpp
#define DEFAULT_MIN_DC_VOLTAGE 0.0f
```

这是为了避免未接母线时一直报 undervoltage。真实上电测试前要恢复成合理安全值。

### 23.2 母线电压强制值

位置：

```cpp
Odriver/Port/Board/motor_control_peripherals_stm32g4.cpp
```

当前：

```cpp
extern "C" void vbus_sense_adc_cb(uint32_t adc_value)
{
    vbus_voltage = 12.0f;
}
```

这会让 ODrive 以为母线是 12V。这个只适合无母线调试控制链路和波形，不能用于真实功率上电。

真实测试前应恢复为 ADC 计算：

```cpp
vbus_voltage = adc_value * adc_ref_voltage *
               VBUS_S_DIVIDER_RATIO / adc_full_scale;
```

## 24. 常见“看起来卡住”的位置

### 24.1 停在 FreeRTOS idle

这不一定是卡死。启动任务 `rtos_main()` 最后会删除自己，系统主要活动变成：

- TIM1 update ISR
- ControlLoop IRQ
- Axis 状态机线程
- 通信线程
- analog thread
- idle hook

如果没有状态请求，Axis 线程会在 idle loop 里每 1ms 睡眠。

### 24.2 requested_state_ 一写就变 undefined

正常。状态机接收请求后会把请求转成 `task_chain_`，然后清掉 `requested_state_`。

要看：

```cpp
axes[0].current_state_
axes[0].task_chain_
```

### 24.3 phase 在跑但 PWM 不动

优先检查：

```cpp
motors[0].is_armed_
motors[0].error_
axes[0].error_
odrv.error_
odrive_board_adc_debug.pwm_control_law_status
odrive_board_adc_debug.pwm_timings[0]
odrive_board_adc_debug.pwm_timings[1]
odrive_board_adc_debug.pwm_timings[2]
odrive_board_adc_debug.pwm_applied_count
odrive_board_adc_debug.pwm_error_count
TIM1->CCR1
TIM1->CCR2
TIM1->CCR3
TIM1->BDTR
```

如果 `pwm_timings` 是 NaN，说明 `get_output()` 没有成功生成 SVPWM timing。

如果 `pwm_timings` 有数，但 `TIM1->CCR1/2/3` 经常回到中点，说明 fallback 半周期正在写 50%，或者 motor 没有 armed/输出被 disarm。

### 24.4 ADC 等待 JEOS 卡住

位置：

```cpp
ControlLoop_IRQHandler()
while (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS) == 0U) {
}
```

如果卡住，说明 ADC2 injected sequence 没有按预期完成。原因通常在：

- TIM1 TRGO 没触发 injected ADC。
- ADC injected external trigger 配错。
- ADC2 injected channel/sequence 配置不完整。
- TIM1 没真正运行。
- 标志位被提前清掉。
- 中心对齐和 RCR 造成预期触发点不一致。

现在你已经观察到能反复进入控制环，说明 TIM1 update 和 ADC injected 触发链路已经基本恢复。

## 25. 推荐 Watch 变量

启动阶段：

```cpp
odrv.system_stats_.fully_booted
odrv.misconfigured_
odrv.error_
axes[0].error_
motors[0].error_
```

TIM1/ADC 时序：

```cpp
odrive_board_adc_debug.timer_update_count
odrive_board_adc_debug.timer_update_missed_count
odrive_board_adc_debug.control_loop_count
odrive_board_adc_debug.injected_count
odrive_board_adc_debug.adc_bad_timing_count
odrive_board_adc_debug.counting_down
```

三相电流：

```cpp
odrive_board_adc_debug.phase_raw[0]
odrive_board_adc_debug.phase_raw[1]
odrive_board_adc_debug.phase_raw[2]
odrive_board_adc_debug.phase_current_a[0]
odrive_board_adc_debug.phase_current_a[1]
odrive_board_adc_debug.phase_current_a[2]
motors[0].current_meas_
motors[0].DC_calib_
motors[0].dc_calib_running_since_
```

状态机：

```cpp
axes[0].requested_state_
axes[0].current_state_
axes[0].task_chain_
motors[0].is_armed_
```

开环：

```cpp
axes[0].open_loop_controller_.phase_
axes[0].open_loop_controller_.phase_vel_
axes[0].open_loop_controller_.Vdq_setpoint_
axes[0].open_loop_controller_.Idq_setpoint_
axes[0].open_loop_controller_.total_distance_
```

FOC/SVPWM：

```cpp
motors[0].current_control_.enable_current_control_
motors[0].current_control_.final_v_alpha_
motors[0].current_control_.final_v_beta_
odrive_board_adc_debug.pwm_timings[0]
odrive_board_adc_debug.pwm_timings[1]
odrive_board_adc_debug.pwm_timings[2]
odrive_board_adc_debug.pwm_ccr[0]
odrive_board_adc_debug.pwm_ccr[1]
odrive_board_adc_debug.pwm_ccr[2]
TIM1->CCR1
TIM1->CCR2
TIM1->CCR3
TIM1->BDTR
```

## 26. 判断启动是否正常的分层标准

### 第一层：系统启动正常

应该看到：

```cpp
odrv.system_stats_.fully_booted == true
```

并且 FreeRTOS 没有卡在 assert、stack overflow、heap allocation failure。

### 第二层：定时器和控制中断正常

应该看到这些计数一直增长：

```cpp
odrive_board_adc_debug.timer_update_count
odrive_board_adc_debug.control_loop_count
```

并且：

```cpp
odrive_board_adc_debug.timer_update_missed_count
odrive_board_adc_debug.adc_bad_timing_count
```

不要持续增加。

### 第三层：ADC 电流采样正常

应该看到：

```cpp
phase_raw[0..2]
```

有稳定原始值，并且在 OPAMP/gate driver/current sense ready 后：

```cpp
current_valid_count
```

持续增加。

### 第四层：开环状态机正常

写入 `AXIS_STATE_LOCKIN_SPIN` 后：

```cpp
current_state_
```

短时间进入 lockin，`phase_` 和 `phase_vel_` 更新。

### 第五层：FOC/SVPWM 正常

应该看到：

```cpp
pwm_timings[0..2]
```

不是 NaN，并且形成三相马鞍波。

如果 `pwm_applied_count` 增长，说明 `pwm_update_cb()` 已经成功把 timing 应用到 PWM。

### 第六层：真实功率输出前检查

真实接母线前必须恢复临时配置，并确认：

- `vbus_sense_adc_cb()` 使用真实 ADC 计算。
- `DEFAULT_MIN_DC_VOLTAGE` 是合理安全值。
- brake resistor / regen current 配置合理。
- TIM1 break 没有 active。
- COMP/DAC 阈值正确。
- `TIM1->BDTR.MOE` 受控打开。
- 三相 PWM 在示波器上没有互补击穿风险。
- 电流零偏稳定。
- 电机参数、极对数、电流限制正确。

## 27. 当前最重要的理解

这套移植现在已经不是旧的“在 ADC callback 里直接跑一套 FOC”的结构，而是更接近 ODrive：

```text
TIM1 是主时基
ADC injected 跟随 TIM1 采样
TIM1 update ISR 做同步采样
ControlLoop IRQ 做控制计算
Axis 线程只负责状态机和长耗时流程
Motor/FOC 在控制环里更新
PWM timing 在 pwm_update_cb() 统一写入
```

所以后续排查问题时，不要只盯一个函数。要沿着这条链查：

```text
main()
  -> board_init()
  -> rtos_main()
  -> start_adc_pwm()/start_timers()
  -> TIM1 update ISR
  -> sampling_cb()
  -> ControlLoop_IRQHandler()
  -> current_meas_cb()
  -> control_loop_cb()
  -> open_loop/controller/motor/current_control
  -> pwm_update_cb()
  -> TIM1 CCR/MOE/实际引脚
```

只要这条链每一层的计数、状态和错误位都对，系统就是按 ODrive 思路在跑。
