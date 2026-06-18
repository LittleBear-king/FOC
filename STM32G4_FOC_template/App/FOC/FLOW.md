# STM32G4_FOC_template 数据流与控制流

本文描述当前 `STM32G4_FOC_template` 的运行路径，重点回答两个问题：

- 数据从哪里来，经过哪些模块，最后输出到哪里。
- 控制权如何在主循环、中断、启动状态机、安全保护和 PWM 输出之间流动。

## 1. 分层边界

```mermaid
flowchart TB
    App[Core/Src/main.c<br/>应用入口与 HAL 回调]
    Platform[App/Platform/STM32G4<br/>ADC/PWM/COMP/OPAMP/Hall 适配]
    Port[foc_port_t<br/>平台回调边界]
    Runtime[FOC/Runtime<br/>foc_motor_on_current_sample]
    Modules[FOC 功能模块<br/>CurrentSense / Startup / Observer / Control / Safety / Sensor]
    Common[Common<br/>PI / Filter / Ramp / Math]
    HW[STM32G4 外设<br/>TIM1 ADC COMP TIM4 GPIO OPAMP DAC]

    App --> Platform
    Platform --> Port
    Port --> Runtime
    Runtime --> Modules
    Modules --> Common
    Platform <--> HW
    Runtime --> Port
    Port --> Platform
```

约定：

- `App/FOC/Inc/foc.h` 是应用层入口。
- `App/FOC/Inc` 只放稳定公共 API、公共类型和平台端口定义。
- `App/FOC/Runtime` 只负责编排，不直接访问 STM32 HAL。
- `App/Platform/STM32G4` 是唯一直接读写 STM32G4 外设寄存器和 HAL 的 FOC 适配层。

## 2. 顶层数据流

```mermaid
flowchart LR
    ADC[ADC 注入组<br/>三相电流 raw]
    ADCReg[ADC 规则组<br/>母线电压 / 命令 raw]
    Hall[TIM4 + GPIO<br/>霍尔状态 / 捕获周期]
    COMP[COMP1 + TIM1 Break<br/>硬件过流]
    UART[UART / 按键<br/>运行/停机/复位命令]

    Platform[STM32G4 Platform<br/>打包硬件数据]
    Sample[foc_adc_raw_sample_t]
    Feedback[foc_electrical_angle_feedback_t]
    Motor[foc_motor_t Runtime]
    Telemetry[foc_runtime_telemetry_t]
    PWM[TIM1 CH1/2/3<br/>三相互补 PWM]

    ADC --> Platform
    ADCReg --> Platform
    Hall --> Platform
    COMP --> Platform
    UART --> Motor

    Platform --> Sample
    Platform --> Feedback
    Sample --> Motor
    Feedback --> Motor
    Motor --> Telemetry
    Motor --> PWM
```

平台同时使用 Cortex-M4 DWT 周期计数器记录快环执行时间和相邻入口周期。运行状态下
任一指标超限都会通过 `foc_motor_latch_fault()` 锁存
`FOC_FAULT_CONTROL_TIMEOUT` 并立即禁止 PWM。

关键数据对象：

| 数据对象 | 生产者 | 消费者 | 含义 |
|---|---|---|---|
| `foc_adc_raw_sample_t` | `foc_platform_stm32g4_build_adc_sample()` | `foc_motor_on_current_sample()` | 三相电流、母线电压、命令通道的 ADC 原始值 |
| `foc_current_sense_t` | `CurrentSense` | `Observer`、`Control`、`Safety`、`Telemetry` | 零漂、三相电流、αβ 电流、母线电压和采样故障 |
| `foc_electrical_angle_feedback_t` | `Platform` + `Sensor/Hall` | `Runtime`、`Safety`、`Startup` | FOC 电角度、电角速度和有效性；Startup 只消费有效性 |
| `foc_observer_output_t` | `Observer` | `Runtime`、`Safety`、`Startup` | 无感角度、速度、锁定状态和 HFI 注入电压；Startup 只消费 valid/locked |
| `foc_startup_step_result_t` | `Startup` | `Runtime` | 本拍是否允许 PWM、开环轨迹、启动电流参考、handoff 比例、速度环接管权限 |
| `foc_motor_selected_phase_t` | `Runtime` | `Control`、`Telemetry` | Motor 顶层选定的最终相位来源、电角度和电角速度 |
| `foc_phase_duty_t` | `Control/Modulation` | `Platform PWM` | 三相占空比 |
| `foc_runtime_telemetry_t` | `Runtime` | 调试/通信层 | 当前状态快照 |

## 3. 上电初始化控制流

```mermaid
sequenceDiagram
    participant main as main()
    participant Cube as CubeMX 外设初始化
    participant Platform as foc_platform_stm32g4
    participant Motor as foc_motor
    participant HW as STM32G4 外设

    main->>Cube: MX_GPIO/ADC/OPAMP/TIM/COMP/DAC/FDCAN_Init()
    main->>Platform: foc_platform_stm32g4_init_port(&g_foc_port)
    Platform-->>main: 填充 foc_port_t 回调
    main->>Motor: foc_motor_init(&g_foc_motor, &g_foc_port)
    Motor->>Motor: 加载 foc_motor_config_t 默认参数
    Motor->>Motor: 初始化 CurrentSense / Control / Observer / Startup / Safety
    main->>Platform: foc_platform_stm32g4_start()
    Platform->>HW: OPAMP 自校准并启动
    Platform->>HW: ADC 校准并启动注入组
    Platform->>HW: TIM1 CH4 触发 ADC
    Platform->>HW: COMP1 / DAC / TIM4 Hall 启动
    main->>Platform: poll_regular_channels()
    main->>Motor: foc_motor_background(command)
```

初始化后的控制节奏：

- `while(1)` 每 1 ms 左右执行一次低频后台任务。
- ADC 注入组转换完成中断触发一次完整 FOC 快环。
- TIM4 霍尔捕获中断只更新霍尔状态，不直接执行 FOC 控制。
- UART 和按键只修改运行请求或执行故障复位，不直接写 PWM。

## 4. 后台低频数据流

后台路径位于 `main()` 的 `while(1)`：

```mermaid
flowchart LR
    Loop[while 1]
    Poll[foc_platform_stm32g4_poll_regular_channels]
    Cmd[foc_platform_stm32g4_get_command_unit]
    Bg[foc_motor_background]
    Led[port.set_status_led]

    Loop --> Poll
    Poll --> Cmd
    Cmd --> Bg
    Bg --> Led
```

后台只处理慢变量：

- 规则 ADC 读取外部速度命令和母线电压缓存。
- 将命令归一化到 `speed_command_unit`。
- 根据 `run_request && fault_flags == 0` 更新状态灯。

注意：真正的三相电流闭环不在后台运行，而是在 ADC 注入组中断里运行。

## 5. 电流采样 ISR 快环控制流

入口为 `HAL_ADCEx_InjectedConvCpltCallback()`：

```mermaid
flowchart TD
    ISR[ADC 注入组完成中断<br/>hadc1]
    BuildSample[Platform 打包 raw sample]
    FastLoop[foc_motor_on_current_sample]

    BusCmd[更新 bus_voltage_v / command_unit]
    OffsetReady{电流零漂完成?}
    OffsetCalib[累积零漂样本<br/>foc_current_sense_accumulate_offset]
    ProcessCurrent[电流换算与诊断<br/>foc_current_sense_update_currents_from_adc]
    CurrentValid{current_valid?}

    ReadFb[读取电角度反馈<br/>port.get_feedback]
    Observer[运行观测器<br/>foc_observer_run]
    Safety[安全检查与故障锁存<br/>foc_safety_step_fast]
    Startup[启动状态机<br/>foc_startup_step]
    SelectPhase[选择最终控制相位<br/>开环/传感器/观测器/handoff]
    CanPWM{pwm_enable && 无故障<br/>current_valid && phase_valid?}

    Park[Park 变换<br/>i_ab -> i_dq]
    SpeedReady{速度环可接管?}
    SpeedTraj[速度斜坡]
    SpeedPI[速度 PI<br/>speed -> Iq]
    Torque[MTPA/弱磁/电流圆<br/>Iq -> Id/Iq]
    StartupIq[启动阶段 dq 电流参考]
    CurrentPI[电流环 + 解耦 + 限幅]
    Modulation[反 Park + 调制<br/>SVPWM/DPWM]
    PWMEnable[port.pwm_enable_outputs]
    PWMWrite[port.pwm_write]
    SafeStop[port.pwm_disable_outputs<br/>复位 PI / last_v_ab]
    Telemetry[更新 telemetry]

    TimingBegin[DWT 快环计时开始]
    TimingEnd[DWT 快环计时结束/超期检查]

    ISR --> TimingBegin --> BuildSample --> FastLoop --> BusCmd --> OffsetReady
    OffsetReady -- 否 --> OffsetCalib --> ReadFb
    OffsetReady -- 是 --> ProcessCurrent --> CurrentValid
    CurrentValid -- 是 --> Observer
    CurrentValid -- 否 --> ReadFb
    Observer --> ReadFb
    ReadFb --> Safety --> Startup --> SelectPhase --> CanPWM

    CanPWM -- 否 --> SafeStop --> Telemetry --> TimingEnd
    CanPWM -- 是 --> Park --> SpeedReady
    SpeedReady -- 是 --> SpeedTraj --> SpeedPI --> Torque --> CurrentPI
    SpeedReady -- 否 --> StartupIq --> CurrentPI
    CurrentPI --> Modulation --> PWMEnable --> PWMWrite --> Telemetry --> TimingEnd
```

这一拍 FOC 的数据顺序：

1. `Platform` 从 ADC 寄存器打包原始样本。
2. `CurrentSense` 完成零漂、ADC 饱和检查、三相电流重构、Clarke 变换。
3. `Observer` 使用上一拍实际输出的 `last_v_ab` 更新无感估计。
4. `Safety` 合并电流采样故障、硬件 Break、母线、电流、温度和 I²t 状态。
5. `Startup` 只决定本拍是否允许 PWM、开环启动轨迹、启动阶段电流参考和速度环接管权限。
6. `Runtime` 根据 Startup 结果和反馈健康状态选择最终控制相位，并在 handoff 时混合开环角与反馈角。
7. `Control` 执行 Park、速度环、转矩策略、电流环、反 Park 和调制。
8. `Platform` 通过端口回调使能 PWM 并写入 TIM1 CCR。
9. `Runtime` 保存遥测和 `last_v_ab`，供下一拍观测器使用。

## 6. 启动状态机控制流

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> WAIT_BUS: run_request = true
    WAIT_BUS --> ADC_CALIB: bus_voltage >= min_bus_voltage
    ADC_CALIB --> ALIGNMENT: offset_ready = true
    ALIGNMENT --> CLOSED_LOOP: 有传感器且允许直接闭环
    ALIGNMENT --> OPEN_LOOP: 无感或需强拖
    OPEN_LOOP --> TRANSITION: 达到切换速度且反馈/观测器有效
    TRANSITION --> CLOSED_LOOP: handoff_ratio = 1

    WAIT_BUS --> FAULT: 超时或外部故障
    ADC_CALIB --> FAULT: 超时或外部故障
    ALIGNMENT --> FAULT: 超时或外部故障
    OPEN_LOOP --> FAULT: 超时或外部故障
    TRANSITION --> FAULT: 反馈失效或观测器失锁
    CLOSED_LOOP --> FAULT: 外部故障锁存
    FAULT --> IDLE: run_request = false 后复位状态机
```

各阶段输出：

| 状态 | PWM | Startup 输出 | Motor 顶层相位/电流选择 |
|---|---|---|---|
| `IDLE` | 禁止 | 安全默认值 | 禁止输出，控制器复位 |
| `WAIT_BUS` | 禁止 | 等待母线 | 禁止输出，控制器复位 |
| `ADC_CALIB` | 禁止 | 等待零漂 | 禁止输出，控制器复位 |
| `ALIGNMENT` | 允许 | 固定开环角 + `Id` 软爬升 | 使用开环角做 Park，电流参考来自 Startup |
| `OPEN_LOOP` | 允许 | IF 开环积分角 + `Iq` 软爬升 | 使用开环角做 Park，电流参考来自 Startup |
| `TRANSITION` | 允许 | 开环端点 + handoff_ratio + 启动 `Iq` | Runtime 混合开环角和反馈角，电流参考仍来自 Startup |
| `CLOSED_LOOP` | 允许 | `speed_loop_ready = true` | Runtime 使用霍尔/编码器/观测器相位，速度环和转矩策略生成电流参考 |
| `FAULT` | 禁止 | 安全默认值 | 禁止输出，控制器复位 |

## 7. 霍尔反馈数据流

```mermaid
flowchart LR
    TIM4[TIM4 Hall 捕获中断]
    ReadGPIO[读取 PB6/PB7/PB8]
    Period[捕获计数 -> edge_period_s]
    HallAlgo[Sensor/foc_hall<br/>合法状态 / 方向 / 速度 / 超时]
    PortFb[port.get_feedback]
    RuntimePhase[Runtime 相位选择]
    Safety[Safety]

    TIM4 --> ReadGPIO --> Period --> HallAlgo
    HallAlgo --> PortFb
    PortFb --> RuntimePhase
    PortFb --> Safety
```

霍尔中断只更新 `foc_hall_t`：

- 合法状态映射为 0..5 电角扇区。
- 相邻扇区跳变用于判断方向和速度。
- 非相邻跳变不更新速度，避免毛刺污染速度环。
- 超过 `FOC_CFG_HALL_EDGE_TIMEOUT_MS` 无新边沿时速度归零，但静态合法扇区角仍可用。

## 8. 安全控制流

```mermaid
flowchart TD
    Inputs[安全输入<br/>采样故障 / Break / 母线 / 电流 / 反馈 / 温度]
    Safety[foc_safety_step_fast]
    Fault{latched_faults != 0?}
    Disable[禁止 PWM<br/>port.pwm_disable_outputs]
    ResetPI[复位速度环 / 电流环]
    Telemetry[记录 fault_flags / warning / i2t_load]
    ManualClear[显式清故障<br/>foc_motor_clear_faults]

    Inputs --> Safety --> Fault
    Fault -- 是 --> Disable --> ResetPI --> Telemetry
    Fault -- 否 --> Continue[允许继续控制流]
    ManualClear -->|停机且故障条件解除| Safety
```

当前安全链特点：

- 采样异常即使 `current_valid=false` 也会锁存到顶层故障。
- TIM1 Break 和 STO 类故障不做软件去抖。
- 母线欠压/过压和反馈丢失有软件去抖。
- I²t 热负荷超过阈值会告警或跳闸。
- 停机不自动清故障；必须在故障条件解除后显式调用 `foc_motor_clear_faults()`。

## 9. PWM 输出数据流

```mermaid
flowchart LR
    IdqRef[Id/Iq 参考]
    IdqMeas[Id/Iq 反馈]
    CurrentPI[d/q PI + 解耦前馈]
    VdqLimit[dq 电压矢量限幅]
    InvPark[反 Park]
    Inject[可选 HFI 注入]
    Deadtime[死区补偿]
    Mod[SVPWM / DPWM / SinePWM]
    Duty[foc_phase_duty_t]
    Port[port.pwm_write]
    TIM1[TIM1 CCR1/2/3]

    IdqRef --> CurrentPI
    IdqMeas --> CurrentPI
    CurrentPI --> VdqLimit --> InvPark --> Inject --> Deadtime --> Mod --> Duty --> Port --> TIM1
```

输出约束：

- 调制层按 `min_duty/max_duty` 预留采样窗口。
- 平台层再次把占空比限制到物理 `[0,1]`。
- 使能 PWM 前先写三相中点，防止旧 CCR 造成启动瞬间冲击。
- Break 标志存在时 `pwm_enable_outputs()` 会拒绝使能。

## 10. 命令与故障复位控制流

```mermaid
flowchart LR
    Button[按键 EXTI]
    UART[UART 字符]
    Run[foc_motor_set_run_request true]
    Stop[foc_motor_set_run_request false]
    Clear[foc_motor_clear_faults]
    Motor[foc_motor_t]

    Button --> Stop
    Button --> Run
    UART -->|S/s| Run
    UART -->|P/p| Stop
    UART -->|R/r| Clear
    Run --> Motor
    Stop --> Motor
    Clear --> Motor
```

命令约定：

- `S/s`：请求运行，进入启动状态机。
- `P/p`：撤销运行请求，立即关闭 PWM 并复位控制动态状态。
- `R/r`：显式清故障；只有停机、硬件故障解除、温度/I²t 条件满足时才成功。
- 按键 `Button3`：切换运行请求。

## 11. 一拍快环的简化伪代码

```c
void HAL_ADCEx_InjectedConvCpltCallback(...)
{
    foc_platform_stm32g4_build_adc_sample(&sample);
    foc_motor_on_current_sample(&motor, &sample);
}

void foc_motor_on_current_sample(...)
{
    update_bus_and_command();

    if (!offset_ready) {
        accumulate_current_offset();
    } else {
        current_valid = process_current_sample();
    }

    feedback = read_feedback_from_port();

    if (current_valid) {
        observer_run(i_ab, last_v_ab);
    } else {
        observer.valid = false;
    }

    safety_step_fast();
    startup_step();
    selected_phase = select_final_phase();

    if (!pwm_enable || fault || !current_valid || !selected_phase.valid) {
        pwm_disable_outputs();
        reset_fast_controllers();
        update_safe_telemetry();
        return;
    }

    park_transform();

    if (speed_loop_ready) {
        speed_ref = trajectory_step(command);
        iq = speed_controller(speed_ref, speed_feedback);
        idq_ref = torque_strategy(iq, speed);
    } else {
        idq_ref = startup_current_ref;
    }

    current_controller_run(idq_ref, idq_meas);
    last_v_ab = v_ab_out;
    pwm_enable_outputs();
    pwm_write(duty);
    update_telemetry();
}
```

## 12. 迁移到其他 MCU 时需要替换的流

保留：

- `App/Common`
- `App/FOC/Config`
- `App/FOC/Math`
- `App/FOC/Runtime`
- `App/FOC/Control`
- `App/FOC/CurrentSense`
- `App/FOC/Observer`
- `App/FOC/Startup`
- `App/FOC/Safety`
- `App/FOC/Sensor`

替换：

- `App/Platform/STM32G4`
- `Core/Src/main.c` 中 HAL 初始化和中断回调绑定
- `foc_motor_config_t` 中 ADC 换算、PWM 限制、传感器方向、保护阈值和电机参数

迁移后必须保持的数据边界：

- 平台层只输出 `foc_adc_raw_sample_t` 和 `foc_electrical_angle_feedback_t`。
- 算法层只通过 `foc_port_t` 写 PWM、读反馈、读硬件故障和温度。
- `Runtime` 不包含任何 `HAL_`、寄存器或具体芯片头文件。
