# FOC 快环与 FreeRTOS 控制架构改造计划

版本: 0.1  
日期: 2026-06-22  
范围: `foc_motor_on_current_sample()` 及其周边快环、模式管理、任务架构

---

## 1. 背景

当前 `foc_motor_on_current_sample()` 已经承担了过多职责。它不只是电流采样快环，还同时处理了:

- 电流传感器 offset 校准
- ADC raw 到相电流/alpha-beta 的转换
- 转子对齐
- 相电阻/相电感辨识
- 开环角度推进
- Hall/Encoder/Observer 角度选择
- observer 更新和 HFI 注入
- MIT torque/speed/position 控制
- D/Q 电流参考生成
- 电流 PI、电压输出、SVPWM
- 遥测快照复制
- PWM 写入

这些内容都和 FOC 相关，但不应该全部由一个快环入口直接调度。尤其项目即将引入 FreeRTOS，如果不先明确边界，后续任务、命令、校准、遥测和快环会共享同一批状态变量，复杂度会快速失控。

本计划的目标不是立即重写算法，而是把现有逻辑重新分层，让快环变成稳定、短小、可预测的执行路径。

---

## 2. 改造目标

### 2.1 核心目标

1. `foc_motor_on_current_sample()` 只保留确定性快环执行职责。
2. 模式选择、命令解析、辨识流程调度、遥测发送从快环中移出。
3. 建立明确的 motor mode，而不是在多处重复推导 `RotorAlignActive` / `PhaseResistanceActive` / `PhaseInductanceActive`。
4. 为 FreeRTOS 引入后的任务边界、数据所有权和并发访问规则打基础。
5. 保留现有算法行为，第一阶段尽量做到重构不改控制效果。

### 2.2 非目标

本轮改造不优先做以下事情:

- 不重写电流环 PI 算法。
- 不重写 observer / HFI 算法。
- 不改变硬件 port 抽象。
- 不引入复杂的动态内存、消息总线或动态注册机制。
- 不把高频电流环改成普通低优先级 FreeRTOS task。

---

## 3. 当前复杂度来源

### 3.1 调试变量进入主控制路径

当前文件顶部存在以下全局变量:

```c
float test = 1.0f;
float volatile CurrentDQRefA_q = 0.2f;
float volatile ObserverMinusHall_rad = 0.0f;
float volatile ObserverMinusOpenLoop_rad = 0.0f;
```

其中 `CurrentDQRefA_q` 已经进入正式控制路径，并覆盖前面由 MIT torque/speed/position 逻辑计算出的 `CurrentDQRefA.q`。这会造成两个问题:

- 上层控制器计算了目标电流，但最终被调试变量替换。
- 后续读代码时无法判断当前系统到底是调试电流模式还是正式控制模式。

处理方向:

- 调试变量不得直接作为正式控制输入。
- 调试入口应通过明确的 command/reference 接口进入。
- observer 差值等 debug 量应进入 telemetry/debug 模块，而不是散落在快环主路径。

### 3.2 多个 bool 变量表达同一个模式问题

当前快环内使用:

```c
bool RotorAlignActive;
bool PhaseResistanceActive;
bool PhaseInductanceActive;
bool HfiActive;
```

这些变量本质是在表达 motor mode，但目前每段逻辑都在重复判断:

```c
!RotorAlignActive && !PhaseResistanceActive && !PhaseInductanceActive
```

这说明系统缺少一个统一的运行模式枚举。

处理方向:

```c
typedef enum
{
    FOC_MOTOR_MODE_IDLE = 0,
    FOC_MOTOR_MODE_OFFSET_CALIBRATION,
    FOC_MOTOR_MODE_ROTOR_ALIGN,
    FOC_MOTOR_MODE_PHASE_RESISTANCE,
    FOC_MOTOR_MODE_PHASE_INDUCTANCE,
    FOC_MOTOR_MODE_OPEN_LOOP,
    FOC_MOTOR_MODE_CLOSED_LOOP,
    FOC_MOTOR_MODE_FAULT
} foc_motor_mode_t;
```

快环应该消费 `foc_motor_mode_t`，而不是每拍从多个 `Enable` 标志重新推导系统状态。

### 3.3 Enable / Active 混用

当前 `foc_rotor_alignment_t`、`foc_phase_resistance_measurement_t`、`foc_phase_inductance_measurement_t` 中都有 `Enable` / `Active` 字段。

建议语义:

| 字段 | 写入者 | 语义 |
|---|---|---|
| `Enable` 或 command request | 慢速任务/命令层 | 用户或流程请求启动 |
| `Active` | mode manager / 快环私有流程 | 当前流程已经被调度并正在执行 |
| `Done` / `Fault` | 对应算法模块 | 当前流程结果 |

FreeRTOS 引入后，不建议多个 task 和 ISR 直接读写同一个 `Enable` 字段。更好的模式是:

```text
Command Task
  -> 发送 start/stop/calibrate/identify 命令

Motor Mode Task
  -> 消费命令
  -> 决定 motor_mode
  -> 更新快环引用参数

Fast Loop ISR
  -> 只消费 motor_mode 和 reference
```

### 3.4 参考电流生成路径冲突

当前流程中先根据 MIT mode 计算 `TauCmd_Nm`，再计算 `CurrentDQRefA.q`:

```c
Frame->CurrentDQRefA.q =
    foc_math_clampf(Frame->TauCmd_Nm /
                    pMotor->MotorParams.torque_constant_nm_per_a,
                    -pMotor->limits.max_iq_current_a,
                    pMotor->limits.max_iq_current_a);
```

但后面普通运行分支又覆盖:

```c
Frame->CurrentDQRefA.d = 0.0f;
Frame->CurrentDQRefA.q = CurrentDQRefA_q;
```

处理方向:

- 明确当前快环到底消费 `torque_ref`、`iq_ref` 还是 `voltage_ref`。
- 同一拍控制中只允许一个模块拥有 `CurrentDQRefA` 的最终写入权。
- 调试电流模式应成为一种显式 control mode，而不是全局变量覆盖。

建议抽象:

```c
typedef enum
{
    FOC_REFERENCE_NONE = 0,
    FOC_REFERENCE_CURRENT_DQ,
    FOC_REFERENCE_TORQUE,
    FOC_REFERENCE_VOLTAGE_DQ
} foc_reference_type_t;

typedef struct
{
    foc_reference_type_t type;
    foc_dq_t current_dq_a;
    float torque_nm;
    foc_dq_t voltage_dq_v;
} foc_fast_reference_t;
```

### 3.5 去耦电压计算被立即清零

当前代码先计算 `VdDecouple` / `VqDecouple`，随后又置零:

```c
Frame->VdDecouple = ...;
Frame->VqDecouple = ...;

Frame->VdDecouple = 0.0f;
Frame->VqDecouple = 0.0f;
```

处理方向:

- 如果暂时禁用去耦，应放到配置项中，例如 `pMotor->current_ctrl.enable_decoupling`。
- 不建议在主流程中保留“算了又清零”的逻辑。
- telemetry 中仍可保留计算值，但应命名清楚，例如 `VdDecoupleRaw` 和 `VdDecoupleApplied`。

### 3.6 遥测复制过长

当前 `TelemetrySnapshot` 与 `CurrentLoopFrame` 类型相同，却逐字段复制。这会带来:

- 快环函数尾部过长。
- 控制逻辑被遥测搬运代码淹没。
- 新增字段时容易忘记同步。

处理方向:

```c
pMotor->TelemetrySnapshot = *Frame;
```

若之后担心 ISR/task 读写一致性，则引入双缓冲:

```c
typedef struct
{
    foc_current_loop_frame_t buffer[2];
    volatile uint32_t write_index;
    volatile uint32_t sequence;
} foc_motor_snapshot_buffer_t;
```

---

## 4. 快环边界定义

### 4.1 必须留在快环中的内容

以下内容与 PWM 周期强相关，应留在 ADC/TIM 触发的快环中:

- 当前 ADC sample 的相电流换算。
- 关键电流采样故障检查。
- alpha-beta / dq 坐标变换。
- observer 每拍更新，前提是它依赖当前电流和上一拍电压。
- 当前 motor mode 下的每拍控制计算。
- D/Q 电流 PI。
- HFI 电压注入的实时输出部分。
- inverse Park。
- SVPWM。
- `LastVoltageABV` 更新。
- PWM 写入。
- 极少量 telemetry snapshot 发布。

### 4.2 应移出快环的内容

以下内容不应由快环直接决策或长期承载:

- UART/CAN/上位机命令解析。
- 用户命令到运行模式的仲裁。
- 是否启动 rotor align / Rs / Ld/Lq 测量。
- 位置环、速度环等低频外环。
- 辨识结果拟合后的参数保存。
- 大量 telemetry 字段整理、打印、发送。
- debug 量计算和显示。
- LED 状态更新。
- 参数合法性扫描和配置加载。

### 4.3 可以短期留在快环、长期再移出的内容

这些内容现在可以先保留，但需要明确后续方向:

- offset calibration: 当前依赖 ADC sample，短期留在快环；长期由 motor mode 显式管理。
- phase resistance / inductance 每拍注入: 每拍输出留快环；启动、停止、结果处理移到慢速任务。
- HFI debug 解调: 如果只用于观察，应降频或移到 telemetry task；如果参与角度估计，则保留核心解调路径。

---

## 5. 推荐的 FreeRTOS 架构

### 5.1 总体原则

电流快环不应变成普通后台任务。推荐保持以下触发方式之一:

1. ADC injected conversion complete ISR 直接调用快环。
2. TIM/ADC ISR 唤醒最高优先级 task，但该 task 不阻塞、不等待复杂资源。

在 STM32G4 FOC 场景下，优先推荐方案 1: ISR 内执行短小快环。FreeRTOS 负责慢速调度、通信、遥测和命令。

### 5.2 任务划分

```text
ADC/TIM ISR
  -> foc_motor_on_current_sample()
     - 电流采样
     - observer
     - 电流环
     - SVPWM
     - PWM write
     - snapshot publish

FOC Mode Task
  -> foc_motor_service()
     - motor mode 状态机
     - 启停流程
     - align / identify / closed-loop 切换
     - fault recovery 仲裁

Command Task
  -> UART / CAN / shell 命令
     - 解析外部命令
     - 生成 foc_motor_command_t
     - 不直接写快环内部状态

Control Task
  -> 外环控制
     - position loop
     - speed loop
     - torque/current reference 更新

Telemetry Task
  -> 降频读取 snapshot
     - 计算 debug 派生量
     - 上传/打印/记录

Calibration Task
  -> 参数辨识流程编排
     - 请求 motor mode
     - 等待 Done/Fault
     - 保存参数
```

### 5.3 建议优先级

| 执行单元 | 频率/触发 | 优先级 | 是否允许阻塞 |
|---|---:|---:|---|
| ADC/TIM ISR fast loop | PWM 周期 | 最高 | 否 |
| FOC Mode Task | 0.5-2 kHz | 高 | 短时间可控 |
| Control Task | 0.5-2 kHz | 高/中 | 可控 |
| Command Task | 100-1000 Hz 或事件触发 | 中 | 是 |
| Telemetry Task | 10-200 Hz | 低 | 是 |
| Calibration Task | 10-100 Hz | 中/低 | 是 |

---

## 6. 数据所有权和并发规则

### 6.1 单写者原则

每个关键数据结构必须只有一个写入者。

| 数据 | 写入者 | 读取者 |
|---|---|---|
| `CurrentLoopFrame` | fast loop | fast loop 内部 |
| `TelemetrySnapshot` | fast loop | telemetry task |
| `motor_mode` | mode task | fast loop |
| `fast_reference` | control/mode task | fast loop |
| `fault_flags` | fast loop/mode task 通过封装 API | command/mode/telemetry |
| `MotorParams` | mode task 或 init 阶段 | fast loop |
| `limits` | mode task 或 init 阶段 | fast loop |

### 6.2 `volatile` 不是同步机制

`volatile` 可以防止编译器优化掉访问，但不能保证:

- 多字段结构体读取一致。
- ISR 与 task 之间的原子更新。
- 更新顺序符合期望。

对于 ISR/task 共享数据，应采用:

- 临界区保护小结构体复制。
- 双缓冲 snapshot。
- sequence counter。
- FreeRTOS queue / stream buffer / event group。
- 禁止 task 直接写快环私有结构。

### 6.3 快环禁止事项

快环内禁止:

- `printf` / 日志格式化。
- malloc/free。
- 等待 mutex/semaphore。
- 访问 Flash 写入。
- 执行长时间拟合/排序/搜索。
- 调用可能阻塞的 HAL API。
- 大量分支式命令解析。

---

## 7. 目标代码结构

### 7.1 建议文件拆分

第一阶段优先保持 `foc_motor_on_current_sample()` 的顺序化主流程，不为了“看起来分层”而机械拆函数。只有当一段代码有独立业务含义、会复用、或明显遮挡主线时，才抽成 `static` helper。行为稳定后再考虑拆文件。

最终建议结构:

```text
App/FOC/Motor/Inc/
  foc_motor.h
  foc_motor_mode.h
  foc_motor_command.h
  foc_motor_reference.h
  foc_motor_snapshot.h

App/FOC/Motor/Src/
  foc_motor.c
  foc_motor_fast_loop.c
  foc_motor_service.c
  foc_motor_mode.c
  foc_motor_snapshot.c
```

说明:

- `foc_motor.c`: public API、init/reset、port 绑定。
- `foc_motor_fast_loop.c`: ADC/TIM 触发的电流快环，只放每拍必须执行的控制路径。
- `foc_motor_service.c`: 慢速服务入口，消费命令、推进模式、处理完成事件。
- `foc_motor_mode.c`: 电机模式仲裁和切换规则，只回答“当前应该处于哪个模式”。
- `foc_motor_reference.h`: 快环参考输入定义，例如电流、力矩、电压参考。
- `foc_motor_snapshot.c`: 快环快照发布和慢速任务读取，不做遥测协议编码。

### 7.2 快环目标形态

目标不是把主流程切成一串 `fast_step_xxx()`。这种名字太抽象，读代码时还要跳进去才知道具体做了什么。参考提交 `23fedb2 实现了电流闭环` 的风格，快环主函数应该保留清晰的控制顺序，让读者能直接沿着 ADC sample 到 PWM duty 的路径读下来。

推荐原则:

- 主流程可以按阶段展开，不必每个阶段都封装函数。
- helper 名字必须说明真实动作，例如 `foc_motor_disable_power_stage()`、`foc_motor_step_open_loop_angle()`、`foc_motor_update_observer_angle()`。
- 避免 `begin`、`process`、`compute_output` 这类需要靠上下文猜含义的泛名；如果使用 `update`，名字必须说明更新对象，例如 `foc_motor_update_observer_angle()`。
- 一次性、短小、只在本函数使用的赋值逻辑可以直接留在主函数中。
- 只有重复使用、需要隔离硬件/模式细节、或会显著打断阅读的代码才抽函数。

目标形态应接近下面这种“顺序化快环”，而不是抽象流水线:

```c
void foc_motor_on_current_sample(foc_motor_t *motor,
                                 const foc_adc_raw_sample_t *sample)
{
    foc_current_loop_frame_t *frame;
    foc_motor_mode_t motor_mode;
    bool observer_ready;
    float pi_voltage_limit_v;

    if ((motor == 0) || (sample == 0))
    {
        return;
    }

    frame = &motor->CurrentLoopFrame;
    memset(frame, 0, sizeof(*frame));
    frame->Duty.duty_a = 0.5f;
    frame->Duty.duty_b = 0.5f;
    frame->Duty.duty_c = 0.5f;

    if (!motor->CurrentSense.offset_ready)
    {
        /* Offset calibration stays visible because it is an early-exit state. */
        ...
        return;
    }

    /* Convert this ADC sample to phase current and alpha-beta current. */
    frame->BusVoltageV = ...;
    frame->CurrentABCA.a = ...;
    frame->CurrentABCA.b = ...;
    frame->CurrentABCA.c = ...;
    frame->CurrentAlphaBetaA.alpha = frame->CurrentABCA.a;
    frame->CurrentAlphaBetaA.beta = ...;

    if ((!motor->run_request) || (motor->fault_flags != FOC_FAULT_NONE))
    {
        foc_motor_disable_power_stage(motor);
        return;
    }

    motor_mode = motor->MotorMode;

    /* Angle path: open-loop advance, sensor read, observer update, then select control angle. */
    foc_motor_step_open_loop_angle(&motor->AngleState.OpenLoopAngle,
                                   motor->current_ctrl.sample_period_s);
    observer_ready = foc_motor_update_observer_angle(...);
    if (!foc_motor_choose_control_angle_from_feedback_source(
            motor,
            motor_mode,
            observer_ready,
            frame))
    {
        foc_motor_disable_power_stage(motor);
        return;
    }

    foc_math_park(&frame->CurrentAlphaBetaA,
                  frame->ControlElectricalAngle.electrical_angle_rad,
                  &frame->CurrentDQMeasA);

    /* Reference and PI output stay together so it is clear what drives CurrentDQRefA. */
    frame->CurrentDQRefA = ...;
    pi_voltage_limit_v = ...;
    common_pi_set_limits(...);
    frame->VoltageDQOutV.d = common_pi_run(...);
    frame->VoltageDQOutV.q = common_pi_run(...);

    foc_math_inverse_park(...);
    foc_math_svpwm(...);

    motor->LastVoltageABV = frame->VoltageABOutV;
    motor->TelemetrySnapshot = *frame;

    if (motor->port.pwm_write != 0)
    {
        motor->port.pwm_write(motor->port.user_data, &frame->Duty);
    }
}
```

上面的 `foc_motor_choose_control_angle_from_feedback_source()` 只是示例: 它有明确业务含义，可以抽。像 `frame->CurrentAlphaBetaA.alpha = ...`、`foc_math_park()`、`common_pi_run()` 这类本身已经足够清楚的语句，不需要再包一层名字更虚的函数。`motor->MotorMode` 应由慢速服务根据请求、故障和流程完成状态更新，快环只读取并执行当前模式；快环仍然可以在发现电流、母线电压、角度等快速故障时立即关断功率级。

### 7.3 motor service 目标形态

```c
void foc_motor_service(foc_motor_t *motor)
{
    foc_motor_command_t command;

    while (foc_motor_pop_command(motor, &command))
    {
        foc_motor_apply_command_to_requested_state(motor, &command);
    }

    foc_motor_choose_mode_from_requests_and_faults(motor);
    foc_motor_update_current_or_torque_reference(motor);
    foc_motor_store_finished_identification_result(motor);
}
```

### 7.4 模式接入方式

新增模式或功能时，不要直接在快环中加一个全局 `Enable`，也不要让多个模块同时争夺 `CurrentDQRefA` 或 `VoltageDQOutV`。每个模式先写清楚四件事:

| 问题 | 归属 | 说明 |
|---|---|---|
| 什么时候允许进入 | `foc_motor_service()` / mode task | 检查 run request、fault、offset ready、bus voltage、当前模式 |
| 进入时重置什么 | `foc_motor_service()` / mode task | 重置 PI、observer、计数器、辨识累加器等 |
| 每个 PWM 周期做什么 | `foc_motor_on_current_sample()` | 只放必须跟 ADC/PWM 同步的动作 |
| 什么时候退出 | `foc_motor_service()` / mode task | 根据 Done/Fault/timeout/用户命令切回 idle 或下一个模式 |

快环里适合保留一个直接的 `switch (motor_mode)`，但这个 `switch` 不应该包住整条快环。更合理的是在几个真正分叉的位置使用:

```c
/* Angle source for this mode. */
switch (motor_mode)
{
case FOC_MOTOR_MODE_ROTOR_ALIGN:
case FOC_MOTOR_MODE_PHASE_RESISTANCE:
case FOC_MOTOR_MODE_PHASE_INDUCTANCE:
    frame->ControlElectricalAngle = motor->AngleState.OpenLoopAngle;
    break;

case FOC_MOTOR_MODE_OPEN_LOOP:
case FOC_MOTOR_MODE_CLOSED_LOOP:
    if (!foc_motor_choose_control_angle_from_feedback_source(...))
    {
        foc_motor_disable_power_stage(motor);
        return;
    }
    break;

default:
    foc_motor_disable_power_stage(motor);
    return;
}

/* Output path for this mode. */
switch (motor_mode)
{
case FOC_MOTOR_MODE_ROTOR_ALIGN:
    frame->CurrentDQRefA.d = motor->RotorAlignment.CurrentRefA;
    frame->CurrentDQRefA.q = 0.0f;
    /* Then use the normal current PI path. */
    break;

case FOC_MOTOR_MODE_PHASE_RESISTANCE:
    foc_phase_resistance_measurement_step(...);
    frame->VoltageDQOutV.d = resistance_output.vd_ref_v;
    frame->VoltageDQOutV.q = resistance_output.vq_ref_v;
    /* This mode bypasses current PI because it is measuring V/I. */
    break;

case FOC_MOTOR_MODE_PHASE_INDUCTANCE:
    foc_phase_inductance_measurement_step(...);
    frame->VoltageDQOutV.d = inductance_output.vd_ref_v;
    frame->VoltageDQOutV.q = inductance_output.vq_ref_v;
    /* This mode also bypasses current PI. */
    break;

case FOC_MOTOR_MODE_OPEN_LOOP:
case FOC_MOTOR_MODE_CLOSED_LOOP:
    frame->CurrentDQRefA = motor->FastReference.current_dq_a;
    frame->VoltageDQOutV.d = common_pi_run(...);
    frame->VoltageDQOutV.q = common_pi_run(...);
    break;
}
```

这个写法的重点是: 模式分支只出现在“角度来源”和“输出来源”这两个真正不同的地方。ADC 转电流、Park、inverse Park、SVPWM、PWM write 这些共同主线不要因为模式不同而复制多份。

### 7.5 校准和辨识怎么接

offset 校准、相电阻、相电感这三类流程看起来都叫 calibration，但放置位置不同:

| 流程 | 是否是 motor mode | 快环职责 | 慢速服务职责 |
|---|---|---|---|
| 电流 offset 校准 | 是，或作为上电早期固定阶段 | 累加 ADC raw，完成前保持功率级关闭 | 决定何时重新校准，完成后切到 idle |
| 转子对齐 | 是 | 固定电角度，输出 d 轴电流参考 | 设置对齐电流/时间，结束后切到 open-loop 或 closed-loop |
| 相电阻测量 | 是 | 固定角度，按测量模块输出 `Vd/Vq`，采样电流 | 发起流程，处理 Done/Fault，保存 Rs |
| 相电感测量 | 是 | 固定角度，按测量模块输出脉冲电压，采样电流斜率 | 发起流程，处理 Done/Fault，保存 Ld/Lq |

因此，校准/辨识流程不要在快环里判断“我要不要开始”。快环只回答: 当前已经处于这个模式，本拍要输出什么、采什么、是否发现快速故障。

### 7.6 HFI 怎么接

HFI 不建议一开始就做成独立 motor mode。它更像 sensorless observer 的一种实现方式或增强功能，因为它通常和 closed-loop / startup / low-speed sensorless 叠在一起使用。

建议拆成三层:

1. `foc_observer_run()` 内部决定 HFI 角度估计逻辑。
2. 快环在电压输出后叠加本拍 HFI 注入电压。
3. telemetry task 降频计算和发送 HFI debug 量。

快环中的 HFI 代码应该只保留实时必要部分:

```c
if (motor->Observer.config.type == FOC_OBSERVER_TYPE_HFI)
{
    foc_observer_get_hfi_injection_voltage(&motor->Observer,
                                           frame->ControlElectricalAngle.electrical_angle_rad,
                                           &frame->ObserverInjectionABV);

    frame->VoltageABOutV.alpha += frame->ObserverInjectionABV.alpha;
    frame->VoltageABOutV.beta += frame->ObserverInjectionABV.beta;
}
```

HFI debug 解调、幅值统计、observer-hall 差值这类内容不要散在主控制路径里。如果它们不影响本拍 PWM，就放到 snapshot 之后由 telemetry task 处理；如果确实影响 HFI 角度估计，就放进 observer 模块内部，并通过 observer output 暴露结果。

只有当 HFI 需要一个独立的启动阶段，例如“低速注入定位，完成后切 closed-loop”，才增加类似 `FOC_MOTOR_MODE_HFI_STARTUP` 的模式。否则不要为了 HFI 增加一个大模式分支。

---

## 8. 分阶段改造计划

### Phase 0: 冻结基线

目标: 在动结构前知道当前行为。

任务:

- 记录当前能跑通的模式: idle、offset calibration、open loop、current injection、rotor align、Rs、Ld/Lq。
- 记录当前关键 watch 变量和典型数值范围。
- 记录快环执行时间上限。
- 明确当前 `CurrentDQRefA_q` 是临时调试入口，不能作为长期 API。

验收:

- 有一份 bench checklist。
- 当前代码可以回退到已知状态。

### Phase 1: 快环内部整理，不改变行为

目标: 保持行为不变，先把快环主线整理清楚，不机械切成小 helper。

任务:

- 保留 `foc_motor_on_current_sample()` 中 ADC -> current -> angle -> dq -> PI -> SVPWM -> PWM write 的顺序。
- 删除或合并会覆盖前面结果的临时代码，例如重复写 `CurrentDQRefA`。
- 将长段遥测复制改成 `TelemetrySnapshot = *Frame` 或明确的 snapshot 发布函数。
- 只抽有清楚业务含义的 helper，例如:
  - `foc_motor_disable_power_stage()`
  - `foc_motor_step_open_loop_angle()`
  - `foc_motor_update_observer_angle()`
  - `foc_motor_choose_control_angle_from_feedback_source()`
  - `foc_motor_publish_current_loop_snapshot()`
- 不抽只会复述代码的 helper，例如:
  - `fast_step_begin()`
  - `fast_step_update_currents()`
  - `fast_step_compute_output()`
  - `fast_step_modulate_and_write()`

约束:

- 不改变任何控制参数。
- 不改变判断顺序。
- 不改变 PWM 输出路径。
- 不用抽象函数名掩盖真实控制动作。

验收:

- 编译通过。
- host tests 通过。
- bench 上当前可运行模式行为不变。

### Phase 2: 引入 `foc_motor_mode_t`

目标: 用单一 motor mode 替代多个散落 bool。

任务:

- 新增 motor mode enum。
- 新增 `pMotor->MotorMode` 或 `pMotor->Motor.mode`。
- 建立 mode 优先级:
  1. fault
  2. offset calibration
  3. phase resistance
  4. phase inductance
  5. rotor align
  6. closed loop / open loop
  7. idle
- 快环从 mode 分支，不再重复写三四个 Active 判断。

验收:

- `!RotorAlignActive && !PhaseResistanceActive && !PhaseInductanceActive` 这类组合判断显著减少。
- 每个 mode 的电流参考、电压输出、角度来源清晰可查。

### Phase 3: 清理 reference 生成路径

目标: 消除 `CurrentDQRefA` 多处覆盖。

任务:

- 定义 `foc_fast_reference_t`。
- 将调试 `CurrentDQRefA_q` 替换为显式 current reference command。
- 将 MIT torque/speed/position 输出转换为 `torque_ref` 或 `current_dq_ref`。
- 每拍只允许一个明确代码位置最终写 `Frame->CurrentDQRefA`。

建议规则:

| mode | reference 来源 |
|---|---|
| rotor align | alignment output |
| phase resistance | measurement voltage override |
| phase inductance | measurement voltage override |
| open loop current | `fast_reference.current_dq_a` |
| torque control | torque to iq |
| speed/position control | slow control task 输出 torque/current |

验收:

- 删除或隔离 `CurrentDQRefA_q`。
- MIT 控制结果不再被调试变量覆盖。
- `CurrentDQRefA` 写入点集中。

### Phase 4: 去耦、HFI、debug 显式化

目标: 消除“算了又清零”和 debug 混入主路径。

任务:

- 增加 decoupling enable 配置。
- 区分 raw decouple 和 applied decouple。
- HFI 注入保留实时部分，debug 解调可降频或移到 telemetry。
- observer-hall/open-loop 差值移到 telemetry/debug 计算。

验收:

- 主控制路径中没有临时清零覆盖。
- debug 变量不再影响控制输出。

### Phase 5: 遥测 snapshot 重构

目标: 缩短快环尾部，保证 ISR/task 数据读取一致性。

任务:

- 第一阶段用 `pMotor->TelemetrySnapshot = *Frame;` 替代逐字段复制。
- 第二阶段引入双缓冲 snapshot。
- telemetry task 只读稳定 snapshot，不访问快环内部 frame。

验收:

- 快环尾部遥测代码明显减少。
- FreeRTOS task 读取 snapshot 不需要长时间关中断。

### Phase 6: 辨识和校准流程调度外移

目标: 快环只执行当前拍的注入/采样，不决定整个辨识流程何时开始。

任务:

- `Calibration Task` 或 `Mode Task` 发起 Rs/Ld/Lq 流程。
- 快环在对应 mode 下调用 measurement step。
- measurement Done/Fault 由慢速任务读取并处理。
- 拟合结果保存、参数更新不在快环执行。

验收:

- phase resistance / inductance 的启动停止不依赖直接改 `Enable`。
- 快环不做参数保存。
- 流程状态在 motor mode 中可观察。

### Phase 7: FreeRTOS 接入

目标: 引入任务但不破坏快环确定性。

任务:

- 保持 ADC/TIM ISR 调用 `foc_motor_on_current_sample()`。
- 新增 `FocModeTask` 调用 `foc_motor_service()`。
- 新增 command queue。
- 新增 telemetry task。
- 建立临界区/双缓冲访问规则。

验收:

- 快环最大执行时间不因 FreeRTOS 明显增加。
- command task 不能直接写 PWM、PI 积分器、CurrentLoopFrame。
- telemetry task 不阻塞快环。

### Phase 8: 删除过渡代码

目标: 去掉临时变量和兼容路径。

任务:

- 删除 `test`。
- 删除或迁移 `CurrentDQRefA_q`。
- 删除或迁移 `ObserverMinusHall_rad` / `ObserverMinusOpenLoop_rad`。
- 删除重复 Active bool。
- 删除逐字段 telemetry copy。
- 清理乱码注释，替换为简洁中文或英文注释。

验收:

- `foc_motor_on_current_sample()` 主体长度明显下降。
- 快环只表达控制流水线。
- 调试入口都有明确 API 或 command。

---

## 9. 模式切换规则建议

### 9.1 启动顺序

推荐启动顺序:

```text
BOOT
  -> motor init
  -> current offset calibration
  -> idle, PWM disabled
  -> user run request
  -> optional rotor align
  -> open-loop startup or sensor feedback validation
  -> observer/sensor ready
  -> closed loop
```

### 9.2 校准/辨识开始时机

相电阻、相电感等辨识不应在任意运行状态直接开始。建议条件:

- motor stopped。
- PWM 处于可控但未闭环输出状态。
- fault_flags == none。
- current offset ready。
- bus voltage valid。
- 没有 active closed-loop torque command。

### 9.3 故障优先级

任何 mode 下出现以下情况应立即进入 fault 或 disable:

- 电流采样饱和。
- bus voltage 非法。
- angle invalid。
- observer required but not ready。
- current PI voltage limit invalid。
- hardware fault active。

故障恢复必须由慢速任务或 command 明确触发，快环不自动清 fault。

---

## 10. 测试计划

### 10.1 Host tests

建议新增或保持以下测试:

- motor mode 优先级测试。
- current reference 选择测试。
- torque to iq 限幅测试。
- telemetry snapshot copy 测试。
- command 到 mode 的状态机测试。
- offset calibration 边界测试。

### 10.2 SIL tests

建议使用 SIL 验证:

- open-loop current injection。
- current PI step response。
- torque reference 到 iq reference。
- mode 切换时 PI reset 是否正确。
- fault disable 是否输出 50% duty 或关闭 PWM。

### 10.3 Bench tests

每阶段上板至少验证:

- 上电后 PWM 不误输出。
- offset calibration 完成前 power stage disabled。
- run request false 时 PWM disabled。
- fault 后 PWM disabled。
- 固定 `Iq` 小电流注入方向正确。
- rotor align 电流方向和幅值正确。
- Rs/Ld/Lq 辨识结果与改造前一致。
- closed loop 切换无突变。

---

## 11. 风险和回退策略

### 11.1 主要风险

- mode 切换顺序改变导致 PWM 意外输出。
- PI 积分器 reset 时机改变导致电流突变。
- reference 生成路径改变导致转矩方向或幅值变化。
- ISR/task 数据竞争导致 telemetry 偶发异常。
- FreeRTOS 临界区使用不当导致快环抖动。

### 11.2 回退策略

- 每个 Phase 单独提交。
- Phase 1 只整理主线和明显冗余，不改行为。
- Phase 2 之后保留原有 mode 推导对照一段时间。
- 所有会改变 PWM 输出的改动必须能通过 compile-time flag 临时回退。
- 上板测试先限流、低母线电压、小 `Iq`。

---

## 12. 最小落地顺序

如果只做最必要的一轮，推荐顺序:

1. 整理 `foc_motor_on_current_sample()` 主线，保留顺序化控制流程。
2. 用 `TelemetrySnapshot = *Frame` 缩短尾部。
3. 引入 `foc_motor_mode_t`。
4. 清掉 `CurrentDQRefA_q` 对正式路径的覆盖。
5. 把 MIT/外环 reference 与快环 current reference 分开。
6. 引入 FreeRTOS command/mode/telemetry task。
7. 再处理 calibration task 和双缓冲 snapshot。

这个顺序的好处是: 先降低阅读复杂度，再降低状态复杂度，最后处理 RTOS 并发复杂度。

---

## 13. 完成标准

改造完成后应满足:

- `foc_motor_on_current_sample()` 主流程可以在 100 行以内读完。
- 快环中没有用户命令解析。
- 快环中没有调试变量覆盖正式控制输出。
- motor mode 是显式枚举，不由多个 bool 在各处临时拼出来。
- 每个 mode 的角度来源、参考输入、电压输出路径清晰。
- FreeRTOS task 与 ISR 之间有明确数据所有权。
- telemetry 读取不会破坏快环确定性。
- 故障路径简单、优先级最高、可预测。
