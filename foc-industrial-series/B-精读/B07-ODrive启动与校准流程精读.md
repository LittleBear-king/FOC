# ODrive启动与校准流程逐行源码精读

> **文档目标**：逐行解读ODrive从上电→初始化→电机校准→编码器校准→闭环控制的完整启动流程与状态机源码。
> **源码版本**：ODrive v0.5.x firmware
> **目标MCU**：STM32F405RG @ 168MHz (Cortex-M4F + FPU)
> **控制频率**：8kHz (PWM 48kHz center-aligned)

---

## 目录

- [1. 系统概览与状态机架构](#1-系统概览与状态机架构)
- [2. 上电启动流程详解](#2-上电启动流程详解)
- [3. 状态机核心：run_state_machine_loop逐行解读](#3-状态机核心run_state_machine_loop逐行解读)
- [4. 电机校准(Motor Calibration)逐行精读](#4-电机校准motor-calibration逐行精读)
- [5. 编码器索引搜索(Index Search)](#5-编码器索引搜索index-search)
- [6. 编码器偏移校准(Encoder Offset Calibration)](#6-编码器偏移校准encoder-offset-calibration)
- [7. 校准数据验证与错误处理](#7-校准数据验证与错误处理)
- [8. Lockin Spin机制详解](#8-lockin-spin机制详解)
- [9. 为什么校准对FOC至关重要](#9-为什么校准对foc至关重要)
- [10. 与VESC/MESC/SimpleFOC校准流程对比](#10-与vescmescsimplefoc校准流程对比)
- [11. 完整启动时序图](#11-完整启动时序图)
- [12. 代码逐行注解表格汇总](#12-代码逐行注解表格汇总)

---

## 1. 系统概览与状态机架构

### 1.1 ODrive启动流程总览

ODrive的启动遵循精心设计的五阶段流水线：

`
[上电复位] → [硬件初始化] → [组件配置] → [状态机校准] → [闭环控制]

  bootloader    main()        config_     run_state_    CLOSED_LOOP_
  →startup     →defaultTask   →apply_all  →machine_loop  →CONTROL
`

每个Axis拥有独立的FreeRTOS线程，运行自己的状态机。两个Axis(M0/M1)并行执行校准，互不阻塞。

### 1.2 状态机状态定义

> **文件**: Firmware/odrive-interface.yaml:1523-1580

| 状态枚举 | 数值 | 功能描述 |
|----------|------|---------|
| AXIS_STATE_UNDEFINED | 0 | 空状态，状态机循环中的"继续"信号 |
| AXIS_STATE_IDLE | 1 | 空闲：禁用PWM，定期重试gate driver初始化 |
| AXIS_STATE_STARTUP_SEQUENCE | 2 | 启动序列：根据config.startup_*标志构建任务链 |
| AXIS_STATE_FULL_CALIBRATION_SEQUENCE | 3 | 完整校准序列：电机校准+编码器校准 |
| AXIS_STATE_MOTOR_CALIBRATION | 4 | 电机校准：测量相电阻、相电感 |
| AXIS_STATE_ENCODER_INDEX_SEARCH | 6 | 索引搜索：旋转电机直到编码器Z信号触发 |
| AXIS_STATE_ENCODER_OFFSET_CALIBRATION | 7 | 编码器偏移校准：测量编码器相位与电气相位的偏移 |
| AXIS_STATE_CLOSED_LOOP_CONTROL | 8 | 闭环控制：正常运行模式 |
| AXIS_STATE_LOCKIN_SPIN | 9 | 锁定旋转：开环强制旋转(用于测试/无传感器启动) |
| AXIS_STATE_ENCODER_DIR_FIND | 10 | 编码器方向检测 |
| AXIS_STATE_HOMING | 11 | 归零：驱动到限位开关后设置零点 |
| AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION | 12 | Hall极性校准 |
| AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION | 13 | Hall相位校准 |

### 1.3 AxisConfig启动标志位

> **文件**: Firmware/MotorControl/axis.hpp:69-75

`cpp
struct Config_t {
    bool startup_motor_calibration = false;        // 启动时运行电机校准
    bool startup_encoder_index_search = false;      // 启动时搜索编码器索引
    bool startup_encoder_offset_calibration = false; // 启动时校准编码器偏移
    bool startup_closed_loop_control = false;        // 校准后进入闭环
    bool startup_homing = false;                     // 校准后执行归零
    // ...
};
`

> **关键理解**：所有startup_*标志默认为alse。用户必须通过odrivetool显式设置这些标志才能使能对应的上电自动校准流程。这提供了灵活性——经验丰富的用户可以跳过校准直接使用预存参数(pre_calibrated = true)。

### 1.4 任务链机制(Task Chain)

ODrive不使用传统的switch-case状态机，而是采用**任务链(task_chain_)**模式：

`cpp
// axis.hpp:203
std::array<AxisState, 10> task_chain_ = { AXIS_STATE_UNDEFINED };
AxisState& current_state_ = task_chain_.front();
`

> **工作原理**：
> 1. 用户设置equested_state_为目标序列类型(如AXIS_STATE_STARTUP_SEQUENCE)
> 2. un_state_machine_loop()根据此类型填充	ask_chain_[]数组
> 3. current_state_始终是	ask_chain_[0]的引用，每次成功完成一个状态后执行std::rotate将下一个任务推到front
> 4. 如果某状态失败：清空整个任务链→进入IDLE
> 5. 如果某状态成功：rotate任务链→继续下一个状态

`
task_chain_ = [MOTOR_CAL, IDX_SEARCH, OFFSET_CAL, CLOSED_LOOP, IDLE, UNDEFINED, ...]
               ↑ current_state_(引用task_chain_[0])
成功后rotate:
task_chain_ = [IDX_SEARCH, OFFSET_CAL, CLOSED_LOOP, IDLE, UNDEFINED, UNDEFINED, ...]
               ↑ current_state_
`

---

## 2. 上电启动流程详解

### 2.1 完整启动时序

> **文件**: Firmware/MotorControl/main.cpp:440-590 (defaultTask函数)

ODrive上电后的完整启动流程分为**硬件层**和**应用层**两个阶段：

`
[硬件上电]
    ↓
[Reset Handler] ─→ SystemInit() ─→ 配置时钟树(168MHz)
    ↓
[early_start_checks()] ─→ 检查reboot cookie, 处理DFU
    ↓
[static constructors] ─→ 构造全局对象(ODrive, Axis, Motor, Encoder...)
    ↓
[main()] ─→ 创建defaultTask线程
    ↓
[defaultTask()] ─→ 以下是应用层初始化
    ↓
`

### 2.2 defaultTask()初始化步骤逐行解读

> **文件**: Firmware/MotorControl/main.cpp:440-590

| 步骤 | 代码位置 | 操作 | 说明 |
|------|---------|------|------|
| 1 | L:452-455 | oard_init() | GPIO、TIM、ADC、DMA等外设初始化，DRV8301门极驱动复位 |
| 2 | L:458-459 | config_load_all() | 从NVM Flash读取所有配置(axis/motor/encoder/controller等) |
| 3 | L:462-463 | config_apply_all() | 将加载的配置应用到各组件：设置PLL增益、索引订阅、电流控制增益等 |
| 4 | L:465-466 | motors[i].setup() | 配置DRV8301增益档位：根据equested_current_range自动选择增益(10/20/40/80) |
| 5 | L:468-470 | encoder[i].setup() | 启动TIM编码器模式、设置索引中断、配置SPI(绝对编码器) |
| 6 | L:472-474 | cim_estimator[i].idq_src_.connect_to(...) | 连接ACIM估算器数据路径 |
| 7 | L:477-478 | start_adc_pwm() | 启动TIM1/TIM8 PWM输出，使能ADC触发和中断 |
| 8 | L:486-495 | 等待2秒DC校准收敛 | 轮询motor.current_meas_.has_value()，等待电流传感器DC偏移校准稳定 |
| 9 | L:499-500 | 清除传感器错误 | 清除UNKNOWN_CURRENT_MEASUREMENT错误(启动阶段无电流数据属正常) |
| 10 | L:505-507 | xes[i].start_thread() | 为每个Axis创建FreeRTOS线程，启动状态机 |
| 11 | L:509 | ully_booted = true | 标记系统完全启动，空闲钩子开始记录统计信息 |
| 12 | L:512 | TaskDelete(defaultTaskHandle) | 启动线程自删除，释放栈空间 |

### 2.3 启动时序的精细设计

> **关键理解1：DC校准等待(步骤8)**
>
> 电流传感器DC偏移校准需要约7.5 * dc_calib_tau秒才能稳定。
> 代码在进入状态机前等待最多2秒：
> `cpp
> // main.cpp:565-573
> for (size_t i = 0; i < 2000; ++i) {
>     bool motors_ready = std::all_of(axes.begin(), axes.end(), [](auto& axis) {
>         return axis.motor_.current_meas_.has_value();
>     });
>     if (motors_ready) break;
>     osDelay(1);
> }
> `
> 这个等待确保电机校准时使用的电流测量已经过DC偏移校正。

> **关键理解2：Gate Driver反复初始化(步骤4)**
>
> 如果DRV8301芯片未上电(电源分两级)，motor.setup()会失败但不会阻塞启动。
> IDLE状态的循环会周期性重试初始化：
> `cpp
> // axis.cpp:443-452
> bool Axis::run_idle_loop() {
>     while (requested_state_ == AXIS_STATE_UNDEFINED) {
>         motor_.setup();   // 每次循环尝试重新初始化gate driver
>         osDelay(1);
>     }
> }
> `
> 这允许ODrive先启动通信(USB/CAN)，然后等待电机电源就绪。

> **关键理解3：config.load_encoder_axis的默认值**
>
> `cpp
> // axis.cpp:133 (config_clear_all中)
> axes[i].controller_.config_.load_encoder_axis = i;
> `
> 每个Axis默认使用自己的编码器(Axis0→Encoder0, Axis1→Encoder1)。
> 但可以配置为使用另一个轴的编码器(例如用于电子齿轮/随动)。

---

## 3. 状态机核心：run_state_machine_loop逐行解读

### 3.1 主循环架构

> **文件**: Firmware/MotorControl/axis.cpp:455-602

`cpp
// @brief 无限循环执行校准和主控制循环的状态机
void Axis::run_state_machine_loop() {
    for (;;) {
        // === 阶段1：任务链构建 ===
        if (requested_state_ != AXIS_STATE_UNDEFINED) {
            size_t pos = 0;
            if (requested_state_ == AXIS_STATE_STARTUP_SEQUENCE) {
                // 根据config.startup_*标志构建任务链
                if (config_.startup_motor_calibration)
                    task_chain_[pos++] = AXIS_STATE_MOTOR_CALIBRATION;
                if (config_.startup_encoder_index_search && encoder_.config_.use_index)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_INDEX_SEARCH;
                if (config_.startup_encoder_offset_calibration)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_OFFSET_CALIBRATION;
                if (config_.startup_homing)
                    task_chain_[pos++] = AXIS_STATE_HOMING;
                if (config_.startup_closed_loop_control)
                    task_chain_[pos++] = AXIS_STATE_CLOSED_LOOP_CONTROL;
                task_chain_[pos++] = AXIS_STATE_IDLE;
            } else if (requested_state_ == AXIS_STATE_FULL_CALIBRATION_SEQUENCE) {
                // 完整校准序列：电机校准 + Hall极性 + 索引搜索 + 偏移校准
                task_chain_[pos++] = AXIS_STATE_MOTOR_CALIBRATION;
                if (encoder_.config_.mode == MODE_HALL)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION;
                if (encoder_.config_.use_index)
                    task_chain_[pos++] = AXIS_STATE_ENCODER_INDEX_SEARCH;
                task_chain_[pos++] = AXIS_STATE_ENCODER_OFFSET_CALIBRATION;
                task_chain_[pos++] = AXIS_STATE_IDLE;
            } else if (requested_state_ != AXIS_STATE_UNDEFINED) {
                // 单状态请求
                task_chain_[pos++] = requested_state_;
                task_chain_[pos++] = AXIS_STATE_IDLE;
            }
            task_chain_[pos++] = AXIS_STATE_UNDEFINED; // 终止标记
            requested_state_ = AXIS_STATE_UNDEFINED;
            error_ &= ~ERROR_INVALID_STATE; // 自动清除无效状态错误
        }

        // === 阶段2：执行当前状态 ===
        bool status;
        switch (current_state_) {
            case AXIS_STATE_MOTOR_CALIBRATION:
                status = motor_.run_calibration();     break;
            case AXIS_STATE_ENCODER_INDEX_SEARCH:
                if (!motor_.is_calibrated_) goto invalid_state_label;
                status = encoder_.run_index_search();  break;
            case AXIS_STATE_ENCODER_OFFSET_CALIBRATION:
                if (!motor_.is_calibrated_) goto invalid_state_label;
                status = encoder_.run_offset_calibration(); break;
            case AXIS_STATE_CLOSED_LOOP_CONTROL:
                if (!motor_.is_calibrated_ || 
                    (encoder_.config_.direction==0 && !config_.enable_sensorless_mode))
                    goto invalid_state_label;
                watchdog_feed();
                status = run_closed_loop_control_loop(); break;
            case AXIS_STATE_IDLE:
                run_idle_loop(); status = true; break;
            // ...
            default:
            invalid_state_label:
                error_ |= ERROR_INVALID_STATE;
                status = false;
                break;
        }

        // === 阶段3：状态推进 ===
        if (!status) {
            // 失败：清空任务链，进入IDLE
            std::fill(task_chain_.begin(), task_chain_.end(), AXIS_STATE_UNDEFINED);
            current_state_ = AXIS_STATE_IDLE;
        } else {
            // 成功：rotate任务链，下一个任务到front
            std::rotate(task_chain_.begin(), task_chain_.begin() + 1, task_chain_.end());
            task_chain_.back() = AXIS_STATE_UNDEFINED;
        }
    }
}
`

### 3.2 关键设计分析

| 设计元素 | 机制 | 目的 |
|---------|------|------|
| equested_state_ | 外部可写(通过CAN/USB/ASCII) | 允许host动态请求状态转换 |
| 	ask_chain_[] | 基于startup_*标志的条件填充 | 灵活组合校准步骤，适应不同硬件配置 |
| goto invalid_state_label | 前置条件检查失败→统一错误出口 | 确保只有满足前置条件的状态才能执行 |
| std::rotate | 环形推进任务链 | O(1)时间复杂度，无内存分配 |
| watchdog_feed() | 闭环控制前喂狗 | 只有成功进入闭环后才启动看门狗 |
| motor_.is_calibrated_ | 检查标志位 | 防止未校准电机直接进入闭环 |

### 3.3 STARTUP_SEQUENCE vs FULL_CALIBRATION_SEQUENCE

| 特性 | STARTUP_SEQUENCE | FULL_CALIBRATION_SEQUENCE |
|------|-----------------|--------------------------|
| 触发方式 | 上电默认(equested_state_初始值) | 用户通过协议显式设置 |
| 任务组成 | 由config.startup_*标志决定 | 固定序列：Motor→Hall→Idx→Offset |
| 灵活性 | 用户可选择性跳过校准 | 始终执行完整校准 |
| 典型用途 | 日常启动：快速进入闭环 | 首次设置/更换电机后 |
| Hall校准 | 不包含 | 包含(Hall极性+Hall相位) |

---

## 4. 电机校准(Motor Calibration)逐行精读

### 4.1 校准入口与流程

> **文件**: Firmware/MotorControl/motor.cpp:493-511

`cpp
bool Motor::run_calibration() {
    float R_calib_max_voltage = config_.resistance_calib_max_voltage;
    if (config_.motor_type == MOTOR_TYPE_HIGH_CURRENT
        || config_.motor_type == MOTOR_TYPE_ACIM) {
        if (!measure_phase_resistance(config_.calibration_current, R_calib_max_voltage))
            return false;          // ①相电阻测量
        if (!measure_phase_inductance(R_calib_max_voltage))
            return false;          // ②相电感测量
    } else if (config_.motor_type == MOTOR_TYPE_GIMBAL) {
        // 云台电机无需校准
    } else {
        return false;
    }
    update_current_controller_gains();   // ③更新PI增益
    is_calibrated_ = true;               // ④设置校准完成标志
    return true;
}
`

> **逐行解读**：
> - ① **measure_phase_resistance()**：对电机施加固定电流，测量稳态电压，计算R=V/I
> - ② **measure_phase_inductance()**：对电机施加正负交替电压方波，测量电流纹波，计算L=V/(di/dt)
> - ③ **update_current_controller_gains()**：用新测得的R和L重新计算PI增益：
>   - p_gain = bandwidth * L
>   - plant_pole = R / L
>   - PI零点置于电机极点处 → 极点-零点对消
> - ④ 只适用于MOTOR_TYPE_HIGH_CURRENT和MOTOR_TYPE_ACIM，云台电机(电压控制)无需校准

### 4.2 相电阻测量(measure_phase_resistance)

> **文件**: Firmware/MotorControl/motor.cpp:416-454

#### 4.2.1 控制律：ResistanceMeasurementControlLaw

`cpp
// motor.cpp:18-79
struct ResistanceMeasurementControlLaw : AlphaBetaFrameController {
    const float kI = 1.0f;           // 积分增益 [(V/s)/A]
    float max_voltage_;              // 最大输出电压限制 [V]
    float target_current_;           // 目标电流 [A]
    float test_voltage_ = 0.0f;      // 当前测试电压(积分器输出) [V]
    float actual_current_ = 0.0f;    // 实际测量的Iα电流 [A]
    float I_beta_ = 0.0f;            // 低通滤波后的Iβ [A](用于相间平衡检测)

    // 每个控制周期(125μs)调用一次
    Error on_measurement(optional<float> vbus, optional<float2D> Iαβ, uint32_t ts) {
        if (Iαβ.has_value()) {
            actual_current_ = Iαβ->first;     // 取Iα分量
            // 积分控制器：test_voltage += kI * dt * (target - actual)
            test_voltage_ += (kI * current_meas_period) * (target_current_ - actual_current_);
            // 低通滤波Iβ用于相间平衡检测
            I_beta_ += (kIBetaFilt * current_meas_period) * (Iαβ->second - I_beta_);
        } else {
            actual_current_ = 0.0f;   // 无电流数据时重置
            test_voltage_ = 0.0f;
        }
        if (abs(test_voltage_) > max_voltage_) {
            test_voltage_ = NAN;      // 超压→报错
            return ERROR_PHASE_RESISTANCE_OUT_OF_RANGE;
        } else if (!vbus.has_value()) {
            return ERROR_UNKNOWN_VBUS_VOLTAGE;
        } else {
            float vfactor = 1.0f / ((2.0f/3.0f) * *vbus);
            test_mod_ = test_voltage_ * vfactor;  // 转换为调制指数
            return ERROR_NONE;
        }
    }

    // 每个PWM更新周期调用
    Error get_alpha_beta_output(uint32_t ts, optional<float2D>* mod_αβ, optional<float>* ibus) {
        if (!test_mod_.has_value()) return ERROR_CONTROLLER_INITIALIZING;
        *mod_αβ = {*test_mod_, 0.0f};   // 仅施加α轴电压(Iβ=0)
        *ibus = *test_mod_ * actual_current_;
        return ERROR_NONE;
    }

    float get_resistance() { return test_voltage_ / target_current_; }
};
`

> **逐行解读 - 电阻测量数学原理**：
>
> **原理**：在α轴施加直流电压，β轴电压为0。稳态时电机等效为纯电阻(Vα = Iα × R)。
> 积分控制器自动调节Vα使Iα=target_current_，稳态电压÷目标电流=相电阻。
>
> 1. **kI = 1.0f**：积分增益1 [(V/s)/A]。在125μs周期下每步增量 = 1.0 × 125e-6 = 0.000125 V/A_error
> 2. **纯积分控制**：无比例项，仅积分。因为是直流信号，积分器自然收敛到稳态
> 3. **I_beta_低通滤波**：监测β轴电流响应。理想电机在纯α轴电压下Iβ=0，显著Iβ说明：
>    - 三相不平衡(Ra≠Rb≠Rc)
>    - 接线错误(缺相)
>    - 电机故障(匝间短路)
> 4. **超压保护**：积分器输出超过max_voltage_(默认2V)→NaN→ERROR_PHASE_RESISTANCE_OUT_OF_RANGE
>    这是为了防止高电阻电机(如小功率电机)施加过大电压导致过流
> 5. **调制指数转换**：factor = 1 / (2/3 * Vbus)，将电压转换为SVPWM调制比
>    - 例如：Vbus=24V, test_voltage=2V → test_mod = 2/(0.667*24) = 0.125

#### 4.2.2 测量执行函数

`cpp
bool Motor::measure_phase_resistance(float test_current, float max_voltage) {
    ResistanceMeasurementControlLaw control_law;
    control_law.target_current_ = test_current;   // 目标电流(默认10A)
    control_law.max_voltage_ = max_voltage;       // 最大电压(默认2V)

    arm(&control_law);  // 使能PWM，启动测量控制律

    // 运行3000次控制迭代(3000 × 125μs = 375ms)
    for (size_t i = 0; i < 3000; ++i) {
        if (!(axis_->requested_state_ == AXIS_STATE_UNDEFINED && is_armed_))
            break;  // 外部取消或故障→退出
        osDelay(1);
    }
    bool success = is_armed_;
    disarm();  // 关闭PWM

    config_.phase_resistance = control_law.get_resistance();  // R = V/I
    if (is_nan(config_.phase_resistance)) {
        disarm_with_error(ERROR_PHASE_RESISTANCE_OUT_OF_RANGE);
        success = false;
    }
    // 检查Iβ平衡：Iβ/target_current > 20% → 不平衡
    float I_beta = control_law.get_Ibeta();
    if (is_nan(I_beta) || (abs(I_beta) / test_current) > 0.2f) {
        disarm_with_error(ERROR_UNBALANCED_PHASES);
        success = false;
    }
    return success;
}
`

> **逐行解读**：
> 1. **rm(&control_law)**：使能PWM输出。控制律被注册为每125μs执行一次的回调
> 2. **3000次迭代(~375ms)**：给积分器足够时间收敛。对于典型电机(L≈100μH, R≈0.1Ω)，
>    电流环时间常数τ=L/R=1ms，375ms远大于5τ，确保完全稳定
> 3. **config_.phase_resistance = control_law.get_resistance()**：直接写入配置结构体
> 4. **不平衡检测**：Iβ/Iα > 20%视为相间不平衡，典型原因：
>    - 一相接线松动(接触电阻大)
>    - 电机内部匝间短路
>    - 采样电阻或运放增益不一致

---

### 4.3 相电感测量(measure_phase_inductance)

> **文件**: Firmware/MotorControl/motor.cpp:457-487

#### 4.3.1 控制律：InductanceMeasurementControlLaw

`cpp
// motor.cpp:88-148
struct InductanceMeasurementControlLaw : AlphaBetaFrameController {
    float test_voltage_ = 0.0f;      // 测试电压幅值 [V]
    bool attached_ = false;          // 是否已开始采集数据
    uint32_t start_timestamp_ = 0;   // 开始时间戳
    float last_Ialpha_ = NAN;        // 上一周期的Iα [A]
    uint32_t last_input_timestamp_ = 0;
    float deltaI_ = 0.0f;           // 累积电流变化量 [A]

    // 每个控制周期调用：采集电流数据
    Error on_measurement(optional<float> vbus, optional<float2D> Iαβ, uint32_t ts) {
        if (!Iαβ.has_value()) return ERROR_UNKNOWN_CURRENT_MEASUREMENT;
        float Ialpha = Iαβ->first;
        if (attached_) {
            float sign = test_voltage_ >= 0.0f ? 1.0f : -1.0f;
            // deltaI累积：电压极性翻转时累加电流差
            deltaI_ += -sign * (Ialpha - last_Ialpha_);
            // 例如：V+时I从-1A→+5A, ΔI = -(+1)*(5-(-1)) = -6A →累积到deltaI_
            //      V-时I从+5A→-2A, ΔI = -(-1)*(-2-5) = -7A →累积到deltaI_
        } else {
            start_timestamp_ = ts;   // 记录测量开始时间
            attached_ = true;
        }
        last_Ialpha_ = Ialpha;
        last_input_timestamp_ = ts;
        return ERROR_NONE;
    }

    // 每个PWM更新周期调用：翻转电压极性
    Error get_alpha_beta_output(uint32_t ts, optional<float2D>* mod_αβ, optional<float>* ibus) {
        test_voltage_ *= -1.0f;  // 每次PWM更新翻转一次极性
        float vfactor = 1.0f / ((2.0f/3.0f) * vbus_voltage);
        *mod_αβ = {test_voltage_ * vfactor, 0.0f};
        *ibus = 0.0f;
        return ERROR_NONE;
    }

    float get_inductance() {
        float dt = (float)(last_input_timestamp_ - start_timestamp_) / TIM_1_8_CLOCK_HZ;
        return abs(test_voltage_) / (deltaI_ / dt);  // L = V / (dI/dt)
    }
};
`

> **逐行解读 - 电感测量数学原理**：
>
> **原理**：利用电感的基本方程 **V = L × di/dt**。通过施加交替翻转的方波电压，
> 测量电流纹波的峰峰值，计算L = |V| × Δt / ΔI。
>
> `
> 电压方波:  +V ───┐     ┌───┐     ┌───
>                   │     │   │     │
>           0 ──────┼─────┼───┼─────┼──
>                   │     │   │     │
>          -V ──────┘     └───┘     └───
>
> 电流响应:        ┌─────┐     ┌─────┐
>            ──────┘     └─────┘     └───
>                  ←─ ΔI ─→
>                  ←─── Δt ───→ (一个半周期)
>
> L = V × Δt / ΔI
> `
>
> 1. **	est_voltage_ *= -1.0f**：每个PWM更新周期(125μs)翻转一次电压极性，
>    产生方波激励。频率 = 1/(2×125μs) = 4kHz
> 2. **deltaI_ += -sign * (Ialpha - last_Ialpha_)**：
>    - sign表示当前半周期的电压极性(+1或-1)
>    - 乘-sign将下降沿也转换为正值累加
>    - 例如V+半周期I从-3A升到+4A, ΔI=7A(正值)
>    - V-半周期I从+4A降到-2A, ΔI=-(-1)×(-6)=+6(也正值)
>    - deltaI_最终=13A(两个半周期之和，用于降噪)
> 3. **dt计算**：测量总持续时间(HCLK ticks转秒)，@168MHz不溢出可达19秒
> 4. **#define注释的重要提示**：离散化误差在电流环的离散化中会**反向抵消**，
>    因此不需要额外的时间步长校正

#### 4.3.2 测量执行函数

`cpp
bool Motor::measure_phase_inductance(float test_voltage) {
    InductanceMeasurementControlLaw control_law;
    control_law.test_voltage_ = test_voltage;  // = resistance_calib_max_voltage(默认2V)

    arm(&control_law);

    // 运行1250次控制迭代(1250 × 125μs ≈ 156ms)
    for (size_t i = 0; i < 1250; ++i) {
        if (!(axis_->requested_state_ == AXIS_STATE_UNDEFINED && is_armed_))
            break;
        osDelay(1);
    }
    bool success = is_armed_;
    disarm();

    config_.phase_inductance = control_law.get_inductance();

    // 合理性检查：2μH < L < 4mH
    if (!(config_.phase_inductance >= 2e-6f && config_.phase_inductance <= 4000e-6f)) {
        error_ |= ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE;
        success = false;
    }
    return success;
}
`

> **逐行解读**：
> 1. **1250次迭代(~156ms)**：在4kHz方波下≈625个完整周期
> 2. **电感范围检查**：
>    - **下限2μH**：低于此值可能是短路或测量错误
>    - **上限4mH**：高于此值说明电机电感极大(如大功率直驱电机)
>    - 典型无刷电机：10~500μH(相-相)

### 4.4 PI增益计算(update_current_controller_gains)

> **文件**: Firmware/MotorControl/motor.cpp:297-302

`cpp
void Motor::update_current_controller_gains() {
    float p_gain = config_.current_control_bandwidth * config_.phase_inductance;
    float plant_pole = config_.phase_resistance / config_.phase_inductance;
    current_control_.pi_gains_ = {p_gain, plant_pole * p_gain};
    //                            Kp     Ki
}
`

> **逐行解读 - PI参数整定理论**：
>
> 电机电气模型是一阶RL环节：**G(s) = 1/(Ls + R)**
>
> PI控制器形式：**C(s) = Kp + Ki/s**
>
> 采用**极点-零点对消**策略：
> - PI零点置于电机极点处：**Ki/Kp = R/L**（即plant_pole）
> - 开环传递函数：**C(s)G(s) = (Kp/L) × 1/s**（纯积分器！）
> - 闭环带宽：**ωb = Kp/L** → **Kp = ωb × L = bandwidth × L**
> - Ki = plant_pole × Kp = (R/L) × Kp
>
> **实例计算**：
> - 电机: L=100μH, R=0.1Ω, 目标带宽=1000 rad/s
> - Kp = 1000 × 100e-6 = **0.1 V/A**
> - Ki = (0.1/100e-6) × 0.1 = **100 V/(A·s)**
> - 验证：Ki/Kp = 100/0.1 = 1000 = R/L = 0.1/100e-6 = 1000 ✓

---

## 5. 编码器索引搜索(Index Search)

### 5.1 索引搜索的目的

增量编码器提供三路信号：A、B(正交脉冲)和Z(索引脉冲，每圈一次)。
A/B信号提供相对位置，但不知道绝对零点。Z脉冲提供了**唯一的绝对参考点**。

索引搜索的目标：旋转电机直到编码器Z脉冲触发，从此以该位置为电气零点。

### 5.2 run_index_search()逐行解读

> **文件**: Firmware/MotorControl/encoder.cpp:174-181

`cpp
bool Encoder::run_index_search() {
    config_.use_index = true;        // ①强制使能索引使用
    index_found_ = false;            // ②复位索引发现标志
    set_idx_subscribe();             // ③订阅索引GPIO中断

    // ④运行lockin spin搜索索引
    bool success = axis_->run_lockin_spin(axis_->config_.calibration_lockin, false);
    return success;
}
`

> **逐行解读**：
> 1. **config_.use_index = true**：即使用户未设置，索引搜索期间强制使能
> 2. **index_found_ = false**：重置标志，等待Z脉冲
> 3. **set_idx_subscribe()**：注册索引GPIO的上升沿中断回调enc_index_cb
> 4. **un_lockin_spin()**：使用校准专用lockin参数旋转电机
>    - inish_on_enc_idx = true：一旦索引触发，立即停止旋转
>    - inish_on_distance = true：如果转了100圈仍未找到索引，也停止(防止无索引编码器卡住)

### 5.3 索引中断回调 enc_index_cb()

> **文件**: Firmware/MotorControl/encoder.cpp:87-108

`cpp
void Encoder::enc_index_cb() {
    if (config_.use_index) {
        set_circular_count(0, false);       // ①CPR计数归零
        if (config_.use_index_offset)
            set_linear_count((int32_t)(config_.index_offset * config_.cpr));  // ②应用索引偏移
        if (config_.pre_calibrated) {
            is_ready_ = true;                // ③预校准模式：立即就绪
            if(axis_->controller_.config_.anticogging.pre_calibrated)
                axis_->controller_.anticogging_valid_ = true;
        } else {
            is_ready_ = false;               // ④非预校准：需要再做偏移校准
        }
        index_found_ = true;                 // ⑤标记索引已找到
    }
    index_gpio_.unsubscribe();               // ⑥关闭索引中断(仅需触发一次)
}
`

> **逐行解读 - 索引对齐机制**：
>
> 1. **set_circular_count(0, false)**：将CPR环形计数器归零，此后编码器位置以Z脉冲为0参考
> 2. **set_linear_count(index_offset * cpr)**：如果用户设置了索引偏移(例如因机械安装导致Z脉冲不在期望位置)，
>    则在此处应用偏移量
> 3. **预校准路径**：如果pre_calibrated=true(偏移量已存储在config中)，找到索引后编码器立即可用
> 4. **非预校准路径**：is_ready_保持false，之后必须运行un_offset_calibration()测量偏移量
> 5. **unsubscribe()**：索引中断只触发一次就够了，释放GPIO中断资源

### 5.4 索引搜索中的延迟订阅设计

> **文件**: Firmware/MotorControl/axis.cpp:233-238

`cpp
// run_lockin_spin()内部
if (reached_target_vel && !encoder_.index_found_ && !subscribed_to_idx_once) {
    encoder_.set_idx_subscribe(true);   // 达到目标速度后才使能索引中断
    subscribed_to_idx_once = true;
}
`

> **关键设计**：索引搜索先加速到目标速度，**达到速度后才使能索引中断**。
> 原因：防止在加速阶段从错误方向触碰到索引(编码器Z脉冲通常有宽度，
> 低速时可能在一个脉冲上停留过久导致误触发)。

---

## 6. 编码器偏移校准(Encoder Offset Calibration)

### 6.1 偏移校准的物理意义

编码器的0位置与电机转子的电气0度(d轴)之间存在一个**固定偏移角**(因机械安装导致)。
FOC需要将编码器读数转换为电气角度来执行Park/逆Park变换。
偏移校准的目标：测量phase_offset = encoder_count_at_electrical_zero - encoder_count_at_Z_pulse。

`
        编码器Z脉冲位置(机械固定)
        │
        │←── phase_offset ──→│
        │                     │
        ▼                     ▼
    [编码器零点]          [转子d轴电气零点]
                          (电机A相通正电流时转子对齐位置)
`

### 6.2 两种偏移校准方法

ODrive支持两种编码器偏移校准方法：

| 方法 | 函数 | 原理 | 适用场景 |
|------|------|------|---------|
| **方法1：锁定转子法** | calib_enc_offset() | 施加固定电流矢量锁定转子，直接读取编码器值 | 仅增量编码器(声明但当前未实现调用) |
| **方法2：旋转扫描法** | un_offset_calibration() | 正反向旋转电机，通过平均化消除摩擦力影响 | **实际使用的方法**，适用于所有编码器类型 |

> **方法1**(calib_enc_offset)在encoder.hpp:73声明，但在当前源码中未找到其调用位置。
> ODrive实际使用的是**方法2：旋转扫描法**，这是更准确的方法。

### 6.3 run_offset_calibration()逐行精读

> **文件**: Firmware/MotorControl/encoder.cpp:328-463

`cpp
bool Encoder::run_offset_calibration() {
    const float start_lock_duration = 1.0f;  // 初始锁定时间

    // === 阶段1：前置条件检查 ===
    if (config_.use_index && !index_found_) {
        set_error(ERROR_INDEX_NOT_FOUND_YET);
        return false;      // ①使用索引但未找到→错误
    }
    if (config_.mode == MODE_HALL && !config_.hall_polarity_calibrated) {
        set_error(ERROR_HALL_NOT_CALIBRATED_YET);
        return false;      // ②Hall编码器需要先做极性校准
    }

    shadow_count_ = count_in_cpr_;  // ③同步shadow和circular计数器

    // === 阶段2：配置OpenLoopController ===
    CRITICAL_SECTION() {
        // 重置开环控制器状态
        axis_->open_loop_controller_.Idq_setpoint_ = {0.0f, 0.0f};
        axis_->open_loop_controller_.Vdq_setpoint_ = {0.0f, 0.0f};
        axis_->open_loop_controller_.phase_ = 0.0f;
        axis_->open_loop_controller_.phase_vel_ = 0.0f;

        // 电流斜坡速率 = calib_current / start_lock_duration * 2
        float max_current_ramp = axis_->motor_.config_.calibration_current
                                 / start_lock_duration * 2.0f;
        axis_->open_loop_controller_.max_current_ramp_ = max_current_ramp;
        axis_->open_loop_controller_.target_current_ = calib_current;  // ④施加校准电流
        axis_->open_loop_controller_.target_vel_ = 0.0f;  // 先不旋转

        // 初始相位 = -scan_distance/2 (从负方向起始)
        axis_->open_loop_controller_.phase_ =
            wrap_pm_pi(0 - config_.calib_scan_distance / 2.0f);

        // ⑤连接数据路径
        motor_.current_control_.phase_src_.connect_to(&open_loop_controller_.phase_);
        motor_.current_control_.Idq_setpoint_src_.connect_to(&open_loop_controller_.Idq_setpoint_);
        // ...
    }
    wait_for_control_iteration();

    // === 阶段3：锁定转子 ===
    motor_.arm(&motor_.current_control_);

    // ⑥在初始位置锁定1秒，等待转子稳定
    for (size_t i = 0; i < (size_t)(start_lock_duration * 1000.0f); ++i) {
        if (!motor_.is_armed_) return false;
        if (axis_->requested_state_ != AXIS_STATE_UNDEFINED) {
            motor_.disarm();
            return false;
        }
        osDelay(1);
    }

    // === 阶段4：正向扫描 ===
    int32_t init_enc_val = shadow_count_;  // ⑦记录起始编码器值
    uint32_t num_steps = 0;
    int64_t encvaluesum = 0;              // ⑧编码器值累加器(用于平均)

    CRITICAL_SECTION() {
        axis_->open_loop_controller_.target_vel_ = config_.calib_scan_omega;
        axis_->open_loop_controller_.total_distance_ = 0.0f;
    }

    // ⑨正向扫描：以calib_scan_omega速度旋转calib_scan_distance弧度
    while (axis_->requested_state_ == AXIS_STATE_UNDEFINED && motor_.is_armed_) {
        bool reached_dist =
            open_loop_controller_.total_distance_.any().value_or(-INFINITY)
            >= config_.calib_scan_distance;
        if (reached_dist) break;
        encvaluesum += shadow_count_;  // 累加编码器值(用于后续平均)
        num_steps++;
        osDelay(1);
    }

    // === 阶段5：方向与CPR验证 ===
    // ⑩检测编码器方向
    if (shadow_count_ > init_enc_val + 8) {
        config_.direction = 1;   // 电机与编码器同向
    } else if (shadow_count_ < init_enc_val - 8) {
        config_.direction = -1;  // 反向
    } else {
        set_error(ERROR_NO_RESPONSE);  // 编码器无响应
        motor_.disarm();
        return false;
    }

    // ⑪验证CPR与极对数
    float elec_rad_per_enc = pole_pairs * 2*PI * (1.0f / cpr);
    float expected_delta = calib_scan_distance / elec_rad_per_enc;
    calib_scan_response_ = abs(shadow_count_ - init_enc_val);
    if (abs(calib_scan_response_ - expected_delta) / expected_delta > config_.calib_range) {
        set_error(ERROR_CPR_POLEPAIRS_MISMATCH);
        // 例如：用户设pole_pairs=7但实际是14极对→CPR/PolePair不匹配
        motor_.disarm();
        return false;
    }

    // === 阶段6：反向扫描 ===
    CRITICAL_SECTION() {
        axis_->open_loop_controller_.target_vel_ = -config_.calib_scan_omega;
    }

    // ⑫反向扫描：以相同速度反向旋转
    while (axis_->requested_state_ == AXIS_STATE_UNDEFINED && motor_.is_armed_) {
        bool reached_dist =
            open_loop_controller_.total_distance_.any().value_or(INFINITY) <= 0.0f;
        if (reached_dist) break;
        encvaluesum += shadow_count_;
        num_steps++;
        osDelay(1);
    }

    if (!motor_.is_armed_) return false;
    motor_.disarm();

    // === 阶段7：计算偏移量 ===
    // ⑬平均编码器值 = 电气零点的编码器位置
    config_.phase_offset = encvaluesum / num_steps;
    int32_t residual = encvaluesum - ((int64_t)phase_offset * (int64_t)num_steps);
    config_.phase_offset_float = (float)residual / (float)num_steps + 0.5f;
    // +0.5f用于中心对齐：使状态在编码器计数中心

    is_ready_ = true;  // ⑭编码器就绪！
    return true;
}
`

> **逐行解读 - 偏移校准核心算法**：
>
> **为什么正反向扫描？**
> 单方向旋转时，摩擦力矩导致电流矢量超前于转子一个小角度(负载角)。
> 正反向扫描后平均，摩擦力引起的负载角在两次扫描中符号相反，平均后抵消。
>
> `
> 正向扫描：θ_encoder_forward  = θ_electrical + θ_offset + θ_load
> 反向扫描：θ_encoder_backward = θ_electrical + θ_offset - θ_load
> 平均：    (forward + backward)/2 = θ_electrical + θ_offset  ← 负载角抵消！
> `
>
> **参数详解**：
> - calib_scan_distance = 16π rad(默认)：扫描8个电气周期，足够平均化
> - calib_scan_omega = 4π rad/s(默认)：慢速扫描，减小动态效应
> - calib_range = 0.02(默认)：CPR验证误差允许±2%
> - start_lock_duration = 1.0s：确保转子在初始位置完全稳定

---

## 7. 校准数据验证与错误处理

### 7.1 多层错误传播机制

ODrive的错误处理采用**分层累加(OR)**机制，子组件错误自动向上传播：

`
Motor::error_  ──OR──→  Axis::error_  ──OR──→  ODrive::error_
Encoder::error_ ──OR──→                   any_error()检查整棵树
Controller::error_─OR──→
Sensorless::error_─OR──→
`

`cpp
// motor.cpp:340-345
void Motor::disarm_with_error(Motor::Error error) {
    error_ |= error;                        // 设置Motor层错误
    axis_->error_ |= Axis::ERROR_MOTOR_FAILED;  // 向上传播
    disarm();                               // 立即关断PWM
}

// encoder.cpp:69-73
void Encoder::set_error(Error error) {
    vel_estimate_valid_ = false;            // 速度估计失效
    pos_estimate_valid_ = false;            // 位置估计失效
    error_ |= error;
    axis_->error_ |= Axis::ERROR_ENCODER_FAILED;  // 向上传播
}
`

### 7.2 校准过程中的错误类型

> **文件**: utogen/interfaces.hpp (YAML生成)

| 错误码 | 触发条件 | 检测位置 | 后果 |
|--------|---------|---------|------|
| ERROR_PHASE_RESISTANCE_OUT_OF_RANGE | 积分器电压 > max_voltage | ResistanceMeasurementControlLaw::on_measurement() | 校准失败→进入IDLE |
| ERROR_PHASE_INDUCTANCE_OUT_OF_RANGE | L ∉ [2μH, 4mH] | measure_phase_inductance() | 校准失败→进入IDLE |
| ERROR_UNBALANCED_PHASES | \|Iβ\|/Iα > 20% | measure_phase_resistance() | 校准失败→进入IDLE |
| ERROR_NO_RESPONSE | 编码器count变化\<8 | un_offset_calibration() | 编码器无响应，可能断线 |
| ERROR_CPR_POLEPAIRS_MISMATCH | abs(实测-预期)/预期 > calib_range | un_offset_calibration() | CPR或极对数配置错误 |
| ERROR_INDEX_NOT_FOUND_YET | use_index=true但index_found_=false | un_offset_calibration() | 需先执行index search |
| ERROR_HALL_NOT_CALIBRATED_YET | Hall模式但未校准极性 | un_offset_calibration() | 需先执行Hall极性校准 |
| ERROR_ILLEGAL_HALL_STATE | Hall状态出现000或111 | un_hall_polarity_calibration() | 检测到非法Hall组合 |
| ERROR_INVALID_STATE | 当前状态不满足前置条件 | un_state_machine_loop() | 强制进入IDLE |
| ERROR_CURRENT_SENSE_SATURATION | ADC值超出线性范围 | phase_current_from_adcval() | 电流测量不可靠 |

### 7.3 校准失败后的恢复路径

`
[校准失败]
    ↓
error_ 置位 + disarm() → PWM关闭
    ↓
状态机: status=false → task_chain_清空 → current_state_=IDLE
    ↓
run_idle_loop():
    while(requested_state_==UNDEFINED) {
        motor_.setup();     // 周期性重试gate driver初始化
        encoder_.setup();   // 周期性重试编码器初始化
        osDelay(1);
    }
    ↓
用户通过odrivetool检查错误 → clear_errors() → 重新请求状态
`

---

## 8. Lockin Spin机制详解

### 8.1 Lockin Spin是什么

Lockin Spin(锁定旋转)是ODrive的**开环旋转**机制：软件强制生成旋转电流矢量，
拖动转子跟随旋转，无需编码器反馈。它是所有校准操作的**底层执行器**。

`
Lockin Spin 开环控制:
  phase(t) = ∫ ω(t) dt
  Iα = I_mag × cos(phase)    ← 旋转电流矢量
  Iβ = I_mag × sin(phase)

编码器仅用于结束条件判断，不参与控制。
`

### 8.2 run_lockin_spin()逐行解读

> **文件**: Firmware/MotorControl/axis.cpp:184-254

`cpp
bool Axis::run_lockin_spin(const LockinConfig_t &lockin_config, bool remain_armed,
        std::function<bool(bool)> loop_cb) {
    // === 配置阶段 ===
    CRITICAL_SECTION() {
        // ①重置开环控制器所有状态
        open_loop_controller_.phase_ = 0.0f;
        open_loop_controller_.phase_vel_ = 0.0f;
        open_loop_controller_.total_distance_ = 0.0f;

        // ②计算斜坡率
        open_loop_controller_.max_current_ramp_ = lockin_config.current / lockin_config.ramp_time;
        //      例：10A / 0.4s = 25 A/s
        open_loop_controller_.max_phase_vel_ramp_ = lockin_config.accel;
        //      例：20 rad/s²

        // ③设置目标值
        open_loop_controller_.target_current_ = lockin_config.current;  // [A]
        open_loop_controller_.target_vel_ = lockin_config.vel;          // [rad/s]

        // ④连接数据路径：开环控制器 → 电流环
        motor_.current_control_.Idq_setpoint_src_.connect_to(&open_loop_controller_.Idq_setpoint_);
        motor_.current_control_.phase_src_.connect_to(&open_loop_controller_.phase_);
        motor_.phase_vel_src_.connect_to(&open_loop_controller_.phase_vel_);
    }
    wait_for_control_iteration();  // ⑤等待一个控制周期确保数据路径生效

    motor_.arm(&motor_.current_control_);  // ⑥使能PWM

    // === 执行阶段 ===
    float dir = lockin_config.vel >= 0.0f ? 1.0f : -1.0f;

    while (requested_state_ == AXIS_STATE_UNDEFINED && motor_.is_armed_) {
        // ⑦检查终止条件
        bool reached_target_vel =
            abs(open_loop_controller_.phase_vel_.any().value_or(0.0f)
                - lockin_config.vel) <= epsilon;
        bool reached_target_dist =
            open_loop_controller_.total_distance_.any().value_or(0.0f) * dir
            >= lockin_config.finish_distance * dir;

        bool terminal_condition =
            (reached_target_vel && lockin_config.finish_on_vel)      // 达到速度
            || (reached_target_dist && lockin_config.finish_on_distance)  // 达到距离
            || (encoder_.index_found_ && lockin_config.finish_on_enc_idx); // 找到索引

        if (terminal_condition) { success = true; break; }

        // ⑧用户回调(用于Hall采样等)
        if (loop_cb)
            if (!loop_cb(reached_target_vel)) break;

        osDelay(1);  // ⑨每次循环等待1ms(≈8个控制周期)
    }

    // === 清理阶段 ===
    if (!success || !remain_armed) motor_.disarm();
    return success;
}
`

### 8.3 LockinConfig_t参数配置

| 参数 | 校准默认值 | 无传感器默认值 | 说明 |
|------|-----------|---------------|------|
| current | 10A | 10A | 旋转电流幅值 |
| amp_time | 0.4s | 0.4s | 电流斜坡时间 |
| amp_distance | π rad | π rad | 电流斜坡期间旋转的电角度 |
| ccel | 20 rad/s² | 200 rad/s² | 加速度限制 |
| el | 40 rad/s | 400 rad/s | 目标速度(电气rad/s) |
| inish_distance | 200π rad | 100 rad | 最大旋转距离(触发停止) |
| inish_on_vel | false | true | 达到目标速度即停止 |
| inish_on_distance | true | false | 达到目标距离即停止 |
| inish_on_enc_idx | true | false | 找到编码器索引即停止 |

### 8.4 OpenLoopController的内部实现

> **文件**: Firmware/MotorControl/open_loop_controller.cpp

`cpp
void OpenLoopController::update(uint32_t timestamp) {
    float dt = current_meas_period;  // 125μs

    // ①斜坡生成：电流逐渐增大到目标值
    float current_error = target_current_ - Idq_setpoint_.previous().value_or({0,0}).first;
    float current_step = std::clamp(current_error, -max_current_ramp_*dt, max_current_ramp_*dt);
    float Id = std::clamp(Idq_setpoint_.previous().value_or({0,0}).first + current_step,
                          -abs(target_current_), abs(target_current_));

    // ②速度斜坡：速度逐渐增大到目标值
    float vel_error = target_vel_ - phase_vel_.previous().value_or(0.0f);
    float vel_step = std::clamp(vel_error, -max_phase_vel_ramp_*dt, max_phase_vel_ramp_*dt);
    float vel = phase_vel_.previous().value_or(0.0f) + vel_step;

    // ③相位积分：累积旋转距离
    float phase = wrap_pm_pi(phase_.previous().value_or(0.0f) + vel * dt);
    total_distance_ = total_distance_.previous().value_or(0.0f) + vel * dt;

    // ④输出Id, Iq = I_mag, 0 (Id轴对齐旋转磁场)
    Idq_setpoint_ = {Id, 0.0f};
    phase_ = phase;
    phase_vel_ = vel;
}
`

> **逐行解读**：
> - 开环控制在dq坐标系中施加纯d轴电流(Id=I_mag, Iq=0)，生成旋转磁场
> - 转子被旋转磁场拖动，像同步电机一样旋转
> - 斜坡机制防止电流突变导致过流或机械冲击
> - 	otal_distance_累积总旋转电角度，用于终止条件判断

---

## 9. 为什么校准对FOC至关重要

### 9.1 参数误差对控制性能的定量影响

FOC的核心假设是控制器参数与电机实际参数精确匹配。以下是三个关键参数的误差影响分析：

#### 9.1.1 相电阻误差的影响

**场景**：真实R=0.1Ω，但配置R'=0.05Ω(低估50%)

`
PI增益计算：
  Kp = ωb × L (不受R影响)
  Ki = (R/L) × Kp
  Ki' = (R'/L) × Kp = 0.5 × Ki  ← 积分增益减半！预估50%

后果：
  - 电流环带宽实际下降(积分器太慢)
  - 负载突变时Iq跟踪滞后→转矩响应变慢
  - 稳态误差增大(Ki/Ts下降→低频扰动抑制变差)
`

**场景**：真实R=0.1Ω，但配置R'=0.2Ω(高估100%)

`
Ki' = 2 × Ki  ← 积分增益加倍！
后果：
  - 积分器过激→电流超调
  - 可能激发高频振荡(相位裕度下降)
  - 电阻前馈(R_FF)过补偿→Vd过冲
`

**定量影响表**：

| R误差 | Ki误差 | 带宽影响 | 相位裕度变化 | 稳态误差 |
|-------|--------|---------|-------------|---------|
| -50% | -50% | -30% (实际带宽) | +15° (更稳定但响应慢) | +100% |
| -20% | -20% | -10% | +5° | +25% |
| 0% | 0% | 0% (设计值) | 设计值 | 0 |
| +20% | +20% | +10% | -5° | - (可能振荡) |
| +50% | +50% | +25% | -15° (欠阻尼) | - (振荡) |
| +100% | +100% | +40% | -30° (危险) | - (不稳定) |

#### 9.1.2 相电感误差的影响

**场景**：真实L=100μH，配置L'=50μH(低估50%)

`
Kp' = ωb × L' = 0.5 × Kp  ← 比例增益减半！
Ki' = (R/L') × Kp' = 2 × Ki  ← 积分增益翻倍！

总效果：PI零点偏移→极点-零点对消失效
  - 真实开环：Kp/(Ls+R)
  - 设计开环：(Kp'/L) × 1/s = (0.5Kp/L) × 1/s ← 交叉频率降为一半
  - 实际闭环带宽：从1000→500 rad/s
`

**定量影响表**：

| L误差 | Kp误差 | 零点偏移 | 带宽影响 | 阶跃响应 |
|-------|--------|---------|---------|---------|
| -50% | -50% | Ki/Kp=2×(R/L) | -50% | 缓慢，无超调 |
| -20% | -20% | Ki/Kp=1.25×(R/L) | -20% | 轻微欠阻尼 |
| 0% | 0% | Ki/Kp=R/L ✓ | 设计值 | 临界阻尼 |
| +20% | +20% | Ki/Kp=0.83×(R/L) | +20% | 明显超调(~15%) |
| +50% | +50% | Ki/Kp=0.67×(R/L) | +50% | 严重超调(~30%) |

#### 9.1.3 编码器偏移误差的影响

编码器偏移角phase_offset将编码器读数映射到电气角度：

`
θ_electrical = (encoder_count + phase_offset) * pole_pairs * 2π / CPR
`

**偏移误差Δθ的影响**：

`
Park变换：Iq_idle = Iα × cos(θ+Δθ) + Iβ × sin(θ+Δθ)
正确应为：     Iα × cos(θ)    + Iβ × sin(θ)

误差展开(Iq为例)：
Iq_measured = Iq × cos(Δθ) - Id × sin(Δθ)
            ≈ Iq × (1 - Δθ²/2) - Id × Δθ  (小角近似)
`

| Δθ | 转矩误差 | 效率影响 | 备注 |
|-----|---------|---------|------|
| 1° | -0.015% | 可忽略 | 极佳校准 |
| 5° | -0.38% | 轻微 | 良好校准 |
| 10° | -1.5% | 可感知 | ROI降低1.5% |
| 20° | -6.0% | 明显 | 需要重校准 |
| 30° | -13.4% | 显著 | Id-Iq耦合严重 |
| 45° | -29.3% | 严重 | 一半电流变成d轴无功 |
| 90° | -100% | 无转矩 | 全部电流变成励磁 |

> **关键结论**：编码器偏移是FOC中最关键的校准参数。10°的偏移导致1.5%的转矩损失，
> 同时产生不必要的d轴电流(励磁或弱磁)，增加铜损(I²R)。

### 9.2 校准对电流环稳定性的影响(根轨迹分析)

`
PI电流环的特征方程：
  s² + (R/L + Kp/L)s + Ki/L = 0

当R和L测量准确时(Ki/Kp=R/L)：
  s² + (R/L + Kp/L)s + (R·Kp/L²) = 0
  = (s + R/L)(s + Kp/L) = 0  ← 极点分离！

当R测量误差+50%：
  s² + (R_act/L + Kp/L)s + (1.5R_act·Kp/L²) = 0 ← 自然频率增加22%
  ζ ≈ 1.15 → 过阻尼(但更接近临界)

当L测量误差-50%：
  s² + (R/L_act + 0.5Kp/L_act)s + (0.5R·Kp/L_act²) = 0
  ≈ s² + 10010s + 5e6 = 0
  极点：-167, -9843 → 一个极点是主导极点的~60倍慢
`

### 9.3 什么时候需要重新校准

| 事件 | 需要重新校准 | 原因 |
|------|-------------|------|
| 更换电机 | ✅ 必须 | R, L, 极对数完全改变 |
| 更换编码器 | ✅ 必须 | phase_offset改变 |
| 编码器机械松动后重装 | ✅ 必须 | phase_offset改变 |
| 环境温度大幅变化(>40°C) | ⚠️ 建议 | 铜电阻变化~16%/40°C |
| 固件升级 | ❌ 不需要 | 配置保存在NVM中 |
| 仅改变控制器带宽 | ❌ 不需要 | 仅需update_current_controller_gains() |
| 电机长时间运行后 | ⚠️ 可选 | 永磁体可能轻微退磁 |

---

## 10. 与VESC/MESC/SimpleFOC校准流程对比

### 10.1 校准流程综合对比

| 特性 | ODrive | VESC | MESC | SimpleFOC |
|------|--------|------|------|-----------|
| **电阻测量方法** | 积分控制器+直流注入 | 固定电压+稳态电流 | 与ODrive类似 | 固定电压+欧姆定律 |
| **电感测量方法** | 4kHz方波+di/dt | 高频注入+响应分析 | 方波+di/dt | 方波+电流斜率 |
| **编码器偏移校准** | 正反向旋转扫描(平均化) | 锁定转子+直接读取 | 旋转平均+index对齐 | 锁定转子(单次) |
| **校准时长** | ~1-2秒(电阻)+~0.16s(电感)+~数秒(编码器) | ~0.5-2秒 | ~1-3秒 | ~0.5-1秒 |
| **摩擦补偿** | ✅ 正反向平均消除 | ✅ 类似方法 | ❌ 未明确 | ❌ 仅单次锁定 |
| **相间平衡检测** | ✅ Iβ/Target_Current > 20% | ❌ 无 | ❌ 无 | ❌ 无 |
| **CPR/极对数验证** | ✅ scan距离vs编码器count | ❌ 依赖用户正确配置 | ❌ | ❌ |
| **霍尔传感器校准** | ✅ 极性+相位校准 | ✅ 基本Hall支持 | ❌ | ✅ 基本Hall |
| **预校准(pre_calibrated)** | ✅ 可跳过校准直接用存储值 | ✅ 类似(app conf) | ❌ 每次启动校准 | ❌ |
| **校准状态机** | ✅ 灵活任务链 | ✅ 状态机 | ⚠️ 简单 | ⚠️ 手动调用 |
| **校准失败恢复** | 自动进入IDLE+可重试 | 报错返回 | 报错返回 | 报错返回 |
| **MCU平台** | STM32F405 | STM32F4 | STM32F3/G4 | 多种(STM32/ESP32) |

### 10.2 ODrive校准流程的独特优势

#### 10.2.1 积分控制器电阻测量 vs VESC固定电压法

`
ODrive方法：
  V(t) = ∫ Ki × (I_target - I_actual) dt
  自动收敛到精确的V=IR

VESC方法：
  施加固定电压V_fixed
  等待电流稳定
  R = V_fixed / I_steady

优势：ODrive方法不受Vbus电压波动影响，自动适应不同电阻范围
劣势：需要更长时间(375ms vs ~100ms)
`

#### 10.2.2 正反向扫描偏移校准 vs SimpleFOC单次锁定

`
ODrive方法(正反向扫描)：
  θ_offset = (Σencoder_forward + Σencoder_backward) / (2 × N)
  摩擦负载角在正反向中符号相反→平均后抵消
  
SimpleFOC方法(单次锁定)：
  θ_offset = encoder_value_at_lock
  负载角直接混入偏移量

精度对比：
  - 摩擦转矩=10%额定转矩→负载角≈3-10°(取决于电机)
  - ODrive: 偏移误差≈0.1-0.5°
  - SimpleFOC: 偏移误差≈3-10°
`

#### 10.2.3 任务链架构 vs MESC的线性流程

`
ODrive: [用户配置任务链] → [条件执行] → [失败回退]
        灵活组合，可跳过已完成校准

MESC:   [固定序列: R→L→Encoder] → [完成或失败]
        每次启动都执行，不支持跳过

VESC:   [自动检测需要的校准] → [执行] → [存储]
        智能但黑盒
`

### 10.3 迁移建议

从其他平台迁移到ODrive时：

| 从VESC迁移 | 从MESC迁移 | 从SimpleFOC迁移 |
|-----------|-----------|----------------|
| 设置pre_calibrated=true可直接使用VESC的R/L值 | 需要重新校准(参数存储格式不同) | 需要重新校准(SimpleFOC精度较低) |
| 极对数×KV验证(ODrive额外检查) | 检查calib_range设置 | 建议使用FULL_CALIBRATION_SEQUENCE |
| Hall校准需额外执行 | 默认增量编码器配置类似 | Hall支持ODrive更全面 |

---

## 11. 完整启动时序图

### 11.1 从冷启动到闭环控制的完整时间线

`
时间轴 (ms)
0    硬件复位→SystemInit()→early_start_checks()
│
10   static constructors (ODrive, Axis[2], Motor[2], Encoder[2]...)
│
20   main()→创建defaultTask
│
30   ┌─ defaultTask() ─────────────────────────────────────────────────────┐
│   │ board_init()                                                         │
50   │   ├─ GPIO, TIM1/8, ADC1/2/3, DMA, SPI初始化                         │
│   │   └─ DRV8301复位释放                                                 │
│   │ config_load_all() ─→ 从NVM Flash读取所有配置                         │
60   │ config_apply_all() ─→ PLL增益, 索引订阅, PI增益计算                  │
│   │ motors[0,1].setup() ─→ DRV8301增益档位选择, gate driver初始化        │
80   │ encoders[0,1].setup() ─→ TIM编码器模式, 索引中断, SPI(绝对编码器)    │
│   │ start_adc_pwm() ─→ TIM1/8 PWM启动, ADC触发使能                       │
100  │                                                                      │
│   │ ╔══════════ DC校准收敛等待(最多2s) ══════════════╗                    │
200  │ ║ motor.current_meas_.has_value() 轮询          ║                    │
│   │ ║ DC_calib_收敛条件:                             ║                    │
500  │ ║   dc_calib_running_since_ >= 7.5*tau           ║                    │
│   │ ║   |DC_calib_.phA| < max_dc_calib_              ║                    │
1000 │ ║   (max_dc_calib_ = 0.1 * max_allowed_current)  ║                    │
│   │ ╚════════════════════════════════════════════════╝                    │
│   │                                                                      │
1100 │ axes[0,1].start_thread() ─→ 创建Axis FreeRTOS线程                   │
│   │ fully_booted = true                                                  │
│   │ vTaskDelete(defaultTaskHandle)                                       │
│   └──────────────────────────────────────────────────────────────────────┘
│
│   ┌─ Axis[0]线程 ───────────────────────────────────────────────────────┐
│   │ requested_state_ = STARTUP_SEQUENCE                                 │
│   │    ↓                                                                │
1200│   │ 构建task_chain_: [MOTOR_CAL] 或 [MOTOR_CAL→IDX→OFFSET→CL→IDLE]  │
│   │    ↓                                                                │
│   │ ╔═══════════ MOTOR_CALIBRATION ═══════════════╗                     │
│   │ ║  measure_phase_resistance()                  ║                    │
1250│   │ ║    arm(ResistanceMeasurementControlLaw)     ║                    │
│   │ ║    积分器收敛 ~375ms                          ║                    │
│   │ ║    R = V_steady / I_target                    ║                    │
│   │ ║    Iβ平衡检查                                  ║                    │
1650│   │ ║  measure_phase_inductance()                 ║                    │
│   │ ║    arm(InductanceMeasurementControlLaw)       ║                    │
│   │ ║    4kHz方波 ~156ms                            ║                    │
│   │ ║    L = V / (di/dt)                            ║                    │
│   │ ║    L∈[2μH, 4mH]检查                            ║                    │
1850│   │ ║  update_current_controller_gains()          ║                    │
│   │ ║    is_calibrated_ = true                      ║                    │
│   │ ╚═══════════════════════════════════════════════╝                    │
│   │    ↓ (状态成功→rotate task_chain_)                                  │
│   │ ╔═══════════ ENCODER_INDEX_SEARCH ═════════════╗                    │
│   │ ║  run_lockin_spin(calibration_lockin)          ║                    │
│   │ ║    电流斜坡 ~0.4s                              ║                    │
2300│   │ ║    速度斜坡到40 rad/s                        ║                    │
│   │ ║    旋转中...                                   ║                    │
│   │ ║    Z脉冲触发→enc_index_cb()→index_found_=true ║                    │
│   │ ╚═══════════════════════════════════════════════╝                    │
│   │    ↓ (状态成功→rotate task_chain_)                                  │
│   │ ╔════════ ENCODER_OFFSET_CALIBRATION ═══════════╗                   │
│   │ ║  run_offset_calibration()                     ║                    │
│   │ ║    锁定转子 ~1s                                ║                    │
3300│   │ ║    正向扫描 ~4s (16π rad @ 4π rad/s)        ║                    │
│   │ ║    方向检测 + CPR验证                          ║                    │
│   │ ║    反向扫描 ~4s                                ║                    │
│   │ ║    计算phase_offset = mean(encvaluesum)        ║                    │
│   │ ║    is_ready_ = true                            ║                    │
11400│  │ ╚══════════════════════════════════════════════╝                   │
│   │    ↓ (状态成功→rotate task_chain_)                                  │
│   │ ╔══════════ CLOSED_LOOP_CONTROL ════════════════╗                   │
│   │ ║  start_closed_loop_control()                  ║                    │
│   │ ║    连接: Encoder→Controller→Motor→FOC         ║                    │
│   │ ║    初始化setpoint=当前位置                     ║                    │
│   │ ║    motor_.arm(current_control_)               ║                    │
│   │ ║    while(ok) osDelay(1)  ← 正常运行           ║                    │
│   │ ╚═══════════════════════════════════════════════╝                   │
│   └─────────────────────────────────────────────────────────────────────┘
│
│   Axis[1]线程并行执行相同流程(由独立TIM8控制，与TIM1有90°相移)
│
`

### 11.2 关键时序约束

| 事件 | 时长 | 影响因素 |
|------|------|---------|
| 硬件初始化 | ~100ms | 外设数量、时钟配置 |
| DC校准收敛 | 0.5~2s | dc_calib_tau(默认0.2s)，运放偏移量 |
| 电阻测量 | ~375ms | 电流收敛速度(与电机RL时间常数相关) |
| 电感测量 | ~156ms | 固定迭代次数(1250×125μs) |
| 索引搜索 | 0.5~数秒 | calibration_lockin.vel，索引出现位置 |
| 偏移校准 | ~9s | calib_scan_distance/calib_scan_omega × 2(往返) |
| **总校准时间** | **~12-15s** | 取决于编码器索引位置和电机参数 |

---

## 12. 代码逐行注解表格汇总

### 12.1 状态机核心：axis.cpp — run_state_machine_loop()

> **文件**: Firmware/MotorControl/axis.cpp:455-602

| 行号 | 代码 | 逐行注解 |
|------|------|---------|
| 455 | oid Axis::run_state_machine_loop() { | 每个Axis的FreeRTOS线程入口函数 |
| 456 | or (;;) { | 无限主循环，永不退出 |
| 457-458 | if (requested_state_ != AXIS_STATE_UNDEFINED) { | 外部请求了新状态(通过CAN/USB/ASCII设equested_state_) |
| 459 | size_t pos = 0; | task_chain_写入指针 |
| 460 | if (requested_state_ == AXIS_STATE_STARTUP_SEQUENCE) { | 上电默认状态：条件启动序列 |
| 461-462 | if (config_.startup_motor_calibration) | 仅当用户使能startup_motor_calibration时才添加电机校准 |
| 463-464 | if (config_.startup_encoder_index_search && encoder_.config_.use_index) | 索引搜索需要两个条件：startup标志 + 编码器硬件支持 |
| 465-466 | if (config_.startup_encoder_offset_calibration) | 偏移校准条件 |
| 467-468 | if (config_.startup_homing) | 归零条件 |
| 469-470 | if (config_.startup_closed_loop_control) | 闭环控制条件(通常在最后) |
| 471 | 	ask_chain_[pos++] = AXIS_STATE_IDLE; | 无论配置如何，IDLE总是任务链终结者 |
| 472 | } else if (requested_state_ == AXIS_STATE_FULL_CALIBRATION_SEQUENCE) { | 完整校准序列(用户主动触发) |
| 473 | 	ask_chain_[pos++] = AXIS_STATE_MOTOR_CALIBRATION; | 完整序列第1步：电机校准 |
| 474-475 | if (encoder_.config_.mode == MODE_HALL) | Hall编码器需要额外极性校准 |
| 476-477 | if (encoder_.config_.use_index) | 有索引的编码器执行索引搜索 |
| 478 | 	ask_chain_[pos++] = AXIS_STATE_ENCODER_OFFSET_CALIBRATION; | 完整序列最后一步：偏移校准 |
| 480-483 | 单状态请求 | 用户请求单个状态(如仅运行偏移校准) |
| 484 | 	ask_chain_[pos++] = AXIS_STATE_UNDEFINED; | 终止哨兵：后面都是UNDEFINED |
| 485 | equested_state_ = AXIS_STATE_UNDEFINED; | 消费请求，防止重复处理 |
| 486-487 | error_ &= ~ERROR_INVALID_STATE; | 自动清除之前可能的无效状态错误 |
| 494 | ool status; | 当前状态执行结果 |
| 496-503 | case AXIS_STATE_MOTOR_CALIBRATION: | 执行motor_.run_calibration()→测量R/L→更新PI增益 |
| 506-512 | case AXIS_STATE_ENCODER_INDEX_SEARCH: | 前置条件motor_.is_calibrated_，执行lockin旋转直到Z脉冲 |
| 515-524 | case AXIS_STATE_ENCODER_DIR_FIND: | 旋转3秒比较编码器方向 |
| 527-531 | case AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION: | 旋转并采样所有Hall状态组合 |
| 534-543 | case AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION: | 旋转30秒采样Hall边沿时序 |
| 556-561 | case AXIS_STATE_ENCODER_OFFSET_CALIBRATION: | 前置条件motor_.is_calibrated_，正反向扫描测量offset |
| 564-569 | case AXIS_STATE_LOCKIN_SPIN: | 通用锁定旋转 |
| 572-578 | case AXIS_STATE_CLOSED_LOOP_CONTROL: | 前置条件：is_calibrated_且direction≠0 |
| 581-583 | case AXIS_STATE_IDLE: | 空闲循环：周期性gate driver重初始化 |
| 587-590 | invalid_state_label: | 未满足前置条件的状态统一错误出口 |
| 593-600 | 状态推进逻辑 | 失败→清空链→IDLE；成功→rotate→下一状态 |

### 12.2 电阻测量：motor.cpp — ResistanceMeasurementControlLaw

> **文件**: Firmware/MotorControl/motor.cpp:18-79

| 行号 | 代码 | 逐行注解 |
|------|------|---------|
| 18 | struct ResistanceMeasurementControlLaw : AlphaBetaFrameController { | 继承自αβ帧控制器基类 |
| 19-22 | oid reset() { test_voltage_=0; test_mod_=nullopt; } | arm时复位：电压清零、调制指数无效 |
| 24-47 | Error on_measurement(vbus, Iαβ, ts) | 每125μs调用一次(电流测量回调) |
| 29 | if (Iαβ.has_value()) { | ADC值在范围内(CURRENT_SENSE_MIN<值<MAX) |
| 30 | ctual_current_ = Iαβ->first; | 提取Iα分量(α轴对齐A相轴线) |
| 31 | 	est_voltage_ += (kI*period)*(target - actual); | **核心**：纯积分控制器，V += 1×(125e-6)×err |
| 32 | I_beta_ += (kIBetaFilt*period)*(Iβ - I_beta_); | 低通滤波Iβ(截止频率≈80 rad/s)，用于不平衡检测 |
| 33-36 | 无电流数据分支 | 传感器饱和或未使能→电压归零(安全状态) |
| 38-40 | if (abs(test_voltage_) > max_voltage_) | 超压保护：如R过大，防止积分器无限增长 |
| 41-42 | else if (!vbus.has_value()) | Vbus测量故障(ADC1注入通道失败) |
| 44 | loat vfactor = 1.0f/((2.0f/3.0f)*vbus); | 电压→调制指数转换因子 |
| 45 | 	est_mod_ = test_voltage_ * vfactor; | 调制指数∈[-1,1]，直接对应SVPWM输出 |
| 50-61 | Error get_alpha_beta_output(ts, mod_αβ, ibus) | 每125μs调用一次(PWM更新回调) |
| 54 | if (!test_mod_.has_value()) | 控制器尚未初始化完成 |
| 57 | *mod_αβ = {*test_mod_, 0.0f}; | **仅输出α轴电压**(β=0)，电流在α轴建立 |
| 58 | *ibus = *test_mod_ * actual_current_; | 估算母线电流(功率守恒：Pdc=Pac) |
| 63-65 | loat get_resistance() { return test_voltage_/target_current_; } | **R=V/I**：稳态时积分器输出=目标电流×电阻 |
| 67-69 | loat get_Ibeta() { return I_beta_; } | 返回滤波后的Iβ用于相间平衡检测 |
| 71 | const float kI = 1.0f; | 积分增益1 [(V/s)/A]，纯积分无比例项 |
| 72 | const float kIBetaFilt = 80.0f; | Iβ低通滤波增益 |

### 12.3 电感测量：motor.cpp — InductanceMeasurementControlLaw

> **文件**: Firmware/MotorControl/motor.cpp:88-148

| 行号 | 代码 | 逐行注解 |
|------|------|---------|
| 88 | struct InductanceMeasurementControlLaw : AlphaBetaFrameController { | 方波注入电感测量控制律 |
| 89-91 | oid reset() { attached_ = false; } | 重置采集状态 |
| 93-116 | Error on_measurement(vbus, Iαβ, ts) | 电流测量回调：采集Iα数据 |
| 98-100 | if (!Iαβ.has_value())  | 电流传感器未就绪 |
| 102 | loat Ialpha = Iαβ->first; | 提取Iα分量 |
| 104-106 | 采集模式(attached_=true) | 累加电流变化量deltaI |
| 105 | loat sign = test_voltage_ >= 0.0f ? 1.0f : -1.0f; | 当前电压极性 |
| 106 | deltaI_ += -sign * (Ialpha - last_Ialpha_); | **核心**：累加电流峰峰值(两次翻转间的ΔI) |
| 107-109 | 首次调用 | 记录start_timestamp_，标记已附着 |
| 118-127 | Error get_alpha_beta_output(...) | PWM更新回调：翻转电压 |
| 122 | 	est_voltage_ *= -1.0f; | **每次PWM更新翻转一次极性**→4kHz方波 |
| 123 | loat vfactor = 1.0f/((2.0f/3.0f)*vbus_voltage); | 电压→调制指数转换 |
| 129-134 | loat get_inductance() | **L = V × Δt / ΔI** |
| 132 | loat dt = (last_ts-start_ts)/TIM_1_8_CLOCK_HZ; | 总测量时间 |
| 133 | eturn abs(test_voltage_)/(deltaI_/dt); | 电感=电压/(电流变化率) |
| 137 | loat test_voltage_ = 0.0f; | 测试电压幅值(由传入参数初始化) |
| 144-147 | 输出变量 | start_timestamp_, last_Ialpha_, deltaI_ |

### 12.4 编码器偏移校准：encoder.cpp — run_offset_calibration()

> **文件**: Firmware/MotorControl/encoder.cpp:328-463

| 行号 | 代码 | 逐行注解 |
|------|------|---------|
| 328-329 | ool Encoder::run_offset_calibration() { | 偏移校准主函数 |
| 329 | const float start_lock_duration = 1.0f; | 初始锁定时间1秒 |
| 332-335 | if (use_index && !index_found_) | 前置条件：索引必须先找到 |
| 337-340 | if (MODE_HALL && !hall_polarity_calibrated) | Hall编码器前置条件 |
| 344 | shadow_count_ = count_in_cpr_; | 同步两个计数器 |
| 346-373 | CRITICAL_SECTION() { ... } | 临界区：原子配置OpenLoopController |
| 353 | loat max_current_ramp = calib_current/start_lock_duration*2; | 电流斜坡=10A/1s×2=20A/s |
| 357-358 | 	arget_current_ = calib_current; | 设置校准电流(默认10A) |
| 359 | 	arget_vel_ = 0.0f; | 初始速度=0(先锁定转子) |
| 361 | phase_ = wrap_pm_pi(0 - calib_scan_distance/2); | 初始相位=-扫描距离/2 |
| 376 | motor_.arm(&motor_.current_control_); | 使能PWM，转子锁定 |
| 379-388 | 锁定循环1秒 | 等待转子在初始位置完全静止 |
| 391-393 | init_enc_val = shadow_count_; num_steps=0; encvaluesum=0; | 初始化正向扫描变量 |
| 396 | 	arget_vel_ = calib_scan_omega; | 开始正向旋转(默认4π rad/s) |
| 401-409 | 正向扫描循环 | 按calib_scan_distance定义的距离旋转 |
| 406 | encvaluesum += shadow_count_; num_steps++; | 累加编码器值用于后续平均 |
| 411-423 | 方向检测 | count变化>8→确定方向；否则→ERROR_NO_RESPONSE |
| 425-433 | CPR验证 | 实际移动count vs 预期count，误差>calib_range→ERROR |
| 435-437 | 	arget_vel_ = -calib_scan_omega; | 反向旋转 |
| 440-448 | 反向扫描循环 | 同样距离反向扫描，继续累加编码器值 |
| 451-453 | if (!is_armed_) return false; | 反向扫描中如有故障→失败 |
| 455 | motor_.disarm(); | 关断PWM |
| 457 | phase_offset = encvaluesum / num_steps; | **核心**：平均编码器值=电气零点的编码器位置 |
| 458 | esidual = encvaluesum - phase_offset*num_steps; | 整数部分外的余数 |
| 459 | phase_offset_float = residual/num_steps + 0.5f; | 子计数偏移，+0.5中心对齐 |
| 461 | is_ready_ = true; | 编码器就绪！后续可进入闭环控制 |

### 12.5 启动主函数：main.cpp — defaultTask()

> **文件**: Firmware/MotorControl/main.cpp:440-590

| 行号 | 代码 | 逐行注解 |
|------|------|---------|
| 446 | oard_init(); | 硬件初始化：GPIO, TIM, ADC, DMA, DRV8301 |
| 448 | config_load_all(); | 从NVM Flash加载所有配置 |
| 449 | config_apply_all(); | 应用配置到各组件(设置PLL、索引、PI增益等) |
| 455-458 | or(auto& axis: axes) axis.motor_.setup(); | 配置DRV8301增益档位并初始化Gate Driver |
| 460-462 | or(auto& axis: axes) axis.encoder_.setup(); | 启动编码器TIM、设置索引中断 |
| 464-466 | or(auto& axis: axes) axis.acim_estimator_.idq_src_.connect_to(...); | ACIM估算器数据路径连接 |
| 469 | start_adc_pwm(); | 启动PWM和ADC，使能触发和中断 |
| 476-484 | DC校准等待循环 | 最多2s等待current_meas_就绪 |
| 488-490 | sensorless_estimator_.error_ &= ~ERROR_UNKNOWN_CURRENT_MEASUREMENT; | 清除启动阶段的预期"错误" |
| 494-496 | xes[i].start_thread(); | 为每个Axis创建FreeRTOS线程→启动状态机 |
| 498 | ully_booted = true; | 标记系统启动完成 |
| 501 | TaskDelete(defaultTaskHandle); | 启动线程自删除 |

### 12.6 Lockin Spin：axis.cpp — run_lockin_spin()

> **文件**: Firmware/MotorControl/axis.cpp:184-254

| 行号 | 代码 | 逐行注解 |
|------|------|---------|
| 184-185 | ool Axis::run_lockin_spin(config, remain_armed, loop_cb) | 通用锁定旋转函数 |
| 186-211 | CRITICAL_SECTION() { ... } | 原子配置OpenLoopController参数 |
| 193 | max_current_ramp_ = current/ramp_time; | 电流斜坡率=10A/0.4s=25A/s |
| 195 | max_phase_vel_ramp_ = accel; | 速度斜坡率=20 rad/s²(校准) |
| 196-197 | 	arget_current_/	arget_voltage_ | 电流控制模式→设电流目标；电压模式→设电压目标 |
| 198 | 	arget_vel_ = lockin_config.vel; | 目标速度=40 rad/s(校准) |
| 212 | wait_for_control_iteration(); | 等待一个控制周期确保数据路径生效 |
| 214 | motor_.arm(&motor_.current_control_); | 使能PWM输出 |
| 220-247 | 主执行循环 | while(requested==UNDEFINED && is_armed) |
| 221 | ool reached_target_vel = ... | 检测是否达到目标速度(误差≤epsilon) |
| 222 | ool reached_target_dist = ... | 检测是否达到目标距离 |
| 225-227 | ool terminal_condition = ... | 三个终止条件OR：速度/距离/索引 |
| 233-238 | 延迟索引订阅 | 达到目标速度后才使能索引GPIO中断(防止误触发) |
| 240-242 | 用户回调 | 如Hall采样回调函数 |
| 245 | osDelay(1); | 1ms循环延迟(≈8个控制周期) |
| 249-251 | if (!success || !remain_armed) motor_.disarm(); | 清理：成功+remain_armed=false→关断 |
| 253 | eturn success; | 返回成功/失败 |

---
