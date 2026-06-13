#include "foc_motor.h"

#include <string.h>

#include "foc_config.h"
#include "foc_math.h"
#include "foc_torque.h"

typedef struct
{
    bool run_request;
    foc_startup_state_t startup_state;
    foc_feedback_source_t feedback_source;
    bool observer_valid;
    bool observer_locked;
    float bus_voltage_v;
    foc_abc_t phase_current_a;
    uint32_t subsystem_faults;
} foc_motor_safety_snapshot_t;

static bool foc_motor_abc_isfinite(const foc_abc_t *value)
{
    return common_math_isfinite(value->a) &&
           common_math_isfinite(value->b) &&
           common_math_isfinite(value->c);
}

static bool foc_motor_ab_isfinite(const foc_alpha_beta_t *value)
{
    return common_math_isfinite(value->alpha) &&
           common_math_isfinite(value->beta);
}

static bool foc_motor_dq_isfinite(const foc_dq_t *value)
{
    return common_math_isfinite(value->d) &&
           common_math_isfinite(value->q);
}

static bool foc_motor_duty_is_valid(const foc_phase_duty_t *duty)
{
    return common_math_isfinite(duty->duty_a) &&
           common_math_isfinite(duty->duty_b) &&
           common_math_isfinite(duty->duty_c) &&
           (duty->duty_a >= 0.0f) && (duty->duty_a <= 1.0f) &&
           (duty->duty_b >= 0.0f) && (duty->duty_b <= 1.0f) &&
           (duty->duty_c >= 0.0f) && (duty->duty_c <= 1.0f);
}

static void foc_motor_apply_config(foc_motor_t *motor,
                                   const foc_motor_config_t *config)
{
    /*
     * 配置在初始化阶段复制到各子模块，运行快环不再依赖可变的外部参数指针。
     * 这既避免 Flash/NVM 缓冲区生命周期问题，也让每个子模块可独立做 SIL 测试。
     */
    motor->config = *config;
    motor->feedback_source = config->feedback_source;
    motor->torque_strategy = config->torque_strategy;
    motor->sample_period_s = config->sample_period_s > 0.0f ?
                             config->sample_period_s : FOC_CFG_SAMPLE_PERIOD_S;
    motor->motor_params = config->motor;
    motor->limits = config->limits;

    /*
     * 顶层公共参数是单一真值来源。即使外部配置块中的子配置来自旧版本，也在这里
     * 同步周期、电机参数和反馈类型，避免观察器/启动器悄悄使用不一致的副本。
     */
    motor->config.sample_period_s = motor->sample_period_s;
    motor->config.observer.sample_period_s = motor->sample_period_s;
    motor->config.observer.motor = motor->motor_params;
    motor->config.startup.feedback_source = motor->feedback_source;
    motor->config.startup.sample_period_s = motor->sample_period_s;
    motor->config.safety.sample_period_s = motor->sample_period_s;

    foc_current_sense_init(&motor->current_sense, &motor->config.current_sense);

    foc_current_controller_init(&motor->current_ctrl,
                                &motor->motor_params,
                                &motor->limits,
                                motor->sample_period_s);
    foc_current_controller_set_modulation(&motor->current_ctrl, motor->config.modulation_type);
    foc_current_controller_set_deadtime(&motor->current_ctrl,
                                        motor->limits.deadtime_comp_voltage_v > 0.0f,
                                        motor->limits.deadtime_comp_voltage_v,
                                        motor->config.deadtime_current_threshold_a);
    foc_speed_controller_init(&motor->speed_ctrl,
                              motor->motor_params.speed_loop_bandwidth_rad_s,
                              motor->limits.max_iq_current_a,
                              motor->sample_period_s,
                              motor->config.speed_loop_divider == 0U ?
                              1U : motor->config.speed_loop_divider);
    motor->torque_config.strategy = motor->torque_strategy;
    motor->torque_config.motor = motor->motor_params;
    motor->torque_config.limits = motor->limits;
    foc_trajectory_init(&motor->speed_trajectory,
                        FOC_TRAJECTORY_TYPE_RAMP,
                        0.0f,
                        motor->config.speed_ramp_up_rad_s2,
                        motor->config.speed_ramp_down_rad_s2);

    foc_observer_init(&motor->observer, &motor->config.observer);
    foc_startup_init(&motor->startup, &motor->config.startup);
    foc_safety_init(&motor->safety, &motor->config.safety);
}

static foc_sensor_feedback_t foc_motor_read_feedback(const foc_port_t *port,
                                                     foc_feedback_source_t feedback_source)
{
    foc_sensor_feedback_t feedback;

    (void)memset(&feedback, 0, sizeof(feedback));

    /*
     * 读取统一反馈结构，把“平台驱动如何采霍尔/编码器”与“FOC 快环如何使用角度”
     * 解耦。调用方只接收 valid、角度和速度，不关心底层是边沿插值、ABZ 解码还是
     * 绝对值传感器；无感模式由 Observer 模块产生反馈，因此不调用平台传感器接口。
     */
    if ((port->get_feedback != 0) &&
        (feedback_source != FOC_FEEDBACK_SOURCE_SENSORLESS))
    {
        (void)port->get_feedback(port->user_data,
                                 feedback_source,
                                 &feedback);
    }

    return feedback;
}

static void foc_motor_update_safety(foc_safety_t *safety,
                                    const foc_port_t *port,
                                    const foc_motor_safety_snapshot_t *snapshot,
                                    bool feedback_valid,
                                    uint32_t *fault_flags)
{
    foc_safety_input_t input;

    memset(&input, 0, sizeof(input));
    /*
     * 安全模块只接收经顶层整理后的“事实状态”：
     *  - 当前是否请求运行
     *  - 当前是否仍处于允许等待母线的阶段
     *  - 当前闭环是否必须具备可信反馈
     *
     * 这样 Safety 不需要知道完整启动状态机细节，但仍能对欠压等待、反馈丢失、
     * 过流和温度等条件做统一锁存。
     */
    input.run_request = snapshot->run_request;
    input.waiting_for_bus = (snapshot->startup_state == FOC_STARTUP_STATE_IDLE) ||
                            (snapshot->startup_state == FOC_STARTUP_STATE_WAIT_BUS);
    input.feedback_required = snapshot->startup_state == FOC_STARTUP_STATE_CLOSED_LOOP;

    if (snapshot->feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
    {
        feedback_valid = snapshot->observer_valid && snapshot->observer_locked;
    }

    input.feedback_valid = feedback_valid;
    input.bus_voltage_v = snapshot->bus_voltage_v;
    input.phase_current_a = snapshot->phase_current_a;
    input.subsystem_faults = snapshot->subsystem_faults;

    if (port->hardware_fault_active != 0)
    {
        input.hardware_break_active =
            port->hardware_fault_active(port->user_data);
    }

    if (port->get_temperature_c != 0)
    {
        input.temperature_valid =
            port->get_temperature_c(port->user_data, &input.temperature_c);
    }

    /*
     * 不论本拍电流样本是否有效，都必须汇入 CurrentSense 故障。
     * 旧实现只在 process_sample() 返回 true 时合并，导致 ADC 饱和或三相和异常
     * 只关闭当拍 PWM、却没有锁存顶层故障，下一拍可能重新使能功率级。
     */
    *fault_flags |= foc_safety_step_fast(safety, &input);
}

static void foc_motor_update_telemetry(foc_motor_t *motor,
                                       const foc_startup_step_output_t *startup_step_output,
                                       float speed_ref_mech_rad_s,
                                       float speed_fb_mech_rad_s,
                                       const foc_dq_t *i_dq_meas,
                                       const foc_dq_t *i_dq_ref,
                                       const foc_dq_t *v_dq,
                                       const foc_alpha_beta_t *v_ab,
                                       const foc_phase_duty_t *duty)
{
    /*
     * 遥测始终记录“本拍最终生效的控制结果”，而不是中间临时变量：
     *  - startup_step_output 表示当前相位来源、是否闭环和最终电角度
     *  - i_dq_ref / v_dq / v_ab / duty 反映保护、限幅和注入之后的真实命令
     *
     * 这样上位机或日志在分析故障拍时，能看到 PWM 最终为什么被禁止、控制器最终
     * 想输出什么、观测器是否同时给出了注入电压。
     */
    motor->telemetry.startup_state = motor->startup.state;
    motor->telemetry.phase_source = startup_step_output->phase_source;
    motor->telemetry.feedback_source = motor->feedback_source;
    motor->telemetry.observer_type = motor->observer.config.type;
    motor->telemetry.fault_flags = motor->fault_flags;
    motor->telemetry.current_sense_fault_flags = motor->current_sense.fault_flags;
    motor->telemetry.safety_warning_flags = motor->safety.warning_flags;
    motor->telemetry.i2t_load = motor->safety.i2t_load;
    motor->telemetry.bus_voltage_v = motor->current_sense.bus_voltage_v;
    motor->telemetry.speed_ref_mech_rad_s = speed_ref_mech_rad_s;
    motor->telemetry.speed_fb_mech_rad_s = speed_fb_mech_rad_s;
    motor->telemetry.electrical_angle_rad = startup_step_output->electrical_angle_rad;
    motor->telemetry.i_abc = motor->current_sense.i_abc;
    motor->telemetry.i_ab = motor->current_sense.i_ab;
    motor->telemetry.i_dq = *i_dq_meas;
    motor->telemetry.i_dq_ref = *i_dq_ref;
    motor->telemetry.v_dq = *v_dq;
    motor->telemetry.v_ab = *v_ab;
    motor->telemetry.observer_injection_v_ab = motor->observer.output.injection_v_ab;
    motor->telemetry.duty = *duty;
}

void foc_motor_init(foc_motor_t *motor, const foc_port_t *port)
{
    foc_motor_config_t config;

    foc_parameters_load_defaults(&config);
    foc_motor_init_with_config(motor, port, &config);
}

void foc_motor_init_with_config(foc_motor_t *motor,
                                const foc_port_t *port,
                                const foc_motor_config_t *config)
{
    (void)memset(motor, 0, sizeof(*motor));
    motor->port = *port;
    foc_motor_apply_config(motor, config);
}

void foc_motor_reset(foc_motor_t *motor)
{
    foc_port_t port = motor->port;
    foc_motor_config_t config = motor->config;

    foc_motor_init_with_config(motor, &port, &config);
}

void foc_motor_set_run_request(foc_motor_t *motor, bool enable)
{
    motor->run_request = enable;

    if (!enable)
    {
        /*
         * 撤销运行请求只负责安全停机，不隐式清除故障原因。积分器、观测器、零漂
         * 和轨迹状态同时复位，防止下次启动继承旧动态状态；故障必须通过显式接口清除。
         */
        foc_current_controller_reset(&motor->current_ctrl);
        foc_speed_controller_reset(&motor->speed_ctrl);
        foc_observer_reset(&motor->observer);
        foc_startup_reset(&motor->startup);
        foc_current_sense_reset_offset(&motor->current_sense);
        foc_trajectory_reset(&motor->speed_trajectory, 0.0f);
        motor->last_v_ab.alpha = 0.0f;
        motor->last_v_ab.beta = 0.0f;

        if (motor->port.pwm_disable_outputs != 0)
        {
            motor->port.pwm_disable_outputs(motor->port.user_data);
        }
    }
}

bool foc_motor_clear_faults(foc_motor_t *motor)
{
    bool hardware_fault = false;
    bool temperature_valid = false;
    float temperature_c = 0.0f;

    if (motor->run_request)
    {
        return false;
    }

    if (motor->port.hardware_fault_active != 0)
    {
        hardware_fault = motor->port.hardware_fault_active(motor->port.user_data);
    }

    if (hardware_fault && (motor->port.clear_hardware_fault != 0))
    {
        hardware_fault = !motor->port.clear_hardware_fault(motor->port.user_data);
    }

    if (motor->port.get_temperature_c != 0)
    {
        temperature_valid =
            motor->port.get_temperature_c(motor->port.user_data, &temperature_c);
    }

    /*
     * Break 标志、持续过压、未冷却的 I²t 或仍处于跳闸温度时拒绝复位。
     * 欠压在停机状态允许清除，因为重新启动会先回到 WAIT_BUS 等待电源建立。
     */
    if (hardware_fault ||
        (motor->current_sense.bus_voltage_v > motor->limits.bus_voltage_max_v) ||
        (motor->safety.active_faults &
         (FOC_FAULT_STO_ACTIVE |
          FOC_FAULT_OVERTEMPERATURE |
          FOC_FAULT_I2T_OVERLOAD)) != 0U ||
        (motor->safety.i2t_load >= 0.8f) ||
        (temperature_valid &&
         (temperature_c >= motor->safety.config.temperature_trip_c)))
    {
        return false;
    }

    motor->fault_flags = 0U;
    foc_safety_clear_latched(&motor->safety);
    return true;
}

void foc_motor_latch_fault(foc_motor_t *motor, uint32_t fault_flags)
{
    if (fault_flags == 0U)
    {
        return;
    }

    motor->fault_flags |= fault_flags;
    foc_safety_latch_external(&motor->safety, fault_flags);
    foc_speed_controller_reset(&motor->speed_ctrl);
    foc_current_controller_reset(&motor->current_ctrl);
    foc_trajectory_reset(&motor->speed_trajectory, 0.0f);
    motor->last_v_ab.alpha = 0.0f;
    motor->last_v_ab.beta = 0.0f;

    if (motor->port.pwm_disable_outputs != 0)
    {
        motor->port.pwm_disable_outputs(motor->port.user_data);
    }
}

void foc_motor_background(foc_motor_t *motor, float command_unit)
{
    motor->speed_command_unit = foc_math_clampf(command_unit, 0.0f, 1.0f);

    if (motor->port.set_status_led != 0)
    {
        motor->port.set_status_led(motor->port.user_data, motor->run_request && (motor->fault_flags == 0U));
    }
}

void foc_motor_on_current_sample(foc_motor_t *motor, const foc_adc_raw_sample_t *sample)
{
    /*
     * 电流采样 ISR 的一拍执行顺序：
     *
     *   原始 ADC -> 零漂/电流重构 -> 故障检查 -> 传感器/观测器
     *   -> 启动状态机/相位选择 -> Clarke/Park -> 速度环/转矩策略
     *   -> dq 电流环 -> 反 Park/补偿/调制 -> PWM
     *
     * 这是一条严格按“采样在前、控制在后、PWM 在末尾”组织的离散控制流水线：
     * 本拍采样永远只驱动本拍末尾的 PWM 更新，而观测器电压模型使用的是上一拍已经
     * 真正作用到电机上的电压。这样可避免把“刚算出来但尚未生效”的命令错误地带回
     * 观测器或控制器，破坏时序因果关系。
     *
     * 任一阶段发现无效样本或故障都会走安全分支，先关闭 PWM，再清控制器状态。
     */
    foc_sensor_feedback_t feedback;
    foc_startup_step_input_t startup_step_input;
    foc_startup_step_output_t startup_step_output;
    foc_dq_t i_dq_meas;
    foc_dq_t i_dq_ref;
    foc_dq_t v_dq;
    foc_alpha_beta_t v_ab;
    foc_phase_duty_t duty;
    const foc_alpha_beta_t *observer_injection = 0;
    foc_motor_safety_snapshot_t safety_snapshot;
    float speed_ref_target_mech_rad_s = motor->speed_command_unit * motor->limits.max_speed_mech_rad_s;
    float speed_ref_mech_rad_s = 0.0f;
    float speed_fb_mech_rad_s = 0.0f;
    bool current_valid = false;

    /*
     * 即使零漂尚未完成，也先更新母线和命令，供 WAIT_BUS/ADC_CALIB 使用。
     * 完整电流换算仍由 CurrentSense 模块在 offset_ready 后执行。
     */
    if (!motor->current_sense.offset_ready)
    {
        /* 启动初期只做零漂累积，不允许未校准电流进入闭环。 */
        foc_current_sense_accumulate_offset(&motor->current_sense, sample);
        motor->fault_flags |= motor->current_sense.fault_flags;
    }
    else
    {
        /* offset_ready 后才把原始码值换算成三相/alpha-beta 电流并做一致性检查。 */
        current_valid = foc_current_sense_process_sample(&motor->current_sense, sample);
    }

    feedback = foc_motor_read_feedback(&motor->port, motor->feedback_source);

    if (feedback.valid &&
        ((!common_math_isfinite(feedback.electrical_angle_rad)) ||
         (!common_math_isfinite(feedback.electrical_speed_rad_s))))
    {
        feedback.valid = false;
        motor->fault_flags |= FOC_FAULT_SENSOR_INVALID |
                              FOC_FAULT_NUMERIC_INVALID;
    }

    if (current_valid &&
        ((!foc_motor_abc_isfinite(&motor->current_sense.i_abc)) ||
         (!foc_motor_ab_isfinite(&motor->current_sense.i_ab)) ||
         (!common_math_isfinite(motor->current_sense.bus_voltage_v))))
    {
        motor->current_sense.fault_flags |= FOC_FAULT_NUMERIC_INVALID;
        motor->fault_flags |= FOC_FAULT_NUMERIC_INVALID;
        current_valid = false;
    }

    if (current_valid)
    {
        /*
         * 观测器使用上一拍实际下发的 alpha-beta 电压，避免把当前尚未计算完成的
         * 电压误当成已经作用于电机的电压。该一拍延迟符合离散控制时序。
         */
        foc_observer_run(&motor->observer,
                         &motor->current_sense.i_ab,
                         &motor->last_v_ab,
                         motor->startup.open_loop_angle_rad,
                         motor->startup.open_loop_speed_rad_s);
    }
    else
    {
        motor->observer.output.valid = false;
    }

    if ((!common_math_isfinite(motor->observer.output.electrical_angle_rad)) ||
        (!common_math_isfinite(motor->observer.output.electrical_speed_rad_s)) ||
        (!foc_motor_ab_isfinite(&motor->observer.output.injection_v_ab)))
    {
        motor->observer.output.valid = false;
        motor->observer.output.locked = false;
        motor->observer.output.injection_v_ab.alpha = 0.0f;
        motor->observer.output.injection_v_ab.beta = 0.0f;

        if (motor->feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
        {
            motor->fault_flags |= FOC_FAULT_OBSERVER_INVALID |
                                  FOC_FAULT_NUMERIC_INVALID;
        }
    }

    /*
     * Safety 在 Startup 之前运行：这样状态机在决定是否允许 PWM 时，已经看到了
     * 本拍最新的母线、电流、温度、Break 和反馈健康状态。
     */
    safety_snapshot.run_request = motor->run_request;
    safety_snapshot.startup_state = motor->startup.state;
    safety_snapshot.feedback_source = motor->feedback_source;
    safety_snapshot.observer_valid = motor->observer.output.valid;
    safety_snapshot.observer_locked = motor->observer.output.locked;
    safety_snapshot.bus_voltage_v = motor->current_sense.bus_voltage_v;
    safety_snapshot.phase_current_a = motor->current_sense.i_abc;
    safety_snapshot.subsystem_faults = motor->current_sense.fault_flags;
    foc_motor_update_safety(&motor->safety,
                            &motor->port,
                            &safety_snapshot,
                            feedback.valid,
                            &motor->fault_flags);

    if (!feedback.valid &&
        motor->feedback_source != FOC_FEEDBACK_SOURCE_SENSORLESS &&
        motor->run_request &&
        motor->startup.state == FOC_STARTUP_STATE_CLOSED_LOOP)
    {
        motor->fault_flags |= FOC_FAULT_SENSOR_INVALID;
    }

    memset(&startup_step_input, 0, sizeof(startup_step_input));
    /*
     * 启动状态机只消费“抽象后的系统状态”，不直接读取子模块内部对象。
     * 这样它既能在真实固件里工作，也便于单元测试中用伪造输入覆盖各种起停场景。
     */
    startup_step_input.run_request = motor->run_request;
    startup_step_input.offset_ready = motor->current_sense.offset_ready;
    startup_step_input.bus_voltage_v = motor->current_sense.bus_voltage_v;
    startup_step_input.feedback = feedback;
    startup_step_input.observer = motor->observer.output;
    startup_step_input.fault_flags = motor->fault_flags;

    foc_startup_step(&motor->startup,
                     &startup_step_input,
                     &startup_step_output,
                     &motor->fault_flags);
    foc_safety_latch_external(&motor->safety, motor->fault_flags);

    if (startup_step_output.closed_loop_ready)
    {
        /* 速度斜坡只在闭环接管后推进，避免启动期间后台命令提前积累。 */
        speed_ref_mech_rad_s = foc_trajectory_step_velocity(&motor->speed_trajectory,
                                                            speed_ref_target_mech_rad_s,
                                                            motor->sample_period_s);
    }
    else
    {
        foc_trajectory_reset(&motor->speed_trajectory, 0.0f);
    }

    if ((!startup_step_output.pwm_enable) || (motor->fault_flags != 0U) || (!current_valid))
    {
        /*
         * 这一分支覆盖三类“本拍绝不能继续驱动功率级”的情况：
         *
         * 1. startup_step_output.pwm_enable == false
         *    启动状态机主动禁止输出，例如仍在 WAIT_BUS、ADC_CALIB、FAULT，
         *    或切换条件尚未满足。
         *
         * 2. motor->fault_flags != 0
         *    顶层任一硬故障已被锁存，例如过流、过压、传感器失效、启动超时等。
         *
         * 3. current_valid == false
         *    本拍电流样本无效，说明当前控制器已经失去可信反馈，不能继续按旧电流
         *    误差推算下一拍电压。
         *
         * 只要满足其中任意一项，就立刻走统一安全出口；这样可以保证“禁止 PWM”
         * 的逻辑只有一处，避免某个异常路径漏掉停机动作。
         *
         * 三相 50% 只是遥测占位，真正的安全动作是 pwm_disable_outputs。
         * 不依赖“写 50% 占空比”关闭功率级，避免驱动使能逻辑差异造成误导通。
         *
         * 同时复位速度环和电流环，可避免故障解除后第一拍带着历史积分量重新使能，
         * 导致突发大电压或大转矩。
         */
        foc_phase_duty_t safe_duty;
        foc_dq_t zero_dq;
        foc_alpha_beta_t zero_ab;

        zero_dq.d = 0.0f;
        zero_dq.q = 0.0f;
        zero_ab.alpha = 0.0f;
        zero_ab.beta = 0.0f;

        /*
         * 这里的 50% 不是“给电机一个安全电压”，而只是给 telemetry 一个统一占位：
         * 从观测和日志角度看，三相中点最容易识别为“未驱动状态”。
         * 真正让功率管截止的动作仍由 pwm_disable_outputs() 完成。
         */
        safe_duty.duty_a = 0.5f;
        safe_duty.duty_b = 0.5f;
        safe_duty.duty_c = 0.5f;

        /*
         * last_v_ab 也必须同步清零。否则下一拍即使 current_valid 仍然为 false，
         * 某些观测器或调试逻辑可能误以为上一拍还给电机施加了非零电压。
         */
        motor->last_v_ab.alpha = 0.0f;
        motor->last_v_ab.beta = 0.0f;

        /*
         * 两级控制器都在这里统一复位：
         * - 速度环避免把旧速度误差积分保留到重新启动后
         * - 电流环避免把旧 dq 电流误差积分保留到重新使能 PWM 后
         *
         * 这相当于告诉控制器：“刚才那条控制链已经中断，下一次重新输出时请从冷状态开始”。
         */
        foc_speed_controller_reset(&motor->speed_ctrl);
        foc_current_controller_reset(&motor->current_ctrl);

        if (motor->port.pwm_disable_outputs != 0)
        {
            /* 平台层在这里执行真正的门驱动关断、MOE 拉低或互补 PWM 停止动作。 */
            motor->port.pwm_disable_outputs(motor->port.user_data);
        }

        /*
         * 即使本拍提前 return，也仍然刷新一次遥测：
         * - 让上位机能看到“为何停机”以及“停机时控制量被清成什么”
         * - 避免 telemetry 残留上一拍的非零 dq 电流、电压或占空比，误导调试
         *
         * speed_fb 置 0 是因为此分支下我们不再信任本拍控制结果；真正的故障原因、
         * 启动状态和 fault_flags 会在 telemetry 里保留下来。
         */
        foc_motor_update_telemetry(motor,
                                   &startup_step_output,
                                   speed_ref_mech_rad_s,
                                   0.0f,
                                   &zero_dq,
                                   &zero_dq,
                                   &zero_dq,
                                   &zero_ab,
                                   &safe_duty);
        return;
    }

    /* 使用状态机选定的统一相位做 Park，控制器无需感知当前是开环还是闭环。 */
    foc_math_park(&motor->current_sense.i_ab, startup_step_output.electrical_angle_rad, &i_dq_meas);

    /* 电流环仍工作在电角速度；速度环和遥测使用机械速度，因此这里完成极对数换算。 */
    speed_fb_mech_rad_s = startup_step_output.electrical_speed_rad_s / motor->motor_params.pole_pairs;

    if (startup_step_output.closed_loop_ready)
    {
        float iq_from_speed = 0.0f;

        /*
         * 正常闭环采用速度环 -> Iq -> MTPA/弱磁 -> Id/Iq 的级联结构。
         * 速度环输出受 max_iq_current_a 限制，转矩策略再决定 Id 分量。
         */
        foc_speed_controller_run(&motor->speed_ctrl,
                                       speed_ref_mech_rad_s,
                                       speed_fb_mech_rad_s,
                                       &iq_from_speed);
        motor->torque_config.strategy = motor->torque_strategy;
        foc_torque_build_current_ref(&motor->torque_config,
                                     iq_from_speed,
                                     startup_step_output.electrical_speed_rad_s,
                                     &i_dq_ref);
    }
    else
    {
        /* 对齐、强拖和切换阶段由启动状态机直接给出 dq 电流，不运行速度 PI。 */
        foc_speed_controller_reset(&motor->speed_ctrl);
        i_dq_ref = startup_step_output.current_ref;
    }

    if ((motor->feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS) &&
        (motor->observer.config.type == FOC_OBSERVER_TYPE_HFI))
    {
        /* 只有明确选择“无感 + HFI”时才叠加高频电压，避免误配置污染有感控制。 */
        observer_injection = &motor->observer.output.injection_v_ab;
    }

    foc_current_controller_run(&motor->current_ctrl,
                               &i_dq_ref,
                               &i_dq_meas,
                               &motor->current_sense.i_abc,
                               startup_step_output.electrical_speed_rad_s,
                               startup_step_output.electrical_angle_rad,
                               motor->current_sense.bus_voltage_v,
                               observer_injection,
                               &v_dq,
                               &v_ab,
                               &duty);

    if ((!foc_motor_dq_isfinite(&i_dq_meas)) ||
        (!foc_motor_dq_isfinite(&i_dq_ref)) ||
        (!foc_motor_dq_isfinite(&v_dq)) ||
        (!foc_motor_ab_isfinite(&v_ab)) ||
        (!foc_motor_duty_is_valid(&duty)))
    {
        foc_dq_t zero_dq;
        foc_alpha_beta_t zero_ab;
        foc_phase_duty_t safe_duty;

        zero_dq.d = 0.0f;
        zero_dq.q = 0.0f;
        zero_ab.alpha = 0.0f;
        zero_ab.beta = 0.0f;
        safe_duty.duty_a = 0.5f;
        safe_duty.duty_b = 0.5f;
        safe_duty.duty_c = 0.5f;

        foc_motor_latch_fault(motor, FOC_FAULT_NUMERIC_INVALID);
        foc_motor_update_telemetry(motor,
                                   &startup_step_output,
                                   speed_ref_mech_rad_s,
                                   speed_fb_mech_rad_s,
                                   &zero_dq,
                                   &zero_dq,
                                   &zero_dq,
                                   &zero_ab,
                                   &safe_duty);
        return;
    }

    /*
     * 保存最终限幅、补偿和注入后的实际电压，下一拍供电压模型观测器使用。
     * 这里保存的是“最终 alpha-beta 电压命令”，而不是 dq PI 原始输出，
     * 因为观测器应看到最接近真实逆变器施加到电机端子的电压。
     */
    motor->last_v_ab = v_ab;

    if (motor->port.pwm_enable_outputs != 0)
    {
        motor->port.pwm_enable_outputs(motor->port.user_data);
    }

    if (motor->port.pwm_write != 0)
    {
        motor->port.pwm_write(motor->port.user_data, &duty);
    }

    foc_motor_update_telemetry(motor,
                               &startup_step_output,
                               speed_ref_mech_rad_s,
                               speed_fb_mech_rad_s,
                               &i_dq_meas,
                               &i_dq_ref,
                               &v_dq,
                               &v_ab,
                               &duty);
}

const foc_runtime_telemetry_t *foc_motor_get_telemetry(const foc_motor_t *motor)
{
    return &motor->telemetry;
}
