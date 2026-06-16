/**
 * @file    foc_motor.c
 * @brief   单轴 FOC 顶层运行时，实现后台状态机和 ADC 快环控制入口。
 *
 * 关键函数:
 * - foc_motor_init_with_config(): 绑定平台端口并初始化所有 FOC 子模块。
 * - foc_motor_background(): 慢环入口，处理运行请求、轨迹、启动和状态迁移。
 * - foc_motor_on_current_sample(): 快环入口，完成电流采样、安全检查、角度反馈和 PWM 输出。
 */
#include "foc_motor.h"

#include <string.h>

#include "foc_config.h"
#include "foc_math.h"
#include "foc_torque.h"

typedef struct
{
    bool valid;
    foc_phase_source_t source;
    float electrical_angle_rad;
    float electrical_speed_rad_s;
    uint32_t fault_flags;
} foc_motor_selected_phase_t;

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

static void foc_motor_make_zero_dq(foc_dq_t *value)
{
    value->d = 0.0f;
    value->q = 0.0f;
}

static void foc_motor_make_zero_ab(foc_alpha_beta_t *value)
{
    value->alpha = 0.0f;
    value->beta = 0.0f;
}

static void foc_motor_make_disabled_duty(foc_phase_duty_t *duty)
{
    duty->duty_a = 0.5f;
    duty->duty_b = 0.5f;
    duty->duty_c = 0.5f;
}

static void foc_motor_disable_power_stage(foc_motor_t *motor)
{
    foc_motor_make_zero_ab(&motor->last_v_ab);
    foc_speed_controller_reset(&motor->speed_ctrl);
    foc_current_controller_reset(&motor->current_ctrl);

    if (motor->port.pwm_disable_outputs != 0)
    {
        motor->port.pwm_disable_outputs(motor->port.user_data);
    }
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
    motor->config.start_sequence.feedback_source = motor->feedback_source;
    motor->config.start_sequence.sample_period_s = motor->sample_period_s;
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
    foc_encoder_init(&motor->encoder, &motor->config.encoder);
    foc_start_sequence_init(&motor->start_sequence, &motor->config.start_sequence);
    foc_safety_init(&motor->safety, &motor->config.safety);
}

static foc_sensor_feedback_t foc_motor_read_feedback(const foc_port_t *port,
                                                     foc_feedback_source_t feedback_source)
{
    foc_sensor_feedback_t feedback;

    memset(&feedback, 0, sizeof(feedback));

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

static foc_phase_source_t foc_motor_sensor_phase_source(foc_feedback_source_t feedback_source)
{
    if (feedback_source == FOC_FEEDBACK_SOURCE_HALL)
    {
        return FOC_PHASE_SOURCE_HALL;
    }

    if (feedback_source == FOC_FEEDBACK_SOURCE_ENCODER)
    {
        return FOC_PHASE_SOURCE_ENCODER;
    }

    return FOC_PHASE_SOURCE_OPEN_LOOP;
}

static bool foc_motor_get_feedback_phase(const foc_motor_t *motor,
                                         const foc_sensor_feedback_t *feedback,
                                         foc_sensor_feedback_t *phase_feedback,
                                         foc_phase_source_t *phase_source)
{
    memset(phase_feedback, 0, sizeof(*phase_feedback));
    *phase_source = FOC_PHASE_SOURCE_OPEN_LOOP;

    if (motor->feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
    {
        if ((!motor->observer.output.valid) || (!motor->observer.output.locked))
        {
            return false;
        }

        phase_feedback->valid = true;
        phase_feedback->electrical_angle_rad = motor->observer.output.electrical_angle_rad;
        phase_feedback->electrical_speed_rad_s = motor->observer.output.electrical_speed_rad_s;
        *phase_source = FOC_PHASE_SOURCE_OBSERVER;
        return true;
    }

    if (motor->feedback_source == FOC_FEEDBACK_SOURCE_OPEN_LOOP)
    {
        return false;
    }

    if (!feedback->valid)
    {
        return false;
    }

    *phase_feedback = *feedback;
    *phase_source = foc_motor_sensor_phase_source(motor->feedback_source);
    return true;
}

static foc_motor_selected_phase_t foc_motor_make_open_loop_phase(
    const foc_start_sequence_step_result_t *start_sequence_result)
{
    foc_motor_selected_phase_t selected;

    memset(&selected, 0, sizeof(selected));
    selected.valid = true;
    selected.source = FOC_PHASE_SOURCE_OPEN_LOOP;
    selected.electrical_angle_rad = start_sequence_result->open_loop_angle_rad;
    selected.electrical_speed_rad_s = start_sequence_result->open_loop_speed_rad_s;

    return selected;
}

static foc_motor_selected_phase_t foc_motor_select_phase(const foc_motor_t *motor,
                                                        const foc_start_sequence_step_result_t *start_sequence_result,
                                                        const foc_sensor_feedback_t *feedback)
{
    foc_motor_selected_phase_t selected;

    /*
     * 相位选择器把启动序列的阶段结果转换成本拍 FOC 真正使用的电角度：
     *   - 对齐/强拖阶段：直接使用启动器生成的开环角度和速度；
     *   - handoff 阶段：在开环相位和反馈相位之间按比例平滑混合；
     *   - 闭环阶段：完全使用传感器或观测器反馈相位。
     */
    selected = foc_motor_make_open_loop_phase(start_sequence_result);

    if (start_sequence_result->handoff_active || start_sequence_result->speed_loop_ready)
    {
        foc_sensor_feedback_t phase_feedback;
        foc_phase_source_t feedback_phase_source;

        /*
         * 只有进入交接或闭环后才强制要求反馈相位。对齐/开环强拖阶段即使反馈
         * 暂时不可用，也仍可依靠启动器的开环轨迹继续运行。
         */
        if (!foc_motor_get_feedback_phase(motor,
                                          feedback,
                                          &phase_feedback,
                                          &feedback_phase_source))
        {
            /*
             * 无感交接期和闭环期故障语义不同：交接期是观测器尚未可信，
             * 闭环后则是已经接管又丢锁；有传感器模式统一报传感器无效。
             */
            selected.valid = false;
            selected.fault_flags =
                (motor->feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS) ?
                (start_sequence_result->speed_loop_ready ?
                 FOC_FAULT_OBSERVER_UNLOCKED : FOC_FAULT_OBSERVER_INVALID) :
                FOC_FAULT_SENSOR_INVALID;
            return selected;
        }

        /*
         * 这里记录的是闭环侧反馈来源。handoff 期间最终角度仍是开环端点
         * 和该反馈端点的混合值，用于遥测时区分 observer/hall/encoder。
         */
        selected.source = feedback_phase_source;

        if (start_sequence_result->handoff_active)
        {
            float ratio = foc_math_clampf(start_sequence_result->handoff_ratio, 0.0f, 1.0f);

            /*
             * 角度有 2pi 包络，不能直接线性相加。foc_math_blend_angle 会沿
             * 最短角差从开环角度过渡到反馈角度，避免跨 0/2pi 时绕远路。
             */
            selected.electrical_angle_rad =
                foc_math_blend_angle(start_sequence_result->open_loop_angle_rad,
                                     phase_feedback.electrical_angle_rad,
                                     ratio);
            selected.electrical_speed_rad_s =
                ((1.0f - ratio) * start_sequence_result->open_loop_speed_rad_s) +
                (ratio * phase_feedback.electrical_speed_rad_s);
        }
        else
        {
            /* handoff 结束后，电流环和速度环都完全使用闭环反馈相位。 */
            selected.electrical_angle_rad = phase_feedback.electrical_angle_rad;
            selected.electrical_speed_rad_s = phase_feedback.electrical_speed_rad_s;
        }
    }

    return selected;
}

static void foc_motor_build_start_sequence_input(const foc_motor_t *motor,
                                                 const foc_sensor_feedback_t *feedback,
                                                 foc_start_sequence_step_input_t *start_sequence_input)
{
    memset(start_sequence_input, 0, sizeof(*start_sequence_input));

    start_sequence_input->run_request = motor->run_request;
    start_sequence_input->offset_ready = motor->current_sense.offset_ready;
    start_sequence_input->bus_voltage_v = motor->current_sense.bus_voltage_v;
    start_sequence_input->feedback_valid = feedback->valid;
    start_sequence_input->observer_valid = motor->observer.output.valid;
    start_sequence_input->observer_locked = motor->observer.output.locked;
    start_sequence_input->fault_flags = motor->fault_flags;
}

static bool foc_motor_update_current_measurement(foc_motor_t *motor,
                                                 const foc_adc_raw_sample_t *sample)
{
    bool current_valid = false;

    /*
     * 即使零漂尚未完成，也先让 CurrentSense 刷新母线电压和 ADC 辅助输入，
     * 供 WAIT_BUS/ADC_CALIB、安全检查和遥测使用。完整电流换算仍在 offset_ready
     * 后执行。
     */
    if (!motor->current_sense.offset_ready)
    {
        /* 启动初期只做零漂累积，不允许未校准电流进入闭环。 */
        foc_current_sense_accumulate_offset(&motor->current_sense, sample);
        motor->fault_flags |= motor->current_sense.fault_flags;
        return false;
    }

    /* offset_ready 后才把原始码值换算成三相/alpha-beta 电流并做一致性检查。 */
    current_valid = foc_current_sense_process_sample(&motor->current_sense, sample);

    if (current_valid &&
        ((!foc_motor_abc_isfinite(&motor->current_sense.i_abc)) ||
         (!foc_motor_ab_isfinite(&motor->current_sense.i_ab)) ||
         (!common_math_isfinite(motor->current_sense.bus_voltage_v))))
    {
        motor->current_sense.fault_flags |= FOC_FAULT_NUMERIC_INVALID;
        motor->fault_flags |= FOC_FAULT_NUMERIC_INVALID;
        current_valid = false;
    }

    return current_valid;
}

static void foc_motor_reject_invalid_feedback(foc_motor_t *motor,
                                              foc_sensor_feedback_t *feedback)
{
    if (feedback->valid &&
        ((!common_math_isfinite(feedback->electrical_angle_rad)) ||
         (!common_math_isfinite(feedback->electrical_speed_rad_s))))
    {
        feedback->valid = false;
        motor->fault_flags |= FOC_FAULT_SENSOR_INVALID |
                              FOC_FAULT_NUMERIC_INVALID;
    }
}

static void foc_motor_update_observer_estimate(foc_motor_t *motor,
                                               bool current_valid)
{
    if (current_valid)
    {
        /*
         * 观测器使用上一拍实际下发的 alpha-beta 电压，避免把当前尚未计算完成的
         * 电压误当成已经作用于电机的电压。该一拍延迟符合离散控制时序。
         */
        foc_observer_run(&motor->observer,
                         &motor->current_sense.i_ab,
                         &motor->last_v_ab,
                         motor->start_sequence.open_loop_angle_rad,
                         motor->start_sequence.open_loop_speed_rad_s);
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
}

static foc_dq_t foc_motor_select_current_ref(
    foc_motor_t *motor,
    const foc_start_sequence_step_result_t *start_sequence_result,
    float speed_ref_mech_rad_s,
    float speed_fb_mech_rad_s,
    float electrical_speed_rad_s)
{
    foc_dq_t current_ref;

    foc_motor_make_zero_dq(&current_ref);

    if (start_sequence_result->speed_loop_ready)
    {
        float iq_from_speed = 0.0f;

        foc_speed_controller_run(&motor->speed_ctrl,
                                 speed_ref_mech_rad_s,
                                 speed_fb_mech_rad_s,
                                 &iq_from_speed);
        motor->torque_config.strategy = motor->torque_strategy;
        foc_torque_build_current_ref(&motor->torque_config,
                                     iq_from_speed,
                                     electrical_speed_rad_s,
                                     &current_ref);
    }
    else
    {
        foc_speed_controller_reset(&motor->speed_ctrl);
        current_ref = start_sequence_result->start_sequence_current_ref;
    }

    return current_ref;
}

static bool foc_motor_control_outputs_are_valid(const foc_dq_t *i_dq_meas,
                                                const foc_dq_t *i_dq_ref,
                                                const foc_dq_t *v_dq,
                                                const foc_alpha_beta_t *v_ab,
                                                const foc_phase_duty_t *duty)
{
    return foc_motor_dq_isfinite(i_dq_meas) &&
           foc_motor_dq_isfinite(i_dq_ref) &&
           foc_motor_dq_isfinite(v_dq) &&
           foc_motor_ab_isfinite(v_ab) &&
           foc_motor_duty_is_valid(duty);
}

static void foc_motor_write_power_stage(foc_motor_t *motor,
                                        const foc_phase_duty_t *duty)
{
    if (motor->port.pwm_enable_outputs != 0)
    {
        motor->port.pwm_enable_outputs(motor->port.user_data);
    }

    if (motor->port.pwm_write != 0)
    {
        motor->port.pwm_write(motor->port.user_data, duty);
    }
}

static void foc_motor_update_safety(foc_motor_t *motor, bool feedback_valid)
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
    input.run_request = motor->run_request;
    input.waiting_for_bus =
        (motor->start_sequence.state == FOC_START_SEQUENCE_STATE_IDLE) ||
        (motor->start_sequence.state == FOC_START_SEQUENCE_STATE_WAIT_BUS);
    input.feedback_required =
        (motor->start_sequence.state == FOC_START_SEQUENCE_STATE_TRANSITION) ||
        (motor->start_sequence.state == FOC_START_SEQUENCE_STATE_CLOSED_LOOP);

    if (motor->feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
    {
        feedback_valid =
            motor->observer.output.valid && motor->observer.output.locked;
    }

    input.feedback_valid = feedback_valid;
    input.bus_voltage_v = motor->current_sense.bus_voltage_v;
    input.phase_current_a = motor->current_sense.i_abc;
    input.subsystem_faults = motor->current_sense.fault_flags;

    if (motor->port.hardware_fault_active != 0)
    {
        input.hardware_break_active =
            motor->port.hardware_fault_active(motor->port.user_data);
    }

    if (motor->port.get_temperature_c != 0)
    {
        input.temperature_valid =
            motor->port.get_temperature_c(motor->port.user_data,
                                          &input.temperature_c);
    }

    /*
     * 不论本拍电流样本是否有效，都必须汇入 CurrentSense 故障。
     * 旧实现只在 process_sample() 返回 true 时合并，导致 ADC 饱和或三相和异常
     * 只关闭当拍 PWM、却没有锁存顶层故障，下一拍可能重新使能功率级。
     */
    motor->fault_flags |= foc_safety_step_fast(&motor->safety, &input);
}

static void foc_motor_update_telemetry(foc_motor_t *motor,
                                       const foc_motor_selected_phase_t *selected_phase,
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
     *  - selected_phase 表示最终相位来源和最终电角度
     *  - i_dq_ref / v_dq / v_ab / duty 反映保护、限幅和注入之后的真实命令
     *
     * 这样上位机或日志在分析故障拍时，能看到 PWM 最终为什么被禁止、控制器最终
     * 想输出什么、观测器是否同时给出了注入电压。
     */
    motor->telemetry.start_sequence_state = motor->start_sequence.state;
    motor->telemetry.phase_source = selected_phase->source;
    motor->telemetry.feedback_source = motor->feedback_source;
    motor->telemetry.observer_type = motor->observer.config.type;
    motor->telemetry.fault_flags = motor->fault_flags;
    motor->telemetry.current_sense_fault_flags = motor->current_sense.fault_flags;
    motor->telemetry.safety_warning_flags = motor->safety.warning_flags;
    motor->telemetry.i2t_load = motor->safety.i2t_load;
    motor->telemetry.bus_voltage_v = motor->current_sense.bus_voltage_v;
    motor->telemetry.speed_ref_mech_rad_s = speed_ref_mech_rad_s;
    motor->telemetry.speed_fb_mech_rad_s = speed_fb_mech_rad_s;
    motor->telemetry.electrical_angle_rad = selected_phase->electrical_angle_rad;
    motor->telemetry.i_abc = motor->current_sense.i_abc;
    motor->telemetry.i_ab = motor->current_sense.i_ab;
    motor->telemetry.i_dq = *i_dq_meas;
    motor->telemetry.i_dq_ref = *i_dq_ref;
    motor->telemetry.v_dq = *v_dq;
    motor->telemetry.v_ab = *v_ab;
    motor->telemetry.observer_injection_v_ab = motor->observer.output.injection_v_ab;
    motor->telemetry.duty = *duty;
}

static void foc_motor_update_disabled_telemetry(foc_motor_t *motor,
                                                const foc_motor_selected_phase_t *selected_phase,
                                                float speed_ref_mech_rad_s,
                                                float speed_fb_mech_rad_s)
{
    foc_phase_duty_t safe_duty;
    foc_dq_t zero_dq;
    foc_alpha_beta_t zero_ab;

    foc_motor_make_zero_dq(&zero_dq);
    foc_motor_make_zero_ab(&zero_ab);
    foc_motor_make_disabled_duty(&safe_duty);

    foc_motor_update_telemetry(motor,
                               selected_phase,
                               speed_ref_mech_rad_s,
                               speed_fb_mech_rad_s,
                               &zero_dq,
                               &zero_dq,
                               &zero_dq,
                               &zero_ab,
                               &safe_duty);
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
        foc_start_sequence_reset(&motor->start_sequence);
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
    foc_start_sequence_step_input_t start_sequence_step_input;
    foc_start_sequence_step_result_t start_sequence_step_result;
    foc_motor_selected_phase_t selected_phase;
    foc_dq_t i_dq_meas;
    foc_dq_t i_dq_ref;
    foc_dq_t v_dq;
    foc_alpha_beta_t v_ab;
    foc_phase_duty_t duty;
    const foc_alpha_beta_t *observer_injection = 0;
    float speed_ref_mech_rad_s = 0.0f;
    float speed_fb_mech_rad_s = 0.0f;
    bool current_valid = false;

    current_valid = foc_motor_update_current_measurement(motor, sample);
    feedback = foc_motor_read_feedback(&motor->port, motor->feedback_source);
    foc_motor_reject_invalid_feedback(motor, &feedback);
    foc_motor_update_observer_estimate(motor, current_valid);

    /*
     * Safety 在启动序列之前运行：这样状态机在决定是否允许 PWM 时，已经看到了
     * 本拍最新的母线、电流、温度、Break 和反馈健康状态。
     */
    foc_motor_update_safety(motor, feedback.valid);

    foc_motor_build_start_sequence_input(motor, &feedback, &start_sequence_step_input);
    foc_start_sequence_step(&motor->start_sequence,
                            &start_sequence_step_input,
                            &start_sequence_step_result,
                            &motor->fault_flags);

    selected_phase = foc_motor_make_open_loop_phase(&start_sequence_step_result);
    foc_safety_latch_external(&motor->safety, motor->fault_flags);

    if (start_sequence_step_result.speed_loop_ready)
    {
        /* 速度斜坡只在闭环接管后推进，避免启动期间后台命令提前积累。 */
        speed_ref_mech_rad_s = foc_trajectory_step_velocity(&motor->speed_trajectory,
                                                            motor->speed_command_unit *
                                                            motor->limits.max_speed_mech_rad_s,
                                                            motor->sample_period_s);
    }
    else
    {
        foc_trajectory_reset(&motor->speed_trajectory, 0.0f);
    }

    /*
     * 先用启动许可、电流有效性和已锁存故障做基础闸门。只有本拍确实可能输出 PWM，
     * 才继续检查闭环相位，避免在已停机路径上追加无关的传感器/观测器故障。
     */
    if ((!start_sequence_step_result.pwm_enable) ||
        (!current_valid) ||
        (motor->fault_flags != 0U))
    {
        foc_motor_disable_power_stage(motor);

        /*
         * 即使本拍提前 return，也仍然刷新一次遥测：
         * - 让上位机能看到“为何停机”以及“停机时控制量被清成什么”
         * - 避免 telemetry 残留上一拍的非零 dq 电流、电压或占空比，误导调试
         *
         * speed_fb 置 0 是因为此分支下我们不再信任本拍控制结果；真正的故障原因、
         * 启动状态和 fault_flags 会在 telemetry 里保留下来。
         */
        foc_motor_update_disabled_telemetry(motor,
                                            &selected_phase,
                                            speed_ref_mech_rad_s,
                                            0.0f);
        return;
    }

    selected_phase = foc_motor_select_phase(motor, &start_sequence_step_result, &feedback);
    if (!selected_phase.valid)
    {
        motor->fault_flags |= selected_phase.fault_flags;
        foc_safety_latch_external(&motor->safety, selected_phase.fault_flags);
        foc_motor_disable_power_stage(motor);
        foc_motor_update_disabled_telemetry(motor,
                                            &selected_phase,
                                            speed_ref_mech_rad_s,
                                            0.0f);
        return;
    }

    foc_math_park(&motor->current_sense.i_ab,
                  selected_phase.electrical_angle_rad,
                  &i_dq_meas);

    /* 电流环仍工作在电角速度；速度环和遥测使用机械速度，因此这里完成极对数换算。 */
    speed_fb_mech_rad_s =
        selected_phase.electrical_speed_rad_s / motor->motor_params.pole_pairs;

    i_dq_ref =
        foc_motor_select_current_ref(motor,
                                     &start_sequence_step_result,
                                     speed_ref_mech_rad_s,
                                     speed_fb_mech_rad_s,
                                     selected_phase.electrical_speed_rad_s);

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
                               selected_phase.electrical_speed_rad_s,
                               selected_phase.electrical_angle_rad,
                               motor->current_sense.bus_voltage_v,
                               observer_injection,
                               &v_dq,
                               &v_ab,
                               &duty);

    if (!foc_motor_control_outputs_are_valid(&i_dq_meas,
                                             &i_dq_ref,
                                             &v_dq,
                                             &v_ab,
                                             &duty))
    {
        foc_motor_latch_fault(motor, FOC_FAULT_NUMERIC_INVALID);
        foc_motor_update_disabled_telemetry(motor,
                                            &selected_phase,
                                            speed_ref_mech_rad_s,
                                            speed_fb_mech_rad_s);
        return;
    }

    /*
     * 保存最终限幅、补偿和注入后的实际电压，下一拍供电压模型观测器使用。
     * 这里保存的是“最终 alpha-beta 电压命令”，而不是 dq PI 原始输出，
     * 因为观测器应看到最接近真实逆变器施加到电机端子的电压。
     */
    motor->last_v_ab = v_ab;

    foc_motor_write_power_stage(motor, &duty);

    foc_motor_update_telemetry(motor,
                               &selected_phase,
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
