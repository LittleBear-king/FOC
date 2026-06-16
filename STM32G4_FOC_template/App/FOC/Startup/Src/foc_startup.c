/**
 * @file    foc_startup.c
 * @brief   FOC 启动序列实现，覆盖对齐、开环加速、闭环 handoff 和失败回退。
 *
 * 关键函数:
 * - foc_start_sequence_step(): 启动序列主入口，输出安全默认值或当前启动动作。
 * - foc_start_sequence_enter_state(): 统一状态切换和驻留计时复位。
 */
#include "foc_startup.h"

#include <string.h>

#include "foc_math.h"

static void foc_start_sequence_result_safe(foc_start_sequence_step_result_t *step_result)
{
    /*
     * 每拍先建立“PWM 关闭、零启动电流”的安全默认结果。
     * 任一状态若忘记显式赋值，结果仍然是停机而不是保留上一拍危险命令。
     */
    step_result->pwm_enable = false;
    step_result->speed_loop_ready = false;
    step_result->handoff_active = false;
    step_result->start_sequence_current_ref.d = 0.0f;
    step_result->start_sequence_current_ref.q = 0.0f;
    step_result->open_loop_angle_rad = 0.0f;
    step_result->open_loop_speed_rad_s = 0.0f;
    step_result->handoff_ratio = 0.0f;
}

static void foc_start_sequence_enter_state(foc_start_sequence_t *start_sequence,
                                           foc_start_sequence_state_t state)
{
    /* 状态切换统一清零驻留时间，避免各分支遗漏计时器复位。 */
    start_sequence->state = state;
    start_sequence->state_time_s = 0.0f;

    if (state != FOC_START_SEQUENCE_STATE_TRANSITION)
    {
        start_sequence->transition_ratio = 0.0f;
    }
}

static float foc_start_sequence_ramp_ratio(float elapsed_s, float ramp_time_s)
{
    /* 将状态驻留时间转换成 [0,1] 的线性软启动系数。 */
    if (ramp_time_s <= 1.0e-6f)
    {
        return 1.0f;
    }

    return foc_math_clampf(elapsed_s / ramp_time_s, 0.0f, 1.0f);
}

static bool foc_start_sequence_feedback_available(foc_feedback_source_t feedback_source,
                                                  bool feedback_valid,
                                                  bool observer_valid,
                                                  bool observer_locked)
{
    /*
     * 无感启动要求 valid 和 locked 同时成立；单纯“本拍有输出”不足以证明已收敛。
     * 有传感器模式只检查统一反馈接口的 valid 标志。
     */
    if (feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
    {
        return observer_valid && observer_locked;
    }

    return feedback_valid;
}

static bool foc_start_sequence_can_skip_open_loop(const foc_start_sequence_t *start_sequence,
                                                  const foc_start_sequence_step_input_t *step_input)
{
    return start_sequence->config.allow_direct_closed_loop &&
           (start_sequence->config.feedback_source != FOC_FEEDBACK_SOURCE_SENSORLESS) &&
           step_input->feedback_valid;
}

static bool foc_start_sequence_sensorless_ready_for_transition(const foc_start_sequence_t *start_sequence)
{
    return (start_sequence->observer_valid_time_s >= start_sequence->config.observer_lock_time_s) &&
           (start_sequence->open_loop_speed_rad_s >= start_sequence->config.open_loop_target_rad_s);
}

static bool foc_start_sequence_sensor_ready_for_transition(const foc_start_sequence_t *start_sequence,
                                                           const foc_start_sequence_step_input_t *step_input)
{
    float sensor_transition_speed_rad_s = 0.5f * start_sequence->config.open_loop_target_rad_s;

    return step_input->feedback_valid &&
           (start_sequence->open_loop_speed_rad_s >= sensor_transition_speed_rad_s);
}

static bool foc_start_sequence_ready_for_transition(const foc_start_sequence_t *start_sequence,
                                                    const foc_start_sequence_step_input_t *step_input)
{
    if (start_sequence->config.feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
    {
        return foc_start_sequence_sensorless_ready_for_transition(start_sequence);
    }

    return foc_start_sequence_sensor_ready_for_transition(start_sequence, step_input);
}

static uint32_t foc_start_sequence_transition_feedback_fault(const foc_start_sequence_t *start_sequence,
                                                             const foc_start_sequence_step_input_t *step_input)
{
    if (start_sequence->config.feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
    {
        if (!step_input->observer_valid)
        {
            return FOC_FAULT_OBSERVER_INVALID;
        }

        if (!step_input->observer_locked)
        {
            return FOC_FAULT_OBSERVER_UNLOCKED;
        }

        return 0U;
    }

    if (!step_input->feedback_valid)
    {
        return FOC_FAULT_SENSOR_INVALID;
    }

    return 0U;
}

void foc_start_sequence_init(foc_start_sequence_t *start_sequence, const foc_start_sequence_config_t *config)
{
    memset(start_sequence, 0, sizeof(*start_sequence));
    start_sequence->config = *config;
    start_sequence->state = FOC_START_SEQUENCE_STATE_IDLE;
}

void foc_start_sequence_reset(foc_start_sequence_t *start_sequence)
{
    foc_start_sequence_config_t config = start_sequence->config;

    memset(start_sequence, 0, sizeof(*start_sequence));
    start_sequence->config = config;
    start_sequence->state = FOC_START_SEQUENCE_STATE_IDLE;
}

void foc_start_sequence_step(foc_start_sequence_t *start_sequence,
                             const foc_start_sequence_step_input_t *step_input,
                             foc_start_sequence_step_result_t *step_result,
                             uint32_t *fault_flags)
{
    /*
     * 状态机每拍都先生成安全默认结果，再根据当前状态逐步“打开权限”：
     * WAIT_BUS 只等待电源，ADC_CALIB 只等待零漂，对齐/强拖阶段只允许启动电流，
     * 直到 CLOSED_LOOP 才声明速度环可以正式接管。最终相位由 Motor 顶层选择。
     */
    foc_start_sequence_result_safe(step_result);

    if (!step_input->run_request)
    {
        /* 停机请求立即清空启动历史，下次启动重新校准、对齐并建立观测器状态。 */
        foc_start_sequence_reset(start_sequence);
        return;
    }

    if ((step_input->fault_flags != 0U) ||
        ((*fault_flags) != 0U && start_sequence->state != FOC_START_SEQUENCE_STATE_IDLE))
    {
        /* 任一硬故障优先于正常状态转换，后续统一进入 FAULT 关闭 PWM。 */
        foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_FAULT);
    }

    start_sequence->state_time_s += start_sequence->config.sample_period_s;
    start_sequence->total_time_s += start_sequence->config.sample_period_s;

    if ((start_sequence->state != FOC_START_SEQUENCE_STATE_CLOSED_LOOP) &&
        (start_sequence->total_time_s > start_sequence->config.start_sequence_timeout_s))
    {
        /* 超时覆盖等待、校准、对齐、强拖和切换，防止状态机无限卡住。 */
        foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_FAULT);
        *fault_flags |= FOC_FAULT_START_SEQUENCE_TIMEOUT;
    }

    if (foc_start_sequence_feedback_available(start_sequence->config.feedback_source,
                                       step_input->feedback_valid,
                                       step_input->observer_valid,
                                       step_input->observer_locked))
    {
        /*
         * 使用连续有效时间而不是累计有效时间：中间任何一次失锁都会清零。
         * 这能过滤临界速度附近偶发的一两拍“假锁定”。
         */
        start_sequence->observer_valid_time_s += start_sequence->config.sample_period_s;
    }
    else
    {
        start_sequence->observer_valid_time_s = 0.0f;
    }

    switch (start_sequence->state)
    {
        case FOC_START_SEQUENCE_STATE_IDLE:
            /* 收到运行请求后先检查母线，不允许直接使能功率级。 */
            foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_WAIT_BUS);
            break;

        case FOC_START_SEQUENCE_STATE_WAIT_BUS:
            /* 欠压时只等待，允许电源上电过程自然建立母线。 */
            if (step_input->bus_voltage_v >= start_sequence->config.min_bus_voltage_v)
            {
                foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_ADC_CALIB);
            }
            break;

        case FOC_START_SEQUENCE_STATE_ADC_CALIB:
            /*
             * 零漂校准期间 PWM 保持关闭，确保采样到模拟链路偏置而非相电流。
             * offset_ready 由 CurrentSense 模块负责判定。
             */
            if (step_input->offset_ready)
            {
                start_sequence->open_loop_angle_rad = start_sequence->config.align_angle_rad;
                start_sequence->open_loop_speed_rad_s = 0.0f;
                foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_ALIGNMENT);
            }
            break;

        case FOC_START_SEQUENCE_STATE_ALIGNMENT:
        {
            /*
             * 固定电角度并逐步施加正 Id，把转子磁极拉到已知方向。
             * 电流软爬升可降低齿槽冲击；align_time 要足够等待机械稳定，
             * 但不宜过长，以免转子锁定时持续发热。
            */
            float align_ratio = foc_start_sequence_ramp_ratio(start_sequence->state_time_s,
                                                              start_sequence->config.align_current_ramp_time_s);

            step_result->pwm_enable = true;
            step_result->open_loop_angle_rad = start_sequence->config.align_angle_rad;
            step_result->open_loop_speed_rad_s = 0.0f;
            step_result->start_sequence_current_ref.d = start_sequence->config.align_current_a * align_ratio;
            step_result->start_sequence_current_ref.q = 0.0f;

            if (start_sequence->state_time_s >= start_sequence->config.align_time_s)
            {
                if (foc_start_sequence_can_skip_open_loop(start_sequence, step_input))
                {
                    /* 霍尔/绝对值编码器有效时可跳过强拖，减少启动时间和反转风险。 */
                    foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_CLOSED_LOOP);
                }
                else
                {
                    foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_OPEN_LOOP);
                }
            }
            break;
        }

        case FOC_START_SEQUENCE_STATE_OPEN_LOOP:
        {
            /*
             * IF 强拖：不用反馈角度，按电角加速度积分出速度和角度，同时软启动 Iq。
             * 加速度过大时转子会跟不上旋转磁场而失步；Iq 过小则无法克服负载转矩。
             */
            float iq_ratio = foc_start_sequence_ramp_ratio(start_sequence->state_time_s,
                                                           start_sequence->config.open_loop_current_ramp_time_s);

            step_result->pwm_enable = true;

            start_sequence->open_loop_speed_rad_s += start_sequence->config.open_loop_accel_rad_s2 *
                                                     start_sequence->config.sample_period_s;
            start_sequence->open_loop_speed_rad_s = foc_math_clampf(start_sequence->open_loop_speed_rad_s,
                                                                    0.0f,
                                                                    start_sequence->config.open_loop_target_rad_s);
            start_sequence->open_loop_angle_rad = foc_math_wrap_0_2pi(start_sequence->open_loop_angle_rad +
                                                                      (start_sequence->open_loop_speed_rad_s *
                                                                       start_sequence->config.sample_period_s));

            step_result->open_loop_angle_rad = start_sequence->open_loop_angle_rad;
            step_result->open_loop_speed_rad_s = start_sequence->open_loop_speed_rad_s;
            step_result->start_sequence_current_ref.d = 0.0f;
            step_result->start_sequence_current_ref.q = start_sequence->config.open_loop_iq_a * iq_ratio;

            /*
             * 无感模式要求达到可观测速度并连续锁定；有传感器模式只需反馈可信且
             * 开环速度过半，避免过早用低速抖动反馈接管。
             */
            if (foc_start_sequence_ready_for_transition(start_sequence, step_input))
            {
                foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_TRANSITION);
            }
            break;
        }

        case FOC_START_SEQUENCE_STATE_TRANSITION:
        {
            uint32_t feedback_fault = 0U;
            float iq_fade_ratio = 0.0f;

            /*
             * 切换阶段只发布开环端点、启动电流和 handoff_ratio。
             * 反馈端点由 Motor 顶层根据选定相位源读取并混合。
             * handoff_ratio 从 0 到 1；启动 Iq 仅缓慢下降，避免速度环尚未建立
             * 输出时转矩突然归零。闭环后速度环再接管完整 Iq 命令。
            */
            start_sequence->transition_ratio = foc_start_sequence_ramp_ratio(start_sequence->state_time_s,
                                                                            start_sequence->config.transition_time_s);
            iq_fade_ratio = 1.0f - (0.5f * start_sequence->transition_ratio);

            step_result->pwm_enable = true;
            step_result->handoff_active = true;
            step_result->open_loop_angle_rad = start_sequence->open_loop_angle_rad;
            step_result->open_loop_speed_rad_s = start_sequence->open_loop_speed_rad_s;
            step_result->start_sequence_current_ref.d = 0.0f;
            step_result->start_sequence_current_ref.q = start_sequence->config.open_loop_iq_a * iq_fade_ratio;
            step_result->handoff_ratio = start_sequence->transition_ratio;

            feedback_fault = foc_start_sequence_transition_feedback_fault(start_sequence, step_input);
            if (feedback_fault != 0U)
            {
                /* 切换过程中反馈失效直接失败，不继续用不可信角度驱动功率级。 */
                foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_FAULT);
                *fault_flags |= feedback_fault;
                break;
            }

            if (start_sequence->transition_ratio >= 1.0f)
            {
                foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_CLOSED_LOOP);
            }
            break;
        }

        case FOC_START_SEQUENCE_STATE_CLOSED_LOOP:
            /* 启动完成后只声明运行权限和速度环接管权；反馈健康由 Motor/Safety 管。 */
            step_result->pwm_enable = true;
            step_result->speed_loop_ready = true;
            step_result->handoff_ratio = 1.0f;
            break;

        case FOC_START_SEQUENCE_STATE_FAULT:
            /* 保持 PWM 禁止并锁存启动失败，等待外部撤销运行请求后复位。 */
            step_result->pwm_enable = false;
            *fault_flags |= FOC_FAULT_START_SEQUENCE_FAILED;
            break;

        default:
            foc_start_sequence_enter_state(start_sequence, FOC_START_SEQUENCE_STATE_FAULT);
            *fault_flags |= FOC_FAULT_INTERNAL;
            break;
    }
}
