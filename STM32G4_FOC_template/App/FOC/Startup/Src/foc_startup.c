#include "foc_startup.h"

#include <string.h>

#include "foc_math.h"

static void foc_startup_output_safe(foc_startup_step_output_t *step_output)
{
    /*
     * 每拍先建立“PWM 关闭、零电流”的安全默认输出。
     * 任一状态若忘记显式赋值，结果仍然是停机而不是保留上一拍危险命令。
     */
    step_output->pwm_enable = false;
    step_output->phase_source = FOC_PHASE_SOURCE_OPEN_LOOP;
    step_output->electrical_angle_rad = 0.0f;
    step_output->electrical_speed_rad_s = 0.0f;
    step_output->current_ref.d = 0.0f;
    step_output->current_ref.q = 0.0f;
    step_output->handoff_ratio = 0.0f;
    step_output->closed_loop_ready = false;
}

static void foc_startup_enter_state(foc_startup_t *startup, foc_startup_state_t state)
{
    /* 状态切换统一清零驻留时间，避免各分支遗漏计时器复位。 */
    startup->state = state;
    startup->state_time_s = 0.0f;

    if (state != FOC_STARTUP_STATE_TRANSITION)
    {
        startup->transition_ratio = 0.0f;
    }
}

static float foc_startup_ramp_ratio(float elapsed_s, float ramp_time_s)
{
    /* 将状态驻留时间转换成 [0,1] 的线性软启动系数。 */
    if (ramp_time_s <= 1.0e-6f)
    {
        return 1.0f;
    }

    return foc_math_clampf(elapsed_s / ramp_time_s, 0.0f, 1.0f);
}

static float foc_startup_blend_angle(float from_rad, float to_rad, float ratio)
{
    /*
     * 不能直接线性混合两个包络角度。例如 +179° 到 -179° 实际只差 2°，
     * 直接相加却会绕过 0° 走 358°。先包络角差可保证沿最短路径切换。
     */
    float delta = foc_math_wrap_pm_pi(to_rad - from_rad);
    return foc_math_wrap_pm_pi(from_rad + (delta * ratio));
}

static bool foc_startup_feedback_available(foc_feedback_source_t feedback_source,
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

void foc_startup_init(foc_startup_t *startup, const foc_startup_config_t *config)
{
    (void)memset(startup, 0, sizeof(*startup));
    startup->config = *config;
    startup->state = FOC_STARTUP_STATE_IDLE;
}

void foc_startup_reset(foc_startup_t *startup)
{
    foc_startup_config_t config = startup->config;

    (void)memset(startup, 0, sizeof(*startup));
    startup->config = config;
    startup->state = FOC_STARTUP_STATE_IDLE;
}

void foc_startup_step(foc_startup_t *startup,
                      const foc_startup_step_input_t *step_input,
                      foc_startup_step_output_t *step_output,
                      uint32_t *fault_flags)
{
    /*
     * 状态机每拍都先生成安全默认输出，再根据当前状态逐步“打开权限”：
     * WAIT_BUS 只等待电源，ADC_CALIB 只等待零漂，对齐/强拖阶段只允许启动电流，
     * 直到 CLOSED_LOOP 才声明速度环可以正式接管。
     */
    foc_startup_output_safe(step_output);

    if (!step_input->run_request)
    {
        /* 停机请求立即清空启动历史，下次启动重新校准、对齐并建立观测器状态。 */
        foc_startup_reset(startup);
        return;
    }

    if ((step_input->fault_flags != 0U) ||
        ((*fault_flags) != 0U && startup->state != FOC_STARTUP_STATE_IDLE))
    {
        /* 任一硬故障优先于正常状态转换，后续统一进入 FAULT 关闭 PWM。 */
        foc_startup_enter_state(startup, FOC_STARTUP_STATE_FAULT);
    }

    startup->state_time_s += startup->config.sample_period_s;
    startup->total_time_s += startup->config.sample_period_s;

    if ((startup->state != FOC_STARTUP_STATE_CLOSED_LOOP) &&
        (startup->total_time_s > startup->config.startup_timeout_s))
    {
        /* 超时覆盖等待、校准、对齐、强拖和切换，防止状态机无限卡住。 */
        foc_startup_enter_state(startup, FOC_STARTUP_STATE_FAULT);
        *fault_flags |= FOC_FAULT_STARTUP_TIMEOUT;
    }

    if (foc_startup_feedback_available(startup->config.feedback_source,
                                       step_input->feedback.valid,
                                       step_input->observer.valid,
                                       step_input->observer.locked))
    {
        /*
         * 使用连续有效时间而不是累计有效时间：中间任何一次失锁都会清零。
         * 这能过滤临界速度附近偶发的一两拍“假锁定”。
         */
        startup->observer_valid_time_s += startup->config.sample_period_s;
    }
    else
    {
        startup->observer_valid_time_s = 0.0f;
    }

    switch (startup->state)
    {
        case FOC_STARTUP_STATE_IDLE:
            /* 收到运行请求后先检查母线，不允许直接使能功率级。 */
            foc_startup_enter_state(startup, FOC_STARTUP_STATE_WAIT_BUS);
            break;

        case FOC_STARTUP_STATE_WAIT_BUS:
            /* 欠压时只等待，允许电源上电过程自然建立母线。 */
            if (step_input->bus_voltage_v >= startup->config.min_bus_voltage_v)
            {
                foc_startup_enter_state(startup, FOC_STARTUP_STATE_ADC_CALIB);
            }
            break;

        case FOC_STARTUP_STATE_ADC_CALIB:
            /*
             * 零漂校准期间 PWM 保持关闭，确保采样到模拟链路偏置而非相电流。
             * offset_ready 由 CurrentSense 模块负责判定。
             */
            if (step_input->offset_ready)
            {
                startup->open_loop_angle_rad = startup->config.align_angle_rad;
                startup->open_loop_speed_rad_s = 0.0f;
                foc_startup_enter_state(startup, FOC_STARTUP_STATE_ALIGNMENT);
            }
            break;

        case FOC_STARTUP_STATE_ALIGNMENT:
        {
            /*
             * 固定电角度并逐步施加正 Id，把转子磁极拉到已知方向。
             * 电流软爬升可降低齿槽冲击；align_time 要足够等待机械稳定，
             * 但不宜过长，以免转子锁定时持续发热。
             */
            float align_ratio = foc_startup_ramp_ratio(startup->state_time_s,
                                                       startup->config.align_current_ramp_time_s);

            step_output->pwm_enable = true;
            step_output->phase_source = FOC_PHASE_SOURCE_OPEN_LOOP;
            step_output->electrical_angle_rad = startup->config.align_angle_rad;
            step_output->electrical_speed_rad_s = 0.0f;
            step_output->current_ref.d = startup->config.align_current_a * align_ratio;
            step_output->current_ref.q = 0.0f;

            if (startup->state_time_s >= startup->config.align_time_s)
            {
                if (startup->config.allow_direct_closed_loop &&
                    step_input->feedback.valid &&
                    startup->config.feedback_source != FOC_FEEDBACK_SOURCE_SENSORLESS)
                {
                    /* 霍尔/绝对值编码器有效时可跳过强拖，减少启动时间和反转风险。 */
                    foc_startup_enter_state(startup, FOC_STARTUP_STATE_CLOSED_LOOP);
                }
                else
                {
                    foc_startup_enter_state(startup, FOC_STARTUP_STATE_OPEN_LOOP);
                }
            }
            break;
        }

        case FOC_STARTUP_STATE_OPEN_LOOP:
        {
            /*
             * IF 强拖：不用反馈角度，按电角加速度积分出速度和角度，同时软启动 Iq。
             * 加速度过大时转子会跟不上旋转磁场而失步；Iq 过小则无法克服负载转矩。
             */
            float iq_ratio = foc_startup_ramp_ratio(startup->state_time_s,
                                                    startup->config.open_loop_current_ramp_time_s);

            step_output->pwm_enable = true;
            step_output->phase_source = FOC_PHASE_SOURCE_OPEN_LOOP;

            startup->open_loop_speed_rad_s += startup->config.open_loop_accel_rad_s2 *
                                              startup->config.sample_period_s;
            startup->open_loop_speed_rad_s = foc_math_clampf(startup->open_loop_speed_rad_s,
                                                             0.0f,
                                                             startup->config.open_loop_target_rad_s);
            startup->open_loop_angle_rad = foc_math_wrap_0_2pi(startup->open_loop_angle_rad +
                                                               (startup->open_loop_speed_rad_s *
                                                                startup->config.sample_period_s));

            step_output->electrical_angle_rad = startup->open_loop_angle_rad;
            step_output->electrical_speed_rad_s = startup->open_loop_speed_rad_s;
            step_output->current_ref.d = 0.0f;
            step_output->current_ref.q = startup->config.open_loop_iq_a * iq_ratio;

            if (startup->config.feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
            {
                /*
                 * 无感模式同时满足“达到可观测速度”和“观测器连续锁定”才允许切换。
                 * 仅有速度不代表参数正确，仅有瞬时锁定也不足以安全接管。
                 */
                if ((startup->observer_valid_time_s >= startup->config.observer_lock_time_s) &&
                    (startup->open_loop_speed_rad_s >= startup->config.open_loop_target_rad_s))
                {
                    foc_startup_enter_state(startup, FOC_STARTUP_STATE_TRANSITION);
                }
            }
            else if (step_input->feedback.valid &&
                     (startup->open_loop_speed_rad_s >= (0.5f * startup->config.open_loop_target_rad_s)))
            {
                foc_startup_enter_state(startup, FOC_STARTUP_STATE_TRANSITION);
            }
            break;
        }

        case FOC_STARTUP_STATE_TRANSITION:
        {
            /*
             * 切换阶段同时混合角度和速度，而不是瞬间替换相位源。
             * handoff_ratio 从 0 到 1；启动 Iq 仅缓慢下降，避免速度环尚未建立
             * 输出时转矩突然归零。闭环后速度环再接管完整 Iq 命令。
             */
            float ratio = 1.0f;
            float target_angle = startup->open_loop_angle_rad;
            float target_speed = startup->open_loop_speed_rad_s;

            if (startup->config.transition_time_s > 1.0e-6f)
            {
                ratio = startup->state_time_s / startup->config.transition_time_s;
            }

            startup->transition_ratio = foc_math_clampf(ratio, 0.0f, 1.0f);
            step_output->pwm_enable = true;
            step_output->current_ref.d = 0.0f;
            step_output->current_ref.q = startup->config.open_loop_iq_a * (1.0f - 0.5f * startup->transition_ratio);
            step_output->handoff_ratio = startup->transition_ratio;

            if (startup->config.feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
            {
                if (!step_input->observer.valid)
                {
                    /* 切换过程中失锁直接失败，不继续用不可信角度驱动功率级。 */
                    foc_startup_enter_state(startup, FOC_STARTUP_STATE_FAULT);
                    *fault_flags |= FOC_FAULT_OBSERVER_INVALID;
                    break;
                }

                target_angle = step_input->observer.electrical_angle_rad;
                target_speed = step_input->observer.electrical_speed_rad_s;
                step_output->phase_source = FOC_PHASE_SOURCE_OBSERVER;
            }
            else
            {
                if (!step_input->feedback.valid)
                {
                    foc_startup_enter_state(startup, FOC_STARTUP_STATE_FAULT);
                    *fault_flags |= FOC_FAULT_SENSOR_INVALID;
                    break;
                }

                target_angle = step_input->feedback.electrical_angle_rad;
                target_speed = step_input->feedback.electrical_speed_rad_s;
                step_output->phase_source = (startup->config.feedback_source == FOC_FEEDBACK_SOURCE_HALL) ?
                                            FOC_PHASE_SOURCE_HALL : FOC_PHASE_SOURCE_ENCODER;
            }

            step_output->electrical_angle_rad = foc_startup_blend_angle(startup->open_loop_angle_rad,
                                                                        target_angle,
                                                                        startup->transition_ratio);
            step_output->electrical_speed_rad_s = ((1.0f - startup->transition_ratio) *
                                                   startup->open_loop_speed_rad_s) +
                                                  (startup->transition_ratio * target_speed);

            if (startup->transition_ratio >= 1.0f)
            {
                foc_startup_enter_state(startup, FOC_STARTUP_STATE_CLOSED_LOOP);
            }
            break;
        }

        case FOC_STARTUP_STATE_CLOSED_LOOP:
            /* 正常运行只发布选定反馈源；任何反馈失效都会转入故障停机。 */
            step_output->pwm_enable = true;
            step_output->closed_loop_ready = true;
            step_output->handoff_ratio = 1.0f;

            if (startup->config.feedback_source == FOC_FEEDBACK_SOURCE_SENSORLESS)
            {
                if (!step_input->observer.valid)
                {
                    foc_startup_enter_state(startup, FOC_STARTUP_STATE_FAULT);
                    *fault_flags |= FOC_FAULT_OBSERVER_UNLOCKED;
                    break;
                }

                step_output->phase_source = FOC_PHASE_SOURCE_OBSERVER;
                step_output->electrical_angle_rad = step_input->observer.electrical_angle_rad;
                step_output->electrical_speed_rad_s = step_input->observer.electrical_speed_rad_s;
            }
            else
            {
                if (!step_input->feedback.valid)
                {
                    foc_startup_enter_state(startup, FOC_STARTUP_STATE_FAULT);
                    *fault_flags |= FOC_FAULT_SENSOR_INVALID;
                    break;
                }

                step_output->phase_source = (startup->config.feedback_source == FOC_FEEDBACK_SOURCE_HALL) ?
                                            FOC_PHASE_SOURCE_HALL : FOC_PHASE_SOURCE_ENCODER;
                step_output->electrical_angle_rad = step_input->feedback.electrical_angle_rad;
                step_output->electrical_speed_rad_s = step_input->feedback.electrical_speed_rad_s;
            }
            break;

        case FOC_STARTUP_STATE_FAULT:
            /* 保持 PWM 禁止并锁存启动失败，等待外部撤销运行请求后复位。 */
            step_output->pwm_enable = false;
            *fault_flags |= FOC_FAULT_STARTUP_FAILED;
            break;

        default:
            foc_startup_enter_state(startup, FOC_STARTUP_STATE_FAULT);
            *fault_flags |= FOC_FAULT_INTERNAL;
            break;
    }
}
