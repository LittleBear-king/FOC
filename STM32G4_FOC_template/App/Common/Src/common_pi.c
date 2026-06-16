/**
 * @file    common_pi.c
 * @brief   通用 PI 控制器实现，包含限幅和条件积分抗饱和。
 *
 * 关键函数:
 * - common_pi_init(): 初始化控制器参数和状态。
 * - common_pi_set_limits(): 动态更新限幅并保护积分状态。
 * - common_pi_run(): 计算比例项、候选积分项和最终限幅输出。
 */
#include "common_pi.h"

#include "common_math.h"

void common_pi_init(common_pi_t *pi,
                    float kp,
                    float ki,
                    float integral_limit,
                    float output_limit)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->integral = 0.0f;
    pi->integral_limit = common_math_absf(integral_limit);
    pi->output_limit = common_math_absf(output_limit);
}

void common_pi_reset(common_pi_t *pi)
{
    pi->integral = 0.0f;
}

void common_pi_set_limits(common_pi_t *pi, float integral_limit, float output_limit)
{
    pi->integral_limit = common_math_absf(integral_limit);
    pi->output_limit = common_math_absf(output_limit);

    /* 动态收紧限幅时同步裁剪已有积分，避免下一拍输出仍携带过大的历史状态。 */
    pi->integral = common_math_clampf(pi->integral,
                                      -pi->integral_limit,
                                      pi->integral_limit);
}

float common_pi_run(common_pi_t *pi, float error, float sample_period_s)
{
    float proportional = pi->kp * error;
    float integral_delta = pi->ki * error * sample_period_s;
    float integral_candidate = pi->integral + integral_delta;
    float output_unclamped = 0.0f;
    float output = 0.0f;

    /* 先限制积分状态本身，避免长时间误差导致积分数值无限增长。 */
    integral_candidate = common_math_clampf(integral_candidate,
                                            -pi->integral_limit,
                                            pi->integral_limit);

    output_unclamped = proportional + integral_candidate;
    output = common_math_clampf(output_unclamped, -pi->output_limit, pi->output_limit);

    /*
     * Freeze integration while it drives the output deeper into saturation,
     * but accept the opposite direction so an existing integral can unwind.
     */
    if (((output_unclamped >= -pi->output_limit) &&
         (output_unclamped <= pi->output_limit)) ||
        ((output_unclamped > pi->output_limit) && (integral_delta < 0.0f)) ||
        ((output_unclamped < -pi->output_limit) && (integral_delta > 0.0f)))
    {
        pi->integral = integral_candidate;
    }

    return output;
}
