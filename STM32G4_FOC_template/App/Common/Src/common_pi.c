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
    float integral_candidate = pi->integral + (pi->ki * error * sample_period_s);
    float output = 0.0f;

    /* 先限制积分状态本身，避免长时间误差导致积分数值无限增长。 */
    integral_candidate = common_math_clampf(integral_candidate,
                                            -pi->integral_limit,
                                            pi->integral_limit);

    output = proportional + integral_candidate;
    output = common_math_clampf(output, -pi->output_limit, pi->output_limit);

    /*
     * 条件积分抗饱和：只有输出未贴住限幅时才接受新的积分状态。
     * 这样可避免大误差阶段积分继续累积，并减少退出饱和后的长时间过冲。
     *
     * 注意：当输出恰好等于限幅时积分被冻结。若需要更平滑的饱和恢复，可升级为
     * back-calculation，通过“限幅后输出 - 未限幅输出”修正积分器。
     */
    if ((output > -pi->output_limit) && (output < pi->output_limit))
    {
        pi->integral = integral_candidate;
    }

    return output;
}
