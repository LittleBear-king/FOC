/**
 * @file    common_ramp.c
 * @brief   通用斜坡限速器实现，用于速度、电流、电压等命令软变化。
 *
 * 关键函数:
 * - common_ramp_init(): 建立当前值和双向变化率。
 * - common_ramp_step(): 根据目标值和采样周期限制单拍变化量。
 */
#include "common_ramp.h"

#include "common_math.h"

void common_ramp_init(common_ramp_t *ramp,
                      float initial_value,
                      float rise_rate_per_s,
                      float fall_rate_per_s)
{
    /* 变化率统一取绝对值，方向由目标值与当前值的差决定。 */
    ramp->value = initial_value;
    ramp->rise_rate_per_s = common_math_absf(rise_rate_per_s);
    ramp->fall_rate_per_s = common_math_absf(fall_rate_per_s);
}

void common_ramp_reset(common_ramp_t *ramp, float value)
{
    ramp->value = value;
}

float common_ramp_step(common_ramp_t *ramp, float target, float sample_period_s)
{
    /*
     * 每拍最大变化量为 rate_per_s*Ts。上升和下降使用独立斜率，
     * 便于实现“缓慢加速、快速制动”等非对称策略。
     */
    float delta = target - ramp->value;
    float max_step = 0.0f;

    if (delta > 0.0f)
    {
        max_step = ramp->rise_rate_per_s * sample_period_s;
        if (delta > max_step)
        {
            /* 距离超过本拍能力时只前进一步，否则直接落到目标避免过冲。 */
            delta = max_step;
        }
    }
    else
    {
        max_step = ramp->fall_rate_per_s * sample_period_s;
        if (delta < -max_step)
        {
            /* 下降过程同理使用独立的 fall_rate_per_s。 */
            delta = -max_step;
        }
    }

    ramp->value += delta;
    return ramp->value;
}
