/**
 * @file    foc_math.c
 * @brief   FOC 数学实现，封装角度处理、Clarke/Park 变换和 SVPWM。
 *
 * 关键函数:
 * - foc_math_clarke_from_abc(): 采用功率不变约定生成 alpha-beta 分量。
 * - foc_math_park()/foc_math_inverse_park(): 使用电角度完成旋转坐标变换。
 * - foc_math_svpwm(): 计算零序偏置并输出中心对齐 PWM 占空比。
 */
#include "foc_math.h"

#include <math.h>

float foc_math_clampf(float value, float min_value, float max_value)
{
    return common_math_clampf(value, min_value, max_value);
}

float foc_math_wrap_pm_pi(float angle_rad)
{
    return common_math_wrap_pm_pi(angle_rad);
}

float foc_math_wrap_0_2pi(float angle_rad)
{
    return common_math_wrap_0_2pi(angle_rad);
}

float foc_math_blend_angle(float from_rad, float to_rad, float ratio)
{
    float limited_ratio = common_math_clampf(ratio, 0.0f, 1.0f);
    float delta = common_math_wrap_pm_pi(to_rad - from_rad);

    return common_math_wrap_0_2pi(from_rad + (delta * limited_ratio));
}

void foc_math_sin_cos(float angle_rad, float *sin_out, float *cos_out)
{
    common_math_sin_cos(angle_rad, sin_out, cos_out);
}

void foc_math_clarke_from_abc(const foc_abc_t *abc, foc_alpha_beta_t *ab)
{
    /*
     * 采用幅值不变 Clarke 变换，并假设 Ia+Ib+Ic=0：
     *   Ialpha = Ia
     *   Ibeta  = (Ia + 2*Ib)/sqrt(3)
     *
     * 该约定必须与反 Clarke、Park 角度正方向以及平台 A/B/C 相映射保持一致。
     */
    ab->alpha = abc->a;
    ab->beta = FOC_ONE_BY_SQRT3_F * (abc->a + 2.0f * abc->b);
}

void foc_math_park(const foc_alpha_beta_t *ab, float angle_rad, foc_dq_t *dq)
{
    float sin_theta = 0.0f;
    float cos_theta = 1.0f;

    /* 这里的角度来自当前相位源，可以是开环积分角、传感器角或观测器角。 */
    foc_math_sin_cos(angle_rad, &sin_theta, &cos_theta);

    /*
     * Park 变换把定子坐标系旋转到转子同步坐标系：
     *   d =  alpha*cos(theta) + beta*sin(theta)
     *   q = -alpha*sin(theta) + beta*cos(theta)
     *
     * 电角度 theta 增大方向必须与电机正转和传感器速度符号一致。
     */
    dq->d = (ab->alpha * cos_theta) + (ab->beta * sin_theta);
    dq->q = (-ab->alpha * sin_theta) + (ab->beta * cos_theta);
}

void foc_math_inverse_park(const foc_dq_t *dq, float angle_rad, foc_alpha_beta_t *ab)
{
    float sin_theta = 0.0f;
    float cos_theta = 1.0f;

    foc_math_sin_cos(angle_rad, &sin_theta, &cos_theta);

    /* 反 Park 使用 Park 矩阵的转置，将控制器 dq 电压旋回定子 alpha-beta 坐标。 */
    ab->alpha = (dq->d * cos_theta) - (dq->q * sin_theta);
    ab->beta = (dq->d * sin_theta) + (dq->q * cos_theta);
}

void foc_math_svpwm(const foc_alpha_beta_t *v_ab,
                    float vbus_v,
                    float min_duty,
                    float max_duty,
                    foc_phase_duty_t *duty_out)
{
    float phase_a = 0.0f;
    float phase_b = 0.0f;
    float phase_c = 0.0f;
    float phase_max = 0.0f;
    float phase_min = 0.0f;
    float offset = 0.0f;

    if ((!common_math_isfinite(vbus_v)) ||
        (!common_math_isfinite(v_ab->alpha)) ||
        (!common_math_isfinite(v_ab->beta)) ||
        (vbus_v < 1.0e-3f))
    {
        duty_out->duty_a = 0.5f;
        duty_out->duty_b = 0.5f;
        duty_out->duty_c = 0.5f;
        return;
    }

    /*
     * 先由反 Clarke 得到三相归一化相电压，再注入 min-max 零序：
     *   offset = (Vmax + Vmin)/2
     *
     * 三相同时减去相同 offset 不改变线电压，效果与经典扇区式 SVPWM 等价。
     * 此函数保留作兼容接口；新代码应优先调用可选择 SPWM/SVPWM/DPWM 的调制模块。
     */
    phase_a = v_ab->alpha / vbus_v;
    phase_b = ((-0.5f * v_ab->alpha) + (FOC_SQRT3_BY_2_F * v_ab->beta)) / vbus_v;
    phase_c = ((-0.5f * v_ab->alpha) - (FOC_SQRT3_BY_2_F * v_ab->beta)) / vbus_v;

    phase_max = common_math_maxf(phase_a, common_math_maxf(phase_b, phase_c));
    phase_min = common_math_minf(phase_a, common_math_minf(phase_b, phase_c));
    offset = 0.5f * (phase_max + phase_min);

    duty_out->duty_a = foc_math_clampf(0.5f + (phase_a - offset), min_duty, max_duty);
    duty_out->duty_b = foc_math_clampf(0.5f + (phase_b - offset), min_duty, max_duty);
    duty_out->duty_c = foc_math_clampf(0.5f + (phase_c - offset), min_duty, max_duty);
}
