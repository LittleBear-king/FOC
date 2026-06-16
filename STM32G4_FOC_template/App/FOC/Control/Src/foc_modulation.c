/**
 * @file    foc_modulation.c
 * @brief   三相 PWM 调制实现，支持 SPWM、SVPWM 和三次谐波注入。
 *
 * 关键函数:
 * - foc_modulation_run(): 对输入电压做母线归一化、零序注入和占空比限幅。
 */
#include "foc_modulation.h"

#include <math.h>

#include "common_math.h"
#include "foc_math.h"

static void foc_modulation_write_centered(float va,
                                          float vb,
                                          float vc,
                                          float zero_sequence,
                                          float min_duty,
                                          float max_duty,
                                          foc_phase_duty_t *duty_out)
{
    /*
     * va/vb/vc 已按 Vbus 归一化，0.5 是中心对齐 PWM 的中点。
     * zero_sequence 对三相同时加相同偏置，不改变线电压，因此不会改变电机电压矢量。
     */
    duty_out->duty_a = common_math_clampf(0.5f + va + zero_sequence, min_duty, max_duty);
    duty_out->duty_b = common_math_clampf(0.5f + vb + zero_sequence, min_duty, max_duty);
    duty_out->duty_c = common_math_clampf(0.5f + vc + zero_sequence, min_duty, max_duty);
}

void foc_modulation_run(const foc_modulation_config_t *config,
                        const foc_alpha_beta_t *v_ab,
                        float vbus_v,
                        foc_phase_duty_t *duty_out)
{
    float va = 0.0f;
    float vb = 0.0f;
    float vc = 0.0f;
    float v_max = 0.0f;
    float v_min = 0.0f;
    float zero_sequence = 0.0f;

    if ((!common_math_isfinite(vbus_v)) ||
        (!common_math_isfinite(v_ab->alpha)) ||
        (!common_math_isfinite(v_ab->beta)) ||
        (vbus_v < 1.0e-3f))
    {
        /* 母线无效时返回三相 50%，由上层负责关闭功率输出。 */
        duty_out->duty_a = 0.5f;
        duty_out->duty_b = 0.5f;
        duty_out->duty_c = 0.5f;
        return;
    }

    /*
     * 反 Clarke 得到三相相电压并除以母线电压：
     *
     *   Va = alpha
     *   Vb = -alpha/2 + sqrt(3)*beta/2
     *   Vc = -alpha/2 - sqrt(3)*beta/2
     *
     * 三相理论和为 0，后续只通过零序分量整体平移。
     */
    va = v_ab->alpha / vbus_v;
    vb = ((-0.5f * v_ab->alpha) + (FOC_SQRT3_BY_2_F * v_ab->beta)) / vbus_v;
    vc = ((-0.5f * v_ab->alpha) - (FOC_SQRT3_BY_2_F * v_ab->beta)) / vbus_v;

    v_max = common_math_maxf(va, common_math_maxf(vb, vc));
    v_min = common_math_minf(va, common_math_minf(vb, vc));

    switch (config->type)
    {
        case FOC_MODULATION_TYPE_SINE_PWM:
            /* 不注入零序，线性范围较小，但波形直观，适合基础调试。 */
            zero_sequence = 0.0f;
            break;

        case FOC_MODULATION_TYPE_DPWM_MIN:
            /* 将最小相钳位到下母线，减少该扇区内一次开关动作。 */
            zero_sequence = -0.5f - v_min;
            break;

        case FOC_MODULATION_TYPE_DPWM_MAX:
            /* 将最大相钳位到上母线，适合根据损耗/采样窗口选择钳位方向。 */
            zero_sequence = 0.5f - v_max;
            break;

        case FOC_MODULATION_TYPE_SVPWM:
        default:
            /*
             * min-max 零序注入与经典扇区式 SVPWM 等价：
             * z = -(Vmax+Vmin)/2，使三相波形在 [0,1] 内居中并提高母线利用率。
             */
            zero_sequence = -0.5f * (v_max + v_min);
            break;
    }

    foc_modulation_write_centered(va,
                                  vb,
                                  vc,
                                  zero_sequence,
                                  config->min_duty,
                                  config->max_duty,
                                  duty_out);
}
