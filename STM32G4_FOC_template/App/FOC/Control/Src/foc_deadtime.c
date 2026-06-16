/**
 * @file    foc_deadtime.c
 * @brief   基于相电流方向的死区补偿实现。
 *
 * 关键函数:
 * - foc_deadtime_compensate(): 将三相补偿电压转换到 alpha-beta 坐标并叠加到电压指令。
 */
#include "foc_deadtime.h"

#include <math.h>

#include "foc_math.h"

static float foc_deadtime_sign(float current_a, float threshold_a)
{
    /*
     * 死区造成的平均电压误差主要由相电流方向决定。
     * 零点附近设置迟滞区，防止电流噪声让补偿电压每拍翻转并产生啸叫。
     */
    if (current_a > threshold_a)
    {
        return 1.0f;
    }

    if (current_a < -threshold_a)
    {
        return -1.0f;
    }

    return 0.0f;
}

void foc_deadtime_compensate(const foc_deadtime_config_t *config,
                             const foc_abc_t *i_abc,
                             foc_alpha_beta_t *v_ab_io)
{
    foc_abc_t compensation_abc;
    foc_alpha_beta_t compensation_ab;

    if (!config->enabled || config->compensation_voltage_v <= 0.0f)
    {
        return;
    }

    /*
     * 每相注入 sign(Iphase)*Vcomp。Vcomp 应通过低压、小电流实测逐步标定，
     * 过补偿会在电流过零点形成新的非线性，甚至恶化低速转矩脉动。
     */
    compensation_abc.a = config->compensation_voltage_v *
                         foc_deadtime_sign(i_abc->a, config->current_threshold_a);
    compensation_abc.b = config->compensation_voltage_v *
                         foc_deadtime_sign(i_abc->b, config->current_threshold_a);
    compensation_abc.c = config->compensation_voltage_v *
                         foc_deadtime_sign(i_abc->c, config->current_threshold_a);

    /* 转到 alpha-beta 后与主电压矢量相加，保持调制模块与三相补偿细节解耦。 */
    foc_math_clarke_from_abc(&compensation_abc, &compensation_ab);
    v_ab_io->alpha += compensation_ab.alpha;
    v_ab_io->beta += compensation_ab.beta;
}
