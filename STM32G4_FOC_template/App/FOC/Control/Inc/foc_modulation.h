#ifndef FOC_MODULATION_H
#define FOC_MODULATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_types.h"

/**
 * @brief PWM 调制配置。
 */
typedef struct
{
    foc_modulation_type_t type;  /**< 调制算法类型。 */
    float min_duty;              /**< 最小允许占空比。 */
    float max_duty;              /**< 最大允许占空比。 */
} foc_modulation_config_t;

/**
 * @brief 根据 alpha-beta 电压生成三相 PWM 占空比。
 *
 * @param config 调制配置。
 * @param v_ab alpha-beta 电压指令 [V]。
 * @param vbus_v 母线电压 [V]。
 * @param duty_out 三相占空比输出。
 */
void foc_modulation_run(const foc_modulation_config_t *config,
                        const foc_alpha_beta_t *v_ab,
                        float vbus_v,
                        foc_phase_duty_t *duty_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MODULATION_H */
