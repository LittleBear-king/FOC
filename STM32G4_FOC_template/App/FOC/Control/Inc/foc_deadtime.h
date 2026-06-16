/**
 * @file    foc_deadtime.h
 * @brief   逆变器死区电压补偿接口。
 *
 * 关键函数:
 * - foc_deadtime_compensate(): 根据三相电流方向对 alpha-beta 电压指令叠加补偿。
 */
#ifndef FOC_DEADTIME_H
#define FOC_DEADTIME_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

#include "foc_types.h"

/**
 * @brief 逆变器死区补偿配置。
 */
typedef struct
{
    bool enabled;                   /**< 是否启用补偿。 */
    float compensation_voltage_v;  /**< 每相补偿电压幅值 [V]。 */
    float current_threshold_a;      /**< 电流符号判定死区 [A]，用于抑制零点抖动。 */
} foc_deadtime_config_t;

/**
 * @brief 根据三相电流方向对 alpha-beta 电压注入死区补偿。
 *
 * @param config 死区补偿配置。
 * @param i_abc 三相电流反馈 [A]。
 * @param v_ab_io alpha-beta 电压输入输出 [V]。
 */
void foc_deadtime_compensate(const foc_deadtime_config_t *config,
                             const foc_abc_t *i_abc,
                             foc_alpha_beta_t *v_ab_io);

#ifdef __cplusplus
}
#endif

#endif /* FOC_DEADTIME_H */
