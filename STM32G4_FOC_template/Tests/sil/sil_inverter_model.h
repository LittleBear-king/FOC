/* Inverter model — duty cycle → phase voltage */
#ifndef SIL_INVERTER_MODEL_H
#define SIL_INVERTER_MODEL_H

#include "sil_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Convert phase duties to αβ voltages.
 *
 * Uses the standard SVPWM voltage relationship:
 *   v_abc = v_bus * (duty_abc - 0.5)
 * then clarke transforms to αβ.
 */
void sil_inverter_duty_to_voltage(const sil_inverter_config_t *cfg,
                                  const sil_phase_duty_t *duty,
                                  sil_alpha_beta_t *v_ab);

/**
 * @brief Convert αβ voltage to dq voltage given electrical angle.
 */
void sil_voltage_ab_to_dq(const sil_alpha_beta_t *v_ab,
                          float theta_elec,
                          sil_dq_t *v_dq);

#ifdef __cplusplus
}
#endif

#endif /* SIL_INVERTER_MODEL_H */
