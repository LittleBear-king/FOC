/**
 * @file    foc_observer_flux_pll.h
 * @brief   Flux observer + PLL sensorless estimator.
 */
#ifndef FOC_OBSERVER_FLUX_PLL_H
#define FOC_OBSERVER_FLUX_PLL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_observer.h"

void foc_observer_run_flux_pll(foc_observer_t *observer,
                               const foc_alpha_beta_t *i_ab,
                               const foc_alpha_beta_t *v_ab,
                               float open_loop_angle_rad,
                               float open_loop_speed_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* FOC_OBSERVER_FLUX_PLL_H */
