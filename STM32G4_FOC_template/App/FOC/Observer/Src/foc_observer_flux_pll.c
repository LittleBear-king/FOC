/**
 * @file    foc_observer_flux_pll.c
 * @brief   Flux observer + PLL sensorless estimator.
 */
#include "foc_observer_flux_pll.h"

#include <stdbool.h>

#include "common_math.h"
#include "foc_observer_internal.h"

void foc_observer_run_flux_pll(foc_observer_t *observer,
                               const foc_alpha_beta_t *i_ab,
                               const foc_alpha_beta_t *v_ab,
                               float open_loop_angle_rad,
                               float open_loop_speed_rad_s)
{
    float ts = observer->config.sample_period_s;
    float rs = observer->config.motor.phase_resistance_ohm;
    float ls = 0.5f * (observer->config.motor.ld_h + observer->config.motor.lq_h);
    float psi_f = observer->config.motor.pm_flux_linkage_wb;
    float psi_f_sq = psi_f * psi_f;
    /*
     * Runtime passes the voltage that was actually applied in the previous
     * control period. Consuming it directly keeps the voltage model causal.
     */
    float y_alpha = v_ab->alpha - (rs * i_ab->alpha);
    float y_beta = v_ab->beta - (rs * i_ab->beta);
    float eta_norm_sq = 0.0f;
    float eta_factor = 0.0f;
    float raw_angle = 0.0f;
    bool flux_sample_stable = false;

    observer->flux_state.alpha += y_alpha * ts;
    observer->flux_state.beta += y_beta * ts;
    observer->eta_state.alpha = observer->flux_state.alpha - (ls * i_ab->alpha);
    observer->eta_state.beta = observer->flux_state.beta - (ls * i_ab->beta);

    eta_norm_sq = (observer->eta_state.alpha * observer->eta_state.alpha) +
                  (observer->eta_state.beta * observer->eta_state.beta);

    if (psi_f_sq > 1.0e-8f)
    {
        eta_factor = 0.5f * observer->config.observer_gain *
                     ((psi_f_sq - eta_norm_sq) / psi_f_sq);
        observer->flux_state.alpha += eta_factor * observer->eta_state.alpha * ts;
        observer->flux_state.beta += eta_factor * observer->eta_state.beta * ts;
        observer->eta_state.alpha = observer->flux_state.alpha - (ls * i_ab->alpha);
        observer->eta_state.beta = observer->flux_state.beta - (ls * i_ab->beta);
        eta_norm_sq = (observer->eta_state.alpha * observer->eta_state.alpha) +
                      (observer->eta_state.beta * observer->eta_state.beta);
    }

    raw_angle = common_math_atan2f(observer->eta_state.beta,
                                  observer->eta_state.alpha);
    foc_observer_pll_step(observer, raw_angle);

    flux_sample_stable = (psi_f_sq > 1.0e-8f) &&
                         (eta_norm_sq > (0.1f * psi_f_sq)) &&
                         (eta_norm_sq < (4.0f * psi_f_sq));
    foc_observer_tracking_update(observer,
                                 flux_sample_stable,
                                 open_loop_angle_rad,
                                 open_loop_speed_rad_s);
    observer->output.electrical_angle_rad = observer->pll.phase_rad;
    observer->output.electrical_speed_rad_s = observer->pll.speed_rad_s;
}
