/**
 * @file    foc_observer_smo.h
 * @brief   Sliding-Mode Observer (SMO) — mid/high-speed sensorless estimation.
 *
 * Estimates rotor angle and speed from αβ currents and voltages using:
 *   1. Current observer (αβ frame)
 *   2. Sliding-mode control law: k_slide * sign(i_est - i_meas)
 *   3. Back-EMF extraction via low-pass filter
 *   4. Phase-Locked Loop (PLL) for angle / speed
 *
 * 关键函数:
 * - foc_smo_run(): 使用 alpha-beta 电流/电压和采样周期更新 SMO 估算。
 * - foc_smo_reset(): 清空电流观测器、反电动势滤波和 PLL 状态。
 */
#ifndef FOC_OBSERVER_SMO_H
#define FOC_OBSERVER_SMO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include "foc_observer.h"
#include "foc_types.h"

#define FOC_SMO_STABLE_THRESHOLD  50U     /**< Consecutive valid samples to lock. */

/* ── SMO configuration ──────────────────────────────────────────── */

typedef struct
{
    float Rs;                /**< Phase resistance [ohm]. */
    float Ls;                /**< Average inductance (Ld+Lq)/2 [H]. */
    float k_slide;           /**< Sliding-mode gain (> max |BEMF|). */
    float lpf_cutoff;        /**< Back-EMF LPF cutoff frequency [rad/s]. */
    float pll_kp;            /**< PLL proportional gain. */
    float pll_ki;            /**< PLL integral gain. */
    float sample_period_s;   /**< SMO update period [s]. */
} foc_smo_config_t;

/* ── SMO state ──────────────────────────────────────────────────── */

typedef struct
{
    foc_smo_config_t config;          /**< Snapshot of init-time config. */

    /* current observer */
    foc_alpha_beta_t i_est;           /**< Estimated αβ currents [A]. */

    /* back-EMF filter */
    foc_alpha_beta_t bemf;            /**< Filtered back-EMF [V]. */

    /* PLL */
    float pll_angle;                  /**< PLL estimated electrical angle [rad]. */
    float pll_speed;                  /**< PLL estimated electrical speed [rad/s]. */
    float pll_integral;               /**< PLL integral term. */

    /* validity */
    uint32_t stable_counter;          /**< Consecutive stable-sample count. */
    foc_observer_output_t output;     /**< Public output. */
} foc_smo_t;

/* ── public API ─────────────────────────────────────────────────── */

void foc_smo_init(foc_smo_t *smo, const foc_smo_config_t *config);
void foc_smo_reset(foc_smo_t *smo);

/**
 * @brief Run one SMO update step.
 *
 * @param smo    SMO instance.
 * @param i_ab   Measured αβ current [A].
 * @param v_ab   Applied αβ voltage from previous step [V].
 * @return       Estimated electrical speed [rad/s] (see smo->output as well).
 */
float foc_smo_run(foc_smo_t *smo,
                  const foc_alpha_beta_t *i_ab,
                  const foc_alpha_beta_t *v_ab);

#ifdef __cplusplus
}
#endif

#endif /* FOC_OBSERVER_SMO_H */
