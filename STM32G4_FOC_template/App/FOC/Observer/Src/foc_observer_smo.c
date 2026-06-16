/**
 * @file    foc_observer_smo.c
 * @brief   Sliding-Mode Observer — implementation.
 *
 * Equations (continuous time, αβ frame):
 *   d(iα_est)/dt = (vα - Rs*iα_est) / Ls + k_slide * sign(iα_est - iα)
 *   d(iβ_est)/dt = (vβ - Rs*iβ_est) / Ls + k_slide * sign(iβ_est - iβ)
 *
 *   eα = LPF{ k_slide * sign(iα_est - iα) }
 *   eβ = LPF{ k_slide * sign(iβ_est - iβ) }
 *
 *   θ = PLL(eα, eβ)
 *   ω = PLL_integral
 *
 * 关键函数:
 * - foc_smo_run(): 更新电流模型、滑模项、反电动势 LPF 和 PLL。
 * - foc_smo_reset(): 清零 SMO 内部状态，避免模式切换时残留估算。
 */
#include "foc_observer_smo.h"
#include "common_math.h"
#include <math.h>
#include <string.h>

/* ── helpers ────────────────────────────────────────────────────── */

static float signf(float x)
{
    if (x > 0.0f) return 1.0f;
    if (x < 0.0f) return -1.0f;
    return 0.0f;
}

/* ── init / reset ───────────────────────────────────────────────── */

void foc_smo_init(foc_smo_t *smo, const foc_smo_config_t *config)
{
    (void)memset(smo, 0, sizeof(*smo));
    if (config != NULL)
        smo->config = *config;
}

void foc_smo_reset(foc_smo_t *smo)
{
    foc_smo_config_t saved = smo->config;
    (void)memset(smo, 0, sizeof(*smo));
    smo->config = saved;
}

/* ── run ────────────────────────────────────────────────────────── */

float foc_smo_run(foc_smo_t *smo,
                  const foc_alpha_beta_t *i_ab,
                  const foc_alpha_beta_t *v_ab)
{
    float dt, Rs, Ls, k_slide, lpf_alpha;
    float i_alpha_err, i_beta_err;
    float z_alpha, z_beta;
    float bemf_mag;
    float pll_err;
    bool valid;

    /* ── numerical guard ── */
    if (smo == NULL || i_ab == NULL || v_ab == NULL)
        return 0.0f;

    dt = smo->config.sample_period_s;
    if (dt <= 0.0f) return 0.0f;

    Rs       = smo->config.Rs;
    if (Rs < 0.001f || Rs > 100.0f) Rs = 1.0f;
    Ls       = smo->config.Ls;
    if (Ls < 1.0e-6f || Ls > 0.1f) Ls = 1.0e-3f;
    k_slide  = smo->config.k_slide;
    if (k_slide < 0.0f || k_slide > 1000.0f) k_slide = 10.0f;
    {
        float lpf_cutoff = (smo->config.lpf_cutoff > 0.0f) ? smo->config.lpf_cutoff : 1.0f;
        lpf_alpha = 1.0f - expf(-lpf_cutoff * dt);
    }

    /* ── validate inputs ── */
    if (!isfinite(i_ab->alpha) || !isfinite(i_ab->beta) ||
        !isfinite(v_ab->alpha) || !isfinite(v_ab->beta))
    {
        smo->output.valid = false;
        smo->stable_counter = 0U;
        return smo->output.electrical_speed_rad_s;
    }

    /* ── step 1: current observer (forward Euler) ── */
    i_alpha_err = smo->i_est.alpha - i_ab->alpha;
    i_beta_err  = smo->i_est.beta  - i_ab->beta;

    z_alpha = k_slide * signf(i_alpha_err);
    z_beta  = k_slide * signf(i_beta_err);

    smo->i_est.alpha += dt * ((v_ab->alpha - Rs * smo->i_est.alpha) / Ls - z_alpha);
    smo->i_est.beta  += dt * ((v_ab->beta  - Rs * smo->i_est.beta)  / Ls - z_beta);

    /* clamp estimated current to plausible bounds to prevent integrator windup
     * under parameter mismatch or CAN-based parameter corruption */
    if (smo->i_est.alpha >  500.0f) smo->i_est.alpha =  500.0f;
    if (smo->i_est.alpha < -500.0f) smo->i_est.alpha = -500.0f;
    if (smo->i_est.beta  >  500.0f) smo->i_est.beta  =  500.0f;
    if (smo->i_est.beta  < -500.0f) smo->i_est.beta  = -500.0f;

    /* ── step 2: back-EMF extraction (LPF on switching signal) ── */
    smo->bemf.alpha += lpf_alpha * (z_alpha - smo->bemf.alpha);
    smo->bemf.beta  += lpf_alpha * (z_beta  - smo->bemf.beta);

    /* ── step 3: PLL for angle/speed ── */
    bemf_mag = common_math_sqrtf(smo->bemf.alpha * smo->bemf.alpha
                               + smo->bemf.beta  * smo->bemf.beta);

    if (bemf_mag > 0.001f)
    {
        /* Standard PMSM BEMF convention: eα = -|e|*sin(θ), eβ = |e|*cos(θ).
         * PLL phase error: sin(θ - θ_est) = -(eα*cos(θ_est) + eβ*sin(θ_est)) / |e|
         * At lock (θ = θ_est): sin(0) = 0, and the PLL gain is positive for small deviations. */
        float sin_a, cos_a;
        common_math_sin_cos(smo->pll_angle, &sin_a, &cos_a);
        pll_err = -(smo->bemf.alpha * cos_a + smo->bemf.beta * sin_a) / bemf_mag;
    }
    else
    {
        pll_err = 0.0f;
    }

    /* PLL update (PI on phase error) */
    smo->pll_integral += smo->config.pll_ki * pll_err * dt;
    /* clamp integral to reasonable speed range */
    if (smo->pll_integral >  5000.0f) smo->pll_integral =  5000.0f;
    if (smo->pll_integral < -5000.0f) smo->pll_integral = -5000.0f;

    smo->pll_speed = smo->config.pll_kp * pll_err + smo->pll_integral;
    smo->pll_angle += smo->pll_speed * dt;
    smo->pll_angle = common_math_wrap_pm_pi(smo->pll_angle);

    /* ── step 4: validity ── */
    valid = (bemf_mag > 0.01f) && isfinite(smo->pll_angle) && isfinite(smo->pll_speed);

    if (valid)
        smo->stable_counter++;
    else
        smo->stable_counter = 0U;

    smo->output.electrical_angle_rad  = smo->pll_angle;
    smo->output.electrical_speed_rad_s = smo->pll_speed;
    smo->output.valid  = valid && (smo->stable_counter >= FOC_SMO_STABLE_THRESHOLD);
    smo->output.locked = smo->output.valid;
    smo->output.injection_v_ab.alpha = 0.0f;
    smo->output.injection_v_ab.beta  = 0.0f;

    return smo->output.electrical_speed_rad_s;
}
