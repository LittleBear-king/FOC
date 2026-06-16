/**
 * @file    foc_observer_hfi.c
 * @brief   HFI — rotating voltage injection + synchronous demodulation.
 *
 * Injects v_d_inj = V_inj * cos(2π * f_inj * t) onto the d-axis.
 * The q-axis HF current amplitude encodes the rotor position error.
 * A BPF extracts the f_inj component, synchronous demodulation recovers
 * the error signal, and a PLL tracks the angle.
 *
 * 关键函数:
 * - foc_hfi_run(): 执行带通滤波、同步解调、PLL 更新和锁定判定。
 * - foc_hfi_get_injection_voltage(): 给调制层提供高频注入电压幅值。
 */
#include "foc_observer_hfi.h"
#include "common_math.h"
#include <math.h>
#include <string.h>

/* ── init / reset ───────────────────────────────────────────────── */

void foc_hfi_init(foc_hfi_t *hfi, const foc_hfi_config_t *config)
{
    (void)memset(hfi, 0, sizeof(*hfi));
    if (config != NULL)
        hfi->config = *config;
}

void foc_hfi_reset(foc_hfi_t *hfi)
{
    foc_hfi_config_t saved = hfi->config;
    (void)memset(hfi, 0, sizeof(*hfi));
    hfi->config = saved;
}

/* ── injection voltage ──────────────────────────────────────────── */

float foc_hfi_get_injection_voltage(const foc_hfi_t *hfi)
{
    return hfi->config.voltage_v;
}

/* ── BPF (2nd-order IIR) ────────────────────────────────────────── */

static float bpf_update(foc_hfi_t *hfi, float input)
{
    /* Simple resonant BPF tuned to injection frequency.
     * Transfer function designed for unity gain at f_inj.
     * Coefficients computed for fs = 1/dt, fc = f_inj, BW = config bandwidth. */
    float dt = hfi->config.sample_period_s;
    float w0 = COMMON_TWO_PI_F * hfi->config.bpf_center_hz;
    float bw = COMMON_TWO_PI_F * hfi->config.bpf_bandwidth_hz;
    float alpha, b0, a1, a2;
    float output;

    if (w0 <= 0.0f || dt <= 0.0f) return input;

    /* bilinear transform for resonant BPF */
    alpha = common_math_sqrtf(2.0f) * w0 * dt * 0.5f;
    if (alpha > 0.99f) alpha = 0.99f;

    b0 = bw * dt;
    a1 = -2.0f * (1.0f - alpha);
    a2 = (1.0f - alpha) * (1.0f - alpha) + (w0 * dt) * (w0 * dt) * 0.25f;

    output = b0 * (input - hfi->bpfi_x2) - a1 * hfi->bpfi_y1 - a2 * hfi->bpfi_y2;

    /* shift history */
    hfi->bpfi_x2 = hfi->bpfi_x1;
    hfi->bpfi_x1 = input;
    hfi->bpfi_y2 = hfi->bpfi_y1;
    hfi->bpfi_y1 = output;

    return output;
}

/* ── run ────────────────────────────────────────────────────────── */

float foc_hfi_run(foc_hfi_t *hfi,
                  const foc_alpha_beta_t *i_ab,
                  const foc_dq_t *i_dq,
                  float angle_rad)
{
    float dt, freq_hz;
    float iq_hf, demod_raw;
    float pll_err;
    bool valid;
    (void)i_ab;     /* kept for future αβ-based demodulation */
    (void)angle_rad;

    if (hfi == NULL || i_dq == NULL)
        return 0.0f;

    dt = hfi->config.sample_period_s;
    if (dt <= 0.0f) return 0.0f;

    freq_hz = hfi->config.frequency_hz;

    /* ── validate ── */
    if (!isfinite(i_dq->d) || !isfinite(i_dq->q))
    {
        hfi->output.valid = false;
        hfi->stable_counter = 0U;
        return hfi->output.electrical_speed_rad_s;
    }

    /* ── step 1: update injection phase (fmodf-safe for any frequency) ── */
    hfi->inj_phase_rad = fmodf(hfi->inj_phase_rad + COMMON_TWO_PI_F * freq_hz * dt, COMMON_TWO_PI_F);

    /* ── step 2: BPF on i_q to extract f_inj component ── */
    iq_hf = bpf_update(hfi, i_dq->q);
    hfi->iqh_filtered = iq_hf;

    /* ── step 3: synchronous demodulation ──
     * Multiply BPF output by sin(2π*f_inj*t) to get error ∝ sin(2*(θ-θ_est)) */
    {
        float sin_a, cos_a;
        common_math_sin_cos(hfi->inj_phase_rad, &sin_a, &cos_a);
        demod_raw = iq_hf * sin_a * 2.0f;  /* ×2 for amplitude normalisation */
    }
    hfi->demod = demod_raw;

    /* ── step 4: PLL (track angle from demodulated error) ── */
    pll_err = demod_raw / (hfi->config.saliency_ratio > 0.001f ?
                           hfi->config.saliency_ratio : 0.01f);
    /* clamp error */
    if (pll_err >  1.0f) pll_err =  1.0f;
    if (pll_err < -1.0f) pll_err = -1.0f;

    hfi->pll_integral += hfi->config.pll_ki * pll_err * dt;
    if (hfi->pll_integral >  2000.0f) hfi->pll_integral =  2000.0f;
    if (hfi->pll_integral < -2000.0f) hfi->pll_integral = -2000.0f;

    hfi->pll_speed = hfi->config.pll_kp * pll_err + hfi->pll_integral;
    hfi->pll_angle += hfi->pll_speed * dt;
    hfi->pll_angle = common_math_wrap_pm_pi(hfi->pll_angle);

    /* ── step 5: validity ── */
    valid = (hfi->stable_counter > 10U) &&
            isfinite(hfi->pll_angle) &&
            isfinite(hfi->pll_speed);

    if (fabsf(iq_hf) > 0.001f)
        hfi->stable_counter++;
    else
        hfi->stable_counter = 0U;

    hfi->output.electrical_angle_rad  = common_math_wrap_pm_pi(hfi->pll_angle + hfi->polarity_offset);
    hfi->output.electrical_speed_rad_s = hfi->pll_speed;
    hfi->output.valid  = valid && (hfi->stable_counter >= FOC_HFI_STABLE_THRESHOLD);
    hfi->output.locked = hfi->output.valid;
    hfi->output.injection_v_ab.alpha = 0.0f;
    hfi->output.injection_v_ab.beta  = 0.0f;

    return hfi->output.electrical_speed_rad_s;
}
