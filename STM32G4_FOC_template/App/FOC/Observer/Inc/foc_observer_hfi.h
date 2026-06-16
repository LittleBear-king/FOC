/**
 * @file    foc_observer_hfi.h
 * @brief   High-Frequency Injection (HFI) — zero/low-speed sensorless estimation.
 *
 * Injects a rotating or pulsating HF voltage into the d-axis and demodulates
 * the resulting HF current to extract rotor position (saliency tracking).
 *
 * 关键函数:
 * - foc_hfi_run(): 输入 dq 电流和时间步长，更新 HFI 角度/速度估计。
 * - foc_hfi_get_injection_voltage(): 输出当前应叠加的高频注入电压幅值。
 */
#ifndef FOC_OBSERVER_HFI_H
#define FOC_OBSERVER_HFI_H

#include <stdbool.h>
#include <stdint.h>
#include "foc_observer.h"
#include "foc_types.h"

#define FOC_HFI_STABLE_THRESHOLD 80U

typedef struct
{
    float voltage_v;         /**< Injection voltage amplitude [V]. */
    float frequency_hz;      /**< Injection frequency [Hz]. */
    float bpf_center_hz;     /**< BPF centre frequency (= injection freq). */
    float bpf_bandwidth_hz;  /**< BPF bandwidth [Hz]. */
    float pll_kp;            /**< PLL proportional gain. */
    float pll_ki;            /**< PLL integral gain. */
    float sample_period_s;   /**< Update period [s]. */
    float saliency_ratio;    /**< (Lq-Ld)/Ld approximation for demodulation gain. */
} foc_hfi_config_t;

typedef struct
{
    foc_hfi_config_t config;

    /* injection */
    float inj_phase_rad;     /**< Injection carrier phase accumulator [rad]. */

    /* BPF states (2nd-order IIR: b0 + b1*z^-1 + b2*z^-2 / 1 + a1*z^-1 + a2*z^-2) */
    float bpfi_x1, bpfi_x2;   /**< BPF input history for i_q. */
    float bpfi_y1, bpfi_y2;   /**< BPF output history for i_q. */
    float iqh_filtered;        /**< Latest BPF output = HF q-axis current. */

    /* demodulation + PLL */
    float demod;               /**< Demodulated position error signal. */
    float pll_angle;           /**< PLL estimated angle [rad]. */
    float pll_speed;           /**< PLL estimated speed [rad/s]. */
    float pll_integral;

    /* polarity */
    bool polarity_determined;
    float polarity_offset;     /**< 0 or π depending on NS detection. */

    /* output */
    uint32_t stable_counter;
    foc_observer_output_t output;
} foc_hfi_t;

/* ── API ────────────────────────────────────────────────────────── */

void foc_hfi_init(foc_hfi_t *hfi, const foc_hfi_config_t *config);
void foc_hfi_reset(foc_hfi_t *hfi);

/**
 * @brief Run one HFI update step.
 *
 * @param hfi       HFI instance.
 * @param i_ab      Measured αβ current [A].
 * @param i_dq      Park-transformed measured dq current [A] (for BPF on iq).
 * @param angle_rad Electrical angle used for Park transform.
 * @return          Estimated electrical speed [rad/s].
 */
float foc_hfi_run(foc_hfi_t *hfi,
                  const foc_alpha_beta_t *i_ab,
                  const foc_dq_t *i_dq,
                  float angle_rad);

/**
 * @brief Get the injection voltage to superimpose on vd.
 */
float foc_hfi_get_injection_voltage(const foc_hfi_t *hfi);

#ifdef __cplusplus
}
#endif

#endif /* FOC_OBSERVER_HFI_H */
