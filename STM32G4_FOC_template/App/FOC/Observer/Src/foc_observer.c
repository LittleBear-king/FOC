/**
 * @file    foc_observer.c
 * @brief   统一无感观测器运行时实现，管理 PLL、锁定判据和多种估算路径。
 *
 * 关键函数:
 * - foc_observer_run(): 快环调用入口，按观测器类型更新角度/速度估计。
 * - foc_observer_seed_open_loop(): 启动切闭环前把开环相位注入 PLL。
 * - foc_observer_reset(): 故障或模式切换时清空观测器内部状态。
 */
#include "foc_observer.h"

#include <stdint.h>
#include <string.h>

#include "common_math.h"

#define FOC_OBSERVER_PLL_STABILITY_MARGIN  (0.95f)
#define FOC_OBSERVER_VALID_COUNT_MIN       (20U)
#define FOC_OBSERVER_LOCKED_COUNT_MIN      (60U)

static void foc_observer_pll_config(foc_observer_t *observer)
{
    float pll_kp = 0.0f;

    if (observer->config.pll_bandwidth <= 0.0f)
    {
        observer->config.pll_bandwidth = 400.0f;
    }

    pll_kp = 2.0f * observer->config.pll_bandwidth;

    if (observer->config.sample_period_s > 1.0e-6f)
    {
        /*
         * Keep the discrete-time PLL inside the stable region.
         * This follows the same dt * Kp < 1 rule used by ODrive.
         */
        pll_kp = common_math_minf(pll_kp,
                                  FOC_OBSERVER_PLL_STABILITY_MARGIN /
                                  observer->config.sample_period_s);
    }

    observer->pll.kp = pll_kp;
    observer->pll.ki = 0.25f * pll_kp * pll_kp;
}

static void foc_observer_pll_seed(foc_observer_t *observer, float angle_rad, float speed_rad_s)
{
    observer->pll.phase_rad = common_math_wrap_pm_pi(angle_rad);
    observer->pll.speed_rad_s = speed_rad_s;
}

static void foc_observer_pll_step(foc_observer_t *observer, float raw_angle)
{
    float ts = observer->config.sample_period_s;
    float phase_error = common_math_wrap_pm_pi(raw_angle - observer->pll.phase_rad);

    observer->pll.speed_rad_s += observer->pll.ki * phase_error * ts;
    observer->pll.phase_rad = common_math_wrap_pm_pi(observer->pll.phase_rad +
                                                     (observer->pll.speed_rad_s * ts) +
                                                     (observer->pll.kp * phase_error * ts));
}

static void foc_observer_tracking_update(foc_observer_t *observer,
                                         bool sample_stable,
                                         float open_loop_angle_rad,
                                         float open_loop_speed_rad_s)
{
    if (sample_stable)
    {
        if (observer->stable_counter < UINT32_MAX)
        {
            observer->stable_counter++;
        }
    }
    else
    {
        observer->stable_counter = 0U;
        foc_observer_pll_seed(observer, open_loop_angle_rad, open_loop_speed_rad_s);
    }

    observer->output.valid = observer->stable_counter >= FOC_OBSERVER_VALID_COUNT_MIN;
    observer->output.locked = observer->stable_counter >= FOC_OBSERVER_LOCKED_COUNT_MIN;
}

void foc_observer_init(foc_observer_t *observer, const foc_observer_config_t *config)
{
    (void)memset(observer, 0, sizeof(*observer));
    observer->config = *config;

    if (observer->config.sample_period_s <= 0.0f)
    {
        observer->config.sample_period_s = 0.0001f;
    }

    if (observer->config.observer_gain <= 0.0f)
    {
        observer->config.observer_gain = 900.0f;
    }

    if (observer->config.sliding_gain <= 0.0f)
    {
        observer->config.sliding_gain = 1200.0f;
    }

    foc_observer_pll_config(observer);
}

void foc_observer_reset(foc_observer_t *observer)
{
    foc_observer_config_t config = observer->config;

    (void)memset(observer, 0, sizeof(*observer));
    observer->config = config;
    foc_observer_pll_config(observer);
}

void foc_observer_seed_open_loop(foc_observer_t *observer, float angle_rad, float speed_rad_s)
{
    foc_observer_pll_seed(observer, angle_rad, speed_rad_s);
    observer->output.electrical_angle_rad = common_math_wrap_pm_pi(angle_rad);
    observer->output.electrical_speed_rad_s = speed_rad_s;
}

static void foc_observer_run_open_loop(foc_observer_t *observer,
                                       float open_loop_angle_rad,
                                       float open_loop_speed_rad_s)
{
    observer->output.valid = true;
    observer->output.locked = true;
    observer->output.electrical_angle_rad = common_math_wrap_pm_pi(open_loop_angle_rad);
    observer->output.electrical_speed_rad_s = open_loop_speed_rad_s;
}

static void foc_observer_run_flux_pll(foc_observer_t *observer,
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
     * Runtime 已传入上一拍真正作用到电机上的电压。这里必须直接消费该输入；
     * 再经过内部缓存会把电压模型额外延迟一拍，降低相位裕度和锁定可靠性。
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

    raw_angle = common_math_atan2f(observer->eta_state.beta, observer->eta_state.alpha);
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

static void foc_observer_run_smo(foc_observer_t *observer,
                                 const foc_alpha_beta_t *i_ab,
                                 const foc_alpha_beta_t *v_ab,
                                 float open_loop_angle_rad,
                                 float open_loop_speed_rad_s)
{
    float rs = observer->config.motor.phase_resistance_ohm;
    float gain = observer->config.sliding_gain;
    float ts = observer->config.sample_period_s;
    float pm_flux = common_math_absf(observer->config.motor.pm_flux_linkage_wb);
    float raw_angle = 0.0f;
    float back_emf_norm_sq = 0.0f;
    float min_speed_rad_s = common_math_maxf(10.0f, 0.025f * observer->pll.kp);
    float min_back_emf_v = 0.0f;
    float phase_error_abs = 0.0f;
    bool smo_sample_stable = false;

    if (ts > 1.0e-6f)
    {
        gain = common_math_minf(gain, FOC_OBSERVER_PLL_STABILITY_MARGIN / ts);
    }

    observer->back_emf.alpha += gain *
                                ((v_ab->alpha - rs * i_ab->alpha) - observer->back_emf.alpha) *
                                ts;
    observer->back_emf.beta += gain *
                               ((v_ab->beta - rs * i_ab->beta) - observer->back_emf.beta) *
                               ts;

    raw_angle = common_math_atan2f(observer->back_emf.beta, observer->back_emf.alpha);
    foc_observer_pll_step(observer, raw_angle);

    back_emf_norm_sq = (observer->back_emf.alpha * observer->back_emf.alpha) +
                       (observer->back_emf.beta * observer->back_emf.beta);
    min_back_emf_v = common_math_maxf(0.1f, 0.5f * pm_flux * min_speed_rad_s);
    phase_error_abs = common_math_absf(common_math_wrap_pm_pi(raw_angle - observer->pll.phase_rad));

    /*
     * This is still a lightweight back-EMF + PLL path, not a full production SMO.
     * Use stricter handoff conditions so the start sequence does not treat a noisy estimate as locked.
     */
    smo_sample_stable = (common_math_absf(observer->pll.speed_rad_s) > min_speed_rad_s) &&
                        (back_emf_norm_sq > (min_back_emf_v * min_back_emf_v)) &&
                        (phase_error_abs < 0.75f);
    foc_observer_tracking_update(observer,
                                 smo_sample_stable,
                                 open_loop_angle_rad,
                                 open_loop_speed_rad_s);
    observer->output.electrical_angle_rad = observer->pll.phase_rad;
    observer->output.electrical_speed_rad_s = observer->pll.speed_rad_s;
}

static void foc_observer_run_mras(foc_observer_t *observer,
                                  const foc_alpha_beta_t *i_ab,
                                  const foc_alpha_beta_t *v_ab,
                                  float open_loop_angle_rad,
                                  float open_loop_speed_rad_s)
{
    /*
     * MRAS is still a placeholder path.
     * Reuse the stricter SMO-style handoff logic until a dedicated adaptive model is added.
     */
    foc_observer_run_smo(observer,
                         i_ab,
                         v_ab,
                         open_loop_angle_rad,
                         open_loop_speed_rad_s);
}

static void foc_observer_run_hfi(foc_observer_t *observer,
                                 float open_loop_angle_rad,
                                 float open_loop_speed_rad_s)
{
    float sin_hfi = 0.0f;
    float cos_theta = 1.0f;
    float sin_theta = 0.0f;

    observer->hfi_phase_rad = common_math_wrap_0_2pi(observer->hfi_phase_rad +
                                                     (COMMON_TWO_PI_F *
                                                      observer->config.hfi_frequency_hz *
                                                      observer->config.sample_period_s));
    common_math_sin_cos(observer->hfi_phase_rad, &sin_hfi, 0);
    common_math_sin_cos(open_loop_angle_rad, &sin_theta, &cos_theta);

    observer->output.injection_v_ab.alpha = observer->config.hfi_voltage_v * sin_hfi * cos_theta;
    observer->output.injection_v_ab.beta = observer->config.hfi_voltage_v * sin_hfi * sin_theta;
    observer->output.electrical_angle_rad = common_math_wrap_pm_pi(open_loop_angle_rad);
    observer->output.electrical_speed_rad_s = open_loop_speed_rad_s;
    observer->stable_counter = 0U;
    observer->output.valid = false;
    observer->output.locked = false;
}

void foc_observer_run(foc_observer_t *observer,
                      const foc_alpha_beta_t *i_ab,
                      const foc_alpha_beta_t *v_ab,
                      float open_loop_angle_rad,
                      float open_loop_speed_rad_s)
{
    observer->output.injection_v_ab.alpha = 0.0f;
    observer->output.injection_v_ab.beta  = 0.0f;

    switch (observer->config.type)
    {
        case FOC_OBSERVER_TYPE_DISABLED:
            observer->stable_counter = 0U;
            observer->output.valid = false;
            observer->output.locked = false;
            observer->output.electrical_angle_rad = common_math_wrap_pm_pi(open_loop_angle_rad);
            observer->output.electrical_speed_rad_s = open_loop_speed_rad_s;
            break;

        case FOC_OBSERVER_TYPE_OPEN_LOOP:
            foc_observer_run_open_loop(observer, open_loop_angle_rad, open_loop_speed_rad_s);
            break;

        case FOC_OBSERVER_TYPE_FLUX_PLL:
            foc_observer_run_flux_pll(observer,
                                      i_ab,
                                      v_ab,
                                      open_loop_angle_rad,
                                      open_loop_speed_rad_s);
            break;

        case FOC_OBSERVER_TYPE_SMO:
            foc_observer_run_smo(observer,
                                 i_ab,
                                 v_ab,
                                 open_loop_angle_rad,
                                 open_loop_speed_rad_s);
            break;

        case FOC_OBSERVER_TYPE_MRAS:
            foc_observer_run_mras(observer,
                                  i_ab,
                                  v_ab,
                                  open_loop_angle_rad,
                                  open_loop_speed_rad_s);
            break;

        case FOC_OBSERVER_TYPE_HFI:
        default:
            foc_observer_run_hfi(observer, open_loop_angle_rad, open_loop_speed_rad_s);
            break;
    }
}
