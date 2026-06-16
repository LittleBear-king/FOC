/* Inverter model implementation */
#include "sil_inverter_model.h"
#include <math.h>

static float clarke_alpha(float a, float b, float c)
{
    /* α = (2a - b - c) / 3 */
    return (2.0f * a - b - c) / 3.0f;
}

static float clarke_beta(float a, float b, float c)
{
    /* β = (b - c) / √3 */
    (void)a;
    return (b - c) / 1.73205080757f;
}

void sil_inverter_duty_to_voltage(const sil_inverter_config_t *cfg,
                                  const sil_phase_duty_t *duty,
                                  sil_alpha_beta_t *v_ab)
{
    float va, vb, vc;

    /* phase voltage referenced to midpoint: v_phase = v_bus * (duty - 0.5) */
    va = cfg->v_bus * (duty->duty_a - 0.5f);
    vb = cfg->v_bus * (duty->duty_b - 0.5f);
    vc = cfg->v_bus * (duty->duty_c - 0.5f);

    v_ab->alpha = clarke_alpha(va, vb, vc);
    v_ab->beta  = clarke_beta(va, vb, vc);
}

void sil_voltage_ab_to_dq(const sil_alpha_beta_t *v_ab,
                          float theta_elec,
                          sil_dq_t *v_dq)
{
    float cos_th = cosf(theta_elec);
    float sin_th = sinf(theta_elec);

    v_dq->d =  v_ab->alpha * cos_th + v_ab->beta * sin_th;
    v_dq->q = -v_ab->alpha * sin_th + v_ab->beta * cos_th;
}
