/**
 * @file    foc_control.c
 * @brief   Minimal current PI controller implementation.
 */
#include "foc_control.h"

#include <string.h>

#include "foc_math.h"

void foc_pi_init(foc_pi_controller_t *pi,
                 float kp,
                 float ki,
                 float integral_limit,
                 float output_limit)
{
    if (pi == 0)
    {
        return;
    }

    common_pi_init(pi, kp, ki, integral_limit, output_limit);
}

void foc_pi_reset(foc_pi_controller_t *pi)
{
    if (pi == 0)
    {
        return;
    }

    common_pi_reset(pi);
}

float foc_pi_run(foc_pi_controller_t *pi,
                 float error,
                 float sample_period_s)
{
    if (pi == 0)
    {
        return 0.0f;
    }

    return common_pi_run(pi, error, sample_period_s);
}

void foc_current_controller_init(foc_current_controller_t *controller,
                                 const foc_motor_params_t *motor,
                                 const foc_limits_t *limits,
                                 float sample_period_s)
{
    float electrical_inductance = 0.0f;
    float kp = 0.0f;
    float ki = 0.0f;
    float v_limit = 0.0f;

    if ((controller == 0) || (motor == 0) || (limits == 0))
    {
        return;
    }

    (void)memset(controller, 0, sizeof(*controller));

    electrical_inductance = 0.5f * (motor->ld_h + motor->lq_h);
    kp = electrical_inductance * motor->current_loop_bandwidth_rad_s;
    ki = motor->phase_resistance_ohm * motor->current_loop_bandwidth_rad_s;
    v_limit =
        limits->bus_voltage_max_v *
        limits->max_modulation *
        FOC_ONE_BY_SQRT3_F;

    controller->sample_period_s = sample_period_s;
    foc_pi_init(&controller->DAxis, kp, ki, v_limit, v_limit);
    foc_pi_init(&controller->QAxis, kp, ki, v_limit, v_limit);
}

void foc_current_controller_reset(foc_current_controller_t *controller)
{
    if (controller == 0)
    {
        return;
    }

    foc_pi_reset(&controller->DAxis);
    foc_pi_reset(&controller->QAxis);
}
