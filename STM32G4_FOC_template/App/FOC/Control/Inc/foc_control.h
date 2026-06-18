/**
 * @file    foc_control.h
 * @brief   Minimal current PI controller interface.
 */
#ifndef FOC_CONTROL_H
#define FOC_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common_pi.h"
#include "foc_types.h"

typedef common_pi_t foc_pi_controller_t;

typedef struct
{
    foc_pi_controller_t DAxis;
    foc_pi_controller_t QAxis;
    float sample_period_s;
} foc_current_controller_t;

void foc_pi_init(foc_pi_controller_t *pi,
                 float kp,
                 float ki,
                 float integral_limit,
                 float output_limit);

void foc_pi_reset(foc_pi_controller_t *pi);

float foc_pi_run(foc_pi_controller_t *pi,
                 float error,
                 float sample_period_s);

void foc_current_controller_init(foc_current_controller_t *controller,
                                 const foc_motor_params_t *motor,
                                 const foc_limits_t *limits,
                                 float sample_period_s);

void foc_current_controller_reset(foc_current_controller_t *controller);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CONTROL_H */
