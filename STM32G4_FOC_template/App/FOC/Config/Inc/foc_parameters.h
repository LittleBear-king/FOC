/**
 * @file    foc_parameters.h
 * @brief   Default parameters for the thin FOC fast-loop runtime.
 */
#ifndef FOC_PARAMETERS_H
#define FOC_PARAMETERS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_current_sense.h"
#include "foc_observer.h"
#include "foc_types.h"

typedef struct
{
    foc_feedback_source_t feedback_source;
    float sample_period_s;

    foc_motor_params_t motor;
    foc_limits_t limits;
    foc_current_sense_config_t current_sense;
    foc_observer_config_t observer;
} foc_motor_config_t;

void foc_parameters_load_defaults(foc_motor_config_t *config);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PARAMETERS_H */
