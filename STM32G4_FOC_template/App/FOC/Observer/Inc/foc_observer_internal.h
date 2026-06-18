/**
 * @file    foc_observer_internal.h
 * @brief   Internal helpers shared by observer implementations.
 */
#ifndef FOC_OBSERVER_INTERNAL_H
#define FOC_OBSERVER_INTERNAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

#include "foc_observer.h"

void foc_observer_pll_step(foc_observer_t *observer, float raw_angle);

void foc_observer_tracking_update(foc_observer_t *observer,
                                  bool sample_stable,
                                  float open_loop_angle_rad,
                                  float open_loop_speed_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* FOC_OBSERVER_INTERNAL_H */
