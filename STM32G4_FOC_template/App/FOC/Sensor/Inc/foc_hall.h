/**
 * @file    foc_hall.h
 * @brief   Six-step Hall sensor angle and speed estimator.
 */
#ifndef FOC_HALL_H
#define FOC_HALL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

typedef struct
{
    int8_t sector_by_state[8];
    float electrical_offset_rad;
    uint32_t edge_timeout_ms;
    float pll_bandwidth_rad_s;
} foc_hall_config_t;

typedef struct
{
    foc_hall_config_t config;
    uint8_t state;
    uint8_t previous_state;
    int8_t sector;
    int8_t previous_sector;
    int8_t transition_direction;
    float angle_rad;
    float speed_rad_s;
    float pll_angle_rad;
    float pll_speed_rad_s;
    uint32_t valid_transition_count;
    uint32_t invalid_transition_count;
    bool transition_valid;
    bool pll_ready;
    bool valid;
} foc_hall_t;

void foc_hall_init(foc_hall_t *hall, const foc_hall_config_t *config);

void foc_hall_set_initial_state(foc_hall_t *hall,
                                uint8_t hall_state);

bool foc_hall_on_edge(foc_hall_t *hall,
                      uint8_t hall_state,
                      float edge_period_s);

bool foc_hall_get_feedback_elapsed_s(foc_hall_t *hall,
                                     float elapsed_since_edge_s,
                                     foc_electrical_angle_feedback_t *feedback);

#ifdef __cplusplus
}
#endif

#endif /* FOC_HALL_H */
