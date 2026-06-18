/**
 * @file    foc_angle.h
 * @brief   Electrical angle selection for the FOC fast loop.
 */
#ifndef FOC_ANGLE_H
#define FOC_ANGLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_types.h"

typedef struct
{
    bool valid;
    foc_phase_source_t source;
    float electrical_angle_rad;
    float electrical_speed_rad_s;
    uint8_t sensor_state;
    int8_t sensor_sector;
    int8_t transition_direction;
    uint32_t valid_transition_count;
    uint32_t invalid_transition_count;
    bool transition_valid;
} foc_control_angle_t;

bool foc_control_angle_is_valid(const foc_control_angle_t *angle);

bool foc_control_angle_blend(const foc_control_angle_t *open_loop,
                             const foc_control_angle_t *closed_loop,
                             float ratio,
                             foc_control_angle_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_ANGLE_H */
