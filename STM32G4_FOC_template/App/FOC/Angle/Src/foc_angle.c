/**
 * @file    foc_angle.c
 * @brief   Small helpers for the electrical angle used by FOC control.
 */
#include "foc_angle.h"

#include <string.h>

#include "common_math.h"
#include "foc_math.h"

bool foc_control_angle_is_valid(const foc_control_angle_t *angle)
{
    return (angle != 0) &&
           angle->valid &&
           common_math_isfinite(angle->electrical_angle_rad) &&
           common_math_isfinite(angle->electrical_speed_rad_s);
}

bool foc_control_angle_blend(const foc_control_angle_t *open_loop,
                             const foc_control_angle_t *closed_loop,
                             float ratio,
                             foc_control_angle_t *out)
{
    float limited_ratio = 0.0f;

    if (out == 0)
    {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->source = FOC_PHASE_SOURCE_OPEN_LOOP;

    if ((!foc_control_angle_is_valid(open_loop)) ||
        (!foc_control_angle_is_valid(closed_loop)))
    {
        return false;
    }

    limited_ratio = foc_math_clampf(ratio, 0.0f, 1.0f);

    out->valid = true;
    out->source = closed_loop->source;
    out->electrical_angle_rad =
        foc_math_blend_angle(open_loop->electrical_angle_rad,
                             closed_loop->electrical_angle_rad,
                             limited_ratio);
    out->electrical_speed_rad_s =
        ((1.0f - limited_ratio) * open_loop->electrical_speed_rad_s) +
        (limited_ratio * closed_loop->electrical_speed_rad_s);
    out->sensor_state = closed_loop->sensor_state;
    out->sensor_sector = closed_loop->sensor_sector;
    out->transition_direction = closed_loop->transition_direction;
    out->valid_transition_count = closed_loop->valid_transition_count;
    out->invalid_transition_count = closed_loop->invalid_transition_count;
    out->transition_valid = closed_loop->transition_valid;
    return true;
}
