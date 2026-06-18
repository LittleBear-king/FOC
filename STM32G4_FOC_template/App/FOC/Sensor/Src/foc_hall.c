/**
 * @file    foc_hall.c
 * @brief   Six-step Hall sector decode, sequence check, speed estimate, and PLL.
 */
#include "foc_hall.h"

#include <string.h>

#include "common_math.h"

#define FOC_HALL_SECTOR_RAD                 (COMMON_PI_F / 3.0f)
#define FOC_HALL_PLL_STABILITY_MARGIN       (0.95f)

static int8_t foc_hall_sector(const foc_hall_t *hall, uint8_t state)
{
    if (state > 0x07U)
    {
        return -1;
    }

    return hall->config.sector_by_state[state];
}

static float foc_hall_sector_angle(const foc_hall_t *hall, int8_t sector)
{
    return common_math_wrap_0_2pi(((float)sector * FOC_HALL_SECTOR_RAD) +
                                  hall->config.electrical_offset_rad);
}

static int8_t foc_hall_direction(int8_t previous_sector, int8_t current_sector)
{
    if ((previous_sector < 0) || (current_sector < 0))
    {
        return 0;
    }

    if (current_sector == ((previous_sector + 1) % 6))
    {
        return 1;
    }

    if (current_sector == ((previous_sector + 5) % 6))
    {
        return -1;
    }

    return 0;
}

static bool foc_hall_pll_enabled(const foc_hall_t *hall)
{
    return common_math_isfinite(hall->config.pll_bandwidth_rad_s) &&
           (hall->config.pll_bandwidth_rad_s > 0.0f);
}

static float foc_hall_limited_advance(float speed_rad_s, float elapsed_s)
{
    return common_math_clampf(speed_rad_s * elapsed_s,
                              -FOC_HALL_SECTOR_RAD,
                              FOC_HALL_SECTOR_RAD);
}

static float foc_hall_predict_from_edge(float angle_rad,
                                        float speed_rad_s,
                                        float elapsed_s)
{
    return common_math_wrap_0_2pi(angle_rad +
                                  foc_hall_limited_advance(speed_rad_s,
                                                           elapsed_s));
}

static float foc_hall_pll_kp(const foc_hall_t *hall, float edge_period_s)
{
    float kp = 2.0f * hall->config.pll_bandwidth_rad_s;

    if (edge_period_s > 1.0e-6f)
    {
        kp = common_math_minf(kp,
                              FOC_HALL_PLL_STABILITY_MARGIN / edge_period_s);
    }

    return kp;
}

static void foc_hall_pll_seed(foc_hall_t *hall)
{
    hall->pll_angle_rad = hall->angle_rad;
    hall->pll_speed_rad_s = hall->speed_rad_s;
    hall->pll_ready = true;
}

static void foc_hall_pll_update_on_edge(foc_hall_t *hall, float edge_period_s)
{
    float predicted_angle = 0.0f;
    float phase_error = 0.0f;
    float kp = 0.0f;
    float ki = 0.0f;

    if (!foc_hall_pll_enabled(hall))
    {
        return;
    }

    if ((!hall->pll_ready) ||
        (!common_math_isfinite(hall->pll_angle_rad)) ||
        (!common_math_isfinite(hall->pll_speed_rad_s)))
    {
        foc_hall_pll_seed(hall);
        return;
    }

    predicted_angle = common_math_wrap_0_2pi(hall->pll_angle_rad +
                                             (hall->pll_speed_rad_s * edge_period_s));
    phase_error = common_math_wrap_pm_pi(hall->angle_rad - predicted_angle);
    kp = foc_hall_pll_kp(hall, edge_period_s);
    ki = 0.25f * kp * kp;

    hall->pll_speed_rad_s += ki * phase_error * edge_period_s;
    hall->pll_angle_rad =
        common_math_wrap_0_2pi(predicted_angle +
                               (kp * phase_error * edge_period_s));
}

void foc_hall_init(foc_hall_t *hall, const foc_hall_config_t *config)
{
    (void)memset(hall, 0, sizeof(*hall));
    hall->config = *config;
    hall->sector = -1;
    hall->previous_sector = -1;
}

void foc_hall_set_initial_state(foc_hall_t *hall,
                                uint8_t hall_state)
{
    int8_t sector = foc_hall_sector(hall, hall_state);

    hall->state = hall_state;
    hall->previous_state = hall_state;
    hall->sector = sector;
    hall->previous_sector = sector;
    hall->transition_direction = 0;
    hall->transition_valid = false;
    hall->speed_rad_s = 0.0f;
    hall->pll_speed_rad_s = 0.0f;
    hall->pll_ready = false;
    hall->valid = sector >= 0;

    if (hall->valid)
    {
        hall->angle_rad = foc_hall_sector_angle(hall, sector);
        hall->pll_angle_rad = hall->angle_rad;
    }
}

bool foc_hall_on_edge(foc_hall_t *hall,
                      uint8_t hall_state,
                      float edge_period_s)
{
    int8_t previous_sector = hall->sector;
    int8_t current_sector = foc_hall_sector(hall, hall_state);
    int8_t direction = foc_hall_direction(previous_sector, current_sector);
    bool sequence_checkable = (previous_sector >= 0) && (current_sector >= 0);

    hall->previous_state = hall->state;
    hall->previous_sector = previous_sector;
    hall->transition_direction = direction;
    hall->transition_valid = sequence_checkable && (direction != 0);
    hall->state = hall_state;
    hall->sector = current_sector;
    hall->valid = current_sector >= 0;

    if (!hall->valid)
    {
        hall->invalid_transition_count++;
        hall->speed_rad_s = 0.0f;
        hall->pll_ready = false;
        return false;
    }

    hall->angle_rad = foc_hall_sector_angle(hall, current_sector);

    if (sequence_checkable)
    {
        if (hall->transition_valid)
        {
            hall->valid_transition_count++;
        }
        else
        {
            hall->invalid_transition_count++;
        }
    }

    if ((direction == 0) ||
        (edge_period_s <= 0.0f) ||
        (!common_math_isfinite(edge_period_s)))
    {
        hall->speed_rad_s = 0.0f;
        hall->pll_speed_rad_s = 0.0f;
        hall->pll_ready = false;
        return false;
    }

    hall->speed_rad_s = ((float)direction * FOC_HALL_SECTOR_RAD) / edge_period_s;
    foc_hall_pll_update_on_edge(hall, edge_period_s);
    return true;
}

bool foc_hall_get_feedback_elapsed_s(foc_hall_t *hall,
                                     float elapsed_since_edge_s,
                                     foc_electrical_angle_feedback_t *feedback)
{
    float angle_rad = hall->angle_rad;
    float speed_rad_s = hall->speed_rad_s;

    (void)memset(feedback, 0, sizeof(*feedback));

    if ((!common_math_isfinite(elapsed_since_edge_s)) ||
        (elapsed_since_edge_s < 0.0f))
    {
        elapsed_since_edge_s = 0.0f;
    }

    if (hall->valid &&
        (elapsed_since_edge_s > ((float)hall->config.edge_timeout_ms * 0.001f)))
    {
        hall->speed_rad_s = 0.0f;
        hall->pll_speed_rad_s = 0.0f;
        hall->pll_angle_rad = hall->angle_rad;
        hall->pll_ready = false;
        speed_rad_s = 0.0f;
    }
    else if (hall->valid)
    {
        angle_rad = foc_hall_predict_from_edge(hall->angle_rad,
                                               hall->speed_rad_s,
                                               elapsed_since_edge_s);

        if (foc_hall_pll_enabled(hall) && hall->pll_ready)
        {
            angle_rad = foc_hall_predict_from_edge(hall->pll_angle_rad,
                                                   hall->pll_speed_rad_s,
                                                   elapsed_since_edge_s);
            speed_rad_s = hall->pll_speed_rad_s;
        }
    }

    feedback->valid = hall->valid;
    feedback->electrical_angle_rad = angle_rad;
    feedback->electrical_speed_rad_s = speed_rad_s;
    feedback->sensor_state = hall->state;
    feedback->sensor_sector = hall->sector;
    feedback->transition_direction = hall->transition_direction;
    feedback->valid_transition_count = hall->valid_transition_count;
    feedback->invalid_transition_count = hall->invalid_transition_count;
    feedback->transition_valid = hall->transition_valid;
    return feedback->valid;
}
