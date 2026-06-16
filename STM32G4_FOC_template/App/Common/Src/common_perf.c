/**
 * @file    common_perf.c
 * @brief   Generic execution-time measurement helpers.
 */
#include "common_perf.h"

#define COMMON_PERF_US_PER_SECOND (1000000.0f)

bool common_perf_clock_is_valid(const common_perf_clock_t *clock)
{
    return (clock != 0) &&
           (clock->read_counter != 0) &&
           (clock->ticks_per_second != 0U);
}

float common_perf_ticks_to_us(const common_perf_clock_t *clock, uint32_t ticks)
{
    if (!common_perf_clock_is_valid(clock))
    {
        return 0.0f;
    }

    return ((float)ticks * COMMON_PERF_US_PER_SECOND) /
           (float)clock->ticks_per_second;
}

void common_perf_timer_init(common_perf_timer_t *timer,
                            const common_perf_clock_t *clock)
{
    if (timer == 0)
    {
        return;
    }

    timer->clock.read_counter = 0;
    timer->clock.user_data = 0;
    timer->clock.ticks_per_second = 0U;
    timer->start_tick = 0U;
    timer->elapsed_ticks = 0U;
    timer->running = false;
    timer->valid = false;

    if (common_perf_clock_is_valid(clock))
    {
        timer->clock = *clock;
        timer->valid = true;
    }
}

void common_perf_timer_reset(common_perf_timer_t *timer)
{
    if (timer == 0)
    {
        return;
    }

    timer->start_tick = 0U;
    timer->elapsed_ticks = 0U;
    timer->running = false;
}

bool common_perf_timer_is_valid(const common_perf_timer_t *timer)
{
    return (timer != 0) &&
           timer->valid &&
           common_perf_clock_is_valid(&timer->clock);
}

bool common_perf_timer_is_running(const common_perf_timer_t *timer)
{
    return (timer != 0) && timer->running;
}

bool common_perf_timer_start(common_perf_timer_t *timer)
{
    if (!common_perf_timer_is_valid(timer))
    {
        return false;
    }

    timer->start_tick = timer->clock.read_counter(timer->clock.user_data);
    timer->elapsed_ticks = 0U;
    timer->running = true;

    return true;
}

bool common_perf_timer_stop(common_perf_timer_t *timer)
{
    uint32_t end_tick;

    if (!common_perf_timer_is_valid(timer) || !timer->running)
    {
        return false;
    }

    end_tick = timer->clock.read_counter(timer->clock.user_data);

    /*
     * Unsigned subtraction is wrap-safe for intervals shorter than one full
     * 32-bit counter period, which is the intended use for ISR timing.
     */
    timer->elapsed_ticks = end_tick - timer->start_tick;
    timer->running = false;

    return true;
}

uint32_t common_perf_timer_elapsed_ticks(const common_perf_timer_t *timer)
{
    if (timer == 0)
    {
        return 0U;
    }

    return timer->elapsed_ticks;
}

float common_perf_timer_elapsed_us(const common_perf_timer_t *timer)
{
    if (!common_perf_timer_is_valid(timer))
    {
        return 0.0f;
    }

    return common_perf_ticks_to_us(&timer->clock, timer->elapsed_ticks);
}
