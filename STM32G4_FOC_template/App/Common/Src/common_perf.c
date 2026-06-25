/**
 * @file    common_perf.c
 * @brief   DWT cycle-counter helpers for short execution-time measurement.
 */
#include "common_perf.h"

#include "stm32g4xx.h"

static void common_perf_loop_reset(common_perf_loop_t *loop)
{
    loop->start_tick = 0U;
    loop->previous_start_tick = 0U;
    loop->last_execution_ticks = 0U;
    loop->max_execution_ticks = 0U;
    loop->last_period_ticks = 0U;
    loop->max_period_ticks = 0U;
    loop->execution_limit_ticks = 0U;
    loop->period_limit_ticks = 0U;
    loop->running = false;
    loop->period_valid = false;
    loop->execution_limit_exceeded = false;
    loop->period_limit_exceeded = false;
}

static bool common_perf_loop_timing_ok(const common_perf_loop_t *loop)
{
    return (loop != 0) &&
           !loop->period_limit_exceeded &&
           !loop->execution_limit_exceeded;
}

void common_perf_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t common_perf_now(void)
{
    return DWT->CYCCNT;
}

uint32_t common_perf_elapsed_since(uint32_t start_tick)
{
    return common_perf_now() - start_tick;
}

void common_perf_loop_init(common_perf_loop_t *loop,
                           uint32_t execution_limit_ticks,
                           uint32_t period_limit_ticks)
{
    if (loop == 0)
    {
        return;
    }

    common_perf_loop_reset(loop);
    loop->execution_limit_ticks = execution_limit_ticks;
    loop->period_limit_ticks = period_limit_ticks;
}

bool common_perf_loop_begin(common_perf_loop_t *loop)
{
    uint32_t now_tick;

    if (loop == 0)
    {
        return false;
    }

    now_tick = common_perf_now();
    loop->execution_limit_exceeded = false;
    loop->period_limit_exceeded = false;

    if (loop->period_valid)
    {
        uint32_t period_ticks = now_tick - loop->previous_start_tick;

        loop->last_period_ticks = period_ticks;
        if (period_ticks > loop->max_period_ticks)
        {
            loop->max_period_ticks = period_ticks;
        }

        if ((loop->period_limit_ticks != 0U) &&
            (period_ticks > loop->period_limit_ticks))
        {
            loop->period_limit_exceeded = true;
        }
    }

    loop->previous_start_tick = now_tick;
    loop->period_valid = true;
    loop->start_tick = now_tick;
    loop->last_execution_ticks = 0U;
    loop->running = true;

    return !loop->period_limit_exceeded;
}

bool common_perf_loop_end(common_perf_loop_t *loop)
{
    uint32_t execution_ticks;

    if ((loop == 0) || !loop->running)
    {
        return false;
    }

    execution_ticks = common_perf_elapsed_since(loop->start_tick);
    loop->last_execution_ticks = execution_ticks;
    if (execution_ticks > loop->max_execution_ticks)
    {
        loop->max_execution_ticks = execution_ticks;
    }

    if ((loop->execution_limit_ticks != 0U) &&
        (execution_ticks > loop->execution_limit_ticks))
    {
        loop->execution_limit_exceeded = true;
    }

    loop->running = false;

    return common_perf_loop_timing_ok(loop);
}
