/**
 * @file    common_perf.h
 * @brief   DWT cycle-counter helpers for short execution-time measurement.
 */
#ifndef COMMON_PERF_H
#define COMMON_PERF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint32_t start_tick;
    uint32_t previous_start_tick;
    uint32_t last_execution_ticks;
    uint32_t max_execution_ticks;
    uint32_t last_period_ticks;
    uint32_t max_period_ticks;
    uint32_t execution_limit_ticks;
    uint32_t period_limit_ticks;
    bool running;
    bool period_valid;
    bool execution_limit_exceeded;
    bool period_limit_exceeded;
} common_perf_loop_t;

void common_perf_init(void);
uint32_t common_perf_now(void);
uint32_t common_perf_elapsed_since(uint32_t start_tick);

void common_perf_loop_init(common_perf_loop_t *loop,
                           uint32_t execution_limit_ticks,
                           uint32_t period_limit_ticks);
bool common_perf_loop_begin(common_perf_loop_t *loop);
bool common_perf_loop_end(common_perf_loop_t *loop);

#ifdef __cplusplus
}
#endif

#endif /* COMMON_PERF_H */
