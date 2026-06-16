/**
 * @file    common_perf.h
 * @brief   Platform-neutral helpers for measuring short execution times.
 *
 * The module does not touch HAL, DWT, SysTick, or timer registers directly.
 * Platform code provides a monotonically increasing 32-bit counter and the
 * counter frequency, so the same API can be used by STM32 firmware and host
 * tests.
 */
#ifndef COMMON_PERF_H
#define COMMON_PERF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t (*common_perf_read_counter_fn_t)(void *user_data);

typedef struct
{
    common_perf_read_counter_fn_t read_counter;
    void *user_data;
    uint32_t ticks_per_second;
} common_perf_clock_t;

typedef struct
{
    common_perf_clock_t clock;
    uint32_t start_tick;
    uint32_t elapsed_ticks;
    bool running;
    bool valid;
} common_perf_timer_t;

bool common_perf_clock_is_valid(const common_perf_clock_t *clock);
float common_perf_ticks_to_us(const common_perf_clock_t *clock, uint32_t ticks);

void common_perf_timer_init(common_perf_timer_t *timer,
                            const common_perf_clock_t *clock);
void common_perf_timer_reset(common_perf_timer_t *timer);

bool common_perf_timer_is_valid(const common_perf_timer_t *timer);
bool common_perf_timer_is_running(const common_perf_timer_t *timer);
bool common_perf_timer_start(common_perf_timer_t *timer);
bool common_perf_timer_stop(common_perf_timer_t *timer);

uint32_t common_perf_timer_elapsed_ticks(const common_perf_timer_t *timer);
float common_perf_timer_elapsed_us(const common_perf_timer_t *timer);

#ifdef __cplusplus
}
#endif

#endif /* COMMON_PERF_H */
