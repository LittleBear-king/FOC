/**
 * @file    foc_platform_math_bench.h
 * @brief   STM32G4 math backend timing benchmark.
 */
#ifndef FOC_PLATFORM_MATH_BENCH_H
#define FOC_PLATFORM_MATH_BENCH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool valid;
    bool dsp_available;
    bool cordic_available;
    uint32_t iterations;
    uint32_t system_core_clock_hz;
    uint32_t loop_overhead_cycles;

    uint32_t mathlib_total_cycles;
    float mathlib_cycles_per_sin_cos;
    float mathlib_us_per_sin_cos;

    uint32_t dsp_total_cycles;
    float dsp_cycles_per_sin_cos;
    float dsp_us_per_sin_cos;
    float dsp_max_sin_error;
    float dsp_max_cos_error;

    uint32_t cordic_total_cycles;
    float cordic_cycles_per_sin_cos;
    float cordic_us_per_sin_cos;
    float cordic_max_sin_error;
    float cordic_max_cos_error;

    float sink;
} foc_platform_math_bench_result_t;

extern volatile foc_platform_math_bench_result_t g_math_bench_result;

void foc_platform_math_bench_run(
    volatile foc_platform_math_bench_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PLATFORM_MATH_BENCH_H */
