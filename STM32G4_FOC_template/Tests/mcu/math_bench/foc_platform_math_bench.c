/**
 * @file    foc_platform_math_bench.c
 * @brief   Timing comparison for libm, CMSIS-DSP and STM32G4 CORDIC.
 */
#include "foc_platform_math_bench.h"

#include <math.h>

#include "arm_math.h"
#include "common_math.h"
#include "stm32g4xx.h"

#define FOC_MATH_BENCH_ITERATIONS        (512U)
#define FOC_MATH_BENCH_Q31_TO_FLOAT      (4.656612873077392578125e-10f)
#define FOC_MATH_BENCH_RAD_TO_Q31        (683565275.576431632f)
#define FOC_MATH_BENCH_RAD_TO_DEG        (57.2957795130823208768f)
#define FOC_MATH_BENCH_CORDIC_PRECISION  (CORDIC_CSR_PRECISION_3 | CORDIC_CSR_PRECISION_2)

volatile foc_platform_math_bench_result_t g_math_bench_result;

static float g_math_bench_angles[FOC_MATH_BENCH_ITERATIONS];

static void foc_platform_math_bench_dwt_enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t foc_platform_math_bench_cycles(void)
{
    return DWT->CYCCNT;
}

static float foc_platform_math_bench_absf(float value)
{
    return value < 0.0f ? -value : value;
}

static void foc_platform_math_bench_init_angles(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < FOC_MATH_BENCH_ITERATIONS; ++index)
    {
        float ratio = ((float)index + 0.5f) /
                      (float)FOC_MATH_BENCH_ITERATIONS;
        g_math_bench_angles[index] =
            -COMMON_PI_F + (ratio * COMMON_TWO_PI_F);
    }
}

static uint32_t foc_platform_math_bench_measure_loop_overhead(
    volatile float *sink)
{
    uint32_t start_cycles = 0U;
    uint32_t stop_cycles = 0U;
    uint32_t index = 0U;
    float acc = 0.0f;

    start_cycles = foc_platform_math_bench_cycles();
    for (index = 0U; index < FOC_MATH_BENCH_ITERATIONS; ++index)
    {
        acc += g_math_bench_angles[index] * 0.000001f;
    }
    stop_cycles = foc_platform_math_bench_cycles();

    *sink += acc;
    return stop_cycles - start_cycles;
}

static uint32_t foc_platform_math_bench_measure_mathlib(
    volatile float *sink)
{
    uint32_t start_cycles = 0U;
    uint32_t stop_cycles = 0U;
    uint32_t index = 0U;
    float acc = 0.0f;

    start_cycles = foc_platform_math_bench_cycles();
    for (index = 0U; index < FOC_MATH_BENCH_ITERATIONS; ++index)
    {
        float angle_rad = g_math_bench_angles[index];
        acc += sinf(angle_rad);
        acc += cosf(angle_rad);
    }
    stop_cycles = foc_platform_math_bench_cycles();

    *sink += acc;
    return stop_cycles - start_cycles;
}

static uint32_t foc_platform_math_bench_measure_dsp(
    volatile float *sink)
{
    uint32_t start_cycles = 0U;
    uint32_t stop_cycles = 0U;
    uint32_t index = 0U;
    float acc = 0.0f;

    start_cycles = foc_platform_math_bench_cycles();
    for (index = 0U; index < FOC_MATH_BENCH_ITERATIONS; ++index)
    {
        float sin_value = 0.0f;
        float cos_value = 1.0f;
        arm_sin_cos_f32(g_math_bench_angles[index] *
                        FOC_MATH_BENCH_RAD_TO_DEG,
                        &sin_value,
                        &cos_value);
        acc += sin_value;
        acc += cos_value;
    }
    stop_cycles = foc_platform_math_bench_cycles();

    *sink += acc;
    return stop_cycles - start_cycles;
}

static void foc_platform_math_bench_cordic_enable(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN;
    (void)RCC->AHB1ENR;

    CORDIC->CSR =
        0U |
        FOC_MATH_BENCH_CORDIC_PRECISION |
        CORDIC_CSR_NRES;
}

static void foc_platform_math_bench_cordic_sin_cos(float angle_rad,
                                                   float *sin_out,
                                                   float *cos_out)
{
    int32_t angle_q31 =
        (int32_t)(angle_rad * FOC_MATH_BENCH_RAD_TO_Q31);
    int32_t cos_q31 = 0;
    int32_t sin_q31 = 0;

    CORDIC->WDATA = (uint32_t)angle_q31;
    while ((CORDIC->CSR & CORDIC_CSR_RRDY) == 0U)
    {
    }

    cos_q31 = (int32_t)CORDIC->RDATA;
    sin_q31 = (int32_t)CORDIC->RDATA;

    *cos_out = (float)cos_q31 * FOC_MATH_BENCH_Q31_TO_FLOAT;
    *sin_out = (float)sin_q31 * FOC_MATH_BENCH_Q31_TO_FLOAT;
}

static uint32_t foc_platform_math_bench_measure_cordic(
    volatile float *sink)
{
    uint32_t start_cycles = 0U;
    uint32_t stop_cycles = 0U;
    uint32_t index = 0U;
    float acc = 0.0f;

    foc_platform_math_bench_cordic_enable();

    start_cycles = foc_platform_math_bench_cycles();
    for (index = 0U; index < FOC_MATH_BENCH_ITERATIONS; ++index)
    {
        float sin_value = 0.0f;
        float cos_value = 1.0f;
        foc_platform_math_bench_cordic_sin_cos(g_math_bench_angles[index],
                                               &sin_value,
                                               &cos_value);
        acc += sin_value;
        acc += cos_value;
    }
    stop_cycles = foc_platform_math_bench_cycles();

    *sink += acc;
    return stop_cycles - start_cycles;
}

static void foc_platform_math_bench_measure_accuracy(
    volatile foc_platform_math_bench_result_t *result)
{
    uint32_t index = 0U;
    float dsp_max_sin_error = 0.0f;
    float dsp_max_cos_error = 0.0f;
    float cordic_max_sin_error = 0.0f;
    float cordic_max_cos_error = 0.0f;

    foc_platform_math_bench_cordic_enable();

    for (index = 0U; index < FOC_MATH_BENCH_ITERATIONS; ++index)
    {
        float angle_rad = g_math_bench_angles[index];
        float ref_sin = sinf(angle_rad);
        float ref_cos = cosf(angle_rad);
        float dsp_sin = 0.0f;
        float dsp_cos = 1.0f;
        float cordic_sin = 0.0f;
        float cordic_cos = 1.0f;
        float error = 0.0f;

        arm_sin_cos_f32(angle_rad * FOC_MATH_BENCH_RAD_TO_DEG,
                        &dsp_sin,
                        &dsp_cos);
        foc_platform_math_bench_cordic_sin_cos(angle_rad,
                                               &cordic_sin,
                                               &cordic_cos);

        error = foc_platform_math_bench_absf(dsp_sin - ref_sin);
        if (error > dsp_max_sin_error)
        {
            dsp_max_sin_error = error;
        }

        error = foc_platform_math_bench_absf(dsp_cos - ref_cos);
        if (error > dsp_max_cos_error)
        {
            dsp_max_cos_error = error;
        }

        error = foc_platform_math_bench_absf(cordic_sin - ref_sin);
        if (error > cordic_max_sin_error)
        {
            cordic_max_sin_error = error;
        }

        error = foc_platform_math_bench_absf(cordic_cos - ref_cos);
        if (error > cordic_max_cos_error)
        {
            cordic_max_cos_error = error;
        }
    }

    result->dsp_max_sin_error = dsp_max_sin_error;
    result->dsp_max_cos_error = dsp_max_cos_error;
    result->cordic_max_sin_error = cordic_max_sin_error;
    result->cordic_max_cos_error = cordic_max_cos_error;
}

static float foc_platform_math_bench_cycles_per_call(uint32_t total_cycles,
                                                     uint32_t overhead_cycles)
{
    if (total_cycles <= overhead_cycles)
    {
        return 0.0f;
    }

    return (float)(total_cycles - overhead_cycles) /
           (float)FOC_MATH_BENCH_ITERATIONS;
}

static float foc_platform_math_bench_us_per_call(float cycles_per_call)
{
    if (SystemCoreClock == 0U)
    {
        return 0.0f;
    }

    return (cycles_per_call * 1000000.0f) / (float)SystemCoreClock;
}

static void foc_platform_math_bench_clear_result(
    volatile foc_platform_math_bench_result_t *result)
{
    result->valid = false;
    result->dsp_available = false;
    result->cordic_available = false;
    result->iterations = 0U;
    result->system_core_clock_hz = 0U;
    result->loop_overhead_cycles = 0U;
    result->mathlib_total_cycles = 0U;
    result->mathlib_cycles_per_sin_cos = 0.0f;
    result->mathlib_us_per_sin_cos = 0.0f;
    result->dsp_total_cycles = 0U;
    result->dsp_cycles_per_sin_cos = 0.0f;
    result->dsp_us_per_sin_cos = 0.0f;
    result->dsp_max_sin_error = 0.0f;
    result->dsp_max_cos_error = 0.0f;
    result->cordic_total_cycles = 0U;
    result->cordic_cycles_per_sin_cos = 0.0f;
    result->cordic_us_per_sin_cos = 0.0f;
    result->cordic_max_sin_error = 0.0f;
    result->cordic_max_cos_error = 0.0f;
    result->sink = 0.0f;
}

void foc_platform_math_bench_run(
    volatile foc_platform_math_bench_result_t *result)
{
    volatile float sink = 0.0f;
    uint32_t loop_overhead_cycles = 0U;
    uint32_t mathlib_total_cycles = 0U;
    uint32_t dsp_total_cycles = 0U;
    uint32_t cordic_total_cycles = 0U;

    if (result == 0)
    {
        return;
    }

    foc_platform_math_bench_clear_result(result);
    foc_platform_math_bench_dwt_enable();
    foc_platform_math_bench_init_angles();

    loop_overhead_cycles =
        foc_platform_math_bench_measure_loop_overhead(&sink);
    mathlib_total_cycles =
        foc_platform_math_bench_measure_mathlib(&sink);
    dsp_total_cycles =
        foc_platform_math_bench_measure_dsp(&sink);
    cordic_total_cycles =
        foc_platform_math_bench_measure_cordic(&sink);

    result->valid = true;
    result->dsp_available = true;
    result->cordic_available = true;
    result->iterations = FOC_MATH_BENCH_ITERATIONS;
    result->system_core_clock_hz = SystemCoreClock;
    result->loop_overhead_cycles = loop_overhead_cycles;
    result->mathlib_total_cycles = mathlib_total_cycles;
    result->dsp_total_cycles = dsp_total_cycles;
    result->cordic_total_cycles = cordic_total_cycles;
    result->mathlib_cycles_per_sin_cos =
        foc_platform_math_bench_cycles_per_call(mathlib_total_cycles,
                                                loop_overhead_cycles);
    result->mathlib_us_per_sin_cos =
        foc_platform_math_bench_us_per_call(
            result->mathlib_cycles_per_sin_cos);
    result->dsp_cycles_per_sin_cos =
        foc_platform_math_bench_cycles_per_call(dsp_total_cycles,
                                                loop_overhead_cycles);
    result->dsp_us_per_sin_cos =
        foc_platform_math_bench_us_per_call(result->dsp_cycles_per_sin_cos);
    result->cordic_cycles_per_sin_cos =
        foc_platform_math_bench_cycles_per_call(cordic_total_cycles,
                                                loop_overhead_cycles);
    result->cordic_us_per_sin_cos =
        foc_platform_math_bench_us_per_call(
            result->cordic_cycles_per_sin_cos);
    result->sink = sink;

    foc_platform_math_bench_measure_accuracy(result);
}
