/**
 * @file    common_math.c
 * @brief   通用数学封装实现，集中处理角度包络、有限性检查和三角函数。
 *
 * 关键函数:
 * - common_math_wrap_pm_pi(): 将角度限制到 [-pi, pi]。
 * - common_math_wrap_0_2pi(): 将角度限制到 [0, 2*pi)。
 * - common_math_sin_cos(): 为坐标变换提供统一 sin/cos 入口。
 */
#include "common_math.h"

#include <math.h>
#include <stdint.h>

#include "arm_math.h"
#if (COMMON_MATH_SIN_COS_BACKEND == COMMON_MATH_SIN_COS_BACKEND_CORDIC)
#include "stm32g4xx.h"
#endif

#define COMMON_MATH_RAD_TO_DEG    (57.2957795130823208768f)
#define COMMON_MATH_Q31_TO_FLOAT  (4.656612873077392578125e-10f)
#define COMMON_MATH_RAD_TO_Q31    (683565275.576431632f)

#if (COMMON_MATH_SIN_COS_BACKEND == COMMON_MATH_SIN_COS_BACKEND_CORDIC)
#define COMMON_MATH_CORDIC_PRECISION \
    (CORDIC_CSR_PRECISION_3 | CORDIC_CSR_PRECISION_2)

static void common_math_cordic_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN;
    (void)RCC->AHB1ENR;

    CORDIC->CSR =
        0U |
        COMMON_MATH_CORDIC_PRECISION |
        CORDIC_CSR_NRES;
}

static void common_math_sin_cos_cordic(float angle_rad,
                                       float *sin_out,
                                       float *cos_out)
{
    int32_t angle_q31 = 0;
    int32_t cos_q31 = 0;
    int32_t sin_q31 = 0;
    float sin_value = 0.0f;
    float cos_value = 1.0f;

    if ((angle_rad > COMMON_PI_F) ||
        (angle_rad < -COMMON_PI_F) ||
        !common_math_isfinite(angle_rad))
    {
        angle_rad = common_math_wrap_pm_pi(angle_rad);
    }
    angle_q31 = (int32_t)(angle_rad * COMMON_MATH_RAD_TO_Q31);

    common_math_cordic_init();
    CORDIC->WDATA = (uint32_t)angle_q31;
    while ((CORDIC->CSR & CORDIC_CSR_RRDY) == 0U)
    {
    }

    cos_q31 = (int32_t)CORDIC->RDATA;
    sin_q31 = (int32_t)CORDIC->RDATA;

    cos_value = (float)cos_q31 * COMMON_MATH_Q31_TO_FLOAT;
    sin_value = (float)sin_q31 * COMMON_MATH_Q31_TO_FLOAT;

    if (sin_out != NULL)
    {
        *sin_out = sin_value;
    }

    if (cos_out != NULL)
    {
        *cos_out = cos_value;
    }
}
#endif

float common_math_clampf(float value, float min_value, float max_value)
{
    /* 调用方应保证 min_value<=max_value，本函数不静默交换错误的上下限。 */
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

float common_math_maxf(float a, float b)
{
    return (a > b) ? a : b;
}

float common_math_minf(float a, float b)
{
    return (a < b) ? a : b;
}

float common_math_absf(float value)
{
    /*
     * 使用简单比较保持平台无关，并避免上层直接依赖 libm 的 fabsf()。
     * 单独处理零值可把 -0.0f 规范为 +0.0f；NaN 的比较均为 false，因此原样传播。
     */
    if (value < 0.0f)
    {
        return -value;
    }

    if (value == 0.0f)
    {
        return 0.0f;
    }

    return value;
}

float common_math_sqrtf(float value)
{
    float result = 0.0f;

    if (arm_sqrt_f32(value, &result) != ARM_MATH_SUCCESS)
    {
        return NAN;
    }

    return result;
}

float common_math_atan2f(float y, float x)
{
    return atan2f(y, x);
}

float common_math_copysignf(float value, float sign)
{
    return copysignf(value, sign);
}

bool common_math_isfinite(float value)
{
    return isfinite(value) != 0;
}

float common_math_wrap_pm_pi(float angle_rad)
{
    if (!common_math_isfinite(angle_rad))
    {
        return 0.0f;
    }

    angle_rad = fmodf(angle_rad, COMMON_TWO_PI_F);
    if (angle_rad > COMMON_PI_F)
    {
        angle_rad -= COMMON_TWO_PI_F;
    }
    else if (angle_rad < -COMMON_PI_F)
    {
        angle_rad += COMMON_TWO_PI_F;
    }

    return angle_rad;
}

float common_math_wrap_0_2pi(float angle_rad)
{
    if (!common_math_isfinite(angle_rad))
    {
        return 0.0f;
    }

    angle_rad = fmodf(angle_rad, COMMON_TWO_PI_F);
    if (angle_rad < 0.0f)
    {
        angle_rad += COMMON_TWO_PI_F;
    }

    return angle_rad;
}

void common_math_sin_cos(float angle_rad, float *sin_out, float *cos_out)
{
    /*
     * 输出指针允许为空。移植到带 CORDIC 的 MCU 时，可在此统一替换为硬件实现，
     * 上层 Clarke/Park 和观测器代码无需改变。
     */
#if (COMMON_MATH_SIN_COS_BACKEND == COMMON_MATH_SIN_COS_BACKEND_CMSIS_DSP)
    float sin_value = 0.0f;
    float cos_value = 1.0f;

    arm_sin_cos_f32(angle_rad * COMMON_MATH_RAD_TO_DEG,
                    &sin_value,
                    &cos_value);

    if (sin_out != NULL)
    {
        *sin_out = sin_value;
    }

    if (cos_out != NULL)
    {
        *cos_out = cos_value;
    }
#elif (COMMON_MATH_SIN_COS_BACKEND == COMMON_MATH_SIN_COS_BACKEND_CORDIC)
    common_math_sin_cos_cordic(angle_rad, sin_out, cos_out);
#elif (COMMON_MATH_SIN_COS_BACKEND == COMMON_MATH_SIN_COS_BACKEND_MATHLIB)
    if (sin_out != NULL)
    {
        *sin_out = sinf(angle_rad);
    }

    if (cos_out != NULL)
    {
        *cos_out = cosf(angle_rad);
    }
#else
#error "Unsupported COMMON_MATH_SIN_COS_BACKEND"
#endif
}
