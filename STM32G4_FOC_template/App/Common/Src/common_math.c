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
    return fmaxf(a, b);
}

float common_math_minf(float a, float b)
{
    return fminf(a, b);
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
    return sqrtf(value);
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
    if (sin_out != 0)
    {
        *sin_out = sinf(angle_rad);
    }

    if (cos_out != 0)
    {
        *cos_out = cosf(angle_rad);
    }
}
