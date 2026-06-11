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

float common_math_wrap_pm_pi(float angle_rad)
{
    /*
     * 控制角每拍变化通常很小，循环只执行 0~1 次。
     * 若输入可能是极大角度，可改用 fmodf 降低最坏执行时间。
     */
    while (angle_rad > COMMON_PI_F)
    {
        angle_rad -= COMMON_TWO_PI_F;
    }

    while (angle_rad < -COMMON_PI_F)
    {
        angle_rad += COMMON_TWO_PI_F;
    }

    return angle_rad;
}

float common_math_wrap_0_2pi(float angle_rad)
{
    /* [0,2pi) 形式适合相位累加器和电角度扇区判断。 */
    while (angle_rad >= COMMON_TWO_PI_F)
    {
        angle_rad -= COMMON_TWO_PI_F;
    }

    while (angle_rad < 0.0f)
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
