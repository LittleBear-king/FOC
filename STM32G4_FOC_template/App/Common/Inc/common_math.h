/**
 * @file    common_math.h
 * @brief   通用数学工具和 FOC 常用角度/三角函数封装。
 *
 * 关键函数:
 * - common_math_wrap_pm_pi()/common_math_wrap_0_2pi(): 统一角度归一化约定。
 * - common_math_sin_cos(): 一次性计算 sin/cos，供 Park/逆 Park 使用。
 * - common_math_isfinite(): 快环入口的 NaN/Inf 防护基础函数。
 */
#ifndef COMMON_MATH_H
#define COMMON_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

#define COMMON_PI_F               (3.14159265358979323846f)
#define COMMON_TWO_PI_F           (6.28318530717958647692f)
#define COMMON_ONE_BY_SQRT3_F     (0.57735026919f)
#define COMMON_SQRT3_BY_2_F       (0.86602540378f)

#define COMMON_MATH_SIN_COS_BACKEND_MATHLIB    (0U)
#define COMMON_MATH_SIN_COS_BACKEND_CMSIS_DSP  (1U)
#define COMMON_MATH_SIN_COS_BACKEND_CORDIC     (2U)

#ifndef COMMON_MATH_SIN_COS_BACKEND
#define COMMON_MATH_SIN_COS_BACKEND COMMON_MATH_SIN_COS_BACKEND_CMSIS_DSP
#endif

/** @brief 将浮点数限制在指定闭区间内。 */
float common_math_clampf(float value, float min_value, float max_value);

/** @brief 返回两个单精度浮点数中的较大值。 */
float common_math_maxf(float a, float b);

/** @brief 返回两个单精度浮点数中的较小值。 */
float common_math_minf(float a, float b);

/**
 * @brief 返回单精度浮点数的绝对值。
 *
 * 将绝对值运算集中在 Common 层，便于后续统一替换为编译器内建函数、
 * CMSIS-DSP 或目标 MCU 的优化实现。
 */
float common_math_absf(float value);

/** @brief 返回单精度平方根。 */
float common_math_sqrtf(float value);

/** @brief 返回直角坐标 (x,y) 对应的反正切角度。 */
float common_math_atan2f(float y, float x);

/** @brief 返回带有 value 幅值和 sign 符号的单精度浮点数。 */
float common_math_copysignf(float value, float sign);

/** @brief 判断单精度浮点数是否为有限值，排除 NaN 和正负无穷。 */
bool common_math_isfinite(float value);

/** @brief 将角度归一化到 [-pi, pi]。 */
float common_math_wrap_pm_pi(float angle_rad);

/** @brief 将角度归一化到 [0, 2pi)。 */
float common_math_wrap_0_2pi(float angle_rad);

/**
 * @brief 同时计算正弦和余弦。
 * @param angle_rad 输入角度 [rad]。
 * @param sin_out 正弦输出，可为 NULL。
 * @param cos_out 余弦输出，可为 NULL。
 */
void common_math_sin_cos(float angle_rad, float *sin_out, float *cos_out);

#ifdef __cplusplus
}
#endif

#endif /* COMMON_MATH_H */
