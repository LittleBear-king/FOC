#ifndef COMMON_MATH_H
#define COMMON_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

#define COMMON_PI_F               (3.14159265358979323846f)
#define COMMON_TWO_PI_F           (6.28318530717958647692f)
#define COMMON_ONE_BY_SQRT3_F     (0.57735026919f)
#define COMMON_SQRT3_BY_2_F       (0.86602540378f)

/** @brief 将浮点数限制在指定闭区间内。 */
float common_math_clampf(float value, float min_value, float max_value);

/**
 * @brief 返回单精度浮点数的绝对值。
 *
 * 将绝对值运算集中在 Common 层，便于后续统一替换为编译器内建函数、
 * CMSIS-DSP 或目标 MCU 的优化实现。
 */
float common_math_absf(float value);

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
