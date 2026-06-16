/**
 * @file    foc_math.h
 * @brief   FOC 坐标变换和 SVPWM 数学接口。
 *
 * 关键函数:
 * - foc_math_clarke_from_abc(): 三相电流/电压转换到 alpha-beta。
 * - foc_math_park()/foc_math_inverse_park(): alpha-beta 与 dq 坐标互转。
 * - foc_math_svpwm(): 根据 alpha-beta 电压生成三相占空比。
 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common_math.h"
#include "foc_types.h"

#define FOC_PI_F               COMMON_PI_F
#define FOC_TWO_PI_F           COMMON_TWO_PI_F
#define FOC_ONE_BY_SQRT3_F     COMMON_ONE_BY_SQRT3_F
#define FOC_SQRT3_BY_2_F       COMMON_SQRT3_BY_2_F

/** @brief 浮点限幅。 */
float foc_math_clampf(float value, float min_value, float max_value);

/** @brief 将角度归一化到 [-pi, pi]。 */
float foc_math_wrap_pm_pi(float angle_rad);

/** @brief 将角度归一化到 [0, 2pi)。 */
float foc_math_wrap_0_2pi(float angle_rad);

/** @brief 沿最短角度差混合两个电角度，ratio 限定在 [0,1]。 */
float foc_math_blend_angle(float from_rad, float to_rad, float ratio);

/** @brief 同时计算正弦和余弦，输出指针可为 NULL。 */
void foc_math_sin_cos(float angle_rad, float *sin_out, float *cos_out);

/**
 * @brief 三相静止坐标到 alpha-beta 坐标的 Clarke 变换。
 * @param abc 三相输入。
 * @param ab alpha-beta 输出。
 */
void foc_math_clarke_from_abc(const foc_abc_t *abc, foc_alpha_beta_t *ab);

/**
 * @brief alpha-beta 坐标到 dq 坐标的 Park 变换。
 *
 * 传入的 `angle_rad` 应与当前控制使用的电角度保持同一正方向和零点约定，否则 d/q
 * 轴会发生耦合，表现为励磁电流和转矩电流互相串扰。
 *
 * @param ab alpha-beta 输入。
 * @param angle_rad 电角度 [rad]。
 * @param dq dq 输出。
 */
void foc_math_park(const foc_alpha_beta_t *ab, float angle_rad, foc_dq_t *dq);

/**
 * @brief dq 坐标到 alpha-beta 坐标的反 Park 变换。
 */
void foc_math_inverse_park(const foc_dq_t *dq, float angle_rad, foc_alpha_beta_t *ab);

/**
 * @brief 兼容接口：使用 SVPWM 将 alpha-beta 电压转换为三相占空比。
 *
 * 新代码优先使用 Control/foc_modulation，以便切换正弦 PWM、SVPWM 和 DPWM。
 */
void foc_math_svpwm(const foc_alpha_beta_t *v_ab,
                    float vbus_v,
                    float min_duty,
                    float max_duty,
                    foc_phase_duty_t *duty_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */
