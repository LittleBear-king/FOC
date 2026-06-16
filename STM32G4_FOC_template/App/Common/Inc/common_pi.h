/**
 * @file    common_pi.h
 * @brief   通用 PI 控制器接口，带积分限幅和输出限幅。
 *
 * 关键函数:
 * - common_pi_init(): 配置增益、积分限幅和输出限幅。
 * - common_pi_set_limits(): 运行时更新限幅并裁剪已有积分状态。
 * - common_pi_run(): 执行一次带条件积分抗饱和的 PI 计算。
 */
#ifndef COMMON_PI_H
#define COMMON_PI_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 通用 PI 控制器。
 *
 * 不绑定电机、传感器或 MCU，可用于电流环、速度环、温控和同步控制等场景。
 */
typedef struct
{
    float kp;              /**< 比例增益。 */
    float ki;              /**< 积分增益。 */
    float integral;        /**< 积分状态。 */
    float integral_limit;  /**< 积分绝对值限幅。 */
    float output_limit;    /**< 输出绝对值限幅。 */
} common_pi_t;

/** @brief 初始化 PI 控制器。 */
void common_pi_init(common_pi_t *pi,
                    float kp,
                    float ki,
                    float integral_limit,
                    float output_limit);

/** @brief 清空 PI 积分状态。 */
void common_pi_reset(common_pi_t *pi);

/** @brief 动态修改积分和输出限幅。 */
void common_pi_set_limits(common_pi_t *pi, float integral_limit, float output_limit);

/**
 * @brief 执行一次带条件积分抗饱和的 PI 更新。
 * @param pi PI 控制器。
 * @param error 当前误差。
 * @param sample_period_s 控制周期 [s]。
 * @return PI 输出。
 */
float common_pi_run(common_pi_t *pi, float error, float sample_period_s);

#ifdef __cplusplus
}
#endif

#endif /* COMMON_PI_H */
