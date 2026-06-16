/**
 * @file    foc_trajectory.h
 * @brief   速度/位置轨迹规划接口，用于命令软启动和限加速度。
 *
 * 关键函数:
 * - foc_trajectory_step_velocity(): 速度命令斜坡限速。
 * - foc_trajectory_step_position(): 梯形位置轨迹推进。
 * - foc_trajectory_configure_trapezoid(): 配置位置轨迹最大速度和加减速度。
 */
#ifndef FOC_TRAJECTORY_H
#define FOC_TRAJECTORY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common_ramp.h"
#include "foc_types.h"

/**
 * @brief 速度/位置轨迹规划对象。
 */
typedef struct
{
    foc_trajectory_type_t type;  /**< 轨迹类型。 */
    common_ramp_t ramp;          /**< 一阶斜坡状态。 */
    float max_accel;             /**< 最大加速度。 */
    float max_decel;             /**< 最大减速度绝对值。 */
    float max_velocity;          /**< 梯形轨迹最大速度。 */
    float position;              /**< 当前规划位置。 */
    float velocity;              /**< 当前规划速度。 */
} foc_trajectory_t;

/**
 * @brief 初始化轨迹规划器。
 */
void foc_trajectory_init(foc_trajectory_t *trajectory,
                         foc_trajectory_type_t type,
                         float initial_value,
                         float rise_rate_per_s,
                         float fall_rate_per_s);

/**
 * @brief 配置梯形位置轨迹的速度和加减速度限制。
 */
void foc_trajectory_configure_trapezoid(foc_trajectory_t *trajectory,
                                        float max_velocity,
                                        float max_accel,
                                        float max_decel);

/**
 * @brief 将轨迹状态直接复位到指定值。
 *
 * 对速度斜坡来说，这意味着当前输出立刻等于 `value`，并清空内部爬坡历史；
 * 常用于停机、故障退出或启动阶段尚未允许后台命令继续积累时。
 */
void foc_trajectory_reset(foc_trajectory_t *trajectory, float value);

/**
 * @brief 对速度/电流等标量给定执行斜坡限速。
 *
 * `DIRECT` 模式直接透传目标值；`RAMP` 模式按 rise/fall 速率限制命令变化率。
 * 该接口常用于把后台速度命令变成更平滑的闭环参考，避免 Iq 和母线电流突变。
 */
float foc_trajectory_step_velocity(foc_trajectory_t *trajectory,
                                   float target,
                                   float sample_period_s);

/**
 * @brief 对位置目标执行梯形轨迹规划。
 */
float foc_trajectory_step_position(foc_trajectory_t *trajectory,
                                   float target_position,
                                   float sample_period_s);

#ifdef __cplusplus
}
#endif

#endif /* FOC_TRAJECTORY_H */
