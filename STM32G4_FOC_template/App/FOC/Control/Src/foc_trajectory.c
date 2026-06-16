/**
 * @file    foc_trajectory.c
 * @brief   速度斜坡和位置梯形轨迹实现。
 *
 * 关键函数:
 * - foc_trajectory_step_velocity(): 一阶斜坡方式限制速度命令变化率。
 * - foc_trajectory_step_position(): 按最大速度/加减速度生成位置轨迹。
 */
#include "foc_trajectory.h"

#include <math.h>
#include <string.h>

#include "common_math.h"

void foc_trajectory_init(foc_trajectory_t *trajectory,
                         foc_trajectory_type_t type,
                         float initial_value,
                         float rise_rate_per_s,
                         float fall_rate_per_s)
{
    /*
     * RAMP 模式把 rise/fall 解释为标量变化率。
     * TRAPEZOID 模式还应调用 configure_trapezoid 明确设置最大速度和加减速度。
     */
    (void)memset(trajectory, 0, sizeof(*trajectory));
    trajectory->type = type;
    trajectory->position = initial_value;
    trajectory->velocity = 0.0f;
    trajectory->max_accel = rise_rate_per_s;
    trajectory->max_decel = fall_rate_per_s;
    trajectory->max_velocity = common_math_absf(rise_rate_per_s);
    common_ramp_init(&trajectory->ramp, initial_value, rise_rate_per_s, fall_rate_per_s);
}

void foc_trajectory_reset(foc_trajectory_t *trajectory, float value)
{
    /* 复位意味着重新把当前位置定义为 value，同时丢弃先前累积的速度状态。 */
    trajectory->position = value;
    trajectory->velocity = 0.0f;
    common_ramp_reset(&trajectory->ramp, value);
}

void foc_trajectory_configure_trapezoid(foc_trajectory_t *trajectory,
                                        float max_velocity,
                                        float max_accel,
                                        float max_decel)
{
    trajectory->max_velocity = common_math_absf(max_velocity);
    trajectory->max_accel = common_math_absf(max_accel);
    trajectory->max_decel = common_math_absf(max_decel);
}

float foc_trajectory_step_velocity(foc_trajectory_t *trajectory,
                                   float target,
                                   float sample_period_s)
{
    if (trajectory->type == FOC_TRAJECTORY_TYPE_DIRECT)
    {
        /* 直接模式常用于上层已自行限速或调试时，希望完全关闭软件斜坡。 */
        trajectory->ramp.value = target;
        return target;
    }

    /* 速度斜坡限制命令变化率，可降低速度环 Iq 阶跃和母线冲击。 */
    return common_ramp_step(&trajectory->ramp, target, sample_period_s);
}

float foc_trajectory_step_position(foc_trajectory_t *trajectory,
                                   float target_position,
                                   float sample_period_s)
{
    float error = target_position - trajectory->position;
    float stop_distance = 0.0f;
    float accel = trajectory->max_accel;

    if (trajectory->type != FOC_TRAJECTORY_TYPE_TRAPEZOID)
    {
        trajectory->position = foc_trajectory_step_velocity(trajectory,
                                                            target_position,
                                                            sample_period_s);
        return trajectory->position;
    }

    /*
     * 根据匀减速公式 v^2=2*a*s 计算当前速度所需制动距离。
     * 剩余距离小于制动距离时开始减速，否则继续向目标方向加速。
     */
    stop_distance = (trajectory->velocity * trajectory->velocity) /
                    (2.0f * common_math_maxf(trajectory->max_decel, 1.0e-6f));

    if (common_math_absf(error) <= stop_distance)
    {
        accel = -common_math_copysignf(trajectory->max_decel, trajectory->velocity);
    }
    else
    {
        accel = common_math_copysignf(trajectory->max_accel, error);
    }

    trajectory->velocity += accel * sample_period_s;
    trajectory->velocity = common_math_clampf(trajectory->velocity,
                                              -trajectory->max_velocity,
                                              trajectory->max_velocity);
    trajectory->position += trajectory->velocity * sample_period_s;

    /*
     * 当前为轻量梯形规划器，未处理一步跨越目标后的吸附和 S 曲线加加速度限制。
     * 高精度伺服可在此基础上增加终点钳位和 jerk-limited 轨迹。
     */
    return trajectory->position;
}
