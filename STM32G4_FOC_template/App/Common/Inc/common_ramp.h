/**
 * @file    common_ramp.h
 * @brief   通用斜坡限速器接口，用于限制标量命令变化率。
 *
 * 关键函数:
 * - common_ramp_init(): 设置初值和上升/下降斜率。
 * - common_ramp_reset(): 直接重置当前输出，常用于状态切换。
 * - common_ramp_step(): 按采样周期把输出逐步推进到目标值。
 */
#ifndef COMMON_RAMP_H
#define COMMON_RAMP_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 通用斜坡限速器。
 *
 * 可用于速度、电流、电压、频率等需要限制变化率的标量命令。
 */
typedef struct
{
    float value;             /**< 当前输出值。 */
    float rise_rate_per_s;   /**< 上升变化率上限。 */
    float fall_rate_per_s;   /**< 下降变化率上限。 */
} common_ramp_t;

/** @brief 初始化斜坡限速器。 */
void common_ramp_init(common_ramp_t *ramp,
                      float initial_value,
                      float rise_rate_per_s,
                      float fall_rate_per_s);

/** @brief 直接设置当前输出值。 */
void common_ramp_reset(common_ramp_t *ramp, float value);

/**
 * @brief 按变化率限制逼近目标值。
 * @param ramp 斜坡限速器。
 * @param target 目标值。
 * @param sample_period_s 调用周期 [s]。
 * @return 更新后的输出值。
 */
float common_ramp_step(common_ramp_t *ramp, float target, float sample_period_s);

#ifdef __cplusplus
}
#endif

#endif /* COMMON_RAMP_H */
