/**
 * @file    foc_torque.h
 * @brief   转矩电流给定生成接口，支持 Iq-only、MTPA 和弱磁策略。
 *
 * 关键函数:
 * - foc_torque_build_current_ref(): 根据上层 Iq 命令、电机参数和限幅生成 Id/Iq 给定。
 */
#ifndef FOC_TORQUE_H
#define FOC_TORQUE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_types.h"

/**
 * @brief 转矩电流策略配置。
 */
typedef struct
{
    foc_torque_strategy_t strategy;  /**< Iq-only、MTPA、弱磁或组合策略。 */
    foc_motor_params_t motor;        /**< 电机参数。 */
    foc_limits_t limits;             /**< 电流、速度和弱磁限制。 */
} foc_torque_config_t;

/**
 * @brief 根据转矩电流命令和电角速度生成 Id/Iq 给定。
 *
 * 函数会先对上层 Iq 命令做边界限制，再按所选策略叠加 MTPA 和/或弱磁产生的 Id，
 * 最后按总电流圆重新裁剪 Iq，确保 `sqrt(Id^2 + Iq^2)` 不超过系统电流能力。
 *
 * @param config 转矩策略配置。
 * @param iq_command_a 上层速度环或转矩接口给出的 Iq 命令 [A]。
 * @param electrical_speed_rad_s 当前电角速度 [rad/s]。
 * @param current_ref_out 输出 dq 电流给定 [A]。
 */
void foc_torque_build_current_ref(const foc_torque_config_t *config,
                                  float iq_command_a,
                                  float electrical_speed_rad_s,
                                  foc_dq_t *current_ref_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_TORQUE_H */
