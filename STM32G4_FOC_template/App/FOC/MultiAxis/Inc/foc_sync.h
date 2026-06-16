/**
 * @file    foc_sync.h
 * @brief   多轴同步控制接口，用于速度/位置偏差的轻量补偿。
 *
 * 关键函数:
 * - foc_sync_run_speed(): 根据主从速度误差输出速度同步修正。
 * - foc_sync_run_position(): 根据主从位置误差输出位置同步修正。
 */
#ifndef FOC_SYNC_H
#define FOC_SYNC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common_pi.h"

/**
 * @brief 双电机主从同步控制器。
 *
 * 输出值是对从电机命令的微调量，可叠加到速度或位置给定，不直接操作 PWM。
 */
typedef struct
{
    common_pi_t speed_pi;       /**< 速度差 PI。 */
    common_pi_t position_pi;    /**< 位置差 PI。 */
    float trim_limit;           /**< 同步微调量限幅。 */
} foc_sync_controller_t;

/**
 * @brief 初始化双电机同步控制器。
 */
void foc_sync_init(foc_sync_controller_t *sync,
                   float speed_kp,
                   float speed_ki,
                   float position_kp,
                   float position_ki,
                   float trim_limit);

/**
 * @brief 清空同步控制器积分状态。
 */
void foc_sync_reset(foc_sync_controller_t *sync);

/**
 * @brief 根据主从速度差计算从电机命令微调量。
 */
float foc_sync_run_speed(foc_sync_controller_t *sync,
                         float master_speed,
                         float slave_speed,
                         float sample_period_s);

/**
 * @brief 根据主从位置差计算从电机命令微调量。
 */
float foc_sync_run_position(foc_sync_controller_t *sync,
                            float master_position,
                            float slave_position,
                            float sample_period_s);

#ifdef __cplusplus
}
#endif

#endif /* FOC_SYNC_H */
