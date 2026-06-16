/**
 * @file    foc_position.h
 * @brief   位置环控制接口，输出速度给定给下一级速度环。
 *
 * 关键函数:
 * - foc_position_controller_run(): 按分频执行位置 PI/P 控制并限幅速度命令。
 */
#ifndef FOC_POSITION_H
#define FOC_POSITION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "common_pi.h"

/**
 * @brief 位置环控制对象。
 *
 * 位置环输出速度给定，速度环再输出 Iq 给定，形成位置-速度-电流三级级联控制。
 */
typedef struct
{
    common_pi_t pi;            /**< 位置 PI，工程上也可将 ki 配置为 0 作为 P 控制器。 */
    float sample_period_s;     /**< 位置环等效周期 [s]。 */
    uint16_t divider;          /**< 相对快环的分频系数。 */
    uint16_t counter;          /**< 当前分频计数。 */
    float speed_ref_rad_s;     /**< 最近一次输出的速度给定 [rad/s]。 */
} foc_position_controller_t;

/**
 * @brief 初始化位置环。
 *
 * @param controller 位置环对象。
 * @param kp 比例增益。
 * @param ki 积分增益，设为 0 可得到常用的位置 P 环。
 * @param speed_limit_rad_s 输出速度限幅 [rad/s]。
 * @param fast_loop_period_s 调用该函数所在快环周期 [s]。
 * @param divider 位置环分频系数，至少为 1。
 */
void foc_position_controller_init(foc_position_controller_t *controller,
                                  float kp,
                                  float ki,
                                  float speed_limit_rad_s,
                                  float fast_loop_period_s,
                                  uint16_t divider);

/**
 * @brief 清空位置环积分和分频状态。
 */
void foc_position_controller_reset(foc_position_controller_t *controller);

/**
 * @brief 执行一次位置环分频更新。
 *
 * @param controller 位置环对象。
 * @param position_ref_rad 位置给定 [rad]。
 * @param position_fb_rad 位置反馈 [rad]。
 * @param speed_ref_out 输出速度给定 [rad/s]。
 * @return true 表示本次计算了 PI；false 表示复用上一拍输出。
 */
bool foc_position_controller_run(foc_position_controller_t *controller,
                                 float position_ref_rad,
                                 float position_fb_rad,
                                 float *speed_ref_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_POSITION_H */
