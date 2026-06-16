/**
 * @file    foc_position.c
 * @brief   位置外环控制实现，输出受限速度给定。
 *
 * 关键函数:
 * - foc_position_controller_init(): 配置位置环 PI、输出限速和分频。
 * - foc_position_controller_run(): 根据位置误差生成速度参考，并在非更新拍保持上次输出。
 */
#include "foc_position.h"

#include <string.h>

void foc_position_controller_init(foc_position_controller_t *controller,
                                  float kp,
                                  float ki,
                                  float speed_limit_rad_s,
                                  float fast_loop_period_s,
                                  uint16_t divider)
{
    /*
     * 位置环位于“位置 -> 速度 -> 电流”三级级联的最外层，输出是速度给定。
     * 外环带宽必须明显低于速度环，通常位置环更新频率也低于速度环。
     *
     * 工业伺服中位置环常采用纯 P 控制，此时 ki=0；若启用积分，应谨慎限幅，
     * 否则机械限位或位置饱和期间容易积累过大速度命令。
     */
    if (divider == 0U)
    {
        divider = 1U;
    }

    (void)memset(controller, 0, sizeof(*controller));
    controller->divider = divider;
    controller->sample_period_s = fast_loop_period_s * (float)divider;
    /*
     * PI 输出和积分均限制在 speed_limit_rad_s，确保位置误差再大也不能绕过
     * 下一级速度安全边界。
     */
    common_pi_init(&controller->pi,
                   kp,
                   ki,
                   speed_limit_rad_s,
                   speed_limit_rad_s);
}

void foc_position_controller_reset(foc_position_controller_t *controller)
{
    controller->counter = 0U;
    controller->speed_ref_rad_s = 0.0f;
    common_pi_reset(&controller->pi);
}

bool foc_position_controller_run(foc_position_controller_t *controller,
                                 float position_ref_rad,
                                 float position_fb_rad,
                                 float *speed_ref_out)
{
    /*
     * 通过 divider 在快环中分频执行位置 PI。未到更新拍时保持上一速度给定，
     * sample_period_s 已按 divider 放大，保证积分使用真实的位置环周期。
     */
    controller->counter++;
    if (controller->counter < controller->divider)
    {
        *speed_ref_out = controller->speed_ref_rad_s;
        return false;
    }

    controller->counter = 0U;
    /*
     * 当前误差是普通位置差，适用于直线轴或多圈位置。
     * 若控制单圈角度，应先把误差包络到 [-pi,pi]，避免跨零点时走远路。
     */
    controller->speed_ref_rad_s = common_pi_run(&controller->pi,
                                                position_ref_rad - position_fb_rad,
                                                controller->sample_period_s);
    *speed_ref_out = controller->speed_ref_rad_s;
    return true;
}
