/**
 * @file    foc_sync.c
 * @brief   多轴速度/位置同步补偿实现。
 *
 * 关键函数:
 * - foc_sync_init(): 配置同步比例增益和补偿限幅。
 * - foc_sync_run_speed()/foc_sync_run_position(): 计算主从偏差并输出限幅修正量。
 */
#include "foc_sync.h"

#include <string.h>

#include "common_math.h"

void foc_sync_init(foc_sync_controller_t *sync,
                   float speed_kp,
                   float speed_ki,
                   float position_kp,
                   float position_ki,
                   float trim_limit)
{
    /*
     * 同步控制器只输出从轴命令的微调量，不直接替代从轴自身闭环：
     *   slave_command = base_command + sync_trim
     *
     * trim_limit 应远小于从轴主命令范围，防止通信延迟或主轴跳变让同步环
     * 夺取整个控制权限。
     */
    (void)memset(sync, 0, sizeof(*sync));
    sync->trim_limit = trim_limit;
    common_pi_init(&sync->speed_pi, speed_kp, speed_ki, trim_limit, trim_limit);
    common_pi_init(&sync->position_pi, position_kp, position_ki, trim_limit, trim_limit);
}

void foc_sync_reset(foc_sync_controller_t *sync)
{
    common_pi_reset(&sync->speed_pi);
    common_pi_reset(&sync->position_pi);
}

float foc_sync_run_speed(foc_sync_controller_t *sync,
                         float master_speed,
                         float slave_speed,
                         float sample_period_s)
{
    /*
     * 主轴比从轴快时误差为正，输出正微调使从轴加速追赶。
     * 两轴速度单位、方向定义和采样时间戳必须一致。
     */
    return common_pi_run(&sync->speed_pi, master_speed - slave_speed, sample_period_s);
}

float foc_sync_run_position(foc_sync_controller_t *sync,
                            float master_position,
                            float slave_position,
                            float sample_period_s)
{
    /*
     * 位置同步适合龙门双驱等需要抑制位置扭差的场景。
     * 对旋转单圈位置应先处理角度包络；分布式双轴还应先做时间同步和插值，
     * 否则通信延迟会被同步 PI 误认为真实机械偏差。
     */
    return common_pi_run(&sync->position_pi, master_position - slave_position, sample_period_s);
}
