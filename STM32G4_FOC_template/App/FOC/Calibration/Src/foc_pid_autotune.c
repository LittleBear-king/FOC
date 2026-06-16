/**
 * @file    foc_pid_autotune.c
 * @brief   继电反馈自整定实现，依据极限环周期和幅值估算 PI 参数。
 *
 * 关键函数:
 * - foc_pid_autotune_init(): 清零状态并保存继电幅值/迟滞。
 * - foc_pid_autotune_step(): 执行迟滞切换、记录峰值和半周期，并输出推荐 kp/ki。
 */
#include "foc_pid_autotune.h"

#include <string.h>

#include "common_math.h"

void foc_pid_autotune_init(foc_pid_autotune_t *tune,
                           float relay_amplitude,
                           float hysteresis)
{
    /*
     * 继电反馈法会主动让闭环产生极限环振荡。
     * relay_amplitude 必须受电流/速度安全限制，hysteresis 应大于测量噪声峰值。
     */
    (void)memset(tune, 0, sizeof(*tune));
    tune->relay_amplitude = common_math_absf(relay_amplitude);
    tune->hysteresis = common_math_absf(hysteresis);
    tune->output_high = true;
}

float foc_pid_autotune_step(foc_pid_autotune_t *tune,
                            float error,
                            float now_s,
                            foc_pid_autotune_result_t *result)
{
    /*
     * 根据误差迟滞切换 ±d 的继电输出，使系统形成稳定振荡。
     * 记录振荡周期 Tu 和误差振幅 a 后，临界增益近似为：
     *   Ku = 4*d/(pi*a)
     */
    float output = tune->output_high ? tune->relay_amplitude : -tune->relay_amplitude;

    result->valid = false;

    if (error > tune->positive_peak)
    {
        tune->positive_peak = error;
    }

    if (error < tune->negative_peak)
    {
        tune->negative_peak = error;
    }

    if (tune->output_high && error < -tune->hysteresis)
    {
        tune->output_high = false;
        if (tune->last_cross_time_s > 0.0f)
        {
            tune->period_acc_s += now_s - tune->last_cross_time_s;
            tune->cycle_count++;
        }
        tune->last_cross_time_s = now_s;
    }
    else if (!tune->output_high && error > tune->hysteresis)
    {
        tune->output_high = true;
        if (tune->last_cross_time_s > 0.0f)
        {
            tune->period_acc_s += now_s - tune->last_cross_time_s;
            tune->cycle_count++;
        }
        tune->last_cross_time_s = now_s;
    }

    if (tune->cycle_count >= 6U)
    {
        /*
         * 一个完整周期包含两个过零半周期，因此 Tu=2*平均半周期。
         * 至少等待 6 个半周期，减少启动瞬态对估计结果的影响。
         */
        float half_period = tune->period_acc_s / (float)tune->cycle_count;
        float period = 2.0f * half_period;
        float amplitude = 0.5f * (tune->positive_peak - tune->negative_peak);

        if ((period > 1.0e-6f) && (amplitude > 1.0e-6f))
        {
            float ku = 4.0f * tune->relay_amplitude /
                       (3.14159265358979323846f * amplitude);

            /*
             * 使用偏保守的 PI 整定：
             *   Kp = 0.45*Ku
             *   Ki = 1.2*Kp/Tu
             *
             * 输出只能作为初值；上板后仍需在限流条件下验证相位裕度和机械共振。
             */
            result->kp = 0.45f * ku;
            result->ki = 1.2f * result->kp / period;
            result->kd = 0.0f;
            result->valid = true;
        }
    }

    return output;
}
