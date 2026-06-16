/**
 * @file    common_filter.c
 * @brief   一阶低通滤波器实现，支持固定 alpha 和截止频率两种配置方式。
 *
 * 关键函数:
 * - common_lpf_init_cutoff(): 把模拟 RC 截止频率离散化为 alpha。
 * - common_lpf_run(): 首次采样直通，后续按 y += alpha*(x-y) 更新。
 */
#include "common_filter.h"

#include <math.h>
#include <string.h>

#include "common_math.h"

void common_lpf_init_alpha(common_lpf_t *filter, float alpha)
{
    /*
     * 一阶低通离散形式：
     *   y[k] = y[k-1] + alpha*(x[k]-y[k-1])
     *
     * alpha=1 表示不过滤；alpha 越小，噪声抑制越强，但相位延迟越大。
     */
    (void)memset(filter, 0, sizeof(*filter));
    filter->alpha = common_math_clampf(alpha, 0.0f, 1.0f);
}

void common_lpf_init_cutoff(common_lpf_t *filter, float cutoff_hz, float sample_period_s)
{
    float rc = 0.0f;
    float alpha = 1.0f;

    if ((cutoff_hz > 0.0f) && (sample_period_s > 0.0f))
    {
        /*
         * 由模拟 RC 低通离散化得到：
         *   RC = 1/(2*pi*fc)
         *   alpha = Ts/(RC+Ts)
         *
         * 控制反馈滤波必须评估新增相位滞后，不能只追求波形平滑。
         */
        rc = 1.0f / (2.0f * COMMON_PI_F * cutoff_hz);
        alpha = sample_period_s / (rc + sample_period_s);
    }

    common_lpf_init_alpha(filter, alpha);
}

void common_lpf_reset(common_lpf_t *filter)
{
    filter->output = 0.0f;
    filter->initialized = false;
}

float common_lpf_run(common_lpf_t *filter, float input)
{
    if (!filter->initialized)
    {
        /* 首个样本直接作为初值，避免滤波器从 0 爬升产生虚假启动瞬态。 */
        filter->output = input;
        filter->initialized = true;
        return filter->output;
    }

    filter->output += filter->alpha * (input - filter->output);
    return filter->output;
}
