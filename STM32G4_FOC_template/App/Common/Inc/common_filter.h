/**
 * @file    common_filter.h
 * @brief   平台无关的一阶低通滤波器接口。
 *
 * 关键函数:
 * - common_lpf_init_alpha(): 使用固定 alpha 初始化，适合已离散化的滤波参数。
 * - common_lpf_init_cutoff(): 由截止频率和采样周期计算 alpha。
 * - common_lpf_run(): 每个采样周期调用一次，输出滤波后的信号。
 */
#ifndef COMMON_FILTER_H
#define COMMON_FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

/** @brief 一阶低通滤波器。 */
typedef struct
{
    float alpha;        /**< 滤波系数，范围 [0,1]，越大响应越快。 */
    float output;       /**< 当前滤波输出。 */
    bool initialized;   /**< 是否已经接收第一个有效输入。 */
} common_lpf_t;

/** @brief 使用固定 alpha 初始化低通滤波器。 */
void common_lpf_init_alpha(common_lpf_t *filter, float alpha);

/** @brief 根据截止频率和采样周期初始化低通滤波器。 */
void common_lpf_init_cutoff(common_lpf_t *filter, float cutoff_hz, float sample_period_s);

/** @brief 清空滤波器状态。 */
void common_lpf_reset(common_lpf_t *filter);

/** @brief 执行一次低通滤波并返回当前输出。 */
float common_lpf_run(common_lpf_t *filter, float input);

#ifdef __cplusplus
}
#endif

#endif /* COMMON_FILTER_H */
