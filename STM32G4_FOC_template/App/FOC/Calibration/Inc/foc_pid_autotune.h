/**
 * @file    foc_pid_autotune.h
 * @brief   继电反馈 PI/PID 自整定接口，用于安全整定模式下估算控制参数。
 *
 * 关键函数:
 * - foc_pid_autotune_init(): 配置继电幅值和迟滞。
 * - foc_pid_autotune_step(): 产生继电输出并在振荡稳定后给出推荐增益。
 */
#ifndef FOC_PID_AUTOTUNE_H
#define FOC_PID_AUTOTUNE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

/**
 * @brief 继电反馈自整定结果。
 */
typedef struct
{
    float kp;      /**< 推荐比例增益。 */
    float ki;      /**< 推荐积分增益。 */
    float kd;      /**< 推荐微分增益，当前 PI 场景固定为 0。 */
    bool valid;    /**< 是否已经得到足够周期的有效结果。 */
} foc_pid_autotune_result_t;

/**
 * @brief 继电反馈 PID/PI 自整定器。
 *
 * 该算法会主动激励系统，只能在限流、限速并确保机械安全的专用整定模式下使用。
 */
typedef struct
{
    float relay_amplitude;      /**< 继电输出幅值。 */
    float hysteresis;           /**< 切换迟滞，避免噪声反复翻转。 */
    float last_cross_time_s;    /**< 上一次过零切换时间。 */
    float period_acc_s;         /**< 半周期累计时间。 */
    float positive_peak;        /**< 记录到的最大正误差。 */
    float negative_peak;        /**< 记录到的最小负误差。 */
    unsigned int cycle_count;   /**< 有效半周期数量。 */
    bool output_high;           /**< 当前继电输出极性。 */
} foc_pid_autotune_t;

/**
 * @brief 初始化继电反馈自整定器。
 */
void foc_pid_autotune_init(foc_pid_autotune_t *tune,
                           float relay_amplitude,
                           float hysteresis);

/**
 * @brief 推进一步自整定过程。
 *
 * @param tune 自整定器对象。
 * @param error 当前控制误差。
 * @param now_s 单调递增时间 [s]。
 * @param result 整定结果输出。
 * @return 当前应施加给被控对象的继电输出。
 */
float foc_pid_autotune_step(foc_pid_autotune_t *tune,
                            float error,
                            float now_s,
                            foc_pid_autotune_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PID_AUTOTUNE_H */
