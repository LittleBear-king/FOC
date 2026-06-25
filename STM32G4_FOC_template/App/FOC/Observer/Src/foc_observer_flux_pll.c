/**
 * @file    foc_observer_flux_pll.c
 * @brief   Flux observer + PLL sensorless estimator.
 */
#include "foc_observer_flux_pll.h"

#include <stdbool.h>

#include "common_math.h"
#include "foc_observer_internal.h"

void foc_observer_run_flux_pll(foc_observer_t *observer,
                               const foc_alpha_beta_t *i_ab,
                               const foc_alpha_beta_t *v_ab,
                               float open_loop_angle_rad,
                               float open_loop_speed_rad_s)
{
    /*
     * 磁链 + PLL 观测器。
     *
     * 这个观测器在静止 alpha-beta 坐标系下使用电机电压方程估算转子电角度：
     *
     *     v = R * i + d(lambda_s) / dt
     *
     * 因此：
     *
     *     d(lambda_s) / dt = v - R * i
     *
     * 对定子磁链 lambda_s 积分后，再减去定子电感磁链 L*i。
     * 剩下的 eta 向量就是永磁体磁链向量，它的方向就是转子电角度。
     *
     *     eta = lambda_s - L * i
     *     theta_raw = atan2(eta_beta, eta_alpha)
     *
     * 原始角度会带噪声，也可能在边界处跳变，所以后面再用 PLL 滤波，
     * 输出更平滑的电角度和电角速度。
     */
    float ts = observer->config.sample_period_s;
    float rs = observer->config.motor.phase_resistance_ohm;
    float ls = 0.5f * (observer->config.motor.ld_h + observer->config.motor.lq_h);
    float psi_f = observer->config.motor.pm_flux_linkage_wb;
    float psi_f_sq = psi_f * psi_f;
    /*
     * Runtime 传入的是上一拍实际下发到电机端的 alpha-beta 电压。
     * 使用上一拍电压可以保证离散控制时序是因果的：本拍采到的电流，
     * 对应的是上一拍 PWM 电压作用后的结果。
     */
    float y_alpha = v_ab->alpha - (rs * i_ab->alpha);
    float y_beta = v_ab->beta - (rs * i_ab->beta);
    float eta_norm_sq = 0.0f;
    float eta_factor = 0.0f;
    float raw_angle = 0.0f;
    bool flux_sample_stable = false;

    /*
     * 第 1 步：积分电压模型。
     *
     * y = v - R*i 是定子磁链变化率的估计值，单位是 [Wb/s]。
     * 乘以采样周期 ts 后累加到 flux_state，得到定子磁链 [Wb]。
     *
     * 注意：这里必须使用已经作用过的电压。如果使用当前刚算出来的电压命令，
     * 就等于拿“未来电压”去解释当前采样电流，会破坏观测器时序。
     */
    observer->flux_state.alpha += y_alpha * ts;
    observer->flux_state.beta += y_beta * ts;

    /*
     * 第 2 步：去掉定子电感磁链。
     *
     * flux_state 里包含两部分：
     * 1. 永磁体磁链；
     * 2. 定子电感电流产生的磁链 L*i。
     *
     * 减掉 L*i 后得到 eta。理想情况下，eta 的幅值应接近 psi_f，
     * eta 的方向就是转子电角度。
     *
     * 这里用 (Ld + Lq) / 2 作为等效电感，所以更适合表贴式 PMSM，
     * 或者凸极效应不强的电机。
     */
    observer->eta_state.alpha = observer->flux_state.alpha - (ls * i_ab->alpha);
    observer->eta_state.beta = observer->flux_state.beta - (ls * i_ab->beta);

    eta_norm_sq = (observer->eta_state.alpha * observer->eta_state.alpha) +
                  (observer->eta_state.beta * observer->eta_state.beta);

    if (psi_f_sq > 1.0e-8f)
    {
        /*
         * 第 3 步：非线性磁链幅值修正。
         *
         * 理想情况下，|eta| 应该等于永磁体磁链 psi_f。
         * 但实际积分会因为电压误差、电阻误差、电流零漂、死区压降、
         * 数值积分误差等原因发生漂移。
         *
         * eta_factor 的作用：
         * - 当 |eta| 太小时，把 flux_state 往外推；
         * - 当 |eta| 太大时，把 flux_state 往内拉。
         *
         * 修正强度由 observer_gain 决定。
         *
         * 这也是 pm_flux_linkage_wb 很敏感的原因：如果 psi_f 与实际电压、
         * 电流标定口径不一致，修正项就可能扭曲角度，甚至导致观测器无法稳定锁定。
         */
        eta_factor = 0.5f * observer->config.observer_gain *
                     ((psi_f_sq - eta_norm_sq) / psi_f_sq);
        observer->flux_state.alpha += eta_factor * observer->eta_state.alpha * ts;
        observer->flux_state.beta += eta_factor * observer->eta_state.beta * ts;

        /*
         * 修正 flux_state 后重新计算 eta。
         * 后面的 PLL 和稳定性判断都应该使用修正后的永磁体磁链估计值。
         */
        observer->eta_state.alpha = observer->flux_state.alpha - (ls * i_ab->alpha);
        observer->eta_state.beta = observer->flux_state.beta - (ls * i_ab->beta);
        eta_norm_sq = (observer->eta_state.alpha * observer->eta_state.alpha) +
                      (observer->eta_state.beta * observer->eta_state.beta);
    }

    /*
     * 第 4 步：把永磁体磁链向量转换成原始角度。
     *
     * atan2 输出范围是 [-pi, pi]。PLL 内部会对相位误差做 wrap，
     * 因此角度跨过 +/-pi 边界时可以自然处理。
     */
    raw_angle = common_math_atan2f(observer->eta_state.beta,
                                  observer->eta_state.alpha);
    foc_observer_pll_step(observer, raw_angle);

    /*
     * 第 5 步：判断本次磁链估计是否在物理上合理。
     *
     * 这里直接比较 eta_norm_sq 和 psi_f_sq，避免在快环里开平方。
     *
     * 当前阈值等价于：
     *
     *     0.316 * psi_f < |eta| < 2.0 * psi_f
     *
     * 如果 psi_f 设得过大，正常的 eta 可能被判断为“太小”；
     * 如果 psi_f 设得过小，正常的 eta 可能被判断为“太大”。
     * 两种情况都会导致 observer 的 valid/locked 状态丢失。
     */
    flux_sample_stable = (psi_f_sq > 1.0e-8f) &&
                         (eta_norm_sq > (0.1f * psi_f_sq)) &&
                         (eta_norm_sq < (4.0f * psi_f_sq));

    /*
     * 第 6 步：更新观测器 valid/locked 状态。
     *
     * 当连续足够多拍都稳定时，output.valid/output.locked 会变为 true。
     * 当某一拍不稳定时，当前公共跟踪函数会清零 stable_counter，
     * 并用开环角度重新给 PLL 播种。
     */
    foc_observer_tracking_update(observer,
                                 flux_sample_stable,
                                 open_loop_angle_rad,
                                 open_loop_speed_rad_s);

    /*
     * 发布 PLL 输出。
     * electrical_angle_rad 是滤波后的电角度；
     * electrical_speed_rad_s 是电角速度，单位是 electrical rad/s，不是机械 rad/s。
     */
    observer->output.electrical_angle_rad = observer->pll.phase_rad;
    observer->output.electrical_speed_rad_s = observer->pll.speed_rad_s;
}
