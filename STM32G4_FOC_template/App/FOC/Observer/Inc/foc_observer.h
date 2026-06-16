/**
 * @file    foc_observer.h
 * @brief   统一无感观测器接口，支持 Flux PLL、SMO、MRAS 占位和 HFI 启动路径。
 *
 * 关键函数:
 * - foc_observer_seed_open_loop(): 用开环角度/速度给 PLL 建立初始状态。
 * - foc_observer_run(): 根据配置运行对应观测器并输出角度、速度和锁定状态。
 */
#ifndef FOC_OBSERVER_H
#define FOC_OBSERVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_types.h"

/**
 * @brief 二阶 PLL 状态。
 *
 * 观测器先得到原始角度，再由 PLL 滤波并估计速度，减小反电动势噪声对控制角度的影响。
 */
typedef struct
{
    float kp;             /**< PLL 比例增益。 */
    float ki;             /**< PLL 积分增益。 */
    float phase_rad;      /**< PLL 输出电角度 [rad]。 */
    float speed_rad_s;    /**< PLL 输出电角速度 [rad/s]。 */
} foc_pll_t;

/**
 * @brief 观测器配置。
 */
typedef struct
{
    foc_observer_type_t type;       /**< 观测器算法类型。 */
    float observer_gain;            /**< 磁链观测器非线性收敛增益。 */
    float pll_bandwidth;            /**< PLL 带宽 [rad/s]。 */
    float sliding_gain;             /**< SMO/MRAS 反电动势滤波增益。 */
    float hfi_voltage_v;            /**< HFI 注入电压 [V]。 */
    float hfi_frequency_hz;         /**< HFI 注入频率 [Hz]。 */
    float sample_period_s;          /**< 观测器调用周期 [s]。 */
    foc_motor_params_t motor;       /**< 电机参数。 */
} foc_observer_config_t;

/**
 * @brief 观测器输出。
 */
typedef struct
{
    bool valid;                         /**< 当前角度是否可用于闭环切换。 */
    bool locked;                        /**< 观测器是否已连续收敛。 */
    float electrical_angle_rad;         /**< 估计电角度 [rad]。 */
    float electrical_speed_rad_s;       /**< 估计电角速度 [rad/s]。 */
    foc_alpha_beta_t injection_v_ab;    /**< HFI/诊断叠加的 alpha-beta 注入电压 [V]。 */
} foc_observer_output_t;

/**
 * @brief 观测器运行对象。
 */
typedef struct
{
    foc_observer_config_t config;       /**< 静态配置。 */
    foc_pll_t pll;                      /**< PLL 状态。 */
    foc_alpha_beta_t flux_state;        /**< 电压模型磁链积分状态。 */
    foc_alpha_beta_t eta_state;         /**< 去除定子电感后的永磁体磁链估计。 */
    foc_alpha_beta_t back_emf;          /**< 反电动势估计。 */
    foc_observer_output_t output;       /**< 当前输出。 */
    float hfi_phase_rad;                /**< HFI 载波相位 [rad]。 */
    uint32_t stable_counter;            /**< 连续稳定计数。 */
} foc_observer_t;

/**
 * @brief 初始化观测器。
 */
void foc_observer_init(foc_observer_t *observer, const foc_observer_config_t *config);

/**
 * @brief 清空观测器动态状态，保留配置。
 */
void foc_observer_reset(foc_observer_t *observer);

/**
 * @brief 用开环角度和速度给 PLL 播种。
 *
 * 典型用于开环强拖即将切入无感闭环之前，让 PLL 从接近真实工况的相位和速度起步，
 * 减少从零状态追赶带来的相位突跳。
 */
void foc_observer_seed_open_loop(foc_observer_t *observer, float angle_rad, float speed_rad_s);

/**
 * @brief 执行一次观测器更新。
 *
 * 调用方应传入上一拍真正下发到电机端的 alpha-beta 电压，而不是当前拍刚计算出的
 * 电压命令。这样观测器电压模型与离散控制时序保持一致，避免出现“未来电压”。
 * `output.valid`/`output.locked` 表示当前算法是否已经收敛到可接管闭环的程度。
 *
 * @param observer 观测器对象。
 * @param i_ab alpha-beta 电流反馈 [A]。
 * @param v_ab alpha-beta 电压输出 [V]。
 * @param open_loop_angle_rad 启动强拖角度 [rad]。
 * @param open_loop_speed_rad_s 启动强拖电角速度 [rad/s]。
 */
void foc_observer_run(foc_observer_t *observer,
                      const foc_alpha_beta_t *i_ab,
                      const foc_alpha_beta_t *v_ab,
                      float open_loop_angle_rad,
                      float open_loop_speed_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* FOC_OBSERVER_H */
