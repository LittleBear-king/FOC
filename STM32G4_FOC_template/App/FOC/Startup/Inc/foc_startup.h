#ifndef FOC_STARTUP_REAL_H
#define FOC_STARTUP_REAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_observer.h"
#include "foc_types.h"

/**
 * @brief 启动状态机配置。
 */
typedef struct
{
    foc_feedback_source_t feedback_source;    /**< 目标闭环反馈来源。 */
    float sample_period_s;                    /**< 状态机调用周期 [s]。 */
    float min_bus_voltage_v;                  /**< 允许启动的最低母线电压 [V]。 */
    float align_current_a;                    /**< 对齐阶段 d 轴目标电流 [A]。 */
    float align_time_s;                       /**< 对齐保持时间 [s]。 */
    float align_current_ramp_time_s;          /**< 对齐电流软爬升时间 [s]。 */
    float align_angle_rad;                    /**< 对齐目标电角度 [rad]。 */
    float open_loop_iq_a;                     /**< 开环强拖 q 轴目标电流 [A]。 */
    float open_loop_current_ramp_time_s;      /**< 开环强拖电流软爬升时间 [s]。 */
    float open_loop_accel_rad_s2;             /**< 开环电角加速度 [rad/s^2]。 */
    float open_loop_target_rad_s;             /**< 开环切换目标电角速度 [rad/s]。 */
    float transition_time_s;                  /**< 开闭环平滑切换时间 [s]。 */
    float observer_lock_time_s;               /**< 观测器连续有效后允许接管的时间 [s]。 */
    float startup_timeout_s;                  /**< 整个启动过程超时时间 [s]。 */
    bool allow_direct_closed_loop;            /**< 有传感器时是否允许对齐后直接闭环。 */
} foc_startup_config_t;

/**
 * @brief 启动状态机单拍输入。
 */
typedef struct
{
    bool run_request;                         /**< 外部是否请求运行。 */
    bool offset_ready;                        /**< 电流零漂校准是否完成。 */
    float bus_voltage_v;                      /**< 当前母线电压 [V]。 */
    foc_sensor_feedback_t feedback;           /**< 目标传感器反馈。 */
    foc_observer_output_t observer;           /**< 无感观测器输出。 */
    uint32_t fault_flags;                     /**< 顶层已有故障位。 */
} foc_startup_step_input_t;

/**
 * @brief 启动状态机单拍输出。
 */
typedef struct
{
    bool pwm_enable;                          /**< 本拍是否允许 PWM 输出。 */
    foc_phase_source_t phase_source;          /**< 当前控制相位来源。 */
    float electrical_angle_rad;               /**< 控制使用的电角度 [rad]。 */
    float electrical_speed_rad_s;             /**< 控制使用的电角速度 [rad/s]。 */
    foc_dq_t current_ref;                     /**< 启动阶段 dq 电流参考 [A]。 */
    float handoff_ratio;                      /**< 开环到闭环切换比例，0 为开环、1 为闭环。 */
    bool closed_loop_ready;                   /**< 是否已进入正常闭环。 */
} foc_startup_step_output_t;

/**
 * @brief 启动状态机运行对象。
 */
typedef struct
{
    foc_startup_config_t config;              /**< 静态配置。 */
    foc_startup_state_t state;                /**< 当前状态。 */
    float state_time_s;                       /**< 当前状态驻留时间 [s]。 */
    float total_time_s;                       /**< 本次启动累计时间 [s]。 */
    float open_loop_angle_rad;                /**< 开环角度积分值 [rad]。 */
    float open_loop_speed_rad_s;              /**< 开环电角速度 [rad/s]。 */
    float transition_ratio;                   /**< 开闭环混合比例。 */
    float observer_valid_time_s;              /**< 观测器连续有效时间 [s]。 */
} foc_startup_t;

/**
 * @brief 初始化启动状态机。
 *
 * @param startup 启动状态机对象指针。
 * @param config 启动配置指针。
 */
void foc_startup_init(foc_startup_t *startup, const foc_startup_config_t *config);

/**
 * @brief 将启动状态机恢复到空闲态。
 *
 * @param startup 启动状态机对象指针。
 */
void foc_startup_reset(foc_startup_t *startup);

/**
 * @brief 推进一步启动状态机。
 *
 * 该函数负责把“外部运行请求 + 当前母线/反馈/故障状态”转换成单拍控制许可：
 * 当前是否允许 PWM、控制相位来自开环还是闭环、启动阶段应给出的 dq 电流参考，
 * 以及是否已经进入速度环可接管的正常闭环状态。
 *
 * @param startup 启动状态机对象指针。
 * @param step_input 当前输入帧。
 * @param step_output 当前输出帧。
 * @param fault_flags 顶层故障位指针，状态机可追加启动相关故障并触发锁存停机。
 */
void foc_startup_step(foc_startup_t *startup,
                      const foc_startup_step_input_t *step_input,
                      foc_startup_step_output_t *step_output,
                      uint32_t *fault_flags);

#ifdef __cplusplus
}
#endif

#endif /* FOC_STARTUP_REAL_H */
