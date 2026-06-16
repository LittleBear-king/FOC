/**
 * @file    foc_startup.h
 * @brief   FOC 启动序列接口，管理对齐、开环强拖和闭环交接。
 *
 * 关键函数:
 * - foc_start_sequence_step(): 每个控制周期推进启动序列并生成启动阶段动作。
 * - foc_start_sequence_reset(): 故障、停机或重新启动前清空启动序列状态。
 */
#ifndef FOC_START_SEQUENCE_H
#define FOC_START_SEQUENCE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_observer.h"
#include "foc_types.h"

/**
 * @brief 启动序列配置。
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
    float start_sequence_timeout_s;           /**< 整个启动序列超时时间 [s]。 */
    bool allow_direct_closed_loop;            /**< 有传感器时是否允许对齐后直接闭环。 */
} foc_start_sequence_config_t;

/**
 * @brief 启动序列单拍输入。
 */
typedef struct
{
    bool run_request;                         /**< 外部是否请求运行。 */
    bool offset_ready;                        /**< 电流零漂校准是否完成。 */
    float bus_voltage_v;                      /**< 当前母线电压 [V]。 */
    bool feedback_valid;                      /**< 目标传感器反馈是否可信。 */
    bool observer_valid;                      /**< 无感观测器输出是否有效。 */
    bool observer_locked;                     /**< 无感观测器是否已连续锁定。 */
    uint32_t fault_flags;                     /**< 顶层已有故障位。 */
} foc_start_sequence_step_input_t;

/**
 * @brief 启动序列单拍结果。
 */
typedef struct
{
    bool pwm_enable;                          /**< 本拍是否允许 PWM 输出。 */
    bool speed_loop_ready;                    /**< 速度环是否可以接管电流给定。 */
    bool handoff_active;                      /**< 是否处于开环到反馈相位的交接阶段。 */
    foc_dq_t start_sequence_current_ref;      /**< 启动阶段 dq 电流参考 [A]。 */
    float open_loop_angle_rad;                /**< 启动器当前开环电角度 [rad]。 */
    float open_loop_speed_rad_s;              /**< 启动器当前开环电角速度 [rad/s]。 */
    float handoff_ratio;                      /**< 开环到闭环切换比例，0 为开环、1 为闭环。 */
} foc_start_sequence_step_result_t;

/**
 * @brief 启动序列运行对象。
 */
typedef struct
{
    foc_start_sequence_config_t config;       /**< 静态配置。 */
    foc_start_sequence_state_t state;         /**< 当前状态。 */
    float state_time_s;                       /**< 当前状态驻留时间 [s]。 */
    float total_time_s;                       /**< 本次启动累计时间 [s]。 */
    float open_loop_angle_rad;                /**< 开环角度积分值 [rad]。 */
    float open_loop_speed_rad_s;              /**< 开环电角速度 [rad/s]。 */
    float transition_ratio;                   /**< 开闭环混合比例。 */
    float observer_valid_time_s;              /**< 观测器连续有效时间 [s]。 */
} foc_start_sequence_t;

/**
 * @brief 初始化启动序列。
 *
 * @param start_sequence 启动序列对象指针。
 * @param config 启动配置指针。
 */
void foc_start_sequence_init(foc_start_sequence_t *start_sequence,
                             const foc_start_sequence_config_t *config);

/**
 * @brief 将启动序列恢复到空闲态。
 *
 * @param start_sequence 启动序列对象指针。
 */
void foc_start_sequence_reset(foc_start_sequence_t *start_sequence);

/**
 * @brief 推进一步启动序列。
 *
 * 该函数只负责把“外部运行请求 + 当前母线/反馈有效性/故障状态”转换成启动阶段动作：
 * 当前是否允许 PWM、启动电流参考、开环相位轨迹、交接比例，以及速度环是否可以接管。
 * 反馈角度的选择和闭环运行期反馈失效保护由顶层电机快环负责。
 *
 * @param start_sequence 启动序列对象指针。
 * @param step_input 当前输入帧。
 * @param step_result 当前启动结果。
 * @param fault_flags 顶层故障位指针，状态机可追加启动相关故障并触发锁存停机。
 */
void foc_start_sequence_step(foc_start_sequence_t *start_sequence,
                             const foc_start_sequence_step_input_t *step_input,
                             foc_start_sequence_step_result_t *step_result,
                             uint32_t *fault_flags);

#ifdef __cplusplus
}
#endif

#endif /* FOC_START_SEQUENCE_H */
