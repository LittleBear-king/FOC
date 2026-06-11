#ifndef FOC_MOTOR_H
#define FOC_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_control.h"
#include "foc_current_sense.h"
#include "foc_observer.h"
#include "foc_parameters.h"
#include "foc_port.h"
#include "foc_safety.h"
#include "foc_startup.h"
#include "foc_torque.h"
#include "foc_trajectory.h"

/**
 * @brief 顶层电机控制对象。
 *
 * 该对象只承担模块编排：采样处理、启动状态机、反馈选择、级联控制、观测器和 PWM 输出。
 * 所有硬件访问都通过 foc_port_t 回调完成，因此算法模块可以复用到其他 MCU。
 */
typedef struct
{
    foc_port_t port;                           /**< 平台端口副本。 */
    foc_motor_config_t config;                 /**< 初始化配置快照，复位时保持产品参数。 */
    foc_feedback_source_t feedback_source;     /**< 目标闭环反馈来源。 */
    foc_torque_strategy_t torque_strategy;     /**< dq 电流给定策略。 */
    float sample_period_s;                     /**< 电流环周期 [s]。 */
    float speed_command_unit;                  /**< 归一化速度命令。 */
    bool run_request;                          /**< 外部运行请求。 */
    uint32_t fault_flags;                      /**< 顶层故障锁存位。 */
    foc_motor_params_t motor_params;           /**< 电机参数。 */
    foc_limits_t limits;                       /**< 运行限制。 */
    foc_current_sense_t current_sense;         /**< 电流采样对象。 */
    foc_current_controller_t current_ctrl;     /**< 电流环对象。 */
    foc_speed_controller_t speed_ctrl;         /**< 速度环对象。 */
    foc_torque_config_t torque_config;         /**< MTPA/弱磁等转矩策略配置。 */
    foc_trajectory_t speed_trajectory;         /**< 速度给定斜坡。 */
    foc_observer_t observer;                   /**< 统一观测器对象。 */
    foc_startup_t startup;                     /**< 启动状态机。 */
    foc_safety_t safety;                       /**< 与平台无关的故障检测和锁存管理器。 */
    foc_alpha_beta_t last_v_ab;                /**< 上一拍 alpha-beta 电压，供观测器使用。 */
    foc_runtime_telemetry_t telemetry;         /**< 调试遥测快照。 */
} foc_motor_t;

/**
 * @brief 初始化顶层电机控制对象。
 *
 * @param motor 顶层电机对象。
 * @param port 平台端口。函数会复制端口结构体，回调的 user_data 生命周期由平台负责。
 */
void foc_motor_init(foc_motor_t *motor, const foc_port_t *port);

/**
 * @brief 使用显式参数对象初始化顶层电机控制器。
 *
 * @param motor 顶层电机对象。
 * @param port 平台端口。
 * @param config 电机、板卡、启动和保护的完整静态配置。
 */
void foc_motor_init_with_config(foc_motor_t *motor,
                                const foc_port_t *port,
                                const foc_motor_config_t *config);

/**
 * @brief 使用原初始化配置重新初始化整个 FOC 对象，同时保留平台端口。
 */
void foc_motor_reset(foc_motor_t *motor);

/**
 * @brief 设置运行请求。
 *
 * @param motor 顶层电机对象。
 * @param enable true 请求运行；false 关闭 PWM 并重置控制状态，但不自动清除锁存故障。
 */
void foc_motor_set_run_request(foc_motor_t *motor, bool enable);

/**
 * @brief 在停机且故障条件已经消失后显式清除锁存故障。
 *
 * @return true 表示故障已清除；false 表示仍在运行、Break 未解除或当前故障仍有效。
 */
bool foc_motor_clear_faults(foc_motor_t *motor);

/**
 * @brief 低频后台任务。
 *
 * @param motor 顶层电机对象。
 * @param command_unit 外部归一化速度命令，建议范围 [0,1]。
 */
void foc_motor_background(foc_motor_t *motor, float command_unit);

/**
 * @brief 电流采样中断入口。
 *
 * 该函数应在 ADC 同步采样完成后调用，内部执行完整的一拍 FOC 快环。
 *
 * @param motor 顶层电机对象。
 * @param sample 当前 ADC 原始采样。
 */
void foc_motor_on_current_sample(foc_motor_t *motor, const foc_adc_raw_sample_t *sample);

/**
 * @brief 获取当前遥测快照。
 *
 * @return 指向对象内部遥测结构的只读指针。
 */
const foc_runtime_telemetry_t *foc_motor_get_telemetry(const foc_motor_t *motor);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MOTOR_H */
