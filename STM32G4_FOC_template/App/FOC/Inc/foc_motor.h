/**
 * @file    foc_motor.h
 * @brief   单轴 FOC 电机运行时顶层接口。
 *
 * 关键函数:
 * - foc_motor_init_with_config(): 使用平台端口和配置初始化整套 FOC 状态机。
 * - foc_motor_background(): 慢速后台任务，处理命令、轨迹、启动序列和故障状态。
 * - foc_motor_on_current_sample(): ADC/PWM 快环入口，执行采样、保护、观测和电流控制。
 */
#ifndef FOC_MOTOR_H
#define FOC_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_control.h"
#include "foc_current_sense.h"
#include "foc_encoder.h"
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
 * 该对象只承担模块编排：采样处理、启动序列、反馈选择、级联控制、观测器和 PWM 输出。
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
    foc_start_sequence_t start_sequence;       /**< 启动序列。 */
    foc_safety_t safety;                       /**< 与平台无关的故障检测和锁存管理器。 */
    foc_encoder_t encoder;                     /**< 编码器对象（ABZ 或 SPI 绝对值）。 */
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
 * @brief 从平台监控、通信或其他顶层模块锁存外部故障。
 *
 * 该接口会立即禁止 PWM、清空控制器动态状态，并把故障并入统一 Safety 锁存。
 * 故障只能在停机且原因解除后通过 foc_motor_clear_faults() 显式清除。
 *
 * @param motor 顶层电机对象。
 * @param fault_flags 一个或多个 foc_fault_t 故障位。
 */
void foc_motor_latch_fault(foc_motor_t *motor, uint32_t fault_flags);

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
 * 该函数是顶层 FOC 快环调度器，应在 PWM 同步点采样完成后、且与当前采样周期严格
 * 一一对应地调用。函数内部不会主动等待硬件事件，而是假设调用者已经提供了“这一拍”
 * 的完整 ADC 原始数据，然后按固定顺序完成：
 *
 * 1. 更新母线电压和外部命令量。
 * 2. 在零漂未完成时继续累积 offset；否则将 ADC 样本换算为三相/alpha-beta 电流。
 * 3. 读取传感器反馈，并在电流有效时用上一拍实际输出电压驱动观测器。
 * 4. 运行快速安全检查和启动状态机，决定本拍是否允许 PWM、当前相位来自开环还是闭环。
 * 5. 在允许输出时执行 Park、速度环、转矩策略、电流环和 PWM 调制。
 * 6. 在任何故障、无效采样或禁止输出条件下，立即走安全分支关闭 PWM 并复位控制器状态。
 *
 * 该函数既修改控制状态，也刷新遥测快照，因此应只在电流快环上下文中调用，避免与
 * 后台线程并发访问同一对象。
 *
 * @param motor 顶层电机对象。
 * @param sample 当前采样周期的 ADC 原始数据。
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
