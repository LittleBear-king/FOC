/**
 * @file    foc_parameters.h
 * @brief   运行参数默认值加载接口，负责构造一份完整 foc_motor_config_t。
 *
 * 关键函数:
 * - foc_parameters_load_defaults(): 清零配置结构并填入电机、控制器、安全、启动等默认值。
 */
#ifndef FOC_PARAMETERS_H
#define FOC_PARAMETERS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "foc_current_sense.h"
#include "foc_encoder.h"
#include "foc_observer.h"
#include "foc_safety.h"
#include "foc_startup.h"
#include "foc_types.h"

/**
 * @brief 单轴 FOC 完整静态配置。
 *
 * 该对象把电机铭牌/辨识参数、板级 ADC 换算、保护阈值和启动参数集中起来。
 * 顶层控制器只消费配置，不再在控制流程中散落具体电机或 PCB 常量。
 */
typedef struct
{
    foc_feedback_source_t feedback_source;       /**< 闭环反馈来源。 */
    foc_torque_strategy_t torque_strategy;       /**< 转矩电流策略。 */
    foc_modulation_type_t modulation_type;       /**< PWM 调制策略。 */
    float sample_period_s;                       /**< 电流快环周期 [s]。 */
    uint16_t speed_loop_divider;                 /**< 速度环相对电流环分频。 */
    float speed_ramp_up_rad_s2;                  /**< 速度命令上升斜率 [机械 rad/s²]。 */
    float speed_ramp_down_rad_s2;                /**< 速度命令下降斜率 [机械 rad/s²]。 */
    float deadtime_current_threshold_a;          /**< 死区补偿判向电流阈值 [A]。 */
    foc_motor_params_t motor;                    /**< 电机电气及机械参数。 */
    foc_limits_t limits;                         /**< 电压、电流、速度和调制限制。 */
    foc_current_sense_config_t current_sense;    /**< 电流采样换算和诊断配置。 */
    foc_encoder_config_t encoder;                /**< 编码器配置。 */
    foc_observer_config_t observer;              /**< 观测器配置。 */
    foc_start_sequence_config_t start_sequence;     /**< 启动序列配置。 */
    foc_safety_config_t safety;                  /**< 软件安全管理配置。 */
} foc_motor_config_t;

/**
 * @brief 生成当前模板板卡的默认配置。
 *
 * 默认值只用于首板 bring-up。量产工程应从带 CRC/版本号的 NVM 参数块加载，
 * 或由具体产品配置文件覆盖后再调用 foc_motor_init_with_config()。
 */
void foc_parameters_load_defaults(foc_motor_config_t *config);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PARAMETERS_H */
