/**
 * @file    foc_control.h
 * @brief   FOC 电流环和速度环控制接口。
 *
 * 关键函数:
 * - foc_current_controller_run(): 执行 dq 电流 PI、解耦前馈、电压限幅和 PWM 调制。
 * - foc_speed_controller_run(): 按分频执行速度 PI，并输出 Iq 命令。
 * - foc_current_controller_set_deadtime(): 运行时配置逆变器死区补偿。
 */
#ifndef FOC_CONTROL_H
#define FOC_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common_pi.h"
#include "foc_deadtime.h"
#include "foc_modulation.h"
#include "foc_types.h"

/**
 * @brief FOC 内部沿用通用 PI 控制器。
 */
typedef common_pi_t foc_pi_controller_t;

/**
 * @brief 电流环控制对象。
 *
 * 该对象只处理 dq 电流闭环、电压前馈解耦、电压矢量限幅、死区补偿和 PWM 调制。
 * 它不读取 ADC、不写定时器，因此可以复用到不同 MCU 或 SIL 仿真环境。
 */
typedef struct
{
    foc_pi_controller_t d_axis;       /**< d 轴 PI。 */
    foc_pi_controller_t q_axis;       /**< q 轴 PI。 */
    foc_motor_params_t motor;         /**< 电机参数快照。 */
    foc_limits_t limits;              /**< 运行限制快照。 */
    foc_modulation_config_t modulation; /**< PWM 调制配置。 */
    foc_deadtime_config_t deadtime;   /**< 死区补偿配置。 */
    float sample_period_s;            /**< 电流环周期 [s]。 */
    foc_dq_t last_v_dq;               /**< 上一次 dq 电压输出 [V]。 */
} foc_current_controller_t;

/**
 * @brief 速度环控制对象。
 */
typedef struct
{
    foc_pi_controller_t pi;           /**< 速度 PI。 */
    float sample_period_s;            /**< 速度环等效周期 [s]。 */
    uint16_t divider;                 /**< 相对电流环的分频系数。 */
    uint16_t counter;                 /**< 当前分频计数。 */
    float iq_ref_a;                   /**< 最近一次输出的 Iq 给定 [A]。 */
} foc_speed_controller_t;

/**
 * @brief 初始化 PI 控制器。
 */
void foc_pi_init(foc_pi_controller_t *pi,
                 float kp,
                 float ki,
                 float integral_limit,
                 float output_limit);

/**
 * @brief 清空 PI 积分状态。
 */
void foc_pi_reset(foc_pi_controller_t *pi);

/**
 * @brief 执行一次 PI 更新。
 */
float foc_pi_run(foc_pi_controller_t *pi, float error, float sample_period_s);

/**
 * @brief 初始化电流环。
 *
 * @param controller 电流环对象。
 * @param motor 电机参数。
 * @param limits 运行限制。
 * @param sample_period_s 电流环周期 [s]。
 */
void foc_current_controller_init(foc_current_controller_t *controller,
                                 const foc_motor_params_t *motor,
                                 const foc_limits_t *limits,
                                 float sample_period_s);

/**
 * @brief 切换 PWM 调制方式。
 */
void foc_current_controller_set_modulation(foc_current_controller_t *controller,
                                           foc_modulation_type_t type);

/**
 * @brief 设置死区补偿。
 */
void foc_current_controller_set_deadtime(foc_current_controller_t *controller,
                                         bool enabled,
                                         float compensation_voltage_v,
                                         float current_threshold_a);

/**
 * @brief 清空电流环积分状态和上一拍输出。
 *
 * 典型用于停机、故障切断或启动阶段尚未允许闭环时，避免历史积分量在重新使能 PWM
 * 的第一拍突然释放成大电压命令。
 */
void foc_current_controller_reset(foc_current_controller_t *controller);

/**
 * @brief 执行一次电流环控制。
 *
 * 该函数完成 dq 电流误差 PI、电压前馈解耦、电压圆限幅、反 Park、死区补偿、可选
 * alpha-beta 注入以及最终 PWM 调制。输出的 `v_ab_out` 和 `duty_out` 是已经过
 * 限幅与补偿后的最终命令，可直接下发到逆变器或用于下一拍观测器电压模型。
 *
 * @param controller 电流环对象。
 * @param i_dq_ref dq 电流给定 [A]。
 * @param i_dq_meas dq 电流反馈 [A]。
 * @param i_abc_meas 三相电流反馈 [A]，用于死区补偿判向。
 * @param electrical_speed_rad_s 电角速度 [rad/s]。
 * @param electrical_angle_rad 电角度 [rad]。
 * @param bus_voltage_v 母线电压 [V]。
 * @param v_ab_injection 额外 alpha-beta 注入电压，可为 NULL；HFI/诊断注入使用。
 * @param v_dq_out 输出 dq 电压 [V]。
 * @param v_ab_out 输出 alpha-beta 电压 [V]。
 * @param duty_out 输出三相占空比。
 */
void foc_current_controller_run(foc_current_controller_t *controller,
                                const foc_dq_t *i_dq_ref,
                                const foc_dq_t *i_dq_meas,
                                const foc_abc_t *i_abc_meas,
                                float electrical_speed_rad_s,
                                float electrical_angle_rad,
                                float bus_voltage_v,
                                const foc_alpha_beta_t *v_ab_injection,
                                foc_dq_t *v_dq_out,
                                foc_alpha_beta_t *v_ab_out,
                                foc_phase_duty_t *duty_out);

/**
 * @brief 初始化速度环。
 *
 * 速度环通常比分流快环低一个固定分频运行，输出的是 q 轴电流参考而不是电压命令，
 * 由此与下游转矩策略和电流环形成标准级联结构。
 */
void foc_speed_controller_init(foc_speed_controller_t *controller,
                               float bandwidth_rad_s,
                               float output_limit_a,
                               float sample_period_s,
                               uint16_t divider);

/**
 * @brief 清空速度环状态。
 *
 * 清零后 `iq_ref_a` 恢复为 0A，下一次调用会重新按分频节奏建立速度 PI 输出。
 */
void foc_speed_controller_reset(foc_speed_controller_t *controller);

/**
 * @brief 执行一次速度环分频更新。
 *
 * 当尚未到达分频更新拍时，函数不会重新计算 PI，而是保持上一拍 Iq 输出。这样速度
 * 环的积分周期与实际更新周期一致，不会因为被更高频的 ISR 反复调用而积分过快。
 *
 * @return true 表示本次真正计算了 PI；false 表示仅复用上一拍输出。
 */
bool foc_speed_controller_run(foc_speed_controller_t *controller,
                              float speed_ref_rad_s,
                              float speed_fb_rad_s,
                              float *iq_ref_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CONTROL_H */
