/**
 * @file    foc_port.h
 * @brief   FOC 平台端口抽象，隔离控制算法与 STM32 外设驱动。
 *
 * 关键内容:
 * - foc_port_t: 定义 PWM、保护输出、反馈读取和时间戳等平台回调。
 * - 平台层实现这些回调，FOC Runtime 只依赖该抽象接口。
 */
#ifndef FOC_PORT_H
#define FOC_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_types.h"

/**
 * @brief 硬件端口回调集合。
 *
 * 这是算法层与平台层之间的唯一依赖边界。迁移到其他 MCU 时实现这些回调，
 * 不需要修改电流环、启动状态机、观测器或顶层编排逻辑。
 */
typedef struct
{
    void *user_data;                                          /**< 平台私有上下文。 */
    void (*pwm_enable_outputs)(void *user_data);              /**< 安全使能三相 PWM 输出。 */
    void (*pwm_disable_outputs)(void *user_data);             /**< 立即禁止三相 PWM 输出。 */
    void (*pwm_write)(void *user_data,
                      const foc_phase_duty_t *duty);          /**< 写入三相占空比。 */
    bool (*get_feedback)(void *user_data,
                         foc_feedback_source_t source,
                         foc_electrical_angle_feedback_t *feedback); /**< 读取霍尔/编码器电角度反馈。 */
    bool (*hardware_fault_active)(void *user_data);           /**< 读取 Break/门驱动故障等硬件停机状态。 */
    bool (*clear_hardware_fault)(void *user_data);            /**< 原因解除后清除平台硬件故障锁存。 */
    bool (*get_temperature_c)(void *user_data,
                              float *temperature_c);          /**< 读取保护温度；未配置传感器时返回 false。 */
    void (*set_status_led)(void *user_data, bool on);         /**< 更新运行状态指示。 */
} foc_port_t;

#ifdef __cplusplus
}
#endif

#endif /* FOC_PORT_H */
