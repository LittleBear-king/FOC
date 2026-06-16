/**
 * @file    foc_safety.h
 * @brief   FOC 安全管理器接口，统一处理电压、电流、温度、反馈和硬件保护故障。
 *
 * 关键函数:
 * - foc_safety_step_fast(): 快环安全检查入口，输出锁存故障位。
 * - foc_safety_latch_external(): 把平台层或其他子系统故障并入安全锁存。
 * - foc_safety_clear_latched(): 在满足清故障条件时释放锁存状态。
 */
#ifndef FOC_SAFETY_H
#define FOC_SAFETY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

/**
 * @brief 安全管理器告警位。
 *
 * 告警不会立即关闭 PWM，用于通知上层执行降额或记录诊断信息；
 * 故障位则会锁存，并由顶层控制器立即禁止功率输出。
 */
typedef enum
{
    FOC_SAFETY_WARNING_NONE        = 0U,
    FOC_SAFETY_WARNING_TEMPERATURE = (1UL << 0),
    FOC_SAFETY_WARNING_I2T         = (1UL << 1)
} foc_safety_warning_t;

/**
 * @brief 与芯片无关的安全保护参数。
 */
typedef struct
{
    float sample_period_s;             /**< 安全快环调用周期 [s]。 */
    float bus_voltage_min_v;           /**< 运行期间母线欠压阈值 [V]。 */
    float bus_voltage_max_v;           /**< 母线过压阈值 [V]。 */
    float phase_current_trip_a;         /**< 软件瞬时相电流阈值 [A]。 */
    float continuous_current_a;         /**< I²t 模型允许的连续电流 [A]。 */
    float i2t_trip_current_a;           /**< I²t 标幺化参考电流 [A]。 */
    float i2t_trip_time_s;              /**< 在参考电流下从冷态到跳闸的时间 [s]。 */
    float i2t_cooldown_time_s;          /**< 无过载时热模型从满载冷却到零的时间 [s]。 */
    float temperature_warning_c;        /**< 功率级温度告警阈值 [degC]。 */
    float temperature_trip_c;           /**< 功率级温度跳闸阈值 [degC]。 */
    uint16_t bus_fault_debounce_samples;/**< 母线故障连续确认样本数。 */
    uint16_t feedback_debounce_samples; /**< 闭环反馈丢失连续确认样本数。 */
} foc_safety_config_t;

/**
 * @brief 单拍安全检查输入。
 *
 * 平台层负责把 Break、STO、温度等硬件状态转换到该结构；安全算法本身不包含
 * STM32 HAL，因此可以在其他 MCU 和 PC 端 SIL 测试中复用。
 */
typedef struct
{
    bool run_request;                   /**< 当前是否请求电机运行。 */
    bool waiting_for_bus;               /**< 启动状态机是否仍处于母线等待阶段。 */
    bool feedback_required;             /**< 当前是否已进入必须具有闭环反馈的阶段。 */
    bool feedback_valid;                /**< 传感器或观测器反馈是否有效。 */
    bool hardware_break_active;         /**< 硬件过流/定时器 Break 是否已触发。 */
    bool sto_active;                    /**< 外部安全转矩关闭输入是否激活。 */
    bool temperature_valid;             /**< temperature_c 是否为有效测量。 */
    float temperature_c;                /**< 功率级或电机保护温度 [degC]。 */
    float bus_voltage_v;                /**< 当前母线电压 [V]。 */
    foc_abc_t phase_current_a;           /**< 当前三相电流 [A]。 */
    uint32_t subsystem_faults;           /**< 电流采样等子模块已检测到的故障位。 */
} foc_safety_input_t;

/**
 * @brief 安全管理器运行状态。
 */
typedef struct
{
    foc_safety_config_t config;          /**< 静态保护参数。 */
    uint32_t active_faults;              /**< 本拍仍然存在的故障条件。 */
    uint32_t latched_faults;             /**< 已锁存故障，清除前一直禁止 PWM。 */
    uint32_t warning_flags;              /**< 当前告警位。 */
    uint16_t undervoltage_counter;       /**< 欠压去抖计数。 */
    uint16_t overvoltage_counter;        /**< 过压去抖计数。 */
    uint16_t feedback_invalid_counter;   /**< 闭环反馈丢失去抖计数。 */
    float i2t_load;                      /**< I²t 热负荷标幺值，0 为冷态，1 为跳闸。 */
} foc_safety_t;

/**
 * @brief 初始化安全管理器。
 *
 * @param safety 安全管理器对象。
 * @param config 保护参数，函数会复制并修正非法边界值。
 */
void foc_safety_init(foc_safety_t *safety, const foc_safety_config_t *config);

/**
 * @brief 清除锁存故障和动态热模型。
 *
 * 调用方必须先禁止 PWM 并撤销运行请求；该函数不会绕过硬件 Break 或 STO。
 */
void foc_safety_reset(foc_safety_t *safety);

/**
 * @brief 仅清除故障锁存和去抖计数，保留 I²t 热负荷。
 *
 * 用于人工故障复位，防止通过反复复位把尚未冷却的热模型清零。
 */
void foc_safety_clear_latched(foc_safety_t *safety);

/**
 * @brief 执行一拍快速安全检查并返回全部锁存故障。
 *
 * 该函数适合在电流 ISR 中调用，负责将 Break、STO、过流、母线异常、反馈丢失、
 * 温度和 I²t 等条件统一转换成“本拍活动故障 + 历史锁存故障”。一旦某故障被锁存，
 * 需要上层在确认条件消失后显式清除，防止功率级自动反复重启。
 *
 * @param safety 安全管理器对象。
 * @param input 当前硬件及算法状态。
 * @return 当前全部锁存故障位。
 */
uint32_t foc_safety_step_fast(foc_safety_t *safety, const foc_safety_input_t *input);

/**
 * @brief 将启动状态机等外部模块产生的故障汇入安全锁存。
 *
 * 该接口不重新评估故障条件本身，只负责把已经确认的外部故障并入锁存集合，保证
 * Safety 与 StartSequence/CurrentSense/顶层运行时看到的是同一份“不可自动恢复”的故障历史。
 */
void foc_safety_latch_external(foc_safety_t *safety, uint32_t fault_flags);

#ifdef __cplusplus
}
#endif

#endif /* FOC_SAFETY_H */
