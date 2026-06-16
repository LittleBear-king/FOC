/**
 * @file    foc_current_sense.h
 * @brief   电流采样抽象接口，支持 2/3 分流校准、换算和一致性检查。
 *
 * 关键函数:
 * - foc_current_sense_accumulate_offset(): 上电静止阶段累积 ADC 零偏。
 * - foc_current_sense_process_sample(): 把原始 ADC 转为相电流，并输出 alpha-beta 电流。
 */
#ifndef FOC_CURRENT_SENSE_REAL_H
#define FOC_CURRENT_SENSE_REAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_types.h"

/**
 * @brief 电流采样处理状态。
 */
typedef enum
{
    FOC_CURRENT_SENSE_STATUS_IDLE = 0U,        /**< 尚未开始零漂校准。 */
    FOC_CURRENT_SENSE_STATUS_CALIBRATING,      /**< 正在累积静态零漂样本。 */
    FOC_CURRENT_SENSE_STATUS_READY,            /**< 已完成零漂校准，可用于控制环。 */
    FOC_CURRENT_SENSE_STATUS_FAULT             /**< 采样链路检测到异常。 */
} foc_current_sense_status_t;

/**
 * @brief ADC 原始采样结果。
 *
 * 该结构体与具体 MCU 寄存器解耦。平台层只负责把 ADC 注入组/规则组读数打包到这里，
 * 算法层不关心读数来自 STM32G4、其他 STM32，还是仿真环境。
 */
typedef struct
{
    uint16_t phase_raw[3];      /**< 三相电流 ADC 原始码值，顺序为 A/B/C。 */
    uint16_t vbus_raw;          /**< 母线电压 ADC 原始码值。 */
    uint16_t command_raw;       /**< 外部命令 ADC 原始码值，例如电位器。 */
} foc_adc_raw_sample_t;

/**
 * @brief 电流采样配置。
 */
typedef struct
{
    foc_current_sense_topology_t topology;    /**< 电流采样拓扑。 */
    float current_lsb_to_amp[3];              /**< 各相 ADC 码值到电流 [A] 的换算系数。 */
    float vbus_lsb_to_volt;                   /**< 母线电压换算系数 [V/LSB]。 */
    float command_lsb_to_unit;                /**< 命令通道归一化系数。 */
    uint32_t offset_calibration_samples;      /**< 零漂校准需要累积的采样帧数。 */
    uint16_t adc_raw_min;                     /**< 允许的 ADC 原始码下限，用于饱和检测。 */
    uint16_t adc_raw_max;                     /**< 允许的 ADC 原始码上限，用于饱和检测。 */
    float offset_nominal_raw;                 /**< 理想零电流 ADC 码值，通常为半量程。 */
    float offset_max_deviation_raw;           /**< 零漂相对理想中点的最大允许偏差 [LSB]。 */
    float phase_sum_max_error_a;              /**< 三电阻采样时 Ia+Ib+Ic 的最大允许误差 [A]。 */
    float current_filter_alpha;               /**< 电流一阶低通系数，1 表示不过滤。 */
} foc_current_sense_config_t;

/**
 * @brief 电流采样运行对象。
 */
typedef struct
{
    foc_current_sense_config_t config;        /**< 静态配置。 */
    float offset_acc_sum[3];                  /**< 零漂校准累积和。 */
    float offset_raw[3];                      /**< 计算得到的零漂码值。 */
    uint32_t offset_sample_count;             /**< 当前已累积的校准帧数。 */
    bool offset_ready;                        /**< 零漂是否已经可用。 */
    bool filter_initialized;                  /**< 电流低通滤波器是否已有初始值。 */
    foc_current_sense_status_t status;        /**< 当前采样处理状态。 */
    uint32_t fault_flags;                     /**< 电流采样子模块故障位。 */
    foc_abc_t i_abc_unfiltered;               /**< 未滤波三相电流 [A]。 */
    foc_abc_t i_abc;                          /**< 滤波后三相电流 [A]。 */
    foc_alpha_beta_t i_ab;                    /**< alpha-beta 电流 [A]。 */
    float bus_voltage_v;                      /**< 母线电压 [V]。 */
    float command_unit;                       /**< 归一化命令量，典型范围 [0,1]。 */
    float phase_sum_error_a;                  /**< 三相电流和误差 [A]。 */
} foc_current_sense_t;

/**
 * @brief 初始化电流采样对象。
 *
 * @param sense 电流采样对象指针。
 * @param config 电流采样配置指针，函数会复制一份配置到对象内部。
 */
void foc_current_sense_init(foc_current_sense_t *sense, const foc_current_sense_config_t *config);

/**
 * @brief 重新开始零漂校准。
 *
 * @param sense 电流采样对象指针。
 */
void foc_current_sense_reset_offset(foc_current_sense_t *sense);

/**
 * @brief 在 PWM 关闭或确认无相电流时累积零漂样本。
 *
 * 该函数只负责估计各采样通道的静态 ADC 偏置，不做电流重构。调用期间必须保证功率级
 * 不向电机施加电压，且相电流已衰减到近似 0A，否则真实电流会被误当成 offset 吸收。
 * 对两电阻拓扑，只累积真实存在的两个通道，第三相仍在运行阶段通过 KCL 重构。
 * 当前运行链路尚未实现单电阻扇区重构，配置为 1-shunt 时会返回 false 并置位
 * `FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED`。
 *
 * @param sense 电流采样对象指针。
 * @param sample 当前 ADC 原始采样。
 * @return true 表示零漂校准已经完成，后续样本可进入 `foc_current_sense_process_sample()`。
 */
bool foc_current_sense_accumulate_offset(foc_current_sense_t *sense, const foc_adc_raw_sample_t *sample);

/**
 * @brief 将 ADC 原始样本转换为物理电流、母线电压和命令量。
 *
 * 函数会完成拓扑支持检查、原始码值有效性检查、offset 扣除、LSB 到安培换算、两电阻第三相重构、
 * 三相和一致性诊断、可选低通滤波，以及最终的 Clarke 变换。任何一步失败都会置位
 * 对应故障并返回 false，此时调用方不应继续进入电流环。
 *
 * @param sense 电流采样对象指针。
 * @param sample 当前 ADC 原始采样。
 * @return true 表示本次样本有效，可以进入控制环。
 */
bool foc_current_sense_process_sample(foc_current_sense_t *sense, const foc_adc_raw_sample_t *sample);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CURRENT_SENSE_REAL_H */
