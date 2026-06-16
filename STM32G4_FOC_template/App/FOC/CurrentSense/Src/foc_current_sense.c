/**
 * @file    foc_current_sense.c
 * @brief   电流采样校准、ADC 到安培换算和 Clarke 输入生成实现。
 *
 * 关键函数:
 * - foc_current_sense_accumulate_offset(): 采集并验证三相零偏稳定性。
 * - foc_current_sense_process_sample(): 执行饱和检测、零偏扣除、三相一致性检查和坐标变换。
 */
#include "foc_current_sense.h"

#include <string.h>

#include "common_math.h"
#include "foc_math.h"

static uint32_t foc_current_sense_active_phase_count(foc_current_sense_topology_t topology)
{
    /*
     * 零漂校准只累积真实存在的 ADC 通道。
     * 两电阻拓扑的第三相由 KCL 重构，不应使用未接通道的随机码值参与校准。
     */
    if (topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT)
    {
        return 3U;
    }

    if (topology == FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT)
    {
        return 2U;
    }

    return 1U;
}

static bool foc_current_sense_topology_supported(foc_current_sense_topology_t topology)
{
    return (topology == FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT) ||
           (topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT);
}

static bool foc_current_sense_raw_in_range(uint16_t raw,
                                           uint16_t adc_raw_min,
                                           uint16_t adc_raw_max)
{
    /*
     * ADC 读数贴近 0 或满量程通常表示运放饱和、接线异常或采样时刻错误。
     * 在换算成电流前拦截，可避免异常码值进入 PI 并产生错误大电压。
     */
    return (raw >= adc_raw_min) && (raw <= adc_raw_max);
}

static bool foc_current_sense_update_aux_inputs(foc_current_sense_t *sense,
                                                const foc_adc_raw_sample_t *sample)
{
    sense->bus_voltage_v = (float)sample->vbus_raw * sense->config.vbus_lsb_to_volt;
    sense->command_unit = common_math_clampf((float)sample->command_raw *
                                             sense->config.command_lsb_to_unit,
                                             0.0f,
                                             1.0f);

    if ((!common_math_isfinite(sense->bus_voltage_v)) ||
        (!common_math_isfinite(sense->command_unit)))
    {
        sense->fault_flags |= FOC_FAULT_NUMERIC_INVALID;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    return true;
}

static void foc_current_sense_apply_config_defaults(foc_current_sense_config_t *config)
{
    /* 对关键边界做防御性修正，避免零样本数、倒置范围或非法滤波系数。 */
    if (config->offset_calibration_samples == 0U)
    {
        config->offset_calibration_samples = 1U;
    }

    if (config->adc_raw_max <= config->adc_raw_min)
    {
        config->adc_raw_min = 0U;
        config->adc_raw_max = 4095U;
    }

    if (config->offset_nominal_raw <= 0.0f)
    {
        config->offset_nominal_raw = 2048.0f;
    }

    if (config->offset_max_deviation_raw <= 0.0f)
    {
        config->offset_max_deviation_raw = 1200.0f;
    }

    if ((config->current_filter_alpha <= 0.0f) || (config->current_filter_alpha > 1.0f))
    {
        config->current_filter_alpha = 1.0f;
    }
}

static bool foc_current_sense_validate_offsets(foc_current_sense_t *sense)
{
    uint32_t index = 0U;
    uint32_t active_count = foc_current_sense_active_phase_count(sense->config.topology);

    for (index = 0U; index < active_count; ++index)
    {
        /*
         * 双向电流模拟前端通常把零电流偏置在 ADC 半量程附近。
         * 偏离理想中点过大常见原因包括 OPAMP 未校准、基准错误、焊接异常或功率级
         * 在校准期间仍有电流，不能把这种偏置当作正常零漂直接扣除。
         */
        float offset_error =
            common_math_absf(sense->offset_raw[index] - sense->config.offset_nominal_raw);

        if (offset_error > sense->config.offset_max_deviation_raw)
        {
            sense->fault_flags |= FOC_FAULT_CURRENT_OFFSET_INVALID;
            sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
            sense->offset_ready = false;
            return false;
        }
    }

    return true;
}

static void foc_current_sense_filter_current(foc_current_sense_t *sense,
                                             const foc_abc_t *current_abc)
{
    float alpha = sense->config.current_filter_alpha;

    sense->i_abc_unfiltered = *current_abc;

    if ((alpha >= 1.0f) || (!sense->filter_initialized))
    {
        sense->i_abc = *current_abc;
        sense->filter_initialized = true;
        return;
    }

    /*
     * 一阶低通形式：y[k] = y[k-1] + alpha*(x[k]-y[k-1])。
     * 电流环对相位延迟非常敏感，alpha 不能只为了“波形好看”而设得过小；
     * 首板调试建议 alpha=1，确认开关噪声后再谨慎滤波。
     */
    sense->i_abc.a += alpha * (current_abc->a - sense->i_abc.a);
    sense->i_abc.b += alpha * (current_abc->b - sense->i_abc.b);
    sense->i_abc.c += alpha * (current_abc->c - sense->i_abc.c);
}

void foc_current_sense_init(foc_current_sense_t *sense, const foc_current_sense_config_t *config)
{
    foc_current_sense_config_t local_config = *config;

    foc_current_sense_apply_config_defaults(&local_config);
    (void)memset(sense, 0, sizeof(*sense));
    sense->config = local_config;
    sense->status = FOC_CURRENT_SENSE_STATUS_IDLE;
}

void foc_current_sense_reset_offset(foc_current_sense_t *sense)
{
    (void)memset(sense->offset_acc_sum, 0, sizeof(sense->offset_acc_sum));
    (void)memset(sense->offset_raw, 0, sizeof(sense->offset_raw));
    sense->offset_sample_count = 0U;
    sense->offset_ready = false;
    sense->filter_initialized = false;
    sense->fault_flags = 0U;
    sense->phase_sum_error_a = 0.0f;
    (void)memset(&sense->i_abc_unfiltered, 0, sizeof(sense->i_abc_unfiltered));
    (void)memset(&sense->i_abc, 0, sizeof(sense->i_abc));
    (void)memset(&sense->i_ab, 0, sizeof(sense->i_ab));
    sense->status = FOC_CURRENT_SENSE_STATUS_IDLE;
}

bool foc_current_sense_accumulate_offset(foc_current_sense_t *sense, const foc_adc_raw_sample_t *sample)
{
    uint32_t index = 0U;
    uint32_t active_count = 0U;

    if (!foc_current_sense_update_aux_inputs(sense, sample))
    {
        return false;
    }

    if (!foc_current_sense_topology_supported(sense->config.topology))
    {
        sense->fault_flags |= FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    active_count = foc_current_sense_active_phase_count(sense->config.topology);

    /*
     * 这个阶段的目标不是“尽快出电流值”，而是先建立可信零点。
     * 只有当每个有效通道都经过足够帧数平均、且最终 offset 没有明显偏离模拟前端
     * 设计中点时，系统才允许后续样本进入闭环。
     */
    if (sense->offset_ready)
    {
        return true;
    }

    sense->status = FOC_CURRENT_SENSE_STATUS_CALIBRATING;

    /*
     * 算术平均估计每路零电流偏置：
     *   offset = sum(raw[k]) / N
     *
     * 调用方必须保证 PWM 已关闭且电机无相电流，否则真实电流会被错误吸收到 offset。
     */
    for (index = 0U; index < active_count; ++index)
    {
        if (!foc_current_sense_raw_in_range(sample->phase_raw[index],
                                            sense->config.adc_raw_min,
                                            sense->config.adc_raw_max))
        {
            sense->fault_flags |= FOC_FAULT_CURRENT_SATURATION;
            sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
            return false;
        }

        sense->offset_acc_sum[index] += (float)sample->phase_raw[index];
    }

    sense->offset_sample_count++;
    if (sense->offset_sample_count >= sense->config.offset_calibration_samples)
    {
        for (index = 0U; index < active_count; ++index)
        {
            sense->offset_raw[index] = sense->offset_acc_sum[index] /
                                       (float)sense->offset_sample_count;
        }

        sense->offset_ready = foc_current_sense_validate_offsets(sense);
        if (sense->offset_ready)
        {
            sense->status = FOC_CURRENT_SENSE_STATUS_READY;
        }
    }

    return sense->offset_ready;
}

bool foc_current_sense_process_sample(foc_current_sense_t *sense, const foc_adc_raw_sample_t *sample)
{
    foc_abc_t current_abc;

    /*
     * 每拍都顺手刷新母线和外部命令量，保证即使本拍电流无效，顶层也能继续基于最新
     * 电源状态和命令做等待母线、故障诊断或遥测。
     */
    if (!foc_current_sense_update_aux_inputs(sense, sample))
    {
        return false;
    }

    if (!foc_current_sense_topology_supported(sense->config.topology))
    {
        sense->fault_flags |= FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    if (!sense->offset_ready)
    {
        sense->fault_flags |= FOC_FAULT_CURRENT_NOT_READY;
        return false;
    }

    if ((!foc_current_sense_raw_in_range(sample->phase_raw[0],
                                         sense->config.adc_raw_min,
                                         sense->config.adc_raw_max)) ||
        (!foc_current_sense_raw_in_range(sample->phase_raw[1],
                                         sense->config.adc_raw_min,
                                         sense->config.adc_raw_max)))
    {
        sense->fault_flags |= FOC_FAULT_CURRENT_SATURATION;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    /*
     * ADC 物理量换算：
     *   Iphase = (raw - offset) * A_per_LSB
     *
     * A_per_LSB 的正负号决定电流方向，必须与 Park 变换、PWM 相序和速度方向一致。
     */
    current_abc.a = ((float)sample->phase_raw[0] - sense->offset_raw[0]) *
                    sense->config.current_lsb_to_amp[0];
    current_abc.b = ((float)sample->phase_raw[1] - sense->offset_raw[1]) *
                    sense->config.current_lsb_to_amp[1];

    if (sense->config.topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT)
    {
        if (!foc_current_sense_raw_in_range(sample->phase_raw[2],
                                            sense->config.adc_raw_min,
                                            sense->config.adc_raw_max))
        {
            sense->fault_flags |= FOC_FAULT_CURRENT_SATURATION;
            sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
            return false;
        }

        current_abc.c = ((float)sample->phase_raw[2] - sense->offset_raw[2]) *
                        sense->config.current_lsb_to_amp[2];
    }
    else
    {
        /*
         * 星形连接且无中性线时满足 Ia+Ib+Ic=0，因此两电阻采样可重构：
         *   Ic = -(Ia+Ib)
         *
         * 该关系要求两路 ADC 同步采样；采样不同步会直接表现为重构误差和电流纹波。
         */
        current_abc.c = -(current_abc.a + current_abc.b);
    }

    if ((!common_math_isfinite(current_abc.a)) ||
        (!common_math_isfinite(current_abc.b)) ||
        (!common_math_isfinite(current_abc.c)) ||
        (!common_math_isfinite(sense->bus_voltage_v)))
    {
        sense->fault_flags |= FOC_FAULT_NUMERIC_INVALID;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    /*
     * 三电阻拓扑可利用 Ia+Ib+Ic≈0 做在线一致性诊断。
     * 误差持续过大通常指向增益不一致、相序映射错误或 ADC 触发不同步。
     */
    sense->phase_sum_error_a = current_abc.a + current_abc.b + current_abc.c;
    if ((sense->config.topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT) &&
        (sense->config.phase_sum_max_error_a > 0.0f) &&
        (common_math_absf(sense->phase_sum_error_a) >
         sense->config.phase_sum_max_error_a))
    {
        sense->fault_flags |= FOC_FAULT_PHASE_CURRENT_IMBALANCE;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    /* 滤波后再做 Clarke，保证 alpha-beta 使用同一时刻、同一带宽的三相电流。 */
    foc_current_sense_filter_current(sense, &current_abc);
    foc_math_clarke_from_abc(&sense->i_abc, &sense->i_ab);
    sense->status = FOC_CURRENT_SENSE_STATUS_READY;

    return true;
}
