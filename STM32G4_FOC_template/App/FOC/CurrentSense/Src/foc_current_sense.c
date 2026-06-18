/**
 * @file    foc_current_sense.c
 * @brief   Current ADC offset calibration and phase-current reconstruction.
 */
#include "foc_current_sense.h"

#include <string.h>

#include "common_math.h"
#include "foc_math.h"

static uint32_t foc_current_sense_active_phase_count(
    foc_current_sense_topology_t topology)
{
    if (topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT)
    {
        return 3U;
    }

    if (topology == FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT)
    {
        return 2U;
    }

    return 0U;
}

static bool foc_current_sense_topology_supported(
    foc_current_sense_topology_t topology)
{
    return (topology == FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT) ||
           (topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT);
}

static bool foc_current_sense_raw_in_range(uint16_t raw,
                                           uint16_t adc_raw_min,
                                           uint16_t adc_raw_max)
{
    return (raw >= adc_raw_min) && (raw <= adc_raw_max);
}

static void foc_current_sense_apply_config_defaults(
    foc_current_sense_config_t *config)
{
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

}

static bool foc_current_sense_validate_offsets(foc_current_sense_t *sense)
{
    uint32_t index = 0U;
    uint32_t active_count =
        foc_current_sense_active_phase_count(sense->config.topology);

    for (index = 0U; index < active_count; ++index)
    {
        float offset_error =
            common_math_absf(sense->offset_raw[index] -
                             sense->config.offset_nominal_raw);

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

static bool foc_current_sense_reconstruct_current_abc(
    foc_current_sense_t *sense,
    const foc_adc_raw_sample_t *sample,
    foc_abc_t *current_abc)
{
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

    current_abc->a =
        ((float)sample->phase_raw[0] - sense->offset_raw[0]) *
        sense->config.current_lsb_to_amp[0];
    current_abc->b =
        ((float)sample->phase_raw[1] - sense->offset_raw[1]) *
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

        current_abc->c =
            ((float)sample->phase_raw[2] - sense->offset_raw[2]) *
            sense->config.current_lsb_to_amp[2];
    }
    else
    {
        current_abc->c = -(current_abc->a + current_abc->b);
    }

    if ((!common_math_isfinite(current_abc->a)) ||
        (!common_math_isfinite(current_abc->b)) ||
        (!common_math_isfinite(current_abc->c)))
    {
        sense->fault_flags |= FOC_FAULT_NUMERIC_INVALID;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    return true;
}

void foc_current_sense_init(foc_current_sense_t *sense,
                            const foc_current_sense_config_t *config)
{
    foc_current_sense_config_t local_config;

    if ((sense == 0) || (config == 0))
    {
        return;
    }

    local_config = *config;
    foc_current_sense_apply_config_defaults(&local_config);

    (void)memset(sense, 0, sizeof(*sense));
    sense->config = local_config;
    sense->status = FOC_CURRENT_SENSE_STATUS_IDLE;
}

void foc_current_sense_reset_offset(foc_current_sense_t *sense)
{
    if (sense == 0)
    {
        return;
    }

    (void)memset(sense->offset_acc_sum, 0, sizeof(sense->offset_acc_sum));
    (void)memset(sense->offset_raw, 0, sizeof(sense->offset_raw));

    sense->offset_sample_count = 0U;
    sense->offset_ready = false;
    sense->fault_flags = FOC_FAULT_NONE;
    sense->phase_sum_error_a = 0.0f;
    sense->status = FOC_CURRENT_SENSE_STATUS_IDLE;
}

bool foc_current_sense_accumulate_offset(foc_current_sense_t *sense,
                                         const foc_adc_raw_sample_t *sample)
{
    uint32_t active_count = 0U;
    uint32_t index = 0U;

    if ((sense == 0) || (sample == 0))
    {
        return false;
    }

    if (!foc_current_sense_topology_supported(sense->config.topology))
    {
        sense->fault_flags |= FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    if (sense->offset_ready)
    {
        return true;
    }

    active_count = foc_current_sense_active_phase_count(sense->config.topology);
    sense->status = FOC_CURRENT_SENSE_STATUS_CALIBRATING;

    for (index = 0U; index < active_count; ++index)
    {
        uint16_t raw = sample->phase_raw[index];

        if (!foc_current_sense_raw_in_range(raw,
                                            sense->config.adc_raw_min,
                                            sense->config.adc_raw_max))
        {
            sense->fault_flags |= FOC_FAULT_CURRENT_SATURATION;
            sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
            return false;
        }

        sense->offset_acc_sum[index] += (float)raw;
    }

    sense->offset_sample_count++;
    if (sense->offset_sample_count < sense->config.offset_calibration_samples)
    {
        return false;
    }

    for (index = 0U; index < active_count; ++index)
    {
        sense->offset_raw[index] =
            sense->offset_acc_sum[index] /
            (float)sense->offset_sample_count;
    }

    sense->offset_ready = foc_current_sense_validate_offsets(sense);
    if (!sense->offset_ready)
    {
        return false;
    }

    sense->status = FOC_CURRENT_SENSE_STATUS_READY;
    return true;
}

bool foc_current_sense_update_currents_from_adc(
    foc_current_sense_t *sense,
    const foc_adc_raw_sample_t *sample,
    foc_abc_t *current_abc_out,
    foc_alpha_beta_t *current_alpha_beta_out)
{
    foc_abc_t current_abc;

    if ((sense == 0) ||
        (sample == 0) ||
        (current_abc_out == 0) ||
        (current_alpha_beta_out == 0))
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

    if (!foc_current_sense_reconstruct_current_abc(sense,
                                                   sample,
                                                   &current_abc))
    {
        return false;
    }

    sense->phase_sum_error_a =
        current_abc.a + current_abc.b + current_abc.c;
    if ((sense->config.topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT) &&
        (sense->config.phase_sum_max_error_a > 0.0f) &&
        (common_math_absf(sense->phase_sum_error_a) >
         sense->config.phase_sum_max_error_a))
    {
        sense->fault_flags |= FOC_FAULT_PHASE_CURRENT_IMBALANCE;
        sense->status = FOC_CURRENT_SENSE_STATUS_FAULT;
        return false;
    }

    *current_abc_out = current_abc;
    foc_math_clarke_from_abc(current_abc_out, current_alpha_beta_out);
    sense->status = FOC_CURRENT_SENSE_STATUS_READY;

    return true;
}
