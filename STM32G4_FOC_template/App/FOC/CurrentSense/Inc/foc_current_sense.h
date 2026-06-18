/**
 * @file    foc_current_sense.h
 * @brief   Current ADC offset calibration and phase-current reconstruction.
 */
#ifndef FOC_CURRENT_SENSE_H
#define FOC_CURRENT_SENSE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_types.h"

typedef enum
{
    FOC_CURRENT_SENSE_STATUS_IDLE = 0U,
    FOC_CURRENT_SENSE_STATUS_CALIBRATING,
    FOC_CURRENT_SENSE_STATUS_READY,
    FOC_CURRENT_SENSE_STATUS_FAULT
} foc_current_sense_status_t;

typedef struct
{
    uint16_t phase_raw[3];
    uint16_t vbus_raw;
    uint16_t command_raw;
} foc_adc_raw_sample_t;

typedef struct
{
    foc_current_sense_topology_t topology;
    float current_lsb_to_amp[3];
    float vbus_lsb_to_volt;
    uint32_t offset_calibration_samples;
    uint16_t adc_raw_min;
    uint16_t adc_raw_max;
    float offset_nominal_raw;
    float offset_max_deviation_raw;
    float phase_sum_max_error_a;
} foc_current_sense_config_t;

typedef struct
{
    foc_current_sense_config_t config;

    float offset_raw[3];
    float offset_acc_sum[3];
    uint32_t offset_sample_count;
    bool offset_ready;

    foc_current_sense_status_t status;
    uint32_t fault_flags;

    float phase_sum_error_a;
} foc_current_sense_t;

void foc_current_sense_init(foc_current_sense_t *sense,
                            const foc_current_sense_config_t *config);

void foc_current_sense_reset_offset(foc_current_sense_t *sense);

bool foc_current_sense_accumulate_offset(foc_current_sense_t *sense,
                                         const foc_adc_raw_sample_t *sample);

bool foc_current_sense_update_currents_from_adc(
    foc_current_sense_t *sense,
    const foc_adc_raw_sample_t *sample,
    foc_abc_t *current_abc_out,
    foc_alpha_beta_t *current_alpha_beta_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CURRENT_SENSE_H */
