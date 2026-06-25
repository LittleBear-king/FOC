/**
 * @file    foc_parameters.c
 * @brief   Default parameters for the thin FOC fast-loop runtime.
 */
#include "foc_parameters.h"

#include <string.h>

#include "foc_config.h"

void foc_parameters_load_defaults(foc_motor_config_t *config)
{
    if (config == 0)
    {
        return;
    }

    (void)memset(config, 0, sizeof(*config));

    config->feedback_source = FOC_CFG_FEEDBACK_SOURCE;
    config->sample_period_s = FOC_CFG_SAMPLE_PERIOD_S;

    config->motor.phase_resistance_ohm = FOC_CFG_MOTOR_PHASE_RESISTANCE_OHM;
    config->motor.ld_h = FOC_CFG_MOTOR_LD_H;
    config->motor.lq_h = FOC_CFG_MOTOR_LQ_H;
    config->motor.pm_flux_linkage_wb = FOC_CFG_MOTOR_PM_FLUX_LINKAGE_WB;
    config->motor.pole_pairs = FOC_CFG_MOTOR_POLE_PAIRS;
    config->motor.torque_constant_nm_per_a =
        1.5f *
        config->motor.pole_pairs *
        config->motor.pm_flux_linkage_wb;
    config->motor.current_loop_bandwidth_rad_s =
        FOC_CFG_MOTOR_CURRENT_LOOP_BANDWIDTH_RAD_S;
    config->motor.speed_loop_bandwidth_rad_s =
        FOC_CFG_MOTOR_SPEED_LOOP_BANDWIDTH_RAD_S;
    config->motor.inertia = FOC_CFG_MOTOR_INERTIA;
    config->motor.damping = FOC_CFG_MOTOR_DAMPING;

    config->limits.bus_voltage_min_v = 12.0f;
    config->limits.bus_voltage_max_v = 60.0f;
    config->limits.max_phase_current_a = 8.0f;
    config->limits.max_iq_current_a = 5.0f;
    config->limits.max_speed_mech_rad_s = 200.0f;
    config->limits.max_modulation = 0.92f;
    config->limits.min_duty = 0.05f;
    config->limits.max_duty = 0.95f;
    config->limits.base_electrical_speed_rad_s = 900.0f;
    config->limits.field_weakening_current_a = 1.5f;
    config->limits.deadtime_comp_voltage_v = FOC_CFG_DEADTIME_COMP_VOLTAGE_V;

    config->current_sense.topology = FOC_CFG_CURRENT_SENSE_TOPOLOGY;
    config->current_sense.current_lsb_to_amp[0] = FOC_CFG_CURRENT_LSB_TO_AMP;
    config->current_sense.current_lsb_to_amp[1] = FOC_CFG_CURRENT_LSB_TO_AMP;
    config->current_sense.current_lsb_to_amp[2] = FOC_CFG_CURRENT_LSB_TO_AMP;
    config->current_sense.vbus_lsb_to_volt = FOC_CFG_VBUS_LSB_TO_VOLT;
    config->current_sense.offset_calibration_samples =
        FOC_CFG_OFFSET_CALIB_SAMPLES;
    config->current_sense.adc_raw_min = FOC_CFG_CURRENT_ADC_RAW_MIN;
    config->current_sense.adc_raw_max = FOC_CFG_CURRENT_ADC_RAW_MAX;
    config->current_sense.offset_nominal_raw = 2048.0f;
    config->current_sense.offset_max_deviation_raw =
        FOC_CFG_CURRENT_OFFSET_MAX_DEVIATION_LSB;
    config->current_sense.phase_sum_max_error_a =
        FOC_CFG_CURRENT_PHASE_SUM_MAX_A;

    config->observer.type = FOC_CFG_OBSERVER_TYPE;
    config->observer.observer_gain = FOC_CFG_OBSERVER_GAIN;
    config->observer.pll_bandwidth = FOC_CFG_OBSERVER_PLL_BANDWIDTH;
    config->observer.sliding_gain = FOC_CFG_OBSERVER_SLIDING_GAIN;
    config->observer.hfi_voltage_v = FOC_CFG_HFI_VOLTAGE_V;
    config->observer.hfi_frequency_hz = FOC_CFG_HFI_FREQUENCY_HZ;
    config->observer.sample_period_s = config->sample_period_s;
    config->observer.motor = config->motor;
}
