/**
 * @file    foc_parameters.c
 * @brief   FOC 默认参数表实现，用于无 NVM 参数时的安全启动基线。
 *
 * 关键函数:
 * - foc_parameters_load_defaults(): 统一填充电机参数、环路增益、限幅、安全阈值和传感器配置。
 */
#include "foc_parameters.h"

#include <string.h>

#include "foc_config.h"

void foc_parameters_load_defaults(foc_motor_config_t *config)
{
    memset(config, 0, sizeof(*config));

    config->feedback_source = FOC_CFG_FEEDBACK_SOURCE;
    config->torque_strategy = FOC_CFG_TORQUE_STRATEGY;
    config->modulation_type = FOC_CFG_MODULATION_TYPE;
    config->sample_period_s = FOC_CFG_SAMPLE_PERIOD_S;
    config->speed_loop_divider = 10U;
    config->speed_ramp_up_rad_s2 = FOC_CFG_SPEED_RAMP_UP_RAD_S2;
    config->speed_ramp_down_rad_s2 = FOC_CFG_SPEED_RAMP_DOWN_RAD_S2;
    config->deadtime_current_threshold_a = 0.05f;

    /*
     * 这里是唯一允许出现“模板电机”常量的位置。完成参数辨识后，应使用实测的
     * Rs/Ld/Lq/磁链/惯量覆盖；否则观测器、解耦和自动 PI 参数都只能作为起点。
     */
    config->motor.phase_resistance_ohm = 0.40f;
    config->motor.ld_h = 0.00025f;
    config->motor.lq_h = 0.00025f;
    config->motor.pm_flux_linkage_wb = 0.015f;
    config->motor.pole_pairs = 7.0f;
    config->motor.current_loop_bandwidth_rad_s = 1200.0f;
    config->motor.speed_loop_bandwidth_rad_s = 60.0f;
    config->motor.inertia = 0.0f;
    config->motor.damping = 0.0f;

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
    config->current_sense.command_lsb_to_unit = FOC_CFG_POT_LSB_TO_UNIT;
    config->current_sense.offset_calibration_samples = FOC_CFG_OFFSET_CALIB_SAMPLES;
    config->current_sense.adc_raw_min = FOC_CFG_CURRENT_ADC_RAW_MIN;
    config->current_sense.adc_raw_max = FOC_CFG_CURRENT_ADC_RAW_MAX;
    config->current_sense.offset_nominal_raw = 2048.0f;
    config->current_sense.offset_max_deviation_raw =
        FOC_CFG_CURRENT_OFFSET_MAX_DEVIATION_LSB;
    config->current_sense.phase_sum_max_error_a = FOC_CFG_CURRENT_PHASE_SUM_MAX_A;
    config->current_sense.current_filter_alpha = FOC_CFG_CURRENT_FILTER_ALPHA;

    config->observer.type = FOC_CFG_OBSERVER_TYPE;
    config->observer.observer_gain = FOC_CFG_OBSERVER_GAIN;
    config->observer.pll_bandwidth = FOC_CFG_OBSERVER_PLL_BANDWIDTH;
    config->observer.sliding_gain = FOC_CFG_OBSERVER_SLIDING_GAIN;
    config->observer.hfi_voltage_v = FOC_CFG_HFI_VOLTAGE_V;
    config->observer.hfi_frequency_hz = FOC_CFG_HFI_FREQUENCY_HZ;
    config->observer.sample_period_s = config->sample_period_s;
    config->observer.motor = config->motor;

    config->encoder.type = FOC_ENCODER_TYPE_NONE;
    config->encoder.pole_pairs = config->motor.pole_pairs;
    config->encoder.abz.counts_per_rev = 4096U;
    config->encoder.abz.electrical_offset_rad = 0.0f;
    config->encoder.abz.speed_mt_threshold_rpm = 100U;
    config->encoder.abz.edge_timeout_ms = 100U;
    config->encoder.abz.T_method_clocks_hz = 1000000U;
    config->encoder.spi.spi_frequency_hz = 4000000U;
    config->encoder.spi.frame_timeout_us = 500U;
    config->encoder.spi.bits_per_frame = 32U;
    config->encoder.spi.position_bits = 17U;
    config->encoder.spi.position_mask = 0x1FFFFU;
    config->encoder.spi.use_crc = false;
    config->encoder.spi.electrical_offset_rad = 0.0f;

    config->start_sequence.feedback_source = config->feedback_source;
    config->start_sequence.sample_period_s = config->sample_period_s;
    config->start_sequence.min_bus_voltage_v = config->limits.bus_voltage_min_v;
    config->start_sequence.align_current_a = 0.8f;
    config->start_sequence.align_time_s = 0.30f;
    config->start_sequence.align_current_ramp_time_s = FOC_CFG_START_SEQUENCE_ALIGN_RAMP_TIME_S;
    config->start_sequence.align_angle_rad = 0.0f;
    config->start_sequence.open_loop_iq_a = 0.6f;
    config->start_sequence.open_loop_current_ramp_time_s =
        FOC_CFG_START_SEQUENCE_OPEN_LOOP_IQ_RAMP_TIME_S;
    config->start_sequence.open_loop_accel_rad_s2 = 200.0f;
    config->start_sequence.open_loop_target_rad_s = 120.0f;
    config->start_sequence.transition_time_s = 0.20f;
    config->start_sequence.observer_lock_time_s = FOC_CFG_START_SEQUENCE_OBSERVER_LOCK_TIME_S;
    config->start_sequence.start_sequence_timeout_s = FOC_CFG_START_SEQUENCE_TIMEOUT_S;
    config->start_sequence.allow_direct_closed_loop = true;

    config->safety.sample_period_s = config->sample_period_s;
    config->safety.bus_voltage_min_v = config->limits.bus_voltage_min_v;
    config->safety.bus_voltage_max_v = config->limits.bus_voltage_max_v;
    config->safety.phase_current_trip_a = config->limits.max_phase_current_a;
    config->safety.continuous_current_a = FOC_CFG_CONTINUOUS_CURRENT_A;
    config->safety.i2t_trip_current_a = config->limits.max_phase_current_a;
    config->safety.i2t_trip_time_s = FOC_CFG_I2T_TRIP_TIME_S;
    config->safety.i2t_cooldown_time_s = FOC_CFG_I2T_COOLDOWN_TIME_S;
    config->safety.temperature_warning_c = FOC_CFG_TEMPERATURE_WARNING_C;
    config->safety.temperature_trip_c = FOC_CFG_TEMPERATURE_TRIP_C;
    config->safety.bus_fault_debounce_samples = FOC_CFG_BUS_FAULT_DEBOUNCE_SAMPLES;
    config->safety.feedback_debounce_samples =
        FOC_CFG_FEEDBACK_FAULT_DEBOUNCE_SAMPLES;
}
