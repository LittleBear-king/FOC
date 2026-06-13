#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "common_math.h"
#include "common_pi.h"
#include "foc_current_sense.h"
#include "foc_math.h"
#include "foc_modulation.h"
#include "foc_safety.h"

static unsigned int g_checks;
static unsigned int g_failures;

#define CHECK_TRUE(condition)                                                   \
    do                                                                          \
    {                                                                           \
        ++g_checks;                                                             \
        if (!(condition))                                                       \
        {                                                                       \
            ++g_failures;                                                       \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);         \
        }                                                                       \
    } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                                 \
    do                                                                          \
    {                                                                           \
        float check_actual = (actual);                                          \
        float check_expected = (expected);                                      \
        float check_tolerance = (tolerance);                                    \
        ++g_checks;                                                             \
        if ((!isfinite(check_actual)) ||                                        \
            (fabsf(check_actual - check_expected) > check_tolerance))           \
        {                                                                       \
            ++g_failures;                                                       \
            printf("FAIL %s:%d: %s=%g expected %g +/- %g\n",                    \
                   __FILE__, __LINE__, #actual, (double)check_actual,            \
                   (double)check_expected, (double)check_tolerance);            \
        }                                                                       \
    } while (0)

static foc_current_sense_config_t current_sense_config(
    foc_current_sense_topology_t topology)
{
    foc_current_sense_config_t config;

    (void)memset(&config, 0, sizeof(config));
    config.topology = topology;
    config.current_lsb_to_amp[0] = 0.01f;
    config.current_lsb_to_amp[1] = 0.01f;
    config.current_lsb_to_amp[2] = 0.01f;
    config.vbus_lsb_to_volt = 0.01f;
    config.command_lsb_to_unit = 1.0f / 4095.0f;
    config.offset_calibration_samples = 4U;
    config.adc_raw_min = 10U;
    config.adc_raw_max = 4085U;
    config.offset_nominal_raw = 2048.0f;
    config.offset_max_deviation_raw = 100.0f;
    config.phase_sum_max_error_a = 0.2f;
    config.current_filter_alpha = 1.0f;
    return config;
}

static foc_adc_raw_sample_t adc_sample(uint16_t a, uint16_t b, uint16_t c)
{
    foc_adc_raw_sample_t sample;

    (void)memset(&sample, 0, sizeof(sample));
    sample.phase_raw[0] = a;
    sample.phase_raw[1] = b;
    sample.phase_raw[2] = c;
    sample.vbus_raw = 2400U;
    sample.command_raw = 2048U;
    return sample;
}

static void calibrate_current_sense(foc_current_sense_t *sense)
{
    foc_adc_raw_sample_t sample = adc_sample(2048U, 2048U, 2048U);
    unsigned int index;

    for (index = 0U; index < 4U; ++index)
    {
        bool ready = foc_current_sense_accumulate_offset(sense, &sample);
        CHECK_TRUE(ready == (index == 3U));
    }
}

static void test_angle_wrap(void)
{
    float large_wrapped = common_math_wrap_pm_pi(1000000.0f);

    CHECK_TRUE(isfinite(large_wrapped));
    CHECK_TRUE(large_wrapped >= -FOC_PI_F && large_wrapped <= FOC_PI_F);
    CHECK_NEAR(common_math_wrap_0_2pi(-FOC_PI_F / 2.0f),
               1.5f * FOC_PI_F,
               1.0e-5f);
    CHECK_NEAR(common_math_wrap_pm_pi(INFINITY), 0.0f, 0.0f);
    CHECK_NEAR(common_math_wrap_0_2pi(NAN), 0.0f, 0.0f);
}

static void test_transforms(void)
{
    static const float angles[] = {-3.0f, -1.2f, 0.0f, 0.7f, 2.8f};
    static const foc_alpha_beta_t vectors[] = {
        {1.0f, 0.0f},
        {-2.5f, 3.25f},
        {0.125f, -4.0f}
    };
    foc_abc_t abc = {3.0f, -1.0f, -2.0f};
    foc_alpha_beta_t clarke;
    size_t angle_index;
    size_t vector_index;

    foc_math_clarke_from_abc(&abc, &clarke);
    CHECK_NEAR(clarke.alpha, 3.0f, 1.0e-6f);
    CHECK_NEAR(clarke.beta, FOC_ONE_BY_SQRT3_F, 1.0e-6f);

    for (angle_index = 0U;
         angle_index < sizeof(angles) / sizeof(angles[0]);
         ++angle_index)
    {
        for (vector_index = 0U;
             vector_index < sizeof(vectors) / sizeof(vectors[0]);
             ++vector_index)
        {
            foc_dq_t dq;
            foc_alpha_beta_t restored;

            foc_math_park(&vectors[vector_index], angles[angle_index], &dq);
            foc_math_inverse_park(&dq, angles[angle_index], &restored);
            CHECK_NEAR(restored.alpha, vectors[vector_index].alpha, 2.0e-6f);
            CHECK_NEAR(restored.beta, vectors[vector_index].beta, 2.0e-6f);
        }
    }
}

static void test_pi(void)
{
    common_pi_t pi;
    float output;
    unsigned int index;

    common_pi_init(&pi, 2.0f, 10.0f, 20.0f, 5.0f);
    output = common_pi_run(&pi, 1.0f, 0.1f);
    CHECK_NEAR(output, 3.0f, 1.0e-6f);
    CHECK_NEAR(pi.integral, 1.0f, 1.0e-6f);

    common_pi_reset(&pi);
    for (index = 0U; index < 20U; ++index)
    {
        output = common_pi_run(&pi, 10.0f, 0.1f);
        CHECK_NEAR(output, 5.0f, 1.0e-6f);
    }
    CHECK_NEAR(pi.integral, 0.0f, 1.0e-6f);

    pi.integral = 8.0f;
    output = common_pi_run(&pi, -1.0f, 0.1f);
    CHECK_NEAR(output, 5.0f, 1.0e-6f);
    CHECK_NEAR(pi.integral, 7.0f, 1.0e-6f);

    for (index = 0U; index < 8U; ++index)
    {
        output = common_pi_run(&pi, -1.0f, 0.1f);
    }
    CHECK_TRUE(output < 5.0f);
    CHECK_TRUE(pi.integral < 7.0f);
}

static void check_duty_bounds(const foc_phase_duty_t *duty,
                              float minimum,
                              float maximum)
{
    CHECK_TRUE(isfinite(duty->duty_a));
    CHECK_TRUE(isfinite(duty->duty_b));
    CHECK_TRUE(isfinite(duty->duty_c));
    CHECK_TRUE(duty->duty_a >= minimum && duty->duty_a <= maximum);
    CHECK_TRUE(duty->duty_b >= minimum && duty->duty_b <= maximum);
    CHECK_TRUE(duty->duty_c >= minimum && duty->duty_c <= maximum);
}

static void test_modulation(void)
{
    foc_modulation_config_t config;
    foc_alpha_beta_t voltage = {12.0f, -7.0f};
    foc_alpha_beta_t zero = {0.0f, 0.0f};
    foc_phase_duty_t duty;
    unsigned int type;

    config.min_duty = 0.02f;
    config.max_duty = 0.98f;
    for (type = (unsigned int)FOC_MODULATION_TYPE_SINE_PWM;
         type <= (unsigned int)FOC_MODULATION_TYPE_DPWM_MAX;
         ++type)
    {
        config.type = (foc_modulation_type_t)type;
        foc_modulation_run(&config, &voltage, 48.0f, &duty);
        check_duty_bounds(&duty, config.min_duty, config.max_duty);
    }

    config.type = FOC_MODULATION_TYPE_SVPWM;
    foc_modulation_run(&config, &zero, 48.0f, &duty);
    CHECK_NEAR(duty.duty_a, 0.5f, 1.0e-6f);
    CHECK_NEAR(duty.duty_b, 0.5f, 1.0e-6f);
    CHECK_NEAR(duty.duty_c, 0.5f, 1.0e-6f);

    voltage.alpha = NAN;
    foc_modulation_run(&config, &voltage, 48.0f, &duty);
    CHECK_NEAR(duty.duty_a, 0.5f, 0.0f);
    CHECK_NEAR(duty.duty_b, 0.5f, 0.0f);
    CHECK_NEAR(duty.duty_c, 0.5f, 0.0f);

    voltage.alpha = 1000.0f;
    voltage.beta = -1000.0f;
    foc_math_svpwm(&voltage, 48.0f, 0.05f, 0.95f, &duty);
    check_duty_bounds(&duty, 0.05f, 0.95f);
}

static void test_current_sense(void)
{
    foc_current_sense_config_t config =
        current_sense_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    foc_current_sense_t sense;
    foc_adc_raw_sample_t sample;

    foc_current_sense_init(&sense, &config);
    calibrate_current_sense(&sense);
    CHECK_TRUE(sense.status == FOC_CURRENT_SENSE_STATUS_READY);
    CHECK_NEAR(sense.offset_raw[0], 2048.0f, 0.0f);
    CHECK_NEAR(sense.offset_raw[1], 2048.0f, 0.0f);

    sample = adc_sample(2148U, 1998U, 0U);
    CHECK_TRUE(foc_current_sense_process_sample(&sense, &sample));
    CHECK_NEAR(sense.i_abc.a, 1.0f, 1.0e-6f);
    CHECK_NEAR(sense.i_abc.b, -0.5f, 1.0e-6f);
    CHECK_NEAR(sense.i_abc.c, -0.5f, 1.0e-6f);
    CHECK_NEAR(sense.bus_voltage_v, 24.0f, 1.0e-6f);

    sample.phase_raw[0] = 0U;
    CHECK_TRUE(!foc_current_sense_process_sample(&sense, &sample));
    CHECK_TRUE((sense.fault_flags & FOC_FAULT_CURRENT_SATURATION) != 0U);

    config = current_sense_config(FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT);
    foc_current_sense_init(&sense, &config);
    calibrate_current_sense(&sense);
    sample = adc_sample(2148U, 2048U, 2048U);
    CHECK_TRUE(!foc_current_sense_process_sample(&sense, &sample));
    CHECK_TRUE((sense.fault_flags & FOC_FAULT_PHASE_CURRENT_IMBALANCE) != 0U);

    config = current_sense_config(FOC_CURRENT_SENSE_TOPOLOGY_1_SHUNT);
    foc_current_sense_init(&sense, &config);
    sample = adc_sample(2048U, 2048U, 2048U);
    CHECK_TRUE(!foc_current_sense_accumulate_offset(&sense, &sample));
    CHECK_TRUE((sense.fault_flags &
                FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED) != 0U);

    config = current_sense_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    config.offset_max_deviation_raw = 50.0f;
    foc_current_sense_init(&sense, &config);
    sample = adc_sample(2200U, 2200U, 2200U);
    CHECK_TRUE(!foc_current_sense_accumulate_offset(&sense, &sample));
    CHECK_TRUE(!foc_current_sense_accumulate_offset(&sense, &sample));
    CHECK_TRUE(!foc_current_sense_accumulate_offset(&sense, &sample));
    CHECK_TRUE(!foc_current_sense_accumulate_offset(&sense, &sample));
    CHECK_TRUE((sense.fault_flags & FOC_FAULT_CURRENT_OFFSET_INVALID) != 0U);

    config = current_sense_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    config.command_lsb_to_unit = NAN;
    foc_current_sense_init(&sense, &config);
    CHECK_TRUE(!foc_current_sense_accumulate_offset(&sense, &sample));
    CHECK_TRUE(sense.status == FOC_CURRENT_SENSE_STATUS_FAULT);
    CHECK_TRUE((sense.fault_flags & FOC_FAULT_NUMERIC_INVALID) != 0U);
}

static foc_safety_config_t safety_config(void)
{
    foc_safety_config_t config;

    (void)memset(&config, 0, sizeof(config));
    config.sample_period_s = 0.1f;
    config.bus_voltage_min_v = 20.0f;
    config.bus_voltage_max_v = 60.0f;
    config.phase_current_trip_a = 20.0f;
    config.continuous_current_a = 10.0f;
    config.i2t_trip_current_a = 15.0f;
    config.i2t_trip_time_s = 1.0f;
    config.i2t_cooldown_time_s = 2.0f;
    config.temperature_warning_c = 80.0f;
    config.temperature_trip_c = 100.0f;
    config.bus_fault_debounce_samples = 3U;
    config.feedback_debounce_samples = 2U;
    return config;
}

static foc_safety_input_t safe_input(void)
{
    foc_safety_input_t input;

    (void)memset(&input, 0, sizeof(input));
    input.run_request = true;
    input.feedback_valid = true;
    input.bus_voltage_v = 48.0f;
    return input;
}

static void test_safety(void)
{
    foc_safety_config_t config = safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = safe_input();
    uint32_t faults;
    unsigned int index;

    foc_safety_init(&safety, &config);
    input.bus_voltage_v = 10.0f;
    CHECK_TRUE(foc_safety_step_fast(&safety, &input) == 0U);
    CHECK_TRUE(foc_safety_step_fast(&safety, &input) == 0U);
    faults = foc_safety_step_fast(&safety, &input);
    CHECK_TRUE((faults & FOC_FAULT_BUS_UNDERVOLTAGE) != 0U);
    input.bus_voltage_v = 48.0f;
    faults = foc_safety_step_fast(&safety, &input);
    CHECK_TRUE((safety.active_faults & FOC_FAULT_BUS_UNDERVOLTAGE) == 0U);
    CHECK_TRUE((faults & FOC_FAULT_BUS_UNDERVOLTAGE) != 0U);

    foc_safety_reset(&safety);
    input = safe_input();
    input.bus_voltage_v = 61.0f;
    CHECK_TRUE(foc_safety_step_fast(&safety, &input) == 0U);
    CHECK_TRUE(foc_safety_step_fast(&safety, &input) == 0U);
    faults = foc_safety_step_fast(&safety, &input);
    CHECK_TRUE((faults & FOC_FAULT_BUS_OVERVOLTAGE) != 0U);

    foc_safety_reset(&safety);
    input = safe_input();
    input.feedback_required = true;
    input.feedback_valid = false;
    CHECK_TRUE(foc_safety_step_fast(&safety, &input) == 0U);
    faults = foc_safety_step_fast(&safety, &input);
    CHECK_TRUE((faults & FOC_FAULT_SENSOR_INVALID) != 0U);

    foc_safety_reset(&safety);
    input = safe_input();
    input.hardware_break_active = true;
    input.sto_active = true;
    faults = foc_safety_step_fast(&safety, &input);
    CHECK_TRUE((faults & FOC_FAULT_HARDWARE_BREAK) != 0U);
    CHECK_TRUE((faults & FOC_FAULT_STO_ACTIVE) != 0U);

    foc_safety_reset(&safety);
    input = safe_input();
    input.phase_current_a.a = 20.1f;
    faults = foc_safety_step_fast(&safety, &input);
    CHECK_TRUE((faults & FOC_FAULT_OVERCURRENT) != 0U);

    foc_safety_reset(&safety);
    input = safe_input();
    input.phase_current_a.a = 15.0f;
    faults = 0U;
    for (index = 0U; index < 12U; ++index)
    {
        faults = foc_safety_step_fast(&safety, &input);
    }
    CHECK_TRUE((safety.warning_flags & FOC_SAFETY_WARNING_I2T) != 0U);
    CHECK_TRUE((faults & FOC_FAULT_I2T_OVERLOAD) != 0U);
    {
        float retained_load = safety.i2t_load;
        foc_safety_clear_latched(&safety);
        CHECK_NEAR(safety.i2t_load, retained_load, 0.0f);
    }

    foc_safety_reset(&safety);
    input = safe_input();
    input.bus_voltage_v = NAN;
    faults = foc_safety_step_fast(&safety, &input);
    CHECK_TRUE((faults & FOC_FAULT_NUMERIC_INVALID) != 0U);
}

int main(void)
{
    test_angle_wrap();
    test_transforms();
    test_pi();
    test_modulation();
    test_current_sense();
    test_safety();

    if (g_failures != 0U)
    {
        printf("%u/%u checks failed\n", g_failures, g_checks);
        return 1;
    }

    printf("PASS: %u checks\n", g_checks);
    return 0;
}
