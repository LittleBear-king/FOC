/* Unit tests: safety manager — bus, overcurrent, break, I²t, NaN defence */
#include "unity.h"
#include "foc_safety.h"
#include <math.h>
#include <string.h>

static foc_safety_config_t make_safety_config(void)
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

static foc_safety_input_t make_safe_input(void)
{
    foc_safety_input_t input;
    (void)memset(&input, 0, sizeof(input));
    input.run_request = true;
    input.feedback_valid = true;
    input.bus_voltage_v = 48.0f;
    return input;
}

/* ── bus undervoltage ───────────────────────────────────────────── */

static void test_bus_undervoltage_after_debounce(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults;

    foc_safety_init(&safety, &config);
    input.bus_voltage_v = 10.0f;

    TEST_ASSERT_EQUAL_UINT(0U, foc_safety_step_fast(&safety, &input));
    TEST_ASSERT_EQUAL_UINT(0U, foc_safety_step_fast(&safety, &input));
    faults = foc_safety_step_fast(&safety, &input);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_BUS_UNDERVOLTAGE) != 0U);
}

static void test_bus_undervoltage_remains_latched(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults;

    foc_safety_init(&safety, &config);
    input.bus_voltage_v = 10.0f;
    (void)foc_safety_step_fast(&safety, &input);
    (void)foc_safety_step_fast(&safety, &input);
    (void)foc_safety_step_fast(&safety, &input);

    input.bus_voltage_v = 48.0f;
    faults = foc_safety_step_fast(&safety, &input);

    TEST_ASSERT_EQUAL_UINT(0U,
        safety.active_faults & FOC_FAULT_BUS_UNDERVOLTAGE);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_BUS_UNDERVOLTAGE) != 0U);
}

/* ── bus overvoltage ────────────────────────────────────────────── */

static void test_bus_overvoltage_after_debounce(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults;

    foc_safety_reset(&safety);
    foc_safety_init(&safety, &config);
    input.bus_voltage_v = 61.0f;

    TEST_ASSERT_EQUAL_UINT(0U, foc_safety_step_fast(&safety, &input));
    TEST_ASSERT_EQUAL_UINT(0U, foc_safety_step_fast(&safety, &input));
    faults = foc_safety_step_fast(&safety, &input);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_BUS_OVERVOLTAGE) != 0U);
}

/* ── sensor / feedback invalid ──────────────────────────────────── */

static void test_sensor_invalid_after_debounce(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults;

    foc_safety_reset(&safety);
    foc_safety_init(&safety, &config);
    input.feedback_required = true;
    input.feedback_valid = false;

    TEST_ASSERT_EQUAL_UINT(0U, foc_safety_step_fast(&safety, &input));
    faults = foc_safety_step_fast(&safety, &input);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_SENSOR_INVALID) != 0U);
}

/* ── hardware break + STO ───────────────────────────────────────── */

static void test_hardware_break_and_sto(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults;

    foc_safety_reset(&safety);
    foc_safety_init(&safety, &config);
    input.hardware_break_active = true;
    input.sto_active = true;

    faults = foc_safety_step_fast(&safety, &input);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_HARDWARE_BREAK) != 0U);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_STO_ACTIVE) != 0U);
}

/* ── software overcurrent ───────────────────────────────────────── */

static void test_overcurrent_instant(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults;

    foc_safety_reset(&safety);
    foc_safety_init(&safety, &config);
    input.phase_current_a.a = 20.1f;

    faults = foc_safety_step_fast(&safety, &input);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_OVERCURRENT) != 0U);
}

/* ── I²t overload ───────────────────────────────────────────────── */

static void test_i2t_overload_after_accumulation(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults = 0U;
    unsigned int i;

    foc_safety_reset(&safety);
    foc_safety_init(&safety, &config);
    input.phase_current_a.a = 15.0f;

    for (i = 0U; i < 12U; ++i)
    {
        faults = foc_safety_step_fast(&safety, &input);
    }

    TEST_ASSERT_TRUE(
        (safety.warning_flags & FOC_SAFETY_WARNING_I2T) != 0U);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_I2T_OVERLOAD) != 0U);
}

static void test_i2t_load_persists_after_clear(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    unsigned int i;

    foc_safety_init(&safety, &config);
    input.phase_current_a.a = 15.0f;
    for (i = 0U; i < 12U; ++i)
    {
        (void)foc_safety_step_fast(&safety, &input);
    }

    float retained_load = safety.i2t_load;
    foc_safety_clear_latched(&safety);
    TEST_ASSERT_FLOAT_WITHIN(0.0f, retained_load, safety.i2t_load);
}

/* ── NaN defence ────────────────────────────────────────────────── */

static void test_nan_bus_voltage_latches_numeric_fault(void)
{
    foc_safety_config_t config = make_safety_config();
    foc_safety_t safety;
    foc_safety_input_t input = make_safe_input();
    uint32_t faults;

    foc_safety_reset(&safety);
    foc_safety_init(&safety, &config);
    input.bus_voltage_v = NAN;

    faults = foc_safety_step_fast(&safety, &input);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_NUMERIC_INVALID) != 0U);
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_safety_run_all(void)
{
    RUN_TEST(test_bus_undervoltage_after_debounce);
    RUN_TEST(test_bus_undervoltage_remains_latched);
    RUN_TEST(test_bus_overvoltage_after_debounce);
    RUN_TEST(test_sensor_invalid_after_debounce);
    RUN_TEST(test_hardware_break_and_sto);
    RUN_TEST(test_overcurrent_instant);
    RUN_TEST(test_i2t_overload_after_accumulation);
    RUN_TEST(test_i2t_load_persists_after_clear);
    RUN_TEST(test_nan_bus_voltage_latches_numeric_fault);
}
