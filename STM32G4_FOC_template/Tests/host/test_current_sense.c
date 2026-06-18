/* Unit tests: current sense — 2/3 shunt, offset calibration, fault detection */
#include "unity.h"
#include "foc_current_sense.h"
#include <math.h>
#include <string.h>

static foc_current_sense_config_t make_config(foc_current_sense_topology_t topology)
{
    foc_current_sense_config_t config;
    (void)memset(&config, 0, sizeof(config));
    config.topology = topology;
    config.current_lsb_to_amp[0] = 0.01f;
    config.current_lsb_to_amp[1] = 0.01f;
    config.current_lsb_to_amp[2] = 0.01f;
    config.vbus_lsb_to_volt = 0.01f;
    config.offset_calibration_samples = 4U;
    config.adc_raw_min = 10U;
    config.adc_raw_max = 4085U;
    config.offset_nominal_raw = 2048.0f;
    config.offset_max_deviation_raw = 100.0f;
    config.phase_sum_max_error_a = 0.2f;
    return config;
}

static foc_adc_raw_sample_t make_sample(uint16_t a, uint16_t b, uint16_t c)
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

static void calibrate(foc_current_sense_t *sense)
{
    foc_adc_raw_sample_t sample = make_sample(2048U, 2048U, 2048U);
    unsigned int i;
    for (i = 0U; i < 4U; ++i)
    {
        bool ready = foc_current_sense_accumulate_offset(sense, &sample);
        TEST_ASSERT_TRUE(ready == (i == 3U));
    }
}

/* ── 2-shunt tests ──────────────────────────────────────────────── */

static void test_2shunt_calibration_ok(void)
{
    foc_current_sense_config_t config =
        make_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    foc_current_sense_t sense;

    foc_current_sense_init(&sense, &config);
    calibrate(&sense);
    TEST_ASSERT_TRUE(sense.status == FOC_CURRENT_SENSE_STATUS_READY);
    TEST_ASSERT_FLOAT_WITHIN(0.0f, 2048.0f, sense.offset_raw[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.0f, 2048.0f, sense.offset_raw[1]);
}

static void test_2shunt_current_calc(void)
{
    foc_current_sense_config_t config =
        make_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    foc_current_sense_t sense;
    foc_adc_raw_sample_t sample;
    foc_abc_t current_abc;
    foc_alpha_beta_t current_ab;

    foc_current_sense_init(&sense, &config);
    calibrate(&sense);

    sample = make_sample(2148U, 1998U, 0U);
    TEST_ASSERT_TRUE(foc_current_sense_update_currents_from_adc(&sense,
                                                                &sample,
                                                                &current_abc,
                                                                &current_ab));
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 1.0f, current_abc.a);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, -0.5f, current_abc.b);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, -0.5f, current_abc.c);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 1.0f, current_ab.alpha);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.0f, current_ab.beta);
}

static void test_2shunt_saturation(void)
{
    foc_current_sense_config_t config =
        make_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    foc_current_sense_t sense;
    foc_adc_raw_sample_t sample;
    foc_abc_t current_abc;
    foc_alpha_beta_t current_ab;

    foc_current_sense_init(&sense, &config);
    calibrate(&sense);

    sample = make_sample(2148U, 1998U, 0U);
    sample.phase_raw[0] = 0U;
    TEST_ASSERT_FALSE(foc_current_sense_update_currents_from_adc(&sense,
                                                                 &sample,
                                                                 &current_abc,
                                                                 &current_ab));
    TEST_ASSERT_TRUE((sense.fault_flags & FOC_FAULT_CURRENT_SATURATION) != 0U);
}

/* ── 3-shunt tests ──────────────────────────────────────────────── */

static void test_3shunt_imbalance_detected(void)
{
    foc_current_sense_config_t config =
        make_config(FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT);
    foc_current_sense_t sense;
    foc_adc_raw_sample_t sample;
    foc_abc_t current_abc;
    foc_alpha_beta_t current_ab;

    foc_current_sense_init(&sense, &config);
    calibrate(&sense);

    sample = make_sample(2148U, 2048U, 2048U);
    TEST_ASSERT_FALSE(foc_current_sense_update_currents_from_adc(&sense,
                                                                 &sample,
                                                                 &current_abc,
                                                                 &current_ab));
    TEST_ASSERT_TRUE(
        (sense.fault_flags & FOC_FAULT_PHASE_CURRENT_IMBALANCE) != 0U);
}

/* ── 1-shunt (unsupported) ──────────────────────────────────────── */

static void test_1shunt_rejected(void)
{
    foc_current_sense_config_t config =
        make_config(FOC_CURRENT_SENSE_TOPOLOGY_1_SHUNT);
    foc_current_sense_t sense;
    foc_adc_raw_sample_t sample;

    foc_current_sense_init(&sense, &config);
    sample = make_sample(2048U, 2048U, 2048U);
    TEST_ASSERT_FALSE(foc_current_sense_accumulate_offset(&sense, &sample));
    TEST_ASSERT_TRUE(
        (sense.fault_flags & FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED) != 0U);
}

/* ── offset out-of-range ────────────────────────────────────────── */

static void test_offset_invalid_detected(void)
{
    foc_current_sense_config_t config =
        make_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    foc_current_sense_t sense;
    foc_adc_raw_sample_t sample;
    int i;

    config.offset_max_deviation_raw = 50.0f;
    foc_current_sense_init(&sense, &config);

    sample = make_sample(2200U, 2200U, 2200U);
    for (i = 0; i < 4; ++i)
    {
        TEST_ASSERT_FALSE(foc_current_sense_accumulate_offset(&sense, &sample));
    }
    TEST_ASSERT_TRUE(
        (sense.fault_flags & FOC_FAULT_CURRENT_OFFSET_INVALID) != 0U);
}

/* ── numeric invalid config ─────────────────────────────────────── */

static void test_nan_gain_rejected(void)
{
    foc_current_sense_config_t config =
        make_config(FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT);
    foc_current_sense_t sense;
    foc_adc_raw_sample_t sample;
    foc_abc_t current_abc;
    foc_alpha_beta_t current_ab;

    config.current_lsb_to_amp[0] = NAN;
    foc_current_sense_init(&sense, &config);
    calibrate(&sense);

    sample = make_sample(2048U, 2048U, 2048U);
    TEST_ASSERT_FALSE(foc_current_sense_update_currents_from_adc(&sense,
                                                                 &sample,
                                                                 &current_abc,
                                                                 &current_ab));
    TEST_ASSERT_TRUE(sense.status == FOC_CURRENT_SENSE_STATUS_FAULT);
    TEST_ASSERT_TRUE((sense.fault_flags & FOC_FAULT_NUMERIC_INVALID) != 0U);
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_current_sense_run_all(void)
{
    RUN_TEST(test_2shunt_calibration_ok);
    RUN_TEST(test_2shunt_current_calc);
    RUN_TEST(test_2shunt_saturation);
    RUN_TEST(test_3shunt_imbalance_detected);
    RUN_TEST(test_1shunt_rejected);
    RUN_TEST(test_offset_invalid_detected);
    RUN_TEST(test_nan_gain_rejected);
}
