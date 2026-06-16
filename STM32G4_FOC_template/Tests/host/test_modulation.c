/* Unit tests: SVPWM/DPWM/SinePWM modulation — duty bounds, centro, NaN defence */
#include "unity.h"
#include "foc_modulation.h"
#include "foc_math.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static void check_duty_bounds(const foc_phase_duty_t *duty,
                              float minimum, float maximum)
{
    TEST_ASSERT_TRUE(isfinite(duty->duty_a));
    TEST_ASSERT_TRUE(isfinite(duty->duty_b));
    TEST_ASSERT_TRUE(isfinite(duty->duty_c));
    TEST_ASSERT_TRUE(duty->duty_a >= minimum && duty->duty_a <= maximum);
    TEST_ASSERT_TRUE(duty->duty_b >= minimum && duty->duty_b <= maximum);
    TEST_ASSERT_TRUE(duty->duty_c >= minimum && duty->duty_c <= maximum);
}

static void test_all_mod_types_duty_in_bounds(void)
{
    foc_modulation_config_t config;
    foc_alpha_beta_t voltage = {12.0f, -7.0f};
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
}

static void test_svpwm_zero_voltage_yields_midpoint(void)
{
    foc_modulation_config_t config;
    foc_alpha_beta_t zero = {0.0f, 0.0f};
    foc_phase_duty_t duty;

    config.min_duty = 0.0f;
    config.max_duty = 1.0f;
    config.type = FOC_MODULATION_TYPE_SVPWM;
    foc_modulation_run(&config, &zero, 48.0f, &duty);

    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.5f, duty.duty_a);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.5f, duty.duty_b);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.5f, duty.duty_c);
}

static void test_svpwm_nan_voltage_safe(void)
{
    foc_alpha_beta_t voltage = {NAN, 0.0f};
    foc_phase_duty_t duty;

    foc_math_svpwm(&voltage, 48.0f, 0.05f, 0.95f, &duty);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.5f, duty.duty_a);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.5f, duty.duty_b);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.5f, duty.duty_c);
}

static void test_svpwm_large_voltage_clamped(void)
{
    foc_alpha_beta_t voltage = {1000.0f, -1000.0f};
    foc_phase_duty_t duty;

    foc_math_svpwm(&voltage, 48.0f, 0.05f, 0.95f, &duty);
    check_duty_bounds(&duty, 0.05f, 0.95f);
}

static void test_svpwm_generates_saddle_wave_csv(void)
{
    const float vbus_v = 24.0f;
    const float v_ref_v = 0.45f * vbus_v;
    const unsigned int point_count = 361U;
    const float tolerance = 1.0e-5f;
    const char *csv_path = ".codex-build/host-tests/svpwm_saddle_wave.csv";
    foc_modulation_config_t sine_config;
    foc_modulation_config_t svpwm_config;
    FILE *csv = 0;
    float zero_min = 1.0f;
    float zero_max = -1.0f;
    unsigned int index;

    sine_config.type = FOC_MODULATION_TYPE_SINE_PWM;
    sine_config.min_duty = 0.0f;
    sine_config.max_duty = 1.0f;

    svpwm_config.type = FOC_MODULATION_TYPE_SVPWM;
    svpwm_config.min_duty = 0.0f;
    svpwm_config.max_duty = 1.0f;

    csv = fopen(csv_path, "w");
    TEST_ASSERT_NOT_NULL(csv);

    TEST_ASSERT_TRUE(fprintf(csv,
                             "angle_rad,alpha_v,beta_v,"
                             "sine_a,sine_b,sine_c,"
                             "svpwm_a,svpwm_b,svpwm_c,"
                             "zero_a,zero_b,zero_c\n") > 0);

    for (index = 0U; index < point_count; ++index)
    {
        float theta = FOC_TWO_PI_F * (float)index / (float)(point_count - 1U);
        foc_alpha_beta_t voltage;
        foc_phase_duty_t sine_duty;
        foc_phase_duty_t svpwm_duty;
        float sine_ab;
        float sine_bc;
        float sine_ca;
        float svpwm_ab;
        float svpwm_bc;
        float svpwm_ca;
        float zero_a;
        float zero_b;
        float zero_c;

        voltage.alpha = v_ref_v * cosf(theta);
        voltage.beta = v_ref_v * sinf(theta);

        foc_modulation_run(&sine_config, &voltage, vbus_v, &sine_duty);
        foc_modulation_run(&svpwm_config, &voltage, vbus_v, &svpwm_duty);

        check_duty_bounds(&svpwm_duty, 0.0f, 1.0f);

        sine_ab = sine_duty.duty_a - sine_duty.duty_b;
        sine_bc = sine_duty.duty_b - sine_duty.duty_c;
        sine_ca = sine_duty.duty_c - sine_duty.duty_a;
        svpwm_ab = svpwm_duty.duty_a - svpwm_duty.duty_b;
        svpwm_bc = svpwm_duty.duty_b - svpwm_duty.duty_c;
        svpwm_ca = svpwm_duty.duty_c - svpwm_duty.duty_a;

        TEST_ASSERT_FLOAT_WITHIN(tolerance, sine_ab, svpwm_ab);
        TEST_ASSERT_FLOAT_WITHIN(tolerance, sine_bc, svpwm_bc);
        TEST_ASSERT_FLOAT_WITHIN(tolerance, sine_ca, svpwm_ca);

        zero_a = svpwm_duty.duty_a - sine_duty.duty_a;
        zero_b = svpwm_duty.duty_b - sine_duty.duty_b;
        zero_c = svpwm_duty.duty_c - sine_duty.duty_c;

        TEST_ASSERT_FLOAT_WITHIN(tolerance, zero_a, zero_b);
        TEST_ASSERT_FLOAT_WITHIN(tolerance, zero_a, zero_c);

        if (zero_a < zero_min)
        {
            zero_min = zero_a;
        }

        if (zero_a > zero_max)
        {
            zero_max = zero_a;
        }

        TEST_ASSERT_TRUE(fprintf(csv,
                                 "%.9f,%.9f,%.9f,"
                                 "%.9f,%.9f,%.9f,"
                                 "%.9f,%.9f,%.9f,"
                                 "%.9f,%.9f,%.9f\n",
                                 theta,
                                 voltage.alpha,
                                 voltage.beta,
                                 sine_duty.duty_a,
                                 sine_duty.duty_b,
                                 sine_duty.duty_c,
                                 svpwm_duty.duty_a,
                                 svpwm_duty.duty_b,
                                 svpwm_duty.duty_c,
                                 zero_a,
                                 zero_b,
                                 zero_c) > 0);
    }

    TEST_ASSERT_TRUE((zero_max - zero_min) > 0.02f);
    TEST_ASSERT_EQUAL_INT(0, ferror(csv));
    TEST_ASSERT_EQUAL_INT(0, fclose(csv));
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_modulation_run_all(void)
{
    RUN_TEST(test_all_mod_types_duty_in_bounds);
    RUN_TEST(test_svpwm_zero_voltage_yields_midpoint);
    RUN_TEST(test_svpwm_nan_voltage_safe);
    RUN_TEST(test_svpwm_large_voltage_clamped);
    RUN_TEST(test_svpwm_generates_saddle_wave_csv);
}
