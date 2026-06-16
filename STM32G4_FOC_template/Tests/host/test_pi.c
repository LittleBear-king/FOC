/* Unit tests: PI controller — proportional, integral, anti-windup, clamping */
#include "unity.h"
#include "common_pi.h"
#include <math.h>

static void test_pi_basic_p(void)
{
    common_pi_t pi;
    float output;

    common_pi_init(&pi, 2.0f, 10.0f, 20.0f, 5.0f);
    output = common_pi_run(&pi, 1.0f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 3.0f, output);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 1.0f, pi.integral);
}

static void test_pi_output_clamp_upper(void)
{
    common_pi_t pi;
    float output;
    int i;

    common_pi_init(&pi, 2.0f, 10.0f, 20.0f, 5.0f);
    common_pi_reset(&pi);
    for (i = 0; i < 20; ++i)
    {
        output = common_pi_run(&pi, 10.0f, 0.1f);
        TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 5.0f, output);
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.0f, pi.integral);
}

static void test_pi_integral_decay(void)
{
    common_pi_t pi;
    float output;
    int i;

    common_pi_init(&pi, 2.0f, 10.0f, 20.0f, 5.0f);
    pi.integral = 8.0f;
    output = common_pi_run(&pi, -1.0f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 5.0f, output);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 7.0f, pi.integral);

    for (i = 0; i < 8; ++i)
    {
        output = common_pi_run(&pi, -1.0f, 0.1f);
    }
    TEST_ASSERT_TRUE(output < 5.0f);
    TEST_ASSERT_TRUE(pi.integral < 7.0f);
}

static void test_pi_reset(void)
{
    common_pi_t pi;

    common_pi_init(&pi, 1.0f, 5.0f, 10.0f, -10.0f);
    common_pi_run(&pi, 2.0f, 0.01f);
    common_pi_reset(&pi);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-9f, 0.0f, pi.integral);
}

static void test_pi_zero_gain(void)
{
    common_pi_t pi;
    float output;

    common_pi_init(&pi, 0.0f, 0.0f, 100.0f, -100.0f);
    output = common_pi_run(&pi, 5.0f, 0.1f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, output);
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_pi_run_all(void)
{
    RUN_TEST(test_pi_basic_p);
    RUN_TEST(test_pi_output_clamp_upper);
    RUN_TEST(test_pi_integral_decay);
    RUN_TEST(test_pi_reset);
    RUN_TEST(test_pi_zero_gain);
}
