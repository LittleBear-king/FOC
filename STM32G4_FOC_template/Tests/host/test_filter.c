/* Unit tests: first-order low-pass filter */
#include "unity.h"
#include "common_filter.h"
#include <math.h>

static common_lpf_t lpf;

static void test_lpf_init_alpha_first_pass_through(void)
{
    common_lpf_init_alpha(&lpf, 1.0f);
    /* alpha=1.0 means no filtering — output = input instantly */
    float out = common_lpf_run(&lpf, 5.0f);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, out);
}

static void test_lpf_init_alpha_steady_state(void)
{
    common_lpf_init_alpha(&lpf, 0.1f);
    int i;
    for (i = 0; i < 200; ++i)
    {
        (void)common_lpf_run(&lpf, 10.0f);
    }
    float out = common_lpf_run(&lpf, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, out);
}

static void test_lpf_init_cutoff_first_init_with_input(void)
{
    /* cutoff 60 Hz, sample 1 ms → alpha ≈ 0.274.
     * First call initializes output = input directly (no filtering). */
    common_lpf_init_cutoff(&lpf, 60.0f, 0.001f);
    float out = common_lpf_run(&lpf, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out);
}

static void test_lpf_reset_clears_state(void)
{
    common_lpf_init_alpha(&lpf, 0.5f);
    (void)common_lpf_run(&lpf, 10.0f);
    common_lpf_reset(&lpf);
    TEST_ASSERT_FALSE(lpf.initialized);
}

static void test_lpf_alpha_clamped(void)
{
    /* alpha > 1.0 should be clamped */
    common_lpf_init_alpha(&lpf, 5.0f);
    float out = common_lpf_run(&lpf, 3.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, out);
}

static void test_lpf_nan_propagates(void)
{
    /* TODO: NaN protection not yet implemented in common_lpf.
     * Currently NaN input produces NaN output — document this behavior. */
    common_lpf_init_alpha(&lpf, 0.5f);
    (void)common_lpf_run(&lpf, 1.0f);  /* seed */
    float out = common_lpf_run(&lpf, NAN);
    TEST_ASSERT_TRUE(isnan(out));
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_filter_run_all(void)
{
    RUN_TEST(test_lpf_init_alpha_first_pass_through);
    RUN_TEST(test_lpf_init_alpha_steady_state);
    RUN_TEST(test_lpf_init_cutoff_first_init_with_input);
    RUN_TEST(test_lpf_reset_clears_state);
    RUN_TEST(test_lpf_alpha_clamped);
    RUN_TEST(test_lpf_nan_propagates);
}
