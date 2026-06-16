/* Unit tests: common_math + foc_math — angle wrap, Clarke, Park, inverse Park */
#include "unity.h"
#include "common_math.h"
#include "foc_math.h"
#include <math.h>

/* ── angle wrap ─────────────────────────────────────────────────── */

static void test_angle_wrap_pm_pi_large(void)
{
    float result = common_math_wrap_pm_pi(1000000.0f);
    TEST_ASSERT_TRUE(isfinite(result));
    TEST_ASSERT_TRUE(result >= -FOC_PI_F && result <= FOC_PI_F);
}

static void test_angle_wrap_0_2pi_conversion(void)
{
    float result = common_math_wrap_0_2pi(-FOC_PI_F / 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f, 1.5f * FOC_PI_F, result);
}

static void test_angle_wrap_inf(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, common_math_wrap_pm_pi(INFINITY));
}

static void test_angle_wrap_nan(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, common_math_wrap_0_2pi(NAN));
}

/* ── Clarke transform ───────────────────────────────────────────── */

static void test_clarke_symmetric(void)
{
    foc_abc_t abc = {3.0f, -1.0f, -2.0f};
    foc_alpha_beta_t clarke;

    foc_math_clarke_from_abc(&abc, &clarke);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 3.0f, clarke.alpha);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, FOC_ONE_BY_SQRT3_F, clarke.beta);
}

/* ── Park ↔ inverse Park round-trip ─────────────────────────────── */

static const float g_park_angles[] = {-3.0f, -1.2f, 0.0f, 0.7f, 2.8f};
static const int   g_park_num_angles = 5;

static const foc_alpha_beta_t g_park_vectors[] = {
    {1.0f, 0.0f},
    {-2.5f, 3.25f},
    {0.125f, -4.0f}
};
static const int g_park_num_vectors = 3;

static void test_park_inverse_roundtrip(void)
{
    int ai, vi;

    for (ai = 0; ai < g_park_num_angles; ++ai)
    {
        for (vi = 0; vi < g_park_num_vectors; ++vi)
        {
            foc_dq_t dq;
            foc_alpha_beta_t restored;

            foc_math_park(&g_park_vectors[vi], g_park_angles[ai], &dq);
            foc_math_inverse_park(&dq, g_park_angles[ai], &restored);

            TEST_ASSERT_FLOAT_WITHIN(2.0e-6f,
                g_park_vectors[vi].alpha, restored.alpha);
            TEST_ASSERT_FLOAT_WITHIN(2.0e-6f,
                g_park_vectors[vi].beta, restored.beta);
        }
    }
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_math_run_all(void)
{
    RUN_TEST(test_angle_wrap_pm_pi_large);
    RUN_TEST(test_angle_wrap_0_2pi_conversion);
    RUN_TEST(test_angle_wrap_inf);
    RUN_TEST(test_angle_wrap_nan);
    RUN_TEST(test_clarke_symmetric);
    RUN_TEST(test_park_inverse_roundtrip);
}
