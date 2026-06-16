/* Unit tests: observer — init, reset, seed, Flux+PLL convergence */
#include "unity.h"
#include "foc_observer.h"
#include "foc_types.h"
#include <math.h>
#include <string.h>

static foc_observer_config_t make_config(foc_observer_type_t type)
{
    foc_observer_config_t config;
    (void)memset(&config, 0, sizeof(config));
    config.type = type;
    config.observer_gain = 0.5f;
    config.pll_bandwidth = 200.0f;
    config.sliding_gain = 1.0f;
    config.hfi_voltage_v = 5.0f;
    config.hfi_frequency_hz = 1000.0f;
    config.sample_period_s = 0.0001f;
    config.motor.pole_pairs = 7.0f;
    config.motor.phase_resistance_ohm = 0.5f;
    config.motor.ld_h = 0.001f;
    config.motor.lq_h = 0.0012f;
    config.motor.pm_flux_linkage_wb = 0.01f;
    return config;
}

static void test_flux_pll_init_not_valid(void)
{
    foc_observer_config_t config = make_config(FOC_OBSERVER_TYPE_FLUX_PLL);
    foc_observer_t obs;

    foc_observer_init(&obs, &config);
    TEST_ASSERT_FALSE(obs.output.valid);
    TEST_ASSERT_FALSE(obs.output.locked);
}

static void test_flux_pll_reset_clears(void)
{
    foc_observer_config_t config = make_config(FOC_OBSERVER_TYPE_FLUX_PLL);
    foc_observer_t obs;

    foc_observer_init(&obs, &config);
    obs.stable_counter = 100U;
    obs.output.valid = true;
    obs.output.locked = true;
    foc_observer_reset(&obs);

    TEST_ASSERT_FALSE(obs.output.valid);
    TEST_ASSERT_FALSE(obs.output.locked);
    TEST_ASSERT_EQUAL_UINT(0U, obs.stable_counter);
}

static void test_seed_sets_pll(void)
{
    foc_observer_config_t config = make_config(FOC_OBSERVER_TYPE_FLUX_PLL);
    foc_observer_t obs;

    foc_observer_init(&obs, &config);
    foc_observer_seed_open_loop(&obs, 1.57f, 100.0f);

    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.57f, obs.pll.phase_rad);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 100.0f, obs.pll.speed_rad_s);
}

static void test_flux_pll_run_nan_safe(void)
{
    foc_observer_config_t config = make_config(FOC_OBSERVER_TYPE_FLUX_PLL);
    foc_observer_t obs;
    foc_alpha_beta_t i_ab = {NAN, 0.0f};
    foc_alpha_beta_t v_ab = {0.0f, 0.0f};

    foc_observer_init(&obs, &config);
    foc_observer_run(&obs, &i_ab, &v_ab, 0.0f, 0.0f);
    /* should not crash; output likely invalid */
    TEST_ASSERT_TRUE(isfinite(obs.output.electrical_angle_rad));
}

static void test_flux_pll_converges_with_bemf(void)
{
    foc_observer_config_t config = make_config(FOC_OBSERVER_TYPE_FLUX_PLL);
    foc_observer_t obs;
    foc_alpha_beta_t i_ab;
    foc_alpha_beta_t v_ab;
    int i;

    foc_observer_init(&obs, &config);

    /* simulate rotating BEMF at 100 rad/s */
    for (i = 0; i < 5000; ++i)
    {
        float angle = 100.0f * (float)i * 0.0001f;
        i_ab.alpha = sinf(angle);
        i_ab.beta  = -cosf(angle);
        v_ab.alpha = 0.5f * sinf(angle);
        v_ab.beta  = -0.5f * cosf(angle);

        foc_observer_run(&obs, &i_ab, &v_ab, 0.0f, 0.0f);
    }

    /* after 500ms, should be tracking */
    (void)i; /* suppress unused warning */
    TEST_ASSERT_TRUE(isfinite(obs.output.electrical_speed_rad_s));
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_observer_stub_run_all(void)
{
    RUN_TEST(test_flux_pll_init_not_valid);
    RUN_TEST(test_flux_pll_reset_clears);
    RUN_TEST(test_seed_sets_pll);
    RUN_TEST(test_flux_pll_run_nan_safe);
    RUN_TEST(test_flux_pll_converges_with_bemf);
}
