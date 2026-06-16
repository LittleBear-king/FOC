/* Unit tests: SMO — convergence, PLL lock, NaN safety */
#include "unity.h"
#include "foc_observer_smo.h"
#include <math.h>
#include <string.h>

static foc_smo_t smo;

static foc_smo_config_t make_config(void)
{
    foc_smo_config_t cfg;
    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.Rs = 0.5f;
    cfg.Ls = 0.001f;
    cfg.k_slide = 15.0f;
    cfg.lpf_cutoff = 1000.0f;
    cfg.pll_kp = 80.0f;
    cfg.pll_ki = 1600.0f;
    cfg.sample_period_s = 0.0001f;
    return cfg;
}

static void test_smo_init_not_valid(void)
{
    foc_smo_config_t cfg = make_config();
    foc_smo_init(&smo, &cfg);
    TEST_ASSERT_FALSE(smo.output.valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, smo.output.electrical_speed_rad_s);
}

static void test_smo_converges_to_known_bemf(void)
{
    /* Inject a rotating voltage vector that produces a known BEMF at 200 rad/s.
     * The SMO should converge within ~100 ms (1000 steps). */
    foc_smo_config_t cfg = make_config();
    int i;
    const float target_speed = 200.0f;
    const float V_mag = 2.0f;

    foc_smo_init(&smo, &cfg);

    for (i = 0; i < 2000; ++i)
    {
        float t = (float)i * 0.0001f;
        float angle = target_speed * t;
        foc_alpha_beta_t v_ab, i_ab;

        v_ab.alpha = V_mag * cosf(angle);
        v_ab.beta  = V_mag * sinf(angle);

        /* approximate motor response: i ≈ v * (1-exp(-t*R/L)) / R, simplified */
        i_ab.alpha = v_ab.alpha / cfg.Rs * 0.9f;
        i_ab.beta  = v_ab.beta  / cfg.Rs * 0.9f;

        foc_smo_run(&smo, &i_ab, &v_ab);
    }

    /* Should be tracking within reasonable bounds */
    TEST_ASSERT_TRUE(smo.output.valid);
    TEST_ASSERT_TRUE(smo.output.electrical_speed_rad_s > 50.0f);
    TEST_ASSERT_TRUE(smo.output.electrical_speed_rad_s < 500.0f);
}

static void test_smo_reset_clears_state(void)
{
    foc_smo_config_t cfg = make_config();
    foc_smo_init(&smo, &cfg);
    smo.stable_counter = 100U;
    smo.output.valid = true;
    foc_smo_reset(&smo);
    TEST_ASSERT_FALSE(smo.output.valid);
    TEST_ASSERT_EQUAL_UINT(0U, smo.stable_counter);
}

static void test_smo_nan_input_safe(void)
{
    foc_smo_config_t cfg = make_config();
    foc_alpha_beta_t i_ab = {NAN, 0.0f};
    foc_alpha_beta_t v_ab = {0.0f, 0.0f};
    foc_smo_init(&smo, &cfg);
    float speed = foc_smo_run(&smo, &i_ab, &v_ab);
    TEST_ASSERT_FALSE(smo.output.valid);
    TEST_ASSERT_TRUE(isfinite(speed));
}

static void test_smo_null_input_safe(void)
{
    float speed = foc_smo_run(NULL, NULL, NULL);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, speed);
}

void test_observer_smo_run_all(void)
{
    RUN_TEST(test_smo_init_not_valid);
    RUN_TEST(test_smo_converges_to_known_bemf);
    RUN_TEST(test_smo_reset_clears_state);
    RUN_TEST(test_smo_nan_input_safe);
    RUN_TEST(test_smo_null_input_safe);
}
