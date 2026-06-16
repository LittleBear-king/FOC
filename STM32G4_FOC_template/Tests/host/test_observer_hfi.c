/* Unit tests: HFI — injection, BPF, demodulation, PLL */
#include "unity.h"
#include "foc_observer_hfi.h"
#include <math.h>
#include <string.h>

static foc_hfi_t hfi;

static foc_hfi_config_t make_config(void)
{
    foc_hfi_config_t cfg;
    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.voltage_v = 5.0f;
    cfg.frequency_hz = 1000.0f;
    cfg.bpf_center_hz = 1000.0f;
    cfg.bpf_bandwidth_hz = 200.0f;
    cfg.pll_kp = 50.0f;
    cfg.pll_ki = 500.0f;
    cfg.sample_period_s = 0.0001f;
    cfg.saliency_ratio = 0.3f;
    return cfg;
}

static void test_hfi_init_not_valid(void)
{
    foc_hfi_config_t cfg = make_config();
    foc_hfi_init(&hfi, &cfg);
    TEST_ASSERT_FALSE(hfi.output.valid);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, foc_hfi_get_injection_voltage(&hfi));
}

static void test_hfi_demod_with_saliency(void)
{
    /* Feed dq currents with a known HF q-axis ripple that encodes
     * a position error of ~0.1 rad. The demod should produce non-zero output. */
    foc_hfi_config_t cfg = make_config();
    foc_dq_t i_dq;
    foc_alpha_beta_t i_ab = {0.0f, 0.0f};
    int i;

    foc_hfi_init(&hfi, &cfg);

    for (i = 0; i < 500; ++i)
    {
        /* synthesize q-axis ripple at injection frequency with amplitude ∝ position error */
        float t = (float)i * 0.0001f;
        i_dq.d = 0.5f;
        i_dq.q = 0.1f * sinf(6.2831853f * 1000.0f * t);  /* HF ripple */

        foc_hfi_run(&hfi, &i_ab, &i_dq, 0.0f);
    }

    /* After filtering, demod should be non-zero */
    TEST_ASSERT_TRUE(fabsf(hfi.demod) > 0.0f || hfi.stable_counter > 0U);
}

static void test_hfi_reset_clears(void)
{
    foc_hfi_config_t cfg = make_config();
    foc_hfi_init(&hfi, &cfg);
    hfi.stable_counter = 100U;
    hfi.output.valid = true;
    foc_hfi_reset(&hfi);
    TEST_ASSERT_FALSE(hfi.output.valid);
}

static void test_hfi_nan_safe(void)
{
    foc_hfi_config_t cfg = make_config();
    foc_dq_t i_dq = {NAN, 0.0f};
    foc_alpha_beta_t i_ab = {0.0f, 0.0f};
    foc_hfi_init(&hfi, &cfg);
    float speed = foc_hfi_run(&hfi, &i_ab, &i_dq, 0.0f);
    TEST_ASSERT_FALSE(hfi.output.valid);
    TEST_ASSERT_TRUE(isfinite(speed));
}

void test_observer_hfi_run_all(void)
{
    RUN_TEST(test_hfi_init_not_valid);
    RUN_TEST(test_hfi_demod_with_saliency);
    RUN_TEST(test_hfi_reset_clears);
    RUN_TEST(test_hfi_nan_safe);
}
