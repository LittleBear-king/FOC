/* Unit tests: torque strategy — Id=0, MTPA, field weakening, current circle */
#include "unity.h"
#include "foc_torque.h"
#include "foc_types.h"
#include <math.h>
#include <string.h>

static foc_torque_config_t make_config(foc_torque_strategy_t strategy)
{
    foc_torque_config_t config;
    (void)memset(&config, 0, sizeof(config));
    config.strategy = strategy;
    config.motor.pole_pairs = 7.0f;
    config.motor.phase_resistance_ohm = 0.5f;
    config.motor.ld_h = 0.001f;
    config.motor.lq_h = 0.0012f;
    config.motor.pm_flux_linkage_wb = 0.01f;
    config.limits.max_iq_current_a = 5.0f;
    config.limits.field_weakening_current_a = 3.0f;
    config.limits.max_phase_current_a = 8.0f;
    config.limits.base_electrical_speed_rad_s = 500.0f;
    return config;
}

static void test_iq_only_strategy(void)
{
    foc_torque_config_t config = make_config(FOC_TORQUE_STRATEGY_IQ_ONLY);
    foc_dq_t ref;

    foc_torque_build_current_ref(&config, 3.0f, 100.0f, &ref);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, ref.d);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, ref.q);
}

static void test_iq_clamped_to_max(void)
{
    foc_torque_config_t config = make_config(FOC_TORQUE_STRATEGY_IQ_ONLY);
    foc_dq_t ref;

    foc_torque_build_current_ref(&config, 10.0f, 100.0f, &ref);
    TEST_ASSERT_TRUE(ref.q <= config.limits.max_iq_current_a + 0.001f);
}

static void test_mtpa_produces_negative_id(void)
{
    foc_torque_config_t config = make_config(FOC_TORQUE_STRATEGY_MTPA);
    foc_dq_t ref;

    foc_torque_build_current_ref(&config, 4.0f, 200.0f, &ref);
    /* MTPA for salient PMSM: Id < 0 (reluctance torque) */
    TEST_ASSERT_TRUE(ref.d <= 0.0f);
    /* total current must not exceed limit */
    float total = sqrtf(ref.d * ref.d + ref.q * ref.q);
    TEST_ASSERT_TRUE(total <= config.limits.max_phase_current_a + 0.001f);
}

static void test_fw_produces_negative_id(void)
{
    foc_torque_config_t config = make_config(FOC_TORQUE_STRATEGY_FIELD_WEAKENING);
    foc_dq_t ref;

    /* high speed should trigger field weakening */
    foc_torque_build_current_ref(&config, 2.0f, 3000.0f, &ref);
    TEST_ASSERT_TRUE(ref.d < 0.0f);
}

static void test_total_current_circle_respected(void)
{
    foc_torque_config_t config = make_config(FOC_TORQUE_STRATEGY_MTPA_FW);
    foc_dq_t ref;

    foc_torque_build_current_ref(&config, 10.0f, 3000.0f, &ref);
    float total = sqrtf(ref.d * ref.d + ref.q * ref.q);
    TEST_ASSERT_TRUE(total <= config.limits.max_phase_current_a + 0.001f);
}

static void test_nan_input_propagates(void)
{
    /* TODO: NaN protection not yet implemented in foc_torque.
     * Currently NaN input produces NaN output — document this behavior. */
    foc_torque_config_t config = make_config(FOC_TORQUE_STRATEGY_MTPA);
    foc_dq_t ref;

    foc_torque_build_current_ref(&config, NAN, 100.0f, &ref);
    TEST_ASSERT_TRUE(isnan(ref.d));
    TEST_ASSERT_TRUE(isnan(ref.q));
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_torque_run_all(void)
{
    RUN_TEST(test_iq_only_strategy);
    RUN_TEST(test_iq_clamped_to_max);
    RUN_TEST(test_mtpa_produces_negative_id);
    RUN_TEST(test_fw_produces_negative_id);
    RUN_TEST(test_total_current_circle_respected);
    RUN_TEST(test_nan_input_propagates);
}
