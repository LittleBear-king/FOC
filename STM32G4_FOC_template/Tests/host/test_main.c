/* Unity test runner — runs all FOC test suites
 *
 * To add a new test file:
 *   1. Declare its void test_xxx_run_all(void) function
 *   2. Call it from main()
 */
#include "unity.h"
#include <stdio.h>

/* ── suite declarations ─────────────────────────────────────────── */

extern void test_math_run_all(void);
extern void test_pi_run_all(void);
extern void test_modulation_run_all(void);
extern void test_current_sense_run_all(void);
extern void test_identification_run_all(void);
extern void test_start_sequence_run_all(void);
extern void test_safety_run_all(void);
extern void test_filter_run_all(void);
extern void test_perf_run_all(void);
extern void test_trajectory_run_all(void);
extern void test_torque_run_all(void);
extern void test_observer_stub_run_all(void);
extern void test_encoder_run_all(void);
extern void test_hall_run_all(void);
extern void test_flash_params_run_all(void);
extern void test_observer_smo_run_all(void);
extern void test_observer_hfi_run_all(void);
extern void test_canopen_run_all(void);

/* ── smoke test (verifies Unity itself works) ───────────────────── */

static void test_unity_smoke(void)
{
    TEST_ASSERT_TRUE(1 == 1);
    TEST_ASSERT_FALSE(0 == 1);
    TEST_ASSERT_EQUAL_INT(42, 42);
    TEST_ASSERT_EQUAL_FLOAT(3.14f, 3.14f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, 1.0005f);
    TEST_ASSERT_NULL(NULL);
    TEST_ASSERT_NOT_NULL((void *)0x1000);
    TEST_ASSERT_EQUAL_STRING("hello", "hello");
}

/* ── runner ─────────────────────────────────────────────────────── */

int main(void)
{
    UnityBegin("test_main.c");

    RUN_TEST(test_unity_smoke);

    test_math_run_all();
    test_pi_run_all();
    test_modulation_run_all();
    test_current_sense_run_all();
    test_identification_run_all();
    test_start_sequence_run_all();
    test_safety_run_all();
    test_filter_run_all();
    test_perf_run_all();
    test_trajectory_run_all();
    test_torque_run_all();
    test_observer_stub_run_all();
    test_encoder_run_all();
    test_hall_run_all();
    test_flash_params_run_all();
    test_observer_smo_run_all();
    test_observer_hfi_run_all();
    test_canopen_run_all();

    return UnityEnd();
}
