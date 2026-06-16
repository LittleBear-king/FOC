/* Unit tests: speed/position trajectory — ramp, trapezoid, direct */
#include "unity.h"
#include "foc_trajectory.h"
#include "foc_types.h"
#include <math.h>

static foc_trajectory_t traj;

static void test_ramp_rising(void)
{
    foc_trajectory_init(&traj, FOC_TRAJECTORY_TYPE_RAMP, 0.0f, 10.0f, 5.0f);
    float out = foc_trajectory_step_velocity(&traj, 20.0f, 0.1f);
    /* rise 10/s * 0.1s = 1.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, out);
}

static void test_ramp_falling(void)
{
    foc_trajectory_init(&traj, FOC_TRAJECTORY_TYPE_RAMP, 20.0f, 10.0f, 5.0f);
    float out = foc_trajectory_step_velocity(&traj, 0.0f, 0.1f);
    /* fall 5/s * 0.1s = 0.5 from 20 → 19.5 */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 19.5f, out);
}

static void test_ramp_stops_at_target(void)
{
    foc_trajectory_init(&traj, FOC_TRAJECTORY_TYPE_RAMP, 0.0f, 10.0f, 10.0f);
    int i;
    float out;
    for (i = 0; i < 200; ++i)
    {
        out = foc_trajectory_step_velocity(&traj, 5.0f, 0.1f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, out);
}

static void test_direct_passthrough(void)
{
    foc_trajectory_init(&traj, FOC_TRAJECTORY_TYPE_DIRECT, 100.0f, 1.0f, 1.0f);
    float out = foc_trajectory_step_velocity(&traj, 42.0f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 42.0f, out);
}

static void test_reset_sets_value(void)
{
    foc_trajectory_init(&traj, FOC_TRAJECTORY_TYPE_RAMP, 50.0f, 10.0f, 10.0f);
    foc_trajectory_reset(&traj, 30.0f);
    float out = foc_trajectory_step_velocity(&traj, 30.0f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 30.0f, out);
}

static void test_trapezoid_position_profile(void)
{
    foc_trajectory_init(&traj, FOC_TRAJECTORY_TYPE_TRAPEZOID, 0.0f, 1.0f, 1.0f);
    foc_trajectory_configure_trapezoid(&traj, 5.0f, 10.0f, 10.0f);
    float pos = foc_trajectory_step_position(&traj, 10.0f, 0.01f);
    /* should have moved toward target */
    TEST_ASSERT_TRUE(pos > 0.0f);
    TEST_ASSERT_TRUE(pos <= 10.0f);
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_trajectory_run_all(void)
{
    RUN_TEST(test_ramp_rising);
    RUN_TEST(test_ramp_falling);
    RUN_TEST(test_ramp_stops_at_target);
    RUN_TEST(test_direct_passthrough);
    RUN_TEST(test_reset_sets_value);
    RUN_TEST(test_trapezoid_position_profile);
}
