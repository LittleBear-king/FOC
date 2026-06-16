/* Unit tests: generic performance timing helpers */
#include "unity.h"
#include "common_perf.h"

#include <stdint.h>

static uint32_t fake_counter;

static uint32_t fake_read_counter(void *user_data)
{
    return *(uint32_t *)user_data;
}

static void test_perf_timer_measures_elapsed_ticks_and_us(void)
{
    common_perf_clock_t clock = {
        fake_read_counter,
        &fake_counter,
        1000000U
    };
    common_perf_timer_t timer;

    fake_counter = 100U;
    common_perf_timer_init(&timer, &clock);

    TEST_ASSERT_TRUE(common_perf_timer_is_valid(&timer));
    TEST_ASSERT_TRUE(common_perf_timer_start(&timer));

    fake_counter = 350U;
    TEST_ASSERT_TRUE(common_perf_timer_stop(&timer));

    TEST_ASSERT_FALSE(common_perf_timer_is_running(&timer));
    TEST_ASSERT_EQUAL_UINT(250U, common_perf_timer_elapsed_ticks(&timer));
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             250.0f,
                             common_perf_timer_elapsed_us(&timer));
}

static void test_perf_timer_handles_uint32_counter_wrap(void)
{
    common_perf_clock_t clock = {
        fake_read_counter,
        &fake_counter,
        1000000U
    };
    common_perf_timer_t timer;

    fake_counter = 0xFFFFFFF0U;
    common_perf_timer_init(&timer, &clock);
    TEST_ASSERT_TRUE(common_perf_timer_start(&timer));

    fake_counter = 0x00000010U;
    TEST_ASSERT_TRUE(common_perf_timer_stop(&timer));

    TEST_ASSERT_EQUAL_UINT(32U, common_perf_timer_elapsed_ticks(&timer));
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             32.0f,
                             common_perf_timer_elapsed_us(&timer));
}

static void test_perf_ticks_to_us_uses_clock_frequency(void)
{
    common_perf_clock_t clock = {
        fake_read_counter,
        &fake_counter,
        2000000U
    };

    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             250.0f,
                             common_perf_ticks_to_us(&clock, 500U));
}

static void test_perf_rejects_invalid_clock(void)
{
    common_perf_clock_t missing_reader = {
        0,
        &fake_counter,
        1000000U
    };
    common_perf_clock_t missing_frequency = {
        fake_read_counter,
        &fake_counter,
        0U
    };
    common_perf_timer_t timer;

    TEST_ASSERT_FALSE(common_perf_clock_is_valid(&missing_reader));
    TEST_ASSERT_FALSE(common_perf_clock_is_valid(&missing_frequency));

    common_perf_timer_init(&timer, &missing_reader);
    TEST_ASSERT_FALSE(common_perf_timer_is_valid(&timer));
    TEST_ASSERT_FALSE(common_perf_timer_start(&timer));
    TEST_ASSERT_FALSE(common_perf_timer_stop(&timer));
    TEST_ASSERT_EQUAL_UINT(0U, common_perf_timer_elapsed_ticks(&timer));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, common_perf_timer_elapsed_us(&timer));
}

static void test_perf_stop_without_start_fails(void)
{
    common_perf_clock_t clock = {
        fake_read_counter,
        &fake_counter,
        1000000U
    };
    common_perf_timer_t timer;

    fake_counter = 10U;
    common_perf_timer_init(&timer, &clock);

    TEST_ASSERT_FALSE(common_perf_timer_stop(&timer));
    TEST_ASSERT_EQUAL_UINT(0U, common_perf_timer_elapsed_ticks(&timer));
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             0.0f,
                             common_perf_timer_elapsed_us(&timer));
}

void test_perf_run_all(void)
{
    RUN_TEST(test_perf_timer_measures_elapsed_ticks_and_us);
    RUN_TEST(test_perf_timer_handles_uint32_counter_wrap);
    RUN_TEST(test_perf_ticks_to_us_uses_clock_frequency);
    RUN_TEST(test_perf_rejects_invalid_clock);
    RUN_TEST(test_perf_stop_without_start_fails);
}
