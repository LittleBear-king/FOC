/* Unit tests: DWT performance timing helpers */
#include "unity.h"
#include "common_perf.h"

#include "stm32g4xx.h"

DWT_Type g_test_dwt;
CoreDebug_Type g_test_core_debug;
uint32_t SystemCoreClock;

static void test_perf_init_enables_and_resets_dwt(void)
{
    g_test_core_debug.DEMCR = 0U;
    g_test_dwt.CTRL = 0U;
    g_test_dwt.CYCCNT = 123U;

    common_perf_init();

    TEST_ASSERT_BITS_HIGH(CoreDebug_DEMCR_TRCENA_Msk,
                          g_test_core_debug.DEMCR);
    TEST_ASSERT_BITS_HIGH(DWT_CTRL_CYCCNTENA_Msk, g_test_dwt.CTRL);
    TEST_ASSERT_EQUAL_UINT(0U, g_test_dwt.CYCCNT);
}

static void test_perf_now_reads_dwt_cycle_counter(void)
{
    g_test_dwt.CYCCNT = 1234U;

    TEST_ASSERT_EQUAL_UINT(1234U, common_perf_now());
}

static void test_perf_elapsed_since_handles_uint32_counter_wrap(void)
{
    g_test_dwt.CYCCNT = 0x00000010U;

    TEST_ASSERT_EQUAL_UINT(32U,
                           common_perf_elapsed_since(0xFFFFFFF0U));
}

static void test_perf_loop_tracks_period_execution_and_limits(void)
{
    common_perf_loop_t loop;

    g_test_dwt.CYCCNT = 100U;
    common_perf_loop_init(&loop, 50U, 80U);

    TEST_ASSERT_TRUE(common_perf_loop_begin(&loop));

    g_test_dwt.CYCCNT = 130U;
    TEST_ASSERT_TRUE(common_perf_loop_end(&loop));
    TEST_ASSERT_EQUAL_UINT(30U, loop.last_execution_ticks);
    TEST_ASSERT_EQUAL_UINT(30U, loop.max_execution_ticks);
    TEST_ASSERT_EQUAL_UINT(0U, loop.last_period_ticks);
    TEST_ASSERT_FALSE(loop.execution_limit_exceeded);
    TEST_ASSERT_FALSE(loop.period_limit_exceeded);

    g_test_dwt.CYCCNT = 170U;
    TEST_ASSERT_TRUE(common_perf_loop_begin(&loop));
    TEST_ASSERT_EQUAL_UINT(70U, loop.last_period_ticks);
    TEST_ASSERT_EQUAL_UINT(70U, loop.max_period_ticks);

    g_test_dwt.CYCCNT = 230U;
    TEST_ASSERT_FALSE(common_perf_loop_end(&loop));
    TEST_ASSERT_EQUAL_UINT(60U, loop.last_execution_ticks);
    TEST_ASSERT_EQUAL_UINT(60U, loop.max_execution_ticks);
    TEST_ASSERT_TRUE(loop.execution_limit_exceeded);
    TEST_ASSERT_FALSE(loop.period_limit_exceeded);

    g_test_dwt.CYCCNT = 300U;
    TEST_ASSERT_FALSE(common_perf_loop_begin(&loop));
    TEST_ASSERT_EQUAL_UINT(130U, loop.last_period_ticks);
    TEST_ASSERT_EQUAL_UINT(130U, loop.max_period_ticks);
    TEST_ASSERT_FALSE(loop.execution_limit_exceeded);
    TEST_ASSERT_TRUE(loop.period_limit_exceeded);
}

static void test_perf_loop_instances_are_independent(void)
{
    common_perf_loop_t loop_a;
    common_perf_loop_t loop_b;

    common_perf_loop_init(&loop_a, 0U, 0U);
    common_perf_loop_init(&loop_b, 0U, 0U);

    g_test_dwt.CYCCNT = 10U;
    TEST_ASSERT_TRUE(common_perf_loop_begin(&loop_a));
    g_test_dwt.CYCCNT = 25U;
    TEST_ASSERT_TRUE(common_perf_loop_begin(&loop_b));
    g_test_dwt.CYCCNT = 45U;
    TEST_ASSERT_TRUE(common_perf_loop_end(&loop_b));
    g_test_dwt.CYCCNT = 70U;
    TEST_ASSERT_TRUE(common_perf_loop_end(&loop_a));

    TEST_ASSERT_EQUAL_UINT(60U, loop_a.last_execution_ticks);
    TEST_ASSERT_EQUAL_UINT(20U, loop_b.last_execution_ticks);
    TEST_ASSERT_EQUAL_UINT(0U, loop_a.last_period_ticks);
    TEST_ASSERT_EQUAL_UINT(0U, loop_b.last_period_ticks);
}

void test_perf_run_all(void)
{
    RUN_TEST(test_perf_init_enables_and_resets_dwt);
    RUN_TEST(test_perf_now_reads_dwt_cycle_counter);
    RUN_TEST(test_perf_elapsed_since_handles_uint32_counter_wrap);
    RUN_TEST(test_perf_loop_tracks_period_execution_and_limits);
    RUN_TEST(test_perf_loop_instances_are_independent);
}
