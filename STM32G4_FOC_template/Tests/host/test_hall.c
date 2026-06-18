#include "unity.h"

#include "common_math.h"
#include "foc_hall.h"

#include <string.h>

static foc_hall_config_t make_hall_config(void)
{
    foc_hall_config_t cfg;
    uint32_t index = 0U;

    (void)memset(&cfg, 0, sizeof(cfg));
    for (index = 0U; index < 8U; ++index)
    {
        cfg.sector_by_state[index] = -1;
    }

    cfg.sector_by_state[0x05U] = 0;
    cfg.sector_by_state[0x04U] = 1;
    cfg.sector_by_state[0x06U] = 2;
    cfg.sector_by_state[0x02U] = 3;
    cfg.sector_by_state[0x03U] = 4;
    cfg.sector_by_state[0x01U] = 5;
    cfg.electrical_offset_rad = 0.0f;
    cfg.edge_timeout_ms = 100U;
    return cfg;
}

static void test_hall_interpolates_between_edges(void)
{
    foc_hall_t hall;
    foc_hall_config_t cfg = make_hall_config();
    foc_electrical_angle_feedback_t feedback;

    foc_hall_init(&hall, &cfg);
    foc_hall_set_initial_state(&hall, 0x05U);
    TEST_ASSERT_TRUE(foc_hall_on_edge(&hall, 0x04U, 0.010f));

    TEST_ASSERT_TRUE(foc_hall_get_feedback_elapsed_s(&hall, 0.005f, &feedback));
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             (COMMON_PI_F / 3.0f) + (COMMON_PI_F / 6.0f),
                             feedback.electrical_angle_rad);
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             (COMMON_PI_F / 3.0f) / 0.010f,
                             feedback.electrical_speed_rad_s);
}

static void test_hall_interpolation_clamps_to_next_sector(void)
{
    foc_hall_t hall;
    foc_hall_config_t cfg = make_hall_config();
    foc_electrical_angle_feedback_t feedback;

    foc_hall_init(&hall, &cfg);
    foc_hall_set_initial_state(&hall, 0x05U);
    TEST_ASSERT_TRUE(foc_hall_on_edge(&hall, 0x04U, 0.010f));

    TEST_ASSERT_TRUE(foc_hall_get_feedback_elapsed_s(&hall, 0.020f, &feedback));
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             (2.0f * COMMON_PI_F / 3.0f),
                             feedback.electrical_angle_rad);
}

static void test_hall_interpolates_with_sub_ms_elapsed_time(void)
{
    foc_hall_t hall;
    foc_hall_config_t cfg = make_hall_config();
    foc_electrical_angle_feedback_t feedback;

    foc_hall_init(&hall, &cfg);
    foc_hall_set_initial_state(&hall, 0x05U);
    TEST_ASSERT_TRUE(foc_hall_on_edge(&hall, 0x04U, 0.010f));

    TEST_ASSERT_TRUE(foc_hall_get_feedback_elapsed_s(&hall, 0.0005f, &feedback));
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             (COMMON_PI_F / 3.0f) + (COMMON_PI_F / 60.0f),
                             feedback.electrical_angle_rad);
}

static void test_hall_records_valid_forward_sequence(void)
{
    foc_hall_t hall;
    foc_hall_config_t cfg = make_hall_config();
    foc_electrical_angle_feedback_t feedback;

    foc_hall_init(&hall, &cfg);
    foc_hall_set_initial_state(&hall, 0x05U);

    TEST_ASSERT_TRUE(foc_hall_on_edge(&hall, 0x04U, 0.010f));
    TEST_ASSERT_TRUE(hall.transition_valid);
    TEST_ASSERT_EQUAL_INT(1, hall.transition_direction);
    TEST_ASSERT_EQUAL_UINT(0x05U, hall.previous_state);
    TEST_ASSERT_EQUAL_UINT(0x04U, hall.state);
    TEST_ASSERT_EQUAL_INT(0, hall.previous_sector);
    TEST_ASSERT_EQUAL_INT(1, hall.sector);
    TEST_ASSERT_EQUAL_UINT(1U, hall.valid_transition_count);
    TEST_ASSERT_EQUAL_UINT(0U, hall.invalid_transition_count);

    TEST_ASSERT_TRUE(foc_hall_get_feedback_elapsed_s(&hall, 0.0f, &feedback));
    TEST_ASSERT_TRUE(feedback.transition_valid);
    TEST_ASSERT_EQUAL_INT(1, feedback.transition_direction);
    TEST_ASSERT_EQUAL_UINT(0x04U, feedback.sensor_state);
    TEST_ASSERT_EQUAL_INT(1, feedback.sensor_sector);
    TEST_ASSERT_EQUAL_UINT(1U, feedback.valid_transition_count);
    TEST_ASSERT_EQUAL_UINT(0U, feedback.invalid_transition_count);
}

static void test_hall_records_invalid_sequence_jump(void)
{
    foc_hall_t hall;
    foc_hall_config_t cfg = make_hall_config();

    foc_hall_init(&hall, &cfg);
    foc_hall_set_initial_state(&hall, 0x05U);

    TEST_ASSERT_FALSE(foc_hall_on_edge(&hall, 0x06U, 0.010f));
    TEST_ASSERT_FALSE(hall.transition_valid);
    TEST_ASSERT_EQUAL_INT(0, hall.transition_direction);
    TEST_ASSERT_EQUAL_UINT(0x05U, hall.previous_state);
    TEST_ASSERT_EQUAL_UINT(0x06U, hall.state);
    TEST_ASSERT_EQUAL_INT(0, hall.previous_sector);
    TEST_ASSERT_EQUAL_INT(2, hall.sector);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, hall.speed_rad_s);
    TEST_ASSERT_EQUAL_UINT(0U, hall.valid_transition_count);
    TEST_ASSERT_EQUAL_UINT(1U, hall.invalid_transition_count);
}

static void test_hall_pll_smooths_edge_speed_change(void)
{
    foc_hall_t hall;
    foc_hall_config_t cfg = make_hall_config();
    foc_electrical_angle_feedback_t feedback;
    float first_edge_speed = 0.0f;
    float second_edge_speed = 0.0f;

    cfg.pll_bandwidth_rad_s = 20.0f;

    foc_hall_init(&hall, &cfg);
    foc_hall_set_initial_state(&hall, 0x05U);

    TEST_ASSERT_TRUE(foc_hall_on_edge(&hall, 0x04U, 0.010f));
    first_edge_speed = hall.speed_rad_s;

    TEST_ASSERT_TRUE(foc_hall_on_edge(&hall, 0x06U, 0.012f));
    second_edge_speed = hall.speed_rad_s;

    TEST_ASSERT_TRUE(foc_hall_get_feedback_elapsed_s(&hall, 0.0f, &feedback));
    TEST_ASSERT_TRUE(feedback.electrical_speed_rad_s < first_edge_speed);
    TEST_ASSERT_TRUE(feedback.electrical_speed_rad_s > second_edge_speed);
    TEST_ASSERT_TRUE(feedback.electrical_angle_rad > (2.0f * COMMON_PI_F / 3.0f));
}

void test_hall_run_all(void)
{
    RUN_TEST(test_hall_interpolates_between_edges);
    RUN_TEST(test_hall_interpolation_clamps_to_next_sector);
    RUN_TEST(test_hall_interpolates_with_sub_ms_elapsed_time);
    RUN_TEST(test_hall_records_valid_forward_sequence);
    RUN_TEST(test_hall_records_invalid_sequence_jump);
    RUN_TEST(test_hall_pll_smooths_edge_speed_change);
}
