/* Unit tests: start_sequence state machine boundary and handoff permissions */
#include "unity.h"
#include "foc_startup.h"

#include <string.h>

static foc_start_sequence_config_t make_start_sequence_config(void)
{
    foc_start_sequence_config_t config;

    (void)memset(&config, 0, sizeof(config));
    config.feedback_source = FOC_FEEDBACK_SOURCE_ENCODER;
    config.sample_period_s = 0.1f;
    config.min_bus_voltage_v = 12.0f;
    config.align_current_a = 2.0f;
    config.align_time_s = 0.3f;
    config.align_current_ramp_time_s = 0.2f;
    config.align_angle_rad = 1.25f;
    config.open_loop_iq_a = 3.0f;
    config.open_loop_current_ramp_time_s = 0.2f;
    config.open_loop_accel_rad_s2 = 20.0f;
    config.open_loop_target_rad_s = 4.0f;
    config.transition_time_s = 0.2f;
    config.observer_lock_time_s = 0.2f;
    config.start_sequence_timeout_s = 5.0f;
    config.allow_direct_closed_loop = false;
    return config;
}

static foc_start_sequence_step_input_t make_start_sequence_input(void)
{
    foc_start_sequence_step_input_t input;

    (void)memset(&input, 0, sizeof(input));
    input.run_request = true;
    input.offset_ready = true;
    input.bus_voltage_v = 24.0f;
    return input;
}

static void step_start_sequence(foc_start_sequence_t *start_sequence,
                         const foc_start_sequence_step_input_t *input,
                         foc_start_sequence_step_result_t *result,
                         uint32_t *faults)
{
    foc_start_sequence_step(start_sequence, input, result, faults);
}

static void enter_alignment(foc_start_sequence_t *start_sequence,
                            foc_start_sequence_step_result_t *result)
{
    foc_start_sequence_step_input_t input = make_start_sequence_input();
    uint32_t faults = 0U;

    step_start_sequence(start_sequence, &input, result, &faults);
    step_start_sequence(start_sequence, &input, result, &faults);
    step_start_sequence(start_sequence, &input, result, &faults);

    TEST_ASSERT_EQUAL_UINT(0U, faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_ALIGNMENT, start_sequence->state);
}

static void test_start_sequence_waits_for_bus_and_offset(void)
{
    foc_start_sequence_config_t config = make_start_sequence_config();
    foc_start_sequence_step_input_t input = make_start_sequence_input();
    foc_start_sequence_step_result_t result;
    foc_start_sequence_t start_sequence;
    uint32_t faults = 0U;

    foc_start_sequence_init(&start_sequence, &config);
    input.bus_voltage_v = 5.0f;
    input.offset_ready = false;

    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_WAIT_BUS, start_sequence.state);
    TEST_ASSERT_FALSE(result.pwm_enable);

    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_WAIT_BUS, start_sequence.state);
    TEST_ASSERT_FALSE(result.pwm_enable);

    input.bus_voltage_v = 24.0f;
    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_ADC_CALIB, start_sequence.state);
    TEST_ASSERT_FALSE(result.pwm_enable);

    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_ADC_CALIB, start_sequence.state);
    TEST_ASSERT_FALSE(result.pwm_enable);

    input.offset_ready = true;
    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_ALIGNMENT, start_sequence.state);
    TEST_ASSERT_FALSE(result.pwm_enable);
    TEST_ASSERT_EQUAL_UINT(0U, faults);
}

static void test_alignment_outputs_only_start_sequence_current_and_open_loop_phase(void)
{
    foc_start_sequence_config_t config = make_start_sequence_config();
    foc_start_sequence_step_input_t input = make_start_sequence_input();
    foc_start_sequence_step_result_t result;
    foc_start_sequence_t start_sequence;
    uint32_t faults = 0U;

    foc_start_sequence_init(&start_sequence, &config);
    enter_alignment(&start_sequence, &result);

    step_start_sequence(&start_sequence, &input, &result, &faults);

    TEST_ASSERT_TRUE(result.pwm_enable);
    TEST_ASSERT_FALSE(result.speed_loop_ready);
    TEST_ASSERT_FALSE(result.handoff_active);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, config.align_angle_rad, result.open_loop_angle_rad);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, result.open_loop_speed_rad_s);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, result.start_sequence_current_ref.d);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, result.start_sequence_current_ref.q);
    TEST_ASSERT_EQUAL_UINT(0U, faults);
}

static void test_sensorless_transition_faults_when_observer_loses_lock(void)
{
    foc_start_sequence_config_t config = make_start_sequence_config();
    foc_start_sequence_step_input_t input = make_start_sequence_input();
    foc_start_sequence_step_result_t result;
    foc_start_sequence_t start_sequence;
    uint32_t faults = 0U;

    config.feedback_source = FOC_FEEDBACK_SOURCE_SENSORLESS;
    config.align_time_s = 0.0f;
    config.open_loop_target_rad_s = 0.0f;
    config.observer_lock_time_s = 0.0f;

    foc_start_sequence_init(&start_sequence, &config);
    enter_alignment(&start_sequence, &result);

    input.observer_valid = true;
    input.observer_locked = true;
    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_OPEN_LOOP, start_sequence.state);

    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_TRANSITION, start_sequence.state);
    TEST_ASSERT_TRUE(result.pwm_enable);
    TEST_ASSERT_FALSE(result.handoff_active);

    input.observer_locked = false;
    step_start_sequence(&start_sequence, &input, &result, &faults);

    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_FAULT, start_sequence.state);
    TEST_ASSERT_TRUE((faults & FOC_FAULT_OBSERVER_UNLOCKED) != 0U);
}

static void test_closed_loop_result_only_grants_speed_loop_permission(void)
{
    foc_start_sequence_config_t config = make_start_sequence_config();
    foc_start_sequence_step_input_t input = make_start_sequence_input();
    foc_start_sequence_step_result_t result;
    foc_start_sequence_t start_sequence;
    uint32_t faults = 0U;

    config.allow_direct_closed_loop = true;
    config.align_time_s = 0.0f;

    foc_start_sequence_init(&start_sequence, &config);
    enter_alignment(&start_sequence, &result);

    input.feedback_valid = true;
    step_start_sequence(&start_sequence, &input, &result, &faults);
    TEST_ASSERT_EQUAL_INT(FOC_START_SEQUENCE_STATE_CLOSED_LOOP, start_sequence.state);

    input.feedback_valid = false;
    step_start_sequence(&start_sequence, &input, &result, &faults);

    TEST_ASSERT_TRUE(result.pwm_enable);
    TEST_ASSERT_TRUE(result.speed_loop_ready);
    TEST_ASSERT_FALSE(result.handoff_active);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, result.start_sequence_current_ref.d);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, result.start_sequence_current_ref.q);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, result.handoff_ratio);
    TEST_ASSERT_EQUAL_UINT(0U, faults);
}

void test_start_sequence_run_all(void)
{
    RUN_TEST(test_start_sequence_waits_for_bus_and_offset);
    RUN_TEST(test_alignment_outputs_only_start_sequence_current_and_open_loop_phase);
    RUN_TEST(test_sensorless_transition_faults_when_observer_loses_lock);
    RUN_TEST(test_closed_loop_result_only_grants_speed_loop_permission);
}
