#include "unity.h"
#include "common_math.h"
#include "foc_identification.h"

static void test_rotor_alignment_ramps_current_and_wraps_angle(void)
{
    foc_rotor_alignment_t alignment;
    foc_rotor_alignment_step_input_t input;
    foc_rotor_alignment_step_output_t output;

    foc_rotor_alignment_init(&alignment);
    alignment.Enable = true;
    alignment.AngleRad = -0.5f;
    alignment.CurrentA = 2.0f;
    alignment.RampTimeS = 0.2f;

    input.sample_period_s = 0.1f;
    input.current_limit_a = 1.0f;

    foc_rotor_alignment_step(&alignment, &input, &output);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f,
                             COMMON_TWO_PI_F - 0.5f,
                             output.electrical_angle_rad);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f, 0.5f, output.id_ref_a);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f, output.id_ref_a, alignment.CurrentRefA);

    foc_rotor_alignment_step(&alignment, &input, &output);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f, 1.0f, output.id_ref_a);
}

static void test_rotor_alignment_disable_resets_runtime_outputs(void)
{
    foc_rotor_alignment_t alignment;
    foc_rotor_alignment_step_input_t input;
    foc_rotor_alignment_step_output_t output;

    foc_rotor_alignment_init(&alignment);
    alignment.Enable = true;
    alignment.CurrentA = 1.0f;
    alignment.RampTimeS = 1.0f;
    input.sample_period_s = 0.1f;
    input.current_limit_a = 2.0f;

    foc_rotor_alignment_step(&alignment, &input, &output);
    TEST_ASSERT_TRUE(alignment.ElapsedS > 0.0f);

    alignment.Enable = false;
    foc_rotor_alignment_step(&alignment, &input, &output);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.0f, alignment.ElapsedS);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.0f, alignment.CurrentRefA);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.0f, output.id_ref_a);
}

static void test_phase_resistance_measurement_fits_slope_and_voltage_offset(void)
{
    foc_identification_t id;
    foc_phase_resistance_measurement_t measurement;
    foc_phase_resistance_step_input_t input;
    foc_phase_resistance_step_output_t output;

    foc_identification_init(&id, 0.001f);
    foc_phase_resistance_measurement_init(&measurement);
    measurement.Enable = true;
    measurement.VoltageStartV = 0.5f;
    measurement.VoltageV = 0.7f;
    measurement.SweepPointCount = 2U;
    measurement.RampTimeS = 0.0f;
    measurement.SampleTimeS = 0.001f;
    measurement.MaxCurrentA = 3.0f;
    measurement.MinCurrentA = 0.01f;

    input.sample_period_s = 0.001f;
    input.voltage_limit_v = 12.0f;
    input.id_meas_a = 1.0f;
    input.iq_meas_a = 0.0f;

    foc_phase_resistance_measurement_step(&measurement, &id, &input, &output);
    TEST_ASSERT_TRUE(output.voltage_override);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.5f, output.vd_ref_v);
    TEST_ASSERT_FALSE(measurement.Done);

    input.id_meas_a = 2.0f;
    foc_phase_resistance_measurement_step(&measurement, &id, &input, &output);

    TEST_ASSERT_TRUE(measurement.Done);
    TEST_ASSERT_FALSE(measurement.Fault);
    TEST_ASSERT_TRUE((id.result.valid_mask & FOC_ID_RESULT_RESISTANCE) != 0U);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f, 0.2f,
                             id.result.phase_resistance_ohm);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f, 0.3f, measurement.VoltageOffsetV);
    TEST_ASSERT_EQUAL_UINT(2U, measurement.FitPointCount);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5f, 2.0f, measurement.CurrentAvgA);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.0f, measurement.VoltageRefV);
}

static void test_phase_resistance_measurement_faults_on_overcurrent(void)
{
    foc_identification_t id;
    foc_phase_resistance_measurement_t measurement;
    foc_phase_resistance_step_input_t input;
    foc_phase_resistance_step_output_t output;

    foc_identification_init(&id, 0.001f);
    foc_phase_resistance_measurement_init(&measurement);
    measurement.Enable = true;
    measurement.MaxCurrentA = 0.1f;
    measurement.MinCurrentA = 0.0f;

    input.sample_period_s = 0.001f;
    input.voltage_limit_v = 12.0f;
    input.id_meas_a = 0.2f;
    input.iq_meas_a = 0.0f;

    foc_phase_resistance_measurement_step(&measurement, &id, &input, &output);

    TEST_ASSERT_TRUE(measurement.Done);
    TEST_ASSERT_TRUE(measurement.Fault);
    TEST_ASSERT_EQUAL_UINT(0U, id.result.valid_mask & FOC_ID_RESULT_RESISTANCE);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-6f, 0.0f, measurement.VoltageRefV);
}

static void test_phase_resistance_measurement_faults_when_too_few_valid_points(void)
{
    foc_identification_t id;
    foc_phase_resistance_measurement_t measurement;
    foc_phase_resistance_step_input_t input;
    foc_phase_resistance_step_output_t output;

    foc_identification_init(&id, 0.001f);
    foc_phase_resistance_measurement_init(&measurement);
    measurement.Enable = true;
    measurement.VoltageStartV = 0.5f;
    measurement.VoltageV = 0.7f;
    measurement.SweepPointCount = 2U;
    measurement.RampTimeS = 0.0f;
    measurement.SampleTimeS = 0.001f;
    measurement.MaxCurrentA = 3.0f;
    measurement.MinCurrentA = 0.5f;

    input.sample_period_s = 0.001f;
    input.voltage_limit_v = 12.0f;
    input.id_meas_a = 0.01f;
    input.iq_meas_a = 0.0f;

    foc_phase_resistance_measurement_step(&measurement, &id, &input, &output);
    foc_phase_resistance_measurement_step(&measurement, &id, &input, &output);

    TEST_ASSERT_TRUE(measurement.Done);
    TEST_ASSERT_TRUE(measurement.Fault);
    TEST_ASSERT_EQUAL_UINT(0U, measurement.FitPointCount);
    TEST_ASSERT_EQUAL_UINT(0U, id.result.valid_mask & FOC_ID_RESULT_RESISTANCE);
}

void test_identification_run_all(void)
{
    RUN_TEST(test_rotor_alignment_ramps_current_and_wraps_angle);
    RUN_TEST(test_rotor_alignment_disable_resets_runtime_outputs);
    RUN_TEST(test_phase_resistance_measurement_fits_slope_and_voltage_offset);
    RUN_TEST(test_phase_resistance_measurement_faults_on_overcurrent);
    RUN_TEST(test_phase_resistance_measurement_faults_when_too_few_valid_points);
}
