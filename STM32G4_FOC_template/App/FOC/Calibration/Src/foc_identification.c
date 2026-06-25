/**
 * @file    foc_identification.c
 * @brief   电机电气/机械参数辨识的累积计算实现。
 *
 * 关键函数:
 * - foc_identification_accumulate_resistance(): 用稳态 V/I 累积比值估算 Rs。
 * - foc_identification_accumulate_inductance(): 用电压阶跃和电流变化估算 L。
 * - foc_identification_accumulate_flux(): 由反电动势和电角速度估算磁链。
 * - foc_identification_accumulate_inertia(): 由转矩和加速度估算等效惯量。
 */
#include "foc_identification.h"

#include <string.h>

#include "common_math.h"

static void foc_identification_update_valid(foc_identification_t *id)
{
    /* Rs、Ld、Lq 和磁链齐全后才认为电气参数辨识完成；惯量作为可选机械参数。 */
    uint32_t required = FOC_ID_RESULT_RESISTANCE |
                        FOC_ID_RESULT_LD |
                        FOC_ID_RESULT_LQ |
                        FOC_ID_RESULT_FLUX;

    id->result.valid = (id->result.valid_mask & required) == required;
    if (id->result.valid)
    {
        id->state = FOC_ID_STATE_DONE;
    }
}

void foc_identification_init(foc_identification_t *id, float sample_period_s)
{
    memset(id, 0, sizeof(*id));
    id->sample_period_s = sample_period_s;
    id->state = FOC_ID_STATE_IDLE;
}

void foc_identification_reset(foc_identification_t *id)
{
    float sample_period_s = id->sample_period_s;
    foc_identification_init(id, sample_period_s);
}

void foc_rotor_alignment_init(foc_rotor_alignment_t *alignment)
{
    if (alignment == 0)
    {
        return;
    }

    memset(alignment, 0, sizeof(*alignment));
    alignment->CurrentA = 0.5f;
    alignment->RampTimeS = 0.3f;
}

void foc_rotor_alignment_reset_run(foc_rotor_alignment_t *alignment)
{
    if (alignment == 0)
    {
        return;
    }

    alignment->ElapsedS = 0.0f;
    alignment->CurrentRefA = 0.0f;
}

void foc_rotor_alignment_step(
    foc_rotor_alignment_t *alignment,
    const foc_rotor_alignment_step_input_t *input,
    foc_rotor_alignment_step_output_t *output)
{
    float sample_period_s = 0.0f;
    float current_limit_a = 0.0f;
    float current_ref_a = 0.0f;
    float ramp_ratio = 1.0f;

    if (output != 0)
    {
        memset(output, 0, sizeof(*output));
    }

    if ((alignment == 0) || (input == 0) || (output == 0))
    {
        return;
    }

    if (!alignment->Enable)
    {
        foc_rotor_alignment_reset_run(alignment);
        return;
    }

    sample_period_s = input->sample_period_s;
    current_limit_a = input->current_limit_a;
    if ((!common_math_isfinite(sample_period_s)) || (sample_period_s < 0.0f))
    {
        sample_period_s = 0.0f;
    }

    if ((!common_math_isfinite(current_limit_a)) || (current_limit_a < 0.0f))
    {
        current_limit_a = 0.0f;
    }

    output->electrical_angle_rad = common_math_wrap_0_2pi(alignment->AngleRad);

    current_ref_a = common_math_isfinite(alignment->CurrentA) ?
                    alignment->CurrentA : 0.0f;
    current_ref_a = common_math_clampf(current_ref_a, 0.0f, current_limit_a);

    alignment->ElapsedS += sample_period_s;
    if ((!common_math_isfinite(alignment->RampTimeS)) ||
        (alignment->RampTimeS <= sample_period_s))
    {
        ramp_ratio = 1.0f;
    }
    else
    {
        ramp_ratio = common_math_clampf(alignment->ElapsedS / alignment->RampTimeS,
                                        0.0f,
                                        1.0f);
    }

    alignment->CurrentRefA = current_ref_a * ramp_ratio;
    output->id_ref_a = alignment->CurrentRefA;
}

void foc_phase_resistance_measurement_init(
    foc_phase_resistance_measurement_t *measurement)
{
    if (measurement == 0)
    {
        return;
    }

    memset(measurement, 0, sizeof(*measurement));
    measurement->VoltageV = 0.7f;
    measurement->VoltageStartV = 0.4f;
    measurement->RampTimeS = 0.05f;
    measurement->SampleTimeS = 0.2f;
    measurement->MaxCurrentA = 2.5f;
    measurement->MinCurrentA = 0.1f;
    measurement->SweepPointCount = 5U;
}

static void foc_identification_clear_resistance_result(foc_identification_t *id)
{
    id->result.phase_resistance_ohm = 0.0f;
    id->result.valid_mask &= ~FOC_ID_RESULT_RESISTANCE;
    id->result.valid = false;
}

static uint32_t foc_phase_resistance_sweep_point_count(
    const foc_phase_resistance_measurement_t *measurement)
{
    uint32_t count = measurement->SweepPointCount;

    if (count < 2U)
    {
        count = 5U;
    }
    else if (count > 16U)
    {
        count = 16U;
    }

    return count;
}

static float foc_phase_resistance_sweep_end_voltage(
    const foc_phase_resistance_measurement_t *measurement,
    float voltage_limit_v)
{
    float voltage_v = measurement->VoltageV;

    if (!common_math_isfinite(voltage_v))
    {
        voltage_v = 0.0f;
    }

    return common_math_clampf(common_math_absf(voltage_v),
                              0.0f,
                              voltage_limit_v);
}

static float foc_phase_resistance_sweep_start_voltage(
    const foc_phase_resistance_measurement_t *measurement,
    float voltage_end_v)
{
    float voltage_start_v = measurement->VoltageStartV;

    if ((!common_math_isfinite(voltage_start_v)) ||
        (voltage_start_v <= 0.0f) ||
        (voltage_start_v >= voltage_end_v))
    {
        voltage_start_v = 0.5f * voltage_end_v;
    }

    return common_math_clampf(voltage_start_v, 0.0f, voltage_end_v);
}

static float foc_phase_resistance_point_voltage(
    const foc_phase_resistance_measurement_t *measurement,
    float voltage_limit_v,
    uint32_t point_index)
{
    uint32_t point_count =
        foc_phase_resistance_sweep_point_count(measurement);
    float voltage_end_v =
        foc_phase_resistance_sweep_end_voltage(measurement, voltage_limit_v);
    float voltage_start_v =
        foc_phase_resistance_sweep_start_voltage(measurement, voltage_end_v);
    float ratio = 0.0f;

    if (point_count <= 1U)
    {
        return voltage_end_v;
    }

    if (point_index >= point_count)
    {
        point_index = point_count - 1U;
    }

    ratio = (float)point_index / (float)(point_count - 1U);
    return voltage_start_v + ((voltage_end_v - voltage_start_v) * ratio);
}

static void foc_phase_resistance_reset_point_accumulators(
    foc_identification_t *id)
{
    id->voltage_acc = 0.0f;
    id->current_acc = 0.0f;
    id->sample_count = 0U;
}

static void foc_phase_resistance_add_fit_point(
    foc_phase_resistance_measurement_t *measurement,
    float voltage_avg_v,
    float current_avg_a)
{
    measurement->FitPointCount++;
    measurement->FitVoltageSumV += voltage_avg_v;
    measurement->FitCurrentSumA += current_avg_a;
    measurement->FitCurrentVoltageSumVA += voltage_avg_v * current_avg_a;
    measurement->FitCurrentSquaredSumA2 += current_avg_a * current_avg_a;
}

static bool foc_phase_resistance_finish_fit(
    foc_phase_resistance_measurement_t *measurement,
    foc_identification_t *id)
{
    float point_count = (float)measurement->FitPointCount;
    float denominator = 0.0f;
    float resistance_ohm = 0.0f;
    float voltage_offset_v = 0.0f;

    if (measurement->FitPointCount < 2U)
    {
        foc_identification_clear_resistance_result(id);
        return false;
    }

    denominator =
        (point_count * measurement->FitCurrentSquaredSumA2) -
        (measurement->FitCurrentSumA * measurement->FitCurrentSumA);
    if (common_math_absf(denominator) <= 1.0e-9f)
    {
        foc_identification_clear_resistance_result(id);
        return false;
    }

    resistance_ohm =
        ((point_count * measurement->FitCurrentVoltageSumVA) -
         (measurement->FitCurrentSumA * measurement->FitVoltageSumV)) /
        denominator;
    voltage_offset_v =
        (measurement->FitVoltageSumV -
         (resistance_ohm * measurement->FitCurrentSumA)) /
        point_count;

    resistance_ohm = common_math_absf(resistance_ohm);
    if ((!common_math_isfinite(resistance_ohm)) ||
        (resistance_ohm <= 1.0e-6f))
    {
        foc_identification_clear_resistance_result(id);
        return false;
    }

    measurement->VoltageOffsetV = voltage_offset_v;
    id->result.phase_resistance_ohm = resistance_ohm;
    id->result.valid_mask |= FOC_ID_RESULT_RESISTANCE;
    foc_identification_update_valid(id);
    return true;
}

void foc_phase_resistance_measurement_reset_run(
    foc_phase_resistance_measurement_t *measurement,
    foc_identification_t *id)
{
    if (measurement == 0)
    {
        return;
    }

    measurement->Active = true;
    measurement->Done = false;
    measurement->Fault = false;
    measurement->ElapsedS = 0.0f;
    measurement->PointElapsedS = 0.0f;
    measurement->VoltageRefV = 0.0f;
    measurement->CurrentAvgA = 0.0f;
    measurement->VoltageOffsetV = 0.0f;
    measurement->PointIndex = 0U;
    measurement->FitPointCount = 0U;
    measurement->FitVoltageSumV = 0.0f;
    measurement->FitCurrentSumA = 0.0f;
    measurement->FitCurrentVoltageSumVA = 0.0f;
    measurement->FitCurrentSquaredSumA2 = 0.0f;

    if (id != 0)
    {
        id->state = FOC_ID_STATE_RESISTANCE;
        id->state_time_s = 0.0f;
        foc_phase_resistance_reset_point_accumulators(id);
        foc_identification_clear_resistance_result(id);
    }
}

void foc_phase_resistance_measurement_step(
    foc_phase_resistance_measurement_t *measurement,
    foc_identification_t *id,
    const foc_phase_resistance_step_input_t *input,
    foc_phase_resistance_step_output_t *output)
{
    float sample_period_s = 0.0f;
    float voltage_limit_v = 0.0f;
    float voltage_end_v = 0.0f;
    float voltage_target_v = 0.0f;
    float voltage_previous_v = 0.0f;
    float voltage_avg_v = 0.0f;
    float current_avg_a = 0.0f;
    float ramp_time_s = 0.0f;
    float sample_time_s = 0.0f;
    float sample_elapsed_s = 0.0f;
    float max_current_a = 0.0f;
    float min_current_a = 0.0f;
    float ramp_ratio = 1.0f;
    uint32_t point_count = 0U;

    if (output != 0)
    {
        memset(output, 0, sizeof(*output));
    }

    if ((measurement == 0) || (id == 0) || (input == 0) || (output == 0))
    {
        return;
    }

    if (!measurement->Enable)
    {
        measurement->Active = false;
        measurement->VoltageRefV = 0.0f;
        return;
    }

    if (!measurement->Active)
    {
        foc_phase_resistance_measurement_reset_run(measurement, id);
    }

    output->voltage_override = true;
    output->electrical_angle_rad =
        common_math_wrap_0_2pi(measurement->AngleRad);

    if (measurement->Done || measurement->Fault)
    {
        measurement->VoltageRefV = 0.0f;
        return;
    }

    sample_period_s = input->sample_period_s;
    voltage_limit_v = input->voltage_limit_v;
    if ((!common_math_isfinite(sample_period_s)) ||
        (sample_period_s <= 0.0f) ||
        (!common_math_isfinite(voltage_limit_v)) ||
        (voltage_limit_v <= 0.0f) ||
        (!common_math_isfinite(input->id_meas_a)) ||
        (!common_math_isfinite(input->iq_meas_a)))
    {
        measurement->Fault = true;
        measurement->Done = true;
        measurement->VoltageRefV = 0.0f;
        foc_identification_clear_resistance_result(id);
        return;
    }

    voltage_end_v =
        foc_phase_resistance_sweep_end_voltage(measurement, voltage_limit_v);
    if (voltage_end_v <= 0.0f)
    {
        measurement->Fault = true;
        measurement->Done = true;
        measurement->VoltageRefV = 0.0f;
        foc_identification_clear_resistance_result(id);
        return;
    }

    max_current_a = measurement->MaxCurrentA;
    if ((!common_math_isfinite(max_current_a)) || (max_current_a <= 0.0f))
    {
        max_current_a = 1.0f;
    }

    if ((common_math_absf(input->id_meas_a) > max_current_a) ||
        (common_math_absf(input->iq_meas_a) > max_current_a))
    {
        measurement->Fault = true;
        measurement->Done = true;
        measurement->VoltageRefV = 0.0f;
        foc_identification_clear_resistance_result(id);
        return;
    }

    min_current_a = measurement->MinCurrentA;
    if ((!common_math_isfinite(min_current_a)) || (min_current_a < 0.0f))
    {
        min_current_a = 0.0f;
    }

    ramp_time_s = measurement->RampTimeS;
    sample_time_s = measurement->SampleTimeS;
    point_count = foc_phase_resistance_sweep_point_count(measurement);
    voltage_target_v =
        foc_phase_resistance_point_voltage(measurement,
                                           voltage_limit_v,
                                           measurement->PointIndex);
    if (measurement->PointIndex == 0U)
    {
        voltage_previous_v = 0.0f;
    }
    else
    {
        voltage_previous_v =
            foc_phase_resistance_point_voltage(measurement,
                                               voltage_limit_v,
                                               measurement->PointIndex - 1U);
    }

    measurement->ElapsedS += sample_period_s;
    measurement->PointElapsedS += sample_period_s;
    id->state_time_s = measurement->ElapsedS;

    if ((!common_math_isfinite(ramp_time_s)) ||
        (ramp_time_s <= sample_period_s))
    {
        ramp_time_s = 0.0f;
        ramp_ratio = 1.0f;
    }
    else
    {
        ramp_ratio = common_math_clampf(measurement->PointElapsedS / ramp_time_s,
                                        0.0f,
                                        1.0f);
    }

    measurement->VoltageRefV =
        voltage_previous_v +
        ((voltage_target_v - voltage_previous_v) * ramp_ratio);
    output->vd_ref_v = measurement->VoltageRefV;
    output->vq_ref_v = 0.0f;

    sample_elapsed_s = measurement->PointElapsedS - ramp_time_s;
    if (sample_elapsed_s >= 0.0f)
    {
        id->voltage_acc += measurement->VoltageRefV;
        id->current_acc += input->id_meas_a;
        id->sample_count++;
        if (id->sample_count > 0U)
        {
            measurement->CurrentAvgA =
                id->current_acc / (float)id->sample_count;
        }
    }

    if ((!common_math_isfinite(sample_time_s)) ||
        (sample_time_s <= sample_period_s))
    {
        sample_time_s = sample_period_s;
    }

    if (sample_elapsed_s >= sample_time_s)
    {
        if (id->sample_count > 0U)
        {
            voltage_avg_v = id->voltage_acc / (float)id->sample_count;
            current_avg_a = id->current_acc / (float)id->sample_count;
            measurement->CurrentAvgA = current_avg_a;

            if (common_math_absf(current_avg_a) >= min_current_a)
            {
                foc_phase_resistance_add_fit_point(measurement,
                                                   voltage_avg_v,
                                                   current_avg_a);
            }
        }

        measurement->PointIndex++;
        if (measurement->PointIndex >= point_count)
        {
            if (!foc_phase_resistance_finish_fit(measurement, id))
            {
                measurement->Fault = true;
            }

            measurement->Done = true;
            measurement->VoltageRefV = 0.0f;
            output->vd_ref_v = 0.0f;
            output->vq_ref_v = 0.0f;
        }
        else
        {
            measurement->PointElapsedS = 0.0f;
            foc_phase_resistance_reset_point_accumulators(id);
        }
    }
}

void foc_phase_inductance_measurement_init(
    foc_phase_inductance_measurement_t *measurement)
{
    if (measurement == 0)
    {
        return;
    }

    memset(measurement, 0, sizeof(*measurement));
    measurement->DAxis = true;
    measurement->VoltageV = 0.8f;
    measurement->VoltageStartV = 0.4f;
    measurement->MaxCurrentA = 2.5f;
    measurement->MinCurrentDeltaA = 0.05f;
    measurement->SweepPointCount = 5U;
    measurement->SamplesPerPoint = 128U;
    measurement->DiscardSamples = 1U;
    measurement->PulseSign = 1;
}

static void foc_identification_clear_inductance_result(
    foc_identification_t *id,
    bool d_axis)
{
    if (d_axis)
    {
        id->result.ld_h = 0.0f;
        id->result.valid_mask &= ~FOC_ID_RESULT_LD;
    }
    else
    {
        id->result.lq_h = 0.0f;
        id->result.valid_mask &= ~FOC_ID_RESULT_LQ;
    }

    id->result.valid = false;
}

static uint32_t foc_phase_inductance_sweep_point_count(
    const foc_phase_inductance_measurement_t *measurement)
{
    uint32_t count = measurement->SweepPointCount;

    if (count < 2U)
    {
        count = 5U;
    }
    else if (count > 16U)
    {
        count = 16U;
    }

    return count;
}

static uint32_t foc_phase_inductance_samples_per_point(
    const foc_phase_inductance_measurement_t *measurement)
{
    uint32_t count = measurement->SamplesPerPoint;

    if (count == 0U)
    {
        count = 16U;
    }
    else if (count > 512U)
    {
        count = 512U;
    }

    return count;
}

static float foc_phase_inductance_sweep_end_voltage(
    const foc_phase_inductance_measurement_t *measurement,
    float voltage_limit_v)
{
    float voltage_v = measurement->VoltageV;

    if (!common_math_isfinite(voltage_v))
    {
        voltage_v = 0.0f;
    }

    return common_math_clampf(common_math_absf(voltage_v),
                              0.0f,
                              voltage_limit_v);
}

static float foc_phase_inductance_sweep_start_voltage(
    const foc_phase_inductance_measurement_t *measurement,
    float voltage_end_v)
{
    float voltage_start_v = measurement->VoltageStartV;

    if ((!common_math_isfinite(voltage_start_v)) ||
        (voltage_start_v <= 0.0f) ||
        (voltage_start_v >= voltage_end_v))
    {
        voltage_start_v = 0.5f * voltage_end_v;
    }

    return common_math_clampf(voltage_start_v, 0.0f, voltage_end_v);
}

static float foc_phase_inductance_point_voltage(
    const foc_phase_inductance_measurement_t *measurement,
    float voltage_limit_v,
    uint32_t point_index)
{
    uint32_t point_count =
        foc_phase_inductance_sweep_point_count(measurement);
    float voltage_end_v =
        foc_phase_inductance_sweep_end_voltage(measurement, voltage_limit_v);
    float voltage_start_v =
        foc_phase_inductance_sweep_start_voltage(measurement, voltage_end_v);
    float ratio = 0.0f;

    if (point_count <= 1U)
    {
        return voltage_end_v;
    }

    if (point_index >= point_count)
    {
        point_index = point_count - 1U;
    }

    ratio = (float)point_index / (float)(point_count - 1U);
    return voltage_start_v + ((voltage_end_v - voltage_start_v) * ratio);
}

static void foc_phase_inductance_reset_point_accumulators(
    foc_phase_inductance_measurement_t *measurement)
{
    measurement->PointSampleCount = 0U;
    measurement->PointValidSampleCount = 0U;
    measurement->PointDiscardCount = 0U;
    measurement->PointVoltageSumV = 0.0f;
    measurement->PointSlopeSumAperS = 0.0f;
}

static void foc_phase_inductance_add_fit_point(
    foc_phase_inductance_measurement_t *measurement,
    float voltage_avg_v,
    float slope_avg_a_per_s)
{
    measurement->FitPointCount++;
    measurement->FitVoltageSumV += voltage_avg_v;
    measurement->FitSlopeSumAperS += slope_avg_a_per_s;
    measurement->FitSlopeVoltageSumVAperS +=
        voltage_avg_v * slope_avg_a_per_s;
    measurement->FitSlopeSquaredSumA2perS2 +=
        slope_avg_a_per_s * slope_avg_a_per_s;
}

static bool foc_phase_inductance_finish_fit(
    foc_phase_inductance_measurement_t *measurement,
    foc_identification_t *id)
{
    float point_count = (float)measurement->FitPointCount;
    float denominator = 0.0f;
    float inductance_h = 0.0f;
    float voltage_offset_v = 0.0f;

    if (measurement->FitPointCount < 2U)
    {
        foc_identification_clear_inductance_result(id, measurement->DAxis);
        return false;
    }

    denominator =
        (point_count * measurement->FitSlopeSquaredSumA2perS2) -
        (measurement->FitSlopeSumAperS * measurement->FitSlopeSumAperS);
    if (common_math_absf(denominator) <= 1.0e-9f)
    {
        foc_identification_clear_inductance_result(id, measurement->DAxis);
        return false;
    }

    inductance_h =
        ((point_count * measurement->FitSlopeVoltageSumVAperS) -
         (measurement->FitSlopeSumAperS * measurement->FitVoltageSumV)) /
        denominator;
    voltage_offset_v =
        (measurement->FitVoltageSumV -
         (inductance_h * measurement->FitSlopeSumAperS)) /
        point_count;
    measurement->VoltageOffsetV = voltage_offset_v;

    if ((!common_math_isfinite(inductance_h)) ||
        (inductance_h <= 1.0e-9f))
    {
        foc_identification_clear_inductance_result(id, measurement->DAxis);
        return false;
    }

    if ((!common_math_isfinite(voltage_offset_v)) ||
        (voltage_offset_v < -1.0e-6f))
    {
        foc_identification_clear_inductance_result(id, measurement->DAxis);
        return false;
    }

    measurement->InductanceH = inductance_h;
    if (measurement->DAxis)
    {
        id->result.ld_h = inductance_h;
        id->result.valid_mask |= FOC_ID_RESULT_LD;
    }
    else
    {
        id->result.lq_h = inductance_h;
        id->result.valid_mask |= FOC_ID_RESULT_LQ;
    }

    foc_identification_update_valid(id);
    return true;
}

void foc_phase_inductance_measurement_reset_run(
    foc_phase_inductance_measurement_t *measurement,
    foc_identification_t *id)
{
    if (measurement == 0)
    {
        return;
    }

    measurement->Active = true;
    measurement->Done = false;
    measurement->Fault = false;
    measurement->HasLastCurrent = false;
    measurement->ElapsedS = 0.0f;
    measurement->VoltageRefV = 0.0f;
    measurement->CurrentNowA = 0.0f;
    measurement->LastCurrentA = 0.0f;
    measurement->CurrentDeltaA = 0.0f;
    measurement->CurrentSlopeAperS = 0.0f;
    measurement->CurrentSlopeAvgAperS = 0.0f;
    measurement->InductanceH = 0.0f;
    measurement->VoltageOffsetV = 0.0f;
    measurement->PointIndex = 0U;
    measurement->FitPointCount = 0U;
    measurement->PulseSign = 1;
    measurement->FitVoltageSumV = 0.0f;
    measurement->FitSlopeSumAperS = 0.0f;
    measurement->FitSlopeVoltageSumVAperS = 0.0f;
    measurement->FitSlopeSquaredSumA2perS2 = 0.0f;
    foc_phase_inductance_reset_point_accumulators(measurement);

    if (id != 0)
    {
        id->state = FOC_ID_STATE_INDUCTANCE;
        id->state_time_s = 0.0f;
        foc_identification_clear_inductance_result(id, measurement->DAxis);
    }
}

void foc_phase_inductance_measurement_step(
    foc_phase_inductance_measurement_t *measurement,
    foc_identification_t *id,
    const foc_phase_inductance_step_input_t *input,
    foc_phase_inductance_step_output_t *output)
{
    float sample_period_s = 0.0f;
    float voltage_limit_v = 0.0f;
    float voltage_end_v = 0.0f;
    float voltage_target_v = 0.0f;
    float previous_voltage_v = 0.0f;
    float current_axis_a = 0.0f;
    float voltage_avg_v = 0.0f;
    float slope_avg_a_per_s = 0.0f;
    float slope_demod_a_per_s = 0.0f;
    float max_current_a = 0.0f;
    float min_delta_a = 0.0f;
    uint32_t point_count = 0U;
    uint32_t samples_per_point = 0U;
    bool advance_pulse = false;

    if (output != 0)
    {
        memset(output, 0, sizeof(*output));
    }

    if ((measurement == 0) || (id == 0) || (input == 0) || (output == 0))
    {
        return;
    }

    if (!measurement->Enable)
    {
        measurement->Active = false;
        measurement->VoltageRefV = 0.0f;
        measurement->HasLastCurrent = false;
        return;
    }

    if (!measurement->Active)
    {
        foc_phase_inductance_measurement_reset_run(measurement, id);
    }

    output->voltage_override = true;
    output->electrical_angle_rad =
        common_math_wrap_0_2pi(measurement->AngleRad);

    if (measurement->Done || measurement->Fault)
    {
        measurement->VoltageRefV = 0.0f;
        return;
    }

    sample_period_s = input->sample_period_s;
    voltage_limit_v = input->voltage_limit_v;
    current_axis_a = measurement->DAxis ? input->id_meas_a : input->iq_meas_a;
    if ((!common_math_isfinite(sample_period_s)) ||
        (sample_period_s <= 0.0f) ||
        (!common_math_isfinite(voltage_limit_v)) ||
        (voltage_limit_v <= 0.0f) ||
        (!common_math_isfinite(input->id_meas_a)) ||
        (!common_math_isfinite(input->iq_meas_a)))
    {
        measurement->Fault = true;
        measurement->Done = true;
        measurement->VoltageRefV = 0.0f;
        foc_identification_clear_inductance_result(id, measurement->DAxis);
        return;
    }

    voltage_end_v =
        foc_phase_inductance_sweep_end_voltage(measurement, voltage_limit_v);
    if (voltage_end_v <= 0.0f)
    {
        measurement->Fault = true;
        measurement->Done = true;
        measurement->VoltageRefV = 0.0f;
        foc_identification_clear_inductance_result(id, measurement->DAxis);
        return;
    }

    max_current_a = measurement->MaxCurrentA;
    if ((!common_math_isfinite(max_current_a)) || (max_current_a <= 0.0f))
    {
        max_current_a = 1.0f;
    }

    if ((common_math_absf(input->id_meas_a) > max_current_a) ||
        (common_math_absf(input->iq_meas_a) > max_current_a))
    {
        measurement->Fault = true;
        measurement->Done = true;
        measurement->VoltageRefV = 0.0f;
        foc_identification_clear_inductance_result(id, measurement->DAxis);
        return;
    }

    min_delta_a = measurement->MinCurrentDeltaA;
    if ((!common_math_isfinite(min_delta_a)) || (min_delta_a < 0.0f))
    {
        min_delta_a = 0.0f;
    }

    point_count = foc_phase_inductance_sweep_point_count(measurement);
    samples_per_point = foc_phase_inductance_samples_per_point(measurement);
    previous_voltage_v = measurement->VoltageRefV;
    measurement->CurrentNowA = current_axis_a;
    measurement->ElapsedS += sample_period_s;
    id->state_time_s = measurement->ElapsedS;

    if (measurement->HasLastCurrent &&
        (common_math_absf(previous_voltage_v) > 0.0f))
    {
        measurement->CurrentDeltaA =
            current_axis_a - measurement->LastCurrentA;
        measurement->CurrentSlopeAperS =
            measurement->CurrentDeltaA / sample_period_s;

        if (measurement->PointDiscardCount < measurement->DiscardSamples)
        {
            measurement->PointDiscardCount++;
        }
        else
        {
            advance_pulse = true;
            measurement->PointSampleCount++;
            if (common_math_absf(measurement->CurrentDeltaA) >= min_delta_a)
            {
                slope_demod_a_per_s =
                    (previous_voltage_v >= 0.0f ? 1.0f : -1.0f) *
                    measurement->CurrentSlopeAperS;
                measurement->PointValidSampleCount++;
                measurement->PointVoltageSumV +=
                    common_math_absf(previous_voltage_v);
                measurement->PointSlopeSumAperS += slope_demod_a_per_s;
            }

            if (measurement->PointSampleCount >= samples_per_point)
            {
                if (measurement->PointValidSampleCount > 0U)
                {
                    voltage_avg_v =
                        measurement->PointVoltageSumV /
                        (float)measurement->PointValidSampleCount;
                    slope_avg_a_per_s =
                        common_math_absf(measurement->PointSlopeSumAperS /
                                         (float)measurement->PointValidSampleCount);
                    measurement->CurrentSlopeAvgAperS = slope_avg_a_per_s;

                    if (slope_avg_a_per_s > 0.0f)
                    {
                        foc_phase_inductance_add_fit_point(
                            measurement,
                            voltage_avg_v,
                            slope_avg_a_per_s);
                    }
                }

                measurement->PointIndex++;
                foc_phase_inductance_reset_point_accumulators(measurement);
                measurement->PulseSign = 1;
                if (measurement->PointIndex >= point_count)
                {
                    if (!foc_phase_inductance_finish_fit(measurement, id))
                    {
                        measurement->Fault = true;
                    }

                    measurement->Done = true;
                    measurement->VoltageRefV = 0.0f;
                    output->vd_ref_v = 0.0f;
                    output->vq_ref_v = 0.0f;
                    measurement->LastCurrentA = current_axis_a;
                    measurement->HasLastCurrent = true;
                    return;
                }
            }
        }
    }
    else
    {
        advance_pulse = true;
    }

    if (advance_pulse)
    {
        voltage_target_v =
            foc_phase_inductance_point_voltage(measurement,
                                               voltage_limit_v,
                                               measurement->PointIndex);
        measurement->VoltageRefV =
            voltage_target_v *
            (measurement->PulseSign >= 0 ? 1.0f : -1.0f);
        measurement->PulseSign =
            (measurement->PulseSign >= 0) ? (int8_t)-1 : (int8_t)1;
        measurement->PointDiscardCount = 0U;
    }

    if (measurement->DAxis)
    {
        output->vd_ref_v = measurement->VoltageRefV;
        output->vq_ref_v = 0.0f;
    }
    else
    {
        output->vd_ref_v = 0.0f;
        output->vq_ref_v = measurement->VoltageRefV;
    }

    measurement->LastCurrentA = current_axis_a;
    measurement->HasLastCurrent = true;
}

void foc_identification_accumulate_resistance(foc_identification_t *id,
                                              float voltage_v,
                                              float current_a)
{
    /*
     * 转子锁定、稳态直流注入时 di/dt≈0，可由 V=R*I 得到：
     *   Rs = sum(V) / sum(I)
     *
     * 使用累积比值比逐样本 V/I 平均更能抑制小电流处的除法噪声。
     */
    id->state = FOC_ID_STATE_RESISTANCE;
    id->state_time_s += id->sample_period_s;
    id->voltage_acc += voltage_v;
    id->current_acc += current_a;
    id->sample_count++;

    if ((id->sample_count > 0U) &&
        (common_math_absf(id->current_acc) > 1.0e-6f))
    {
        id->result.phase_resistance_ohm =
            common_math_absf(id->voltage_acc / id->current_acc);
        id->result.valid_mask |= FOC_ID_RESULT_RESISTANCE;
        foc_identification_update_valid(id);
    }
}

void foc_identification_accumulate_inductance(foc_identification_t *id,
                                              float voltage_step_v,
                                              float current_delta_a,
                                              float delta_time_s)
{
    float inductance_h = 0.0f;

    id->state = FOC_ID_STATE_INDUCTANCE;
    if ((common_math_absf(current_delta_a) <= 1.0e-6f) || (delta_time_s <= 0.0f))
    {
        return;
    }

    /*
     * 短时电压阶跃中忽略电阻压降，可由 V=L*di/dt 估算：
     *   L = V*dt/di
     *
     * 该简化接口默认非凸极或未对齐轴，因此把结果同时写入 Ld/Lq。
     */
    inductance_h =
        common_math_absf(voltage_step_v * delta_time_s / current_delta_a);
    id->result.ld_h = inductance_h;
    id->result.lq_h = inductance_h;
    id->result.valid_mask |= FOC_ID_RESULT_LD | FOC_ID_RESULT_LQ;
    foc_identification_update_valid(id);
}

void foc_identification_measure_axis_inductance(foc_identification_t *id,
                                                bool d_axis,
                                                float voltage_step_v,
                                                float current_delta_a,
                                                float delta_time_s)
{
    float inductance_h = 0.0f;

    id->state = FOC_ID_STATE_INDUCTANCE;
    if ((common_math_absf(current_delta_a) <= 1.0e-6f) || (delta_time_s <= 0.0f))
    {
        return;
    }

    /*
     * 转子已对齐时，沿 d/q 轴分别施加短脉冲可辨识 Ld 和 Lq。
     * 实际使用应扣除 Rs*I 压降，并限制脉冲能量，防止过流或转子移动。
     */
    inductance_h =
        common_math_absf(voltage_step_v * delta_time_s / current_delta_a);
    if (d_axis)
    {
        id->result.ld_h = inductance_h;
        id->result.valid_mask |= FOC_ID_RESULT_LD;
    }
    else
    {
        id->result.lq_h = inductance_h;
        id->result.valid_mask |= FOC_ID_RESULT_LQ;
    }

    foc_identification_update_valid(id);
}

void foc_identification_accumulate_flux(foc_identification_t *id,
                                        float electrical_speed_rad_s,
                                        float vq_v,
                                        float iq_a)
{
    float flux_estimate_wb = 0.0f;

    id->state = FOC_ID_STATE_FLUX;
    if ((common_math_absf(electrical_speed_rad_s) <= 1.0f) ||
        ((id->result.valid_mask & FOC_ID_RESULT_RESISTANCE) == 0U))
    {
        return;
    }

    /*
     * 在 Id≈0、稳态运行且忽略 Lq*dIq/dt 时：
     *   Vq = Rs*Iq + we*psi_f
     *   psi_f = (Vq-Rs*Iq)/we
     *
     * 低速时分母过小、逆变器电压误差占比高，因此设置最低电角速度门限。
     */
    flux_estimate_wb = (vq_v - (id->result.phase_resistance_ohm * iq_a)) /
                       electrical_speed_rad_s;
    id->flux_acc += common_math_absf(flux_estimate_wb);
    id->flux_sample_count++;
    id->result.flux_linkage_wb = id->flux_acc / (float)id->flux_sample_count;
    id->result.valid_mask |= FOC_ID_RESULT_FLUX;
    foc_identification_update_valid(id);
}

void foc_identification_accumulate_inertia(foc_identification_t *id,
                                           float net_torque_nm,
                                           float mech_accel_rad_s2)
{
    float inertia_estimate = 0.0f;

    id->state = FOC_ID_STATE_INERTIA;
    if (common_math_absf(mech_accel_rad_s2) <= 1.0e-3f)
    {
        return;
    }

    /*
     * 忽略或已补偿摩擦/负载转矩时，机械方程近似为：
     *   Tnet = J*dwm/dt
     *   J = Tnet/accel
     *
     * 真实辨识需要已知转矩常数、平滑速度微分，并在多个加减速段平均。
     */
    inertia_estimate = common_math_absf(net_torque_nm / mech_accel_rad_s2);
    id->inertia_acc += inertia_estimate;
    id->inertia_sample_count++;
    id->result.inertia = id->inertia_acc / (float)id->inertia_sample_count;
    id->result.valid_mask |= FOC_ID_RESULT_INERTIA;
    foc_identification_update_valid(id);
}
