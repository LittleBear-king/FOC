/**
 * @file    foc_motor.c
 * @brief   Thin top-level FOC current-loop runtime.
 */
#include "foc_motor.h"

#include <string.h>

#include "common_math.h"
#include "common_pi.h"
#include "foc_config.h"
#include "foc_deadtime.h"
#include "foc_math.h"
#include "foc_parameters.h"

float volatile ObserverMinusHall_rad = 0.0f;
float volatile ObserverMinusOpenLoop_rad = 0.0f;

#define FOC_HFI_DEBUG_IQ_LPF_ALPHA      (0.02f)
#define FOC_HFI_DEBUG_DEMOD_LPF_ALPHA   (0.03f)
#define FOC_DEADTIME_COMP_CURRENT_THRESHOLD_A (0.02f)
#define FOC_OUTPUT_VOLTAGE_TEST_LINE_RESISTANCE_OHM (1.0f)
#define FOC_OUTPUT_VOLTAGE_TEST_LINE_VOLTAGE_V      (1.0f)
#define FOC_OUTPUT_VOLTAGE_TEST_START_VOLTAGE_V     (0.2f)
#define FOC_OUTPUT_VOLTAGE_TEST_RAMP_TIME_S         (0.05f)
#define FOC_OUTPUT_VOLTAGE_TEST_SAMPLE_TIME_S       (0.2f)
#define FOC_OUTPUT_VOLTAGE_TEST_MAX_CURRENT_A       (3.0f)

static void foc_motor_disable_power_stage(foc_motor_t *pMotor)
{
    pMotor->LastVoltageABV.alpha = 0.0f;
    pMotor->LastVoltageABV.beta = 0.0f;
    foc_current_controller_reset(&pMotor->current_ctrl);

    if (pMotor->port.pwm_disable_outputs != 0)
    {
        pMotor->port.pwm_disable_outputs(pMotor->port.user_data);
    }
}

static foc_phase_source_t foc_motor_sensor_phase_source(
    foc_feedback_source_t feedback_source)
{
    if (feedback_source == FOC_FEEDBACK_SOURCE_HALL)
    {
        return FOC_PHASE_SOURCE_HALL;
    }

    if (feedback_source == FOC_FEEDBACK_SOURCE_ENCODER)
    {
        return FOC_PHASE_SOURCE_ENCODER;
    }

    return FOC_PHASE_SOURCE_OPEN_LOOP;
}

static void foc_motor_step_open_loop_angle(foc_control_angle_t *pOpenLoopAngle,
                                           float sample_period_s)
{
    if (!foc_control_angle_is_valid(pOpenLoopAngle))
    {
        memset(pOpenLoopAngle, 0, sizeof(*pOpenLoopAngle));
        pOpenLoopAngle->valid = true;
        pOpenLoopAngle->source = FOC_PHASE_SOURCE_OPEN_LOOP;
    }

    pOpenLoopAngle->source = FOC_PHASE_SOURCE_OPEN_LOOP;
    pOpenLoopAngle->electrical_angle_rad =
        foc_math_wrap_0_2pi(pOpenLoopAngle->electrical_angle_rad +
                            (pOpenLoopAngle->electrical_speed_rad_s *
                             sample_period_s));
}

static bool foc_motor_update_sensor_control_angle(
    const foc_port_t *pPort,
    foc_feedback_source_t feedback_source,
    foc_control_angle_t *pSensorAngle)
{
    foc_electrical_angle_feedback_t feedback;

    memset(&feedback, 0, sizeof(feedback));

    if ((pPort->get_feedback == 0) ||
        (!pPort->get_feedback(pPort->user_data,
                              feedback_source,
                              &feedback)) ||
        (!feedback.valid) ||
        (!common_math_isfinite(feedback.electrical_angle_rad)) ||
        (!common_math_isfinite(feedback.electrical_speed_rad_s)))
    {
        return false;
    }

    pSensorAngle->valid  = true;
    pSensorAngle->source = foc_motor_sensor_phase_source(feedback_source);
    pSensorAngle->electrical_angle_rad   = feedback.electrical_angle_rad;
    pSensorAngle->electrical_speed_rad_s = feedback.electrical_speed_rad_s;
    pSensorAngle->sensor_state  = feedback.sensor_state;
    pSensorAngle->sensor_sector = feedback.sensor_sector;
    pSensorAngle->transition_direction     = feedback.transition_direction;
    pSensorAngle->valid_transition_count   = feedback.valid_transition_count;
    pSensorAngle->invalid_transition_count = feedback.invalid_transition_count;
    pSensorAngle->transition_valid = feedback.transition_valid;
    return true;
}

static bool foc_motor_update_observer_angle(
    foc_observer_t *pObserver,
    const foc_alpha_beta_t *pCurrentAlphaBetaA,
    const foc_alpha_beta_t *pLastVoltageABV,
    float open_loop_angle_rad,
    float open_loop_speed_rad_s,
    foc_control_angle_t *pObserverAngle)
{
    foc_observer_run(pObserver,
                     pCurrentAlphaBetaA,
                     pLastVoltageABV,
                     open_loop_angle_rad,
                     open_loop_speed_rad_s);

    memset(pObserverAngle, 0, sizeof(*pObserverAngle));
    pObserverAngle->source = FOC_PHASE_SOURCE_OBSERVER;

    if ((!common_math_isfinite(pObserver->output.electrical_angle_rad)) ||
        (!common_math_isfinite(pObserver->output.electrical_speed_rad_s)))
    {
        return false;
    }

    pObserverAngle->valid = pObserver->output.valid;
    pObserverAngle->electrical_angle_rad = pObserver->output.electrical_angle_rad;
    pObserverAngle->electrical_speed_rad_s = pObserver->output.electrical_speed_rad_s;
    return pObserver->output.valid && pObserver->output.locked;
}

static void foc_motor_reset_hfi_debug(foc_motor_t *pMotor)
{
    memset(&pMotor->HfiDebug, 0, sizeof(pMotor->HfiDebug));
}

static void foc_motor_update_hfi_debug(foc_motor_t *pMotor,
                                       foc_current_loop_frame_t *pFrame)
{
    foc_hfi_debug_t *pDebug = &pMotor->HfiDebug;
    float sin_hfi = 0.0f;
    float cos_hfi = 1.0f;
    float iq_meas_a = pFrame->CurrentDQMeasA.q;
    float demod_sin_raw_a = 0.0f;
    float demod_cos_raw_a = 0.0f;

    if (!common_math_isfinite(iq_meas_a))
    {
        foc_motor_reset_hfi_debug(pMotor);
        pFrame->HfiDebug = pMotor->HfiDebug;
        return;
    }

    foc_math_sin_cos(pMotor->Observer.hfi_phase_rad,
                     &sin_hfi,
                     &cos_hfi);

    pDebug->CarrierSin = sin_hfi;
    pDebug->CarrierCos = cos_hfi;
    pDebug->InjectionVoltageV =
        pMotor->Observer.config.hfi_voltage_v * sin_hfi;

    pDebug->IqLpfA +=
        FOC_HFI_DEBUG_IQ_LPF_ALPHA * (iq_meas_a - pDebug->IqLpfA);
    pDebug->IqHfA = iq_meas_a - pDebug->IqLpfA;

    demod_sin_raw_a = 2.0f * pDebug->IqHfA * sin_hfi;
    demod_cos_raw_a = 2.0f * pDebug->IqHfA * cos_hfi;

    pDebug->DemodRawA = demod_sin_raw_a;
    pDebug->DemodCosRawA = demod_cos_raw_a;
    pDebug->DemodLpfA +=
        FOC_HFI_DEBUG_DEMOD_LPF_ALPHA *
        (pDebug->DemodRawA - pDebug->DemodLpfA);
    pDebug->DemodCosLpfA +=
        FOC_HFI_DEBUG_DEMOD_LPF_ALPHA *
        (pDebug->DemodCosRawA - pDebug->DemodCosLpfA);
    pDebug->DemodAmpA =
        common_math_sqrtf((pDebug->DemodLpfA * pDebug->DemodLpfA) +
                          (pDebug->DemodCosLpfA * pDebug->DemodCosLpfA));
    pDebug->DemodPhaseRad =
        common_math_atan2f(pDebug->DemodCosLpfA,
                           pDebug->DemodLpfA);

    pFrame->HfiDebug = *pDebug;
}

static foc_motor_control_state_t foc_motor_choose_control_state_from_flags(
    const foc_motor_t *pMotor)
{
    if ((pMotor->fault_flags != FOC_FAULT_NONE) ||
        (pMotor->CurrentSense.fault_flags != FOC_FAULT_NONE))
    {
        return FOC_MOTOR_CONTROL_STATE_FAULT;
    }

    if (!pMotor->CurrentSense.offset_ready)
    {
        return FOC_MOTOR_CONTROL_STATE_CURRENT_OFFSET_CALIBRATION;
    }

    if (pMotor->PhaseResistance.Enable)
    {
        return FOC_MOTOR_CONTROL_STATE_IDENT_RESISTANCE;
    }

    if (pMotor->PhaseInductance.Enable)
    {
        return FOC_MOTOR_CONTROL_STATE_IDENT_INDUCTANCE;
    }

    if (pMotor->OutputVoltageTest.Enable)
    {
        return FOC_MOTOR_CONTROL_STATE_OUTPUT_VOLTAGE_TEST;
    }

    if (!pMotor->run_request)
    {
        return FOC_MOTOR_CONTROL_STATE_STOPPED;
    }

    if (pMotor->RotorAlignment.Enable)
    {
        return FOC_MOTOR_CONTROL_STATE_ROTOR_ALIGNMENT;
    }

    return FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL;
}

static bool foc_motor_debug_hfi_should_run(const foc_motor_t *pMotor)
{
    return (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL) &&
           (pMotor->Observer.config.type == FOC_OBSERVER_TYPE_HFI);
}

static void foc_motor_reset_identification_runs(foc_motor_t *pMotor)
{
    if (pMotor == 0)
    {
        return;
    }

    pMotor->PhaseResistance.Enable = false;
    pMotor->PhaseResistance.Active = false;
    pMotor->PhaseInductance.Enable = false;
    pMotor->PhaseInductance.Active = false;
    pMotor->OutputVoltageTest.Enable = false;
    pMotor->OutputVoltageTest.Active = false;
}

static void foc_motor_init_output_voltage_test(foc_output_voltage_test_t *test)
{
    if (test == 0)
    {
        return;
    }

    memset(test, 0, sizeof(*test));
    test->LineResistanceOhm = FOC_OUTPUT_VOLTAGE_TEST_LINE_RESISTANCE_OHM;
    test->LineVoltageV = FOC_OUTPUT_VOLTAGE_TEST_LINE_VOLTAGE_V;
    test->LineVoltageStartV = FOC_OUTPUT_VOLTAGE_TEST_START_VOLTAGE_V;
    test->RampTimeS = FOC_OUTPUT_VOLTAGE_TEST_RAMP_TIME_S;
    test->SampleTimeS = FOC_OUTPUT_VOLTAGE_TEST_SAMPLE_TIME_S;
    test->MaxCurrentA = FOC_OUTPUT_VOLTAGE_TEST_MAX_CURRENT_A;
}

static void foc_motor_reset_output_voltage_test_run(
    foc_output_voltage_test_t *test)
{
    if (test == 0)
    {
        return;
    }

    test->Active = true;
    test->Done = false;
    test->Fault = false;
    test->ElapsedS = 0.0f;
    test->VoltageRefV = 0.0f;
    test->LineCurrentA = 0.0f;
    test->CurrentAvgA = 0.0f;
    test->EstimatedLineVoltageV = 0.0f;
    test->EffectiveGain = 0.0f;
    test->SampleCount = 0U;
    test->CurrentSumA = 0.0f;
}

static void foc_motor_apply_phase_resistance_result(foc_motor_t *pMotor)
{
    float sample_period_s = 0.0f;
    float phase_resistance_ohm = 0.0f;

    if (pMotor == 0)
    {
        return;
    }

    if ((pMotor->Identification.result.valid_mask &
         FOC_ID_RESULT_RESISTANCE) == 0U)
    {
        return;
    }

    phase_resistance_ohm =
        pMotor->Identification.result.phase_resistance_ohm;
    if ((!common_math_isfinite(phase_resistance_ohm)) ||
        (phase_resistance_ohm <= 0.0f))
    {
        return;
    }

    pMotor->MotorParams.phase_resistance_ohm = phase_resistance_ohm;
    sample_period_s = pMotor->current_ctrl.sample_period_s;
    foc_current_controller_init(&pMotor->current_ctrl,
                                &pMotor->MotorParams,
                                &pMotor->limits,
                                sample_period_s);
    pMotor->Observer.config.motor = pMotor->MotorParams;
    foc_observer_reset(&pMotor->Observer);
}

static void foc_motor_apply_phase_inductance_result(foc_motor_t *pMotor)
{
    float sample_period_s = 0.0f;
    float ld_h = 0.0f;
    float lq_h = 0.0f;

    if (pMotor == 0)
    {
        return;
    }

    if ((pMotor->Identification.result.valid_mask & FOC_ID_RESULT_LD) != 0U)
    {
        ld_h = pMotor->Identification.result.ld_h;
        if (common_math_isfinite(ld_h) && (ld_h > 0.0f))
        {
            pMotor->MotorParams.ld_h = ld_h;
        }
    }

    if ((pMotor->Identification.result.valid_mask & FOC_ID_RESULT_LQ) != 0U)
    {
        lq_h = pMotor->Identification.result.lq_h;
        if (common_math_isfinite(lq_h) && (lq_h > 0.0f))
        {
            pMotor->MotorParams.lq_h = lq_h;
        }
    }

    sample_period_s = pMotor->current_ctrl.sample_period_s;
    foc_current_controller_init(&pMotor->current_ctrl,
                                &pMotor->MotorParams,
                                &pMotor->limits,
                                sample_period_s);
    pMotor->Observer.config.motor = pMotor->MotorParams;
    foc_observer_reset(&pMotor->Observer);
}

static void foc_motor_update_debug_values(foc_motor_t *pMotor)
{
    foc_current_loop_frame_t *pSnapshot = &pMotor->TelemetrySnapshot;

    ObserverMinusHall_rad =
        foc_math_wrap_pm_pi(
            pSnapshot->ObserverElectricalAngle.electrical_angle_rad -
            pSnapshot->HallElectricalAngle.electrical_angle_rad);

    ObserverMinusOpenLoop_rad =
        foc_math_wrap_pm_pi(
            pSnapshot->ObserverElectricalAngle.electrical_angle_rad -
            pMotor->AngleState.OpenLoopAngle.electrical_angle_rad);

    if (foc_motor_debug_hfi_should_run(pMotor))
    {
        foc_motor_update_hfi_debug(pMotor, pSnapshot);
    }
    else
    {
        foc_motor_reset_hfi_debug(pMotor);
        pSnapshot->HfiDebug = pMotor->HfiDebug;
    }
}

static void foc_motor_add_hfi_injection_voltage(
    foc_motor_t *pMotor,
    foc_current_loop_frame_t *pFrame)
{
    float sin_theta = 0.0f;
    float cos_theta = 1.0f;
    float sin_hfi = 0.0f;
    float injection_v = 0.0f;

    foc_math_sin_cos(pFrame->ControlElectricalAngle.electrical_angle_rad,
                     &sin_theta,
                     &cos_theta);
    foc_math_sin_cos(pMotor->Observer.hfi_phase_rad, &sin_hfi, 0);
    injection_v = pMotor->Observer.config.hfi_voltage_v * sin_hfi;

    pFrame->ObserverInjectionABV.alpha = injection_v * cos_theta;
    pFrame->ObserverInjectionABV.beta = injection_v * sin_theta;
    pMotor->Observer.output.injection_v_ab = pFrame->ObserverInjectionABV;
    pFrame->VoltageABOutV.alpha += pFrame->ObserverInjectionABV.alpha;
    pFrame->VoltageABOutV.beta += pFrame->ObserverInjectionABV.beta;
}

static void foc_motor_apply_output_voltage_compensation(
    foc_motor_t *pMotor,
    foc_current_loop_frame_t *pFrame)
{
    foc_deadtime_config_t DeadtimeConfig;

    if ((pMotor == 0) || (pFrame == 0))
    {
        return;
    }

    DeadtimeConfig.enabled =
        pMotor->limits.deadtime_comp_voltage_v > 0.0f;
    DeadtimeConfig.compensation_voltage_v =
        pMotor->limits.deadtime_comp_voltage_v;
    DeadtimeConfig.current_threshold_a =
        FOC_DEADTIME_COMP_CURRENT_THRESHOLD_A;

    foc_deadtime_compensate(&DeadtimeConfig,
                            &pFrame->CurrentABCA,
                            &pFrame->VoltageABOutV);
}

static void foc_motor_publish_current_loop_snapshot(
    foc_motor_t *pMotor,
    const foc_current_loop_frame_t *pFrame)
{
    foc_current_loop_frame_t *pSnapshot = &pMotor->TelemetrySnapshot;

    pSnapshot->BusVoltageV = pFrame->BusVoltageV;

    pSnapshot->CurrentABCA.a = pFrame->CurrentABCA.a;
    pSnapshot->CurrentABCA.b = pFrame->CurrentABCA.b;
    pSnapshot->CurrentABCA.c = pFrame->CurrentABCA.c;

    pSnapshot->CurrentAlphaBetaA.alpha = pFrame->CurrentAlphaBetaA.alpha;
    pSnapshot->CurrentAlphaBetaA.beta = pFrame->CurrentAlphaBetaA.beta;

    pSnapshot->ControlElectricalAngle.valid =
        pFrame->ControlElectricalAngle.valid;
    pSnapshot->ControlElectricalAngle.source =
        pFrame->ControlElectricalAngle.source;
    pSnapshot->ControlElectricalAngle.electrical_angle_rad =
        pFrame->ControlElectricalAngle.electrical_angle_rad;
    pSnapshot->ControlElectricalAngle.electrical_speed_rad_s =
        pFrame->ControlElectricalAngle.electrical_speed_rad_s;
    pSnapshot->ControlElectricalAngle.sensor_state =
        pFrame->ControlElectricalAngle.sensor_state;
    pSnapshot->ControlElectricalAngle.sensor_sector =
        pFrame->ControlElectricalAngle.sensor_sector;
    pSnapshot->ControlElectricalAngle.transition_direction =
        pFrame->ControlElectricalAngle.transition_direction;
    pSnapshot->ControlElectricalAngle.valid_transition_count =
        pFrame->ControlElectricalAngle.valid_transition_count;
    pSnapshot->ControlElectricalAngle.invalid_transition_count =
        pFrame->ControlElectricalAngle.invalid_transition_count;
    pSnapshot->ControlElectricalAngle.transition_valid =
        pFrame->ControlElectricalAngle.transition_valid;

    pSnapshot->HallElectricalAngle.valid =
        pFrame->HallElectricalAngle.valid;
    pSnapshot->HallElectricalAngle.source =
        pFrame->HallElectricalAngle.source;
    pSnapshot->HallElectricalAngle.electrical_angle_rad =
        pFrame->HallElectricalAngle.electrical_angle_rad;
    pSnapshot->HallElectricalAngle.electrical_speed_rad_s =
        pFrame->HallElectricalAngle.electrical_speed_rad_s;
    pSnapshot->HallElectricalAngle.sensor_state =
        pFrame->HallElectricalAngle.sensor_state;
    pSnapshot->HallElectricalAngle.sensor_sector =
        pFrame->HallElectricalAngle.sensor_sector;
    pSnapshot->HallElectricalAngle.transition_direction =
        pFrame->HallElectricalAngle.transition_direction;
    pSnapshot->HallElectricalAngle.valid_transition_count =
        pFrame->HallElectricalAngle.valid_transition_count;
    pSnapshot->HallElectricalAngle.invalid_transition_count =
        pFrame->HallElectricalAngle.invalid_transition_count;
    pSnapshot->HallElectricalAngle.transition_valid =
        pFrame->HallElectricalAngle.transition_valid;

    pSnapshot->ObserverElectricalAngle.valid =
        pFrame->ObserverElectricalAngle.valid;
    pSnapshot->ObserverElectricalAngle.source =
        pFrame->ObserverElectricalAngle.source;
    pSnapshot->ObserverElectricalAngle.electrical_angle_rad =
        pFrame->ObserverElectricalAngle.electrical_angle_rad;
    pSnapshot->ObserverElectricalAngle.electrical_speed_rad_s =
        pFrame->ObserverElectricalAngle.electrical_speed_rad_s;
    pSnapshot->ObserverElectricalAngle.sensor_state =
        pFrame->ObserverElectricalAngle.sensor_state;
    pSnapshot->ObserverElectricalAngle.sensor_sector =
        pFrame->ObserverElectricalAngle.sensor_sector;
    pSnapshot->ObserverElectricalAngle.transition_direction =
        pFrame->ObserverElectricalAngle.transition_direction;
    pSnapshot->ObserverElectricalAngle.valid_transition_count =
        pFrame->ObserverElectricalAngle.valid_transition_count;
    pSnapshot->ObserverElectricalAngle.invalid_transition_count =
        pFrame->ObserverElectricalAngle.invalid_transition_count;
    pSnapshot->ObserverElectricalAngle.transition_valid =
        pFrame->ObserverElectricalAngle.transition_valid;
    pSnapshot->ObserverControlReady = pFrame->ObserverControlReady;

    pSnapshot->CurrentDQMeasA.d = pFrame->CurrentDQMeasA.d;
    pSnapshot->CurrentDQMeasA.q = pFrame->CurrentDQMeasA.q;
    pSnapshot->CurrentDQRefA.d = pFrame->CurrentDQRefA.d;
    pSnapshot->CurrentDQRefA.q = pFrame->CurrentDQRefA.q;

    pSnapshot->VdDecouple = pFrame->VdDecouple;
    pSnapshot->VqDecouple = pFrame->VqDecouple;
    pSnapshot->VoltageLimitV = pFrame->VoltageLimitV;

    pSnapshot->VoltageDQOutV.d = pFrame->VoltageDQOutV.d;
    pSnapshot->VoltageDQOutV.q = pFrame->VoltageDQOutV.q;
    pSnapshot->VoltageABOutV.alpha = pFrame->VoltageABOutV.alpha;
    pSnapshot->VoltageABOutV.beta = pFrame->VoltageABOutV.beta;
    pSnapshot->ObserverInjectionABV.alpha =
        pFrame->ObserverInjectionABV.alpha;
    pSnapshot->ObserverInjectionABV.beta =
        pFrame->ObserverInjectionABV.beta;

    pSnapshot->HfiDebug.CarrierSin = pFrame->HfiDebug.CarrierSin;
    pSnapshot->HfiDebug.CarrierCos = pFrame->HfiDebug.CarrierCos;
    pSnapshot->HfiDebug.InjectionVoltageV =
        pFrame->HfiDebug.InjectionVoltageV;
    pSnapshot->HfiDebug.IqLpfA = pFrame->HfiDebug.IqLpfA;
    pSnapshot->HfiDebug.IqHfA = pFrame->HfiDebug.IqHfA;
    pSnapshot->HfiDebug.DemodRawA = pFrame->HfiDebug.DemodRawA;
    pSnapshot->HfiDebug.DemodLpfA = pFrame->HfiDebug.DemodLpfA;
    pSnapshot->HfiDebug.DemodCosRawA = pFrame->HfiDebug.DemodCosRawA;
    pSnapshot->HfiDebug.DemodCosLpfA = pFrame->HfiDebug.DemodCosLpfA;
    pSnapshot->HfiDebug.DemodAmpA = pFrame->HfiDebug.DemodAmpA;
    pSnapshot->HfiDebug.DemodPhaseRad = pFrame->HfiDebug.DemodPhaseRad;

    pSnapshot->TauCmd_Nm = pFrame->TauCmd_Nm;
    pSnapshot->SpeedMeas_rad_s = pFrame->SpeedMeas_rad_s;
    pSnapshot->PositionMeas_rad = pFrame->PositionMeas_rad;

    pSnapshot->Duty.duty_a = pFrame->Duty.duty_a;
    pSnapshot->Duty.duty_b = pFrame->Duty.duty_b;
    pSnapshot->Duty.duty_c = pFrame->Duty.duty_c;
}

void foc_motor_init(foc_motor_t *pMotor, const foc_port_t *pPort)
{
    foc_motor_config_t config;
    float sample_period_s;

    if (pMotor == 0)
    {
        return;
    }

    foc_parameters_load_defaults(&config);
    sample_period_s = config.sample_period_s > 0.0f ?
                      config.sample_period_s : FOC_CFG_SAMPLE_PERIOD_S;

    memset(pMotor, 0, sizeof(*pMotor));

    if (pPort != 0)
    {
        pMotor->port = *pPort;
    }

    pMotor->MotorParams = config.motor;
    pMotor->limits = config.limits;
    foc_motor_init_output_voltage_test(&pMotor->OutputVoltageTest);
    foc_rotor_alignment_init(&pMotor->RotorAlignment);
    foc_phase_resistance_measurement_init(&pMotor->PhaseResistance);
    foc_phase_inductance_measurement_init(&pMotor->PhaseInductance);
    foc_identification_init(&pMotor->Identification, sample_period_s);
    pMotor->AngleState.FeedbackSource = config.feedback_source;
    pMotor->AngleState.OpenLoopAngle.valid = true;
    pMotor->AngleState.OpenLoopAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;

    config.observer.sample_period_s = sample_period_s;
    config.observer.motor = pMotor->MotorParams;

    foc_current_sense_init(&pMotor->CurrentSense, &config.current_sense);
    foc_current_controller_init(&pMotor->current_ctrl,
                                &pMotor->MotorParams,
                                &pMotor->limits,
                                sample_period_s);
    foc_observer_init(&pMotor->Observer, &config.observer);
    pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
}

void foc_motor_reset(foc_motor_t *pMotor)
{
    foc_port_t port;

    if (pMotor == 0)
    {
        return;
    }

    port = pMotor->port;
    foc_motor_init(pMotor, &port);
}

void foc_motor_set_run_request(foc_motor_t *pMotor, bool enable)
{
    if (pMotor == 0)
    {
        return;
    }

    if (enable &&
        (pMotor->PhaseResistance.Enable ||
         pMotor->PhaseInductance.Enable ||
         pMotor->OutputVoltageTest.Enable))
    {
        return;
    }

    pMotor->run_request = enable;
    if (enable && (pMotor->port.pwm_enable_outputs != 0))
    {
        pMotor->port.pwm_enable_outputs(pMotor->port.user_data);
    }
    if (!enable)
    {
        foc_motor_reset_identification_runs(pMotor);
        foc_observer_reset(&pMotor->Observer);
        foc_current_sense_reset_offset(&pMotor->CurrentSense);
        foc_motor_disable_power_stage(pMotor);
    }

    pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
}

void foc_motor_set_mit_command(foc_motor_t *pMotor,
                               const foc_motor_mit_controller_t *pCommand)
{
    foc_motor_mit_controller_t command;

    if ((pMotor == 0) || (pCommand == 0))
    {
        return;
    }

    command = *pCommand;

    switch (command.Mode)
    {
    case FOC_MIT_MODE_TORQUE:
    case FOC_MIT_MODE_SPEED:
    case FOC_MIT_MODE_POSITION:
        break;

    case FOC_MIT_MODE_IDLE:
    default:
        foc_motor_disable_mit(pMotor);
        return;
    }

    if (!common_math_isfinite(command.TauRef_Nm))
    {
        command.TauRef_Nm = 0.0f;
    }
    if (!common_math_isfinite(command.SpeedRef_rad_s))
    {
        command.SpeedRef_rad_s = 0.0f;
    }
    if (!common_math_isfinite(command.PositionRef_rad))
    {
        command.PositionRef_rad = 0.0f;
    }
    if ((!common_math_isfinite(command.Kp_Nm_per_rad)) ||
        (command.Kp_Nm_per_rad < 0.0f))
    {
        command.Kp_Nm_per_rad = 0.0f;
    }
    if ((!common_math_isfinite(command.Kd_Nm_per_rad_s)) ||
        (command.Kd_Nm_per_rad_s < 0.0f))
    {
        command.Kd_Nm_per_rad_s = 0.0f;
    }

    pMotor->MitController.TauRef_Nm = command.TauRef_Nm;
    pMotor->MitController.SpeedRef_rad_s = command.SpeedRef_rad_s;
    pMotor->MitController.PositionRef_rad = command.PositionRef_rad;
    pMotor->MitController.Kp_Nm_per_rad = command.Kp_Nm_per_rad;
    pMotor->MitController.Kd_Nm_per_rad_s = command.Kd_Nm_per_rad_s;
    pMotor->MitController.Mode = command.Mode;
}

void foc_motor_disable_mit(foc_motor_t *pMotor)
{
    if (pMotor == 0)
    {
        return;
    }

    memset(&pMotor->MitController, 0, sizeof(pMotor->MitController));
    pMotor->RequestedCurrentDQRefA.d = 0.0f;
    pMotor->RequestedCurrentDQRefA.q = 0.0f;
    pMotor->TelemetrySnapshot.TauCmd_Nm = 0.0f;
}

bool foc_motor_clear_faults(foc_motor_t *pMotor)
{
    bool hardware_fault = false;

    if ((pMotor == 0) || pMotor->run_request)
    {
        return false;
    }

    if (pMotor->port.hardware_fault_active != 0)
    {
        hardware_fault = pMotor->port.hardware_fault_active(pMotor->port.user_data);
    }

    if (hardware_fault && (pMotor->port.clear_hardware_fault != 0))
    {
        hardware_fault =
            !pMotor->port.clear_hardware_fault(pMotor->port.user_data);
    }

    if (hardware_fault)
    {
        return false;
    }

    pMotor->fault_flags = FOC_FAULT_NONE;
    pMotor->CurrentSense.fault_flags = FOC_FAULT_NONE;
    pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
    return true;
}

void foc_motor_latch_fault(foc_motor_t *pMotor, uint32_t fault_flags)
{
    if ((pMotor == 0) || (fault_flags == FOC_FAULT_NONE))
    {
        return;
    }

    foc_motor_reset_identification_runs(pMotor);
    pMotor->fault_flags |= fault_flags;
    pMotor->ControlState = FOC_MOTOR_CONTROL_STATE_FAULT;
    foc_motor_disable_power_stage(pMotor);
}

bool foc_motor_start_phase_resistance_measurement(foc_motor_t *pMotor)
{
    if (pMotor == 0)
    {
        return false;
    }

    if ((pMotor->fault_flags != FOC_FAULT_NONE) ||
        (pMotor->CurrentSense.fault_flags != FOC_FAULT_NONE) ||
        (!pMotor->CurrentSense.offset_ready) ||
        pMotor->run_request)
    {
        return false;
    }

    foc_motor_reset_identification_runs(pMotor);
    foc_identification_reset(&pMotor->Identification);
    foc_phase_resistance_measurement_reset_run(&pMotor->PhaseResistance,
                                               &pMotor->Identification);
    pMotor->PhaseResistance.Enable = true;
    pMotor->PhaseResistance.Done = false;
    pMotor->PhaseResistance.Fault = false;
    pMotor->ControlState = FOC_MOTOR_CONTROL_STATE_IDENT_RESISTANCE;
    foc_current_controller_reset(&pMotor->current_ctrl);

    if (pMotor->port.pwm_enable_outputs != 0)
    {
        pMotor->port.pwm_enable_outputs(pMotor->port.user_data);
    }

    return true;
}

bool foc_motor_start_phase_inductance_measurement(foc_motor_t *pMotor,
                                                  bool d_axis)
{
    if (pMotor == 0)
    {
        return false;
    }

    if ((pMotor->fault_flags != FOC_FAULT_NONE) ||
        (pMotor->CurrentSense.fault_flags != FOC_FAULT_NONE) ||
        (!pMotor->CurrentSense.offset_ready) ||
        pMotor->run_request)
    {
        return false;
    }

    foc_motor_reset_identification_runs(pMotor);
    pMotor->PhaseInductance.DAxis = d_axis;
    foc_phase_inductance_measurement_reset_run(&pMotor->PhaseInductance,
                                               &pMotor->Identification);
    pMotor->PhaseInductance.Enable = true;
    pMotor->PhaseInductance.Done = false;
    pMotor->PhaseInductance.Fault = false;
    pMotor->ControlState = FOC_MOTOR_CONTROL_STATE_IDENT_INDUCTANCE;
    foc_current_controller_reset(&pMotor->current_ctrl);

    if (pMotor->port.pwm_enable_outputs != 0)
    {
        pMotor->port.pwm_enable_outputs(pMotor->port.user_data);
    }

    return true;
}

bool foc_motor_start_output_voltage_test(foc_motor_t *pMotor)
{
    if (pMotor == 0)
    {
        return false;
    }

    if ((pMotor->fault_flags != FOC_FAULT_NONE) ||
        (pMotor->CurrentSense.fault_flags != FOC_FAULT_NONE) ||
        (!pMotor->CurrentSense.offset_ready) ||
        pMotor->run_request)
    {
        return false;
    }

    foc_motor_reset_identification_runs(pMotor);
    foc_motor_reset_output_voltage_test_run(&pMotor->OutputVoltageTest);
    pMotor->OutputVoltageTest.Enable = true;
    pMotor->ControlState = FOC_MOTOR_CONTROL_STATE_OUTPUT_VOLTAGE_TEST;

    if (pMotor->port.pwm_enable_outputs != 0)
    {
        pMotor->port.pwm_enable_outputs(pMotor->port.user_data);
    }

    return true;
}

const foc_identification_result_t *
foc_motor_get_identification_result(const foc_motor_t *pMotor)
{
    if (pMotor == 0)
    {
        return 0;
    }

    return &pMotor->Identification.result;
}

void foc_motor_background(foc_motor_t *pMotor)
{
    if (pMotor == 0)
    {
        return;
    }

    if (!pMotor->PhaseResistance.Enable &&
        !pMotor->PhaseInductance.Enable &&
        !pMotor->OutputVoltageTest.Enable)
    {
        pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
    }
    foc_motor_update_debug_values(pMotor);

    if (pMotor->port.set_status_led != 0)
    {
        pMotor->port.set_status_led(pMotor->port.user_data,
                                    (pMotor->ControlState ==
                                     FOC_MOTOR_CONTROL_STATE_ROTOR_ALIGNMENT) ||
                                    (pMotor->ControlState ==
                                     FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL) ||
                                    (pMotor->ControlState ==
                                     FOC_MOTOR_CONTROL_STATE_IDENT_RESISTANCE) ||
                                    (pMotor->ControlState ==
                                     FOC_MOTOR_CONTROL_STATE_IDENT_INDUCTANCE) ||
                                    (pMotor->ControlState ==
                                     FOC_MOTOR_CONTROL_STATE_OUTPUT_VOLTAGE_TEST));
    }
}

void foc_motor_on_current_sample(foc_motor_t *pMotor,
                                 const foc_adc_raw_sample_t *pSample)
{
    foc_current_loop_frame_t *Frame = 0;
    foc_rotor_alignment_step_input_t RotorAlignInput;
    foc_rotor_alignment_step_output_t RotorAlignOutput;
    foc_phase_resistance_step_input_t ResistanceInput;
    foc_phase_resistance_step_output_t ResistanceOutput;
    foc_phase_inductance_step_input_t InductanceInput;
    foc_phase_inductance_step_output_t InductanceOutput;

    if ((pMotor == 0) || (pSample == 0))
    {
        return;
    }

    Frame = &pMotor->CurrentLoopFrame;
    memset(Frame, 0, sizeof(*Frame));
    Frame->Duty.duty_a = 0.5f;
    Frame->Duty.duty_b = 0.5f;
    Frame->Duty.duty_c = 0.5f;

    pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);

    /*
     * 入口模式门控：offset 校准只累加原始 ADC 样本，并保持功率级关闭；
     * stopped/fault 状态在这里立即退出。
     */
    switch (pMotor->ControlState)
    {
    case FOC_MOTOR_CONTROL_STATE_CURRENT_OFFSET_CALIBRATION:
    {
        uint32_t PhaseCount = 0U;
        uint32_t Index = 0U;

        foc_motor_disable_power_stage(pMotor);

        if (pMotor->CurrentSense.config.topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT)
        {
            PhaseCount = 3U;
        }
        else if (pMotor->CurrentSense.config.topology == FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT)
        {
            PhaseCount = 2U;
        }
        else
        {
            pMotor->CurrentSense.fault_flags |= FOC_FAULT_CURRENT_TOPOLOGY_UNSUPPORTED;
            pMotor->CurrentSense.status = FOC_CURRENT_SENSE_STATUS_FAULT;
            foc_motor_latch_fault(pMotor, pMotor->CurrentSense.fault_flags);
            return;
        }

        pMotor->CurrentSense.status = FOC_CURRENT_SENSE_STATUS_CALIBRATING;

        for (Index = 0U; Index < PhaseCount; ++Index)
        {
            uint16_t Raw = pSample->phase_raw[Index];

            if ((Raw < pMotor->CurrentSense.config.adc_raw_min) ||
                (Raw > pMotor->CurrentSense.config.adc_raw_max))
            {
                pMotor->CurrentSense.fault_flags |= FOC_FAULT_CURRENT_SATURATION;
                pMotor->CurrentSense.status = FOC_CURRENT_SENSE_STATUS_FAULT;
                foc_motor_latch_fault(pMotor, pMotor->CurrentSense.fault_flags);
                return;
            }

            pMotor->CurrentSense.offset_acc_sum[Index] += (float)Raw;
        }

        pMotor->CurrentSense.offset_sample_count++;
        if (pMotor->CurrentSense.offset_sample_count <
            pMotor->CurrentSense.config.offset_calibration_samples)
        {
            return;
        }

        for (Index = 0U; Index < PhaseCount; ++Index)
        {
            pMotor->CurrentSense.offset_raw[Index] =
                pMotor->CurrentSense.offset_acc_sum[Index] /
                (float)pMotor->CurrentSense.offset_sample_count;

            if (common_math_absf(pMotor->CurrentSense.offset_raw[Index] -
                                 pMotor->CurrentSense.config.offset_nominal_raw) >
                pMotor->CurrentSense.config.offset_max_deviation_raw)
            {
                pMotor->CurrentSense.fault_flags |= FOC_FAULT_CURRENT_OFFSET_INVALID;
                pMotor->CurrentSense.status = FOC_CURRENT_SENSE_STATUS_FAULT;
                foc_motor_latch_fault(pMotor, pMotor->CurrentSense.fault_flags);
                return;
            }
        }

        pMotor->CurrentSense.offset_ready = true;
        pMotor->CurrentSense.status = FOC_CURRENT_SENSE_STATUS_READY;
        pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
        return;
    }

    case FOC_MOTOR_CONTROL_STATE_STOPPED:
    case FOC_MOTOR_CONTROL_STATE_FAULT:
        foc_motor_disable_power_stage(pMotor);
        return;

    case FOC_MOTOR_CONTROL_STATE_ROTOR_ALIGNMENT:
    case FOC_MOTOR_CONTROL_STATE_IDENT_RESISTANCE:
    case FOC_MOTOR_CONTROL_STATE_IDENT_INDUCTANCE:
    case FOC_MOTOR_CONTROL_STATE_OUTPUT_VOLTAGE_TEST:
    case FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL:
        break;

    default:
        foc_motor_disable_power_stage(pMotor);
        return;
    }

    /* 将本拍 PWM 同步采样转换为相电流和 alpha-beta 电流。 */
    Frame->BusVoltageV =
        (float)pSample->vbus_raw *
        pMotor->CurrentSense.config.vbus_lsb_to_volt;

    Frame->CurrentABCA.a =
        ((float)pSample->phase_raw[0] - pMotor->CurrentSense.offset_raw[0]) *
        -pMotor->CurrentSense.config.current_lsb_to_amp[0];
    Frame->CurrentABCA.b =
        ((float)pSample->phase_raw[1] - pMotor->CurrentSense.offset_raw[1]) *
        -pMotor->CurrentSense.config.current_lsb_to_amp[1];

    if (pMotor->CurrentSense.config.topology == FOC_CURRENT_SENSE_TOPOLOGY_3_SHUNT)
    {
        Frame->CurrentABCA.c =
            ((float)pSample->phase_raw[2] - pMotor->CurrentSense.offset_raw[2]) *
            -pMotor->CurrentSense.config.current_lsb_to_amp[2];
    }
    else if (pMotor->CurrentSense.config.topology == FOC_CURRENT_SENSE_TOPOLOGY_2_SHUNT)
    {
        Frame->CurrentABCA.c = -(Frame->CurrentABCA.a + Frame->CurrentABCA.b);
    }
    else
    {
        foc_motor_disable_power_stage(pMotor);
        return;
    }

    Frame->CurrentAlphaBetaA.alpha = Frame->CurrentABCA.a;
    Frame->CurrentAlphaBetaA.beta =
        FOC_ONE_BY_SQRT3_F *
        (Frame->CurrentABCA.a + (2.0f * Frame->CurrentABCA.b));

    /*
     * 角度路径：转子对齐模式直接接管开环角度；电流控制模式正常推进开环角度，
     * 并按配置切换到 Hall/Encoder/Observer 等反馈角度。
     */
    if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_ROTOR_ALIGNMENT)
    {
        RotorAlignInput.sample_period_s = pMotor->current_ctrl.sample_period_s;
        RotorAlignInput.current_limit_a =
            common_math_maxf(pMotor->limits.max_iq_current_a, 0.0f);
        foc_rotor_alignment_step(&pMotor->RotorAlignment,
                                 &RotorAlignInput,
                                 &RotorAlignOutput);

        pMotor->AngleState.OpenLoopAngle.valid = true;
        pMotor->AngleState.OpenLoopAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        pMotor->AngleState.OpenLoopAngle.electrical_angle_rad =
            RotorAlignOutput.electrical_angle_rad;
        pMotor->AngleState.OpenLoopAngle.electrical_speed_rad_s = 0.0f;
    }
    else
    {
        foc_rotor_alignment_reset_run(&pMotor->RotorAlignment);
        foc_motor_step_open_loop_angle(&pMotor->AngleState.OpenLoopAngle,
                                       pMotor->current_ctrl.sample_period_s);
    }

    foc_motor_update_sensor_control_angle(&pMotor->port,
                                                FOC_FEEDBACK_SOURCE_HALL,
                                                &Frame->HallElectricalAngle);

    Frame->ObserverControlReady =
        foc_motor_update_observer_angle(
            &pMotor->Observer,
            &Frame->CurrentAlphaBetaA,
            &pMotor->LastVoltageABV,
            pMotor->AngleState.OpenLoopAngle.electrical_angle_rad,
            pMotor->AngleState.OpenLoopAngle.electrical_speed_rad_s,
            &Frame->ObserverElectricalAngle);
    pMotor->AngleState.ObserverAngle = Frame->ObserverElectricalAngle;

    if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_IDENT_RESISTANCE)
    {
        memset(&pMotor->AngleState.ControlAngle,
               0,
               sizeof(pMotor->AngleState.ControlAngle));
        pMotor->AngleState.ControlAngle.valid = true;
        pMotor->AngleState.ControlAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        pMotor->AngleState.ControlAngle.electrical_angle_rad =
            foc_math_wrap_0_2pi(pMotor->PhaseResistance.AngleRad);
        pMotor->AngleState.ControlAngle.electrical_speed_rad_s = 0.0f;
    }
    else if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_IDENT_INDUCTANCE)
    {
        memset(&pMotor->AngleState.ControlAngle,
               0,
               sizeof(pMotor->AngleState.ControlAngle));
        pMotor->AngleState.ControlAngle.valid = true;
        pMotor->AngleState.ControlAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        pMotor->AngleState.ControlAngle.electrical_angle_rad =
            foc_math_wrap_0_2pi(pMotor->PhaseInductance.AngleRad);
        pMotor->AngleState.ControlAngle.electrical_speed_rad_s = 0.0f;
    }
    else if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_OUTPUT_VOLTAGE_TEST)
    {
        memset(&pMotor->AngleState.ControlAngle,
               0,
               sizeof(pMotor->AngleState.ControlAngle));
        pMotor->AngleState.ControlAngle.valid = true;
        pMotor->AngleState.ControlAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        pMotor->AngleState.ControlAngle.electrical_angle_rad = 0.0f;
        pMotor->AngleState.ControlAngle.electrical_speed_rad_s = 0.0f;
    }
    else if (pMotor->ControlState != FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL)
    {
        pMotor->AngleState.ControlAngle = pMotor->AngleState.OpenLoopAngle;
    }
    else if (pMotor->AngleState.FeedbackSource == FOC_FEEDBACK_SOURCE_OPEN_LOOP)
    {
        pMotor->AngleState.ControlAngle = pMotor->AngleState.OpenLoopAngle;
    }
    else
    {
        const foc_control_angle_t *pClosedLoopAngle = 0;

        if (pMotor->AngleState.FeedbackSource == FOC_FEEDBACK_SOURCE_SENSORLESS)
        {
            if (!Frame->ObserverControlReady)
            {
                foc_motor_disable_power_stage(pMotor);
                return;
            }

            pClosedLoopAngle = &pMotor->AngleState.ObserverAngle;
        }
        else if ((pMotor->AngleState.FeedbackSource == FOC_FEEDBACK_SOURCE_HALL) ||
                 (pMotor->AngleState.FeedbackSource == FOC_FEEDBACK_SOURCE_ENCODER))
        {
            if (!foc_motor_update_sensor_control_angle(
                    &pMotor->port,
                    pMotor->AngleState.FeedbackSource,
                    &pMotor->AngleState.SensorAngle))
            {
                foc_motor_disable_power_stage(pMotor);
                return;
            }

            pClosedLoopAngle = &pMotor->AngleState.SensorAngle;
        }
        else
        {
            foc_motor_disable_power_stage(pMotor);
            return;
        }

        if (pMotor->AngleState.HandoffActive)
        {
            if (!foc_control_angle_blend(&pMotor->AngleState.OpenLoopAngle,
                                         pClosedLoopAngle,
                                         pMotor->AngleState.HandoffRatio,
                                         &pMotor->AngleState.ControlAngle))
            {
                foc_motor_disable_power_stage(pMotor);
                return;
            }
        }
        else
        {
            pMotor->AngleState.ControlAngle = *pClosedLoopAngle;
        }
    }

    if (!foc_control_angle_is_valid(&pMotor->AngleState.ControlAngle))
    {
        foc_motor_disable_power_stage(pMotor);
        return;
    }
    Frame->ControlElectricalAngle = pMotor->AngleState.ControlAngle;

    /* 根据当前 ControlState 生成 dq 参考并执行电流环输出。 */
    foc_math_park(&Frame->CurrentAlphaBetaA,
                  Frame->ControlElectricalAngle.electrical_angle_rad,
                  &Frame->CurrentDQMeasA);

    if (pMotor->MotorParams.pole_pairs > 0.0f)
    {
        Frame->SpeedMeas_rad_s =
            Frame->ControlElectricalAngle.electrical_speed_rad_s /
            pMotor->MotorParams.pole_pairs;
        Frame->PositionMeas_rad =
            Frame->ControlElectricalAngle.electrical_angle_rad /
            pMotor->MotorParams.pole_pairs;
    }

    if ((pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL) &&
        ((pMotor->MotorParams.torque_constant_nm_per_a <= 0.0f) ||
         (pMotor->MotorParams.pole_pairs <= 0.0f)))
    {
        foc_motor_disable_power_stage(pMotor);
        return;
    }

    Frame->VdDecouple =
        -Frame->ControlElectricalAngle.electrical_speed_rad_s *
        pMotor->MotorParams.lq_h *
        Frame->CurrentDQMeasA.q;
    Frame->VqDecouple =
        Frame->ControlElectricalAngle.electrical_speed_rad_s *
        ((pMotor->MotorParams.ld_h * Frame->CurrentDQMeasA.d) +
         pMotor->MotorParams.pm_flux_linkage_wb);

    if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_ROTOR_ALIGNMENT)
    {
        Frame->CurrentDQRefA.d = RotorAlignOutput.id_ref_a;
        Frame->CurrentDQRefA.q = 0.0f;
    }
    else if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL)
    {
        switch (pMotor->MitController.Mode)
        {
        case FOC_MIT_MODE_TORQUE:
            Frame->TauCmd_Nm =
                pMotor->MitController.TauRef_Nm;
            break;

        case FOC_MIT_MODE_SPEED:
            Frame->TauCmd_Nm =
                pMotor->MitController.TauRef_Nm +
                (pMotor->MitController.Kd_Nm_per_rad_s *
                 (pMotor->MitController.SpeedRef_rad_s -
                  Frame->SpeedMeas_rad_s));
            break;

        case FOC_MIT_MODE_POSITION:
            Frame->TauCmd_Nm =
                pMotor->MitController.TauRef_Nm +
                (pMotor->MitController.Kp_Nm_per_rad *
                 common_math_wrap_pm_pi(
                     pMotor->MitController.PositionRef_rad -
                     Frame->PositionMeas_rad)) +
                (pMotor->MitController.Kd_Nm_per_rad_s *
                 (pMotor->MitController.SpeedRef_rad_s -
                  Frame->SpeedMeas_rad_s));
            break;

        case FOC_MIT_MODE_IDLE:
        default:
            Frame->TauCmd_Nm =
                pMotor->RequestedCurrentDQRefA.q *
                pMotor->MotorParams.torque_constant_nm_per_a;
            break;
        }

        if ((pMotor->MitController.Mode == FOC_MIT_MODE_TORQUE) ||
            (pMotor->MitController.Mode == FOC_MIT_MODE_SPEED) ||
            (pMotor->MitController.Mode == FOC_MIT_MODE_POSITION))
        {
            float torque_constant_nm_per_a =
                pMotor->MotorParams.torque_constant_nm_per_a;
            float iq_limit_a =
                common_math_maxf(pMotor->limits.max_iq_current_a, 0.0f);
            float iq_ref_a = 0.0f;

            if (!common_math_isfinite(Frame->TauCmd_Nm))
            {
                Frame->TauCmd_Nm = 0.0f;
            }

            pMotor->RequestedCurrentDQRefA.d = 0.0f;
            pMotor->RequestedCurrentDQRefA.q = 0.0f;

            if (common_math_isfinite(torque_constant_nm_per_a) &&
                (torque_constant_nm_per_a > 0.0f) &&
                common_math_isfinite(iq_limit_a) &&
                (iq_limit_a > 0.0f))
            {
                iq_ref_a = Frame->TauCmd_Nm / torque_constant_nm_per_a;
                if (!common_math_isfinite(iq_ref_a))
                {
                    iq_ref_a = 0.0f;
                }

                pMotor->RequestedCurrentDQRefA.q =
                    common_math_clampf(iq_ref_a, -iq_limit_a, iq_limit_a);
            }
        }

        Frame->CurrentDQRefA = pMotor->RequestedCurrentDQRefA;
    }

    Frame->VoltageLimitV =
        Frame->BusVoltageV *
        pMotor->limits.max_modulation *
        FOC_ONE_BY_SQRT3_F;

    if ((!common_math_isfinite(Frame->VoltageLimitV)) ||
        (Frame->VoltageLimitV <= 0.0f))
    {
        foc_motor_disable_power_stage(pMotor);
        return;
    }

    if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_IDENT_RESISTANCE)
    {
        ResistanceInput.sample_period_s = pMotor->current_ctrl.sample_period_s;
        ResistanceInput.voltage_limit_v = Frame->VoltageLimitV;
        ResistanceInput.id_meas_a = Frame->CurrentDQMeasA.d;
        ResistanceInput.iq_meas_a = Frame->CurrentDQMeasA.q;
        foc_phase_resistance_measurement_step(&pMotor->PhaseResistance,
                                              &pMotor->Identification,
                                              &ResistanceInput,
                                              &ResistanceOutput);

        if (pMotor->PhaseResistance.Fault)
        {
            foc_motor_latch_fault(pMotor, FOC_FAULT_INTERNAL);
            return;
        }

        Frame->ControlElectricalAngle.valid = true;
        Frame->ControlElectricalAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        Frame->ControlElectricalAngle.electrical_angle_rad =
            ResistanceOutput.electrical_angle_rad;
        Frame->ControlElectricalAngle.electrical_speed_rad_s = 0.0f;
        pMotor->AngleState.ControlAngle = Frame->ControlElectricalAngle;

        if (ResistanceOutput.voltage_override)
        {
            Frame->VoltageDQOutV.d = ResistanceOutput.vd_ref_v;
            Frame->VoltageDQOutV.q = ResistanceOutput.vq_ref_v;
        }
        else
        {
            Frame->VoltageDQOutV.d = 0.0f;
            Frame->VoltageDQOutV.q = 0.0f;
        }

        foc_math_inverse_park(&Frame->VoltageDQOutV,
                              Frame->ControlElectricalAngle.electrical_angle_rad,
                              &Frame->VoltageABOutV);
        foc_motor_apply_output_voltage_compensation(pMotor, Frame);
        foc_math_svpwm(&Frame->VoltageABOutV,
                       Frame->BusVoltageV,
                       0.0f,
                       1.0f,
                       &Frame->Duty);
        pMotor->LastVoltageABV = Frame->VoltageABOutV;

        if (pMotor->port.pwm_write != NULL)
        {
            pMotor->port.pwm_write(pMotor->port.user_data, &Frame->Duty);
        }

        foc_motor_publish_current_loop_snapshot(pMotor, Frame);

        if (pMotor->PhaseResistance.Done)
        {
            foc_motor_apply_phase_resistance_result(pMotor);
            pMotor->PhaseResistance.Enable = false;
            pMotor->PhaseResistance.Active = false;
            foc_motor_disable_power_stage(pMotor);
            pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
        }

        return;
    }

    if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_IDENT_INDUCTANCE)
    {
        InductanceInput.sample_period_s = pMotor->current_ctrl.sample_period_s;
        InductanceInput.voltage_limit_v = Frame->VoltageLimitV;
        InductanceInput.id_meas_a = Frame->CurrentDQMeasA.d;
        InductanceInput.iq_meas_a = Frame->CurrentDQMeasA.q;
        foc_phase_inductance_measurement_step(&pMotor->PhaseInductance,
                                              &pMotor->Identification,
                                              &InductanceInput,
                                              &InductanceOutput);

        if (pMotor->PhaseInductance.Fault)
        {
            foc_motor_latch_fault(pMotor, FOC_FAULT_INTERNAL);
            return;
        }

        Frame->ControlElectricalAngle.valid = true;
        Frame->ControlElectricalAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        Frame->ControlElectricalAngle.electrical_angle_rad =
            InductanceOutput.electrical_angle_rad;
        Frame->ControlElectricalAngle.electrical_speed_rad_s = 0.0f;
        pMotor->AngleState.ControlAngle = Frame->ControlElectricalAngle;

        if (InductanceOutput.voltage_override)
        {
            Frame->VoltageDQOutV.d = InductanceOutput.vd_ref_v;
            Frame->VoltageDQOutV.q = InductanceOutput.vq_ref_v;
        }
        else
        {
            Frame->VoltageDQOutV.d = 0.0f;
            Frame->VoltageDQOutV.q = 0.0f;
        }

        foc_math_inverse_park(&Frame->VoltageDQOutV,
                              Frame->ControlElectricalAngle.electrical_angle_rad,
                              &Frame->VoltageABOutV);
        foc_motor_apply_output_voltage_compensation(pMotor, Frame);
        foc_math_svpwm(&Frame->VoltageABOutV,
                       Frame->BusVoltageV,
                       0.0f,
                       1.0f,
                       &Frame->Duty);
        pMotor->LastVoltageABV = Frame->VoltageABOutV;

        if (pMotor->port.pwm_write != NULL)
        {
            pMotor->port.pwm_write(pMotor->port.user_data, &Frame->Duty);
        }

        foc_motor_publish_current_loop_snapshot(pMotor, Frame);

        if (pMotor->PhaseInductance.Done)
        {
            foc_motor_apply_phase_inductance_result(pMotor);
            pMotor->PhaseInductance.Enable = false;
            pMotor->PhaseInductance.Active = false;
            foc_motor_disable_power_stage(pMotor);
            pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
        }

        return;
    }

    if (pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_OUTPUT_VOLTAGE_TEST)
    {
        foc_output_voltage_test_t *Test = &pMotor->OutputVoltageTest;
        float sample_period_s = pMotor->current_ctrl.sample_period_s;
        float line_resistance_ohm = Test->LineResistanceOhm;
        float line_voltage_v = Test->LineVoltageV;
        float line_voltage_start_v = Test->LineVoltageStartV;
        float ramp_time_s = Test->RampTimeS;
        float sample_time_s = Test->SampleTimeS;
        float target_voltage_v = 0.0f;
        float ramp_ratio = 1.0f;
        float current_ab_a = 0.5f * (Frame->CurrentABCA.a - Frame->CurrentABCA.b);

        if ((!common_math_isfinite(line_resistance_ohm)) ||
            (line_resistance_ohm <= 0.0f) ||
            (!common_math_isfinite(line_voltage_v)) ||
            (line_voltage_v <= 0.0f) ||
            (common_math_absf(current_ab_a) > Test->MaxCurrentA))
        {
            Test->Fault = true;
            foc_motor_latch_fault(pMotor, FOC_FAULT_INTERNAL);
            return;
        }

        line_voltage_v = common_math_clampf(line_voltage_v,
                                            0.0f,
                                            Frame->VoltageLimitV);
        if ((!common_math_isfinite(line_voltage_start_v)) ||
            (line_voltage_start_v < 0.0f) ||
            (line_voltage_start_v > line_voltage_v))
        {
            line_voltage_start_v = 0.0f;
        }

        Test->Active = true;
        Test->ElapsedS += sample_period_s;
        if ((!common_math_isfinite(ramp_time_s)) ||
            (ramp_time_s <= sample_period_s))
        {
            ramp_time_s = 0.0f;
            ramp_ratio = 1.0f;
        }
        else
        {
            ramp_ratio = common_math_clampf(Test->ElapsedS / ramp_time_s,
                                            0.0f,
                                            1.0f);
        }

        target_voltage_v =
            line_voltage_start_v +
            ((line_voltage_v - line_voltage_start_v) * ramp_ratio);
        Test->VoltageRefV = target_voltage_v;
        Test->LineCurrentA = current_ab_a;

        if (Test->ElapsedS >= ramp_time_s)
        {
            Test->CurrentSumA += current_ab_a;
            Test->SampleCount++;
            Test->CurrentAvgA =
                Test->CurrentSumA / (float)Test->SampleCount;
            Test->EstimatedLineVoltageV =
                Test->CurrentAvgA * line_resistance_ohm;
            if (common_math_absf(target_voltage_v) > 1.0e-6f)
            {
                Test->EffectiveGain =
                    Test->EstimatedLineVoltageV / target_voltage_v;
            }
        }

        if ((!common_math_isfinite(sample_time_s)) ||
            (sample_time_s <= sample_period_s))
        {
            sample_time_s = sample_period_s;
        }

        Frame->VoltageABOutV.alpha = 0.5f * target_voltage_v;
        Frame->VoltageABOutV.beta =
            FOC_ONE_BY_SQRT3_F * 0.5f * target_voltage_v;
        foc_motor_apply_output_voltage_compensation(pMotor, Frame);
        foc_math_svpwm(&Frame->VoltageABOutV,
                       Frame->BusVoltageV,
                       0.0f,
                       1.0f,
                       &Frame->Duty);
        pMotor->LastVoltageABV = Frame->VoltageABOutV;

        if (pMotor->port.pwm_write != NULL)
        {
            pMotor->port.pwm_write(pMotor->port.user_data, &Frame->Duty);
        }

        foc_motor_publish_current_loop_snapshot(pMotor, Frame);

        if ((Test->ElapsedS - ramp_time_s) >= sample_time_s)
        {
            Test->Done = true;
            Test->Enable = false;
            Test->Active = false;
            foc_motor_disable_power_stage(pMotor);
            pMotor->ControlState = foc_motor_choose_control_state_from_flags(pMotor);
        }

        return;
    }

    common_pi_set_limits(&pMotor->current_ctrl.DAxis,
                         Frame->VoltageLimitV,
                         Frame->VoltageLimitV);
    common_pi_set_limits(&pMotor->current_ctrl.QAxis,
                         Frame->VoltageLimitV,
                         Frame->VoltageLimitV);

    Frame->VoltageDQOutV.d =
        common_pi_run(&pMotor->current_ctrl.DAxis,
                      Frame->CurrentDQRefA.d - Frame->CurrentDQMeasA.d,
                      pMotor->current_ctrl.sample_period_s) +
        Frame->VdDecouple;
    Frame->VoltageDQOutV.q =
        common_pi_run(&pMotor->current_ctrl.QAxis,
                      Frame->CurrentDQRefA.q - Frame->CurrentDQMeasA.q,
                      pMotor->current_ctrl.sample_period_s) +
        Frame->VqDecouple;

    foc_math_inverse_park(&Frame->VoltageDQOutV,
                          Frame->ControlElectricalAngle.electrical_angle_rad,
                          &Frame->VoltageABOutV);

    if ((pMotor->ControlState == FOC_MOTOR_CONTROL_STATE_CURRENT_CONTROL) &&
        (pMotor->Observer.config.type == FOC_OBSERVER_TYPE_HFI))
    {
        foc_motor_add_hfi_injection_voltage(pMotor, Frame);
    }

    foc_motor_apply_output_voltage_compensation(pMotor, Frame);

    foc_math_svpwm(&Frame->VoltageABOutV,
                   Frame->BusVoltageV,
                   0.0f,
                   1.0f,
                   &Frame->Duty);

    /* 保存本拍实际输出电压，供下一拍 observer 使用。 */
    pMotor->LastVoltageABV = Frame->VoltageABOutV;

    if (pMotor->port.pwm_write != NULL)
    {
        pMotor->port.pwm_write(pMotor->port.user_data, &Frame->Duty);
    }
    
    foc_motor_publish_current_loop_snapshot(pMotor, Frame);

}
