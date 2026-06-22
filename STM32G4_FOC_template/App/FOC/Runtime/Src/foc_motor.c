/**
 * @file    foc_motor.c
 * @brief   Thin top-level FOC current-loop runtime.
 */
#include "foc_motor.h"

#include <string.h>

#include "common_math.h"
#include "common_pi.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_parameters.h"

float test = 1.0f;
float volatile CurrentDQRefA_q = 0.2f;
float volatile ObserverMinusHall_rad = 0.0f;
float volatile ObserverMinusOpenLoop_rad = 0.0f;

#define FOC_HFI_DEBUG_IQ_LPF_ALPHA      (0.02f)
#define FOC_HFI_DEBUG_DEMOD_LPF_ALPHA   (0.03f)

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

    pMotor->run_request = enable;
    pMotor->port.pwm_enable_outputs(pMotor->port.user_data);
    if (!enable)
    {
        foc_observer_reset(&pMotor->Observer);
        foc_current_sense_reset_offset(&pMotor->CurrentSense);
        foc_motor_disable_power_stage(pMotor);
    }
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
    return true;
}

void foc_motor_latch_fault(foc_motor_t *pMotor, uint32_t fault_flags)
{
    if ((pMotor == 0) || (fault_flags == FOC_FAULT_NONE))
    {
        return;
    }

    pMotor->fault_flags |= fault_flags;
    foc_motor_disable_power_stage(pMotor);
}

void foc_motor_background(foc_motor_t *pMotor, float command_unit)
{
    (void)command_unit;

    if (pMotor == 0)
    {
        return;
    }

    if (pMotor->port.set_status_led != 0)
    {
        pMotor->port.set_status_led(pMotor->port.user_data,
                                    pMotor->run_request &&
                                    (pMotor->fault_flags == FOC_FAULT_NONE));
    }
}

void foc_motor_on_current_sample(foc_motor_t *pMotor,
                                 const foc_adc_raw_sample_t *pSample)
{
    foc_current_loop_frame_t *Frame = 0;
    bool ObserverControlReady = false;
    bool RotorAlignActive = false;
    bool PhaseResistanceActive = false;
    bool PhaseInductanceActive = false;
    bool HfiActive = false;
    foc_rotor_alignment_step_input_t RotorAlignInput;
    foc_rotor_alignment_step_output_t RotorAlignOutput;
    foc_phase_resistance_step_input_t PhaseResistanceInput;
    foc_phase_resistance_step_output_t PhaseResistanceOutput;
    foc_phase_inductance_step_input_t PhaseInductanceInput;
    foc_phase_inductance_step_output_t PhaseInductanceOutput;
    float PiVoltageLimitV = 0.0f;

    if ((pMotor == 0) || (pSample == 0))
    {
        return;
    }

    Frame = &pMotor->CurrentLoopFrame;
    memset(Frame, 0, sizeof(*Frame));
    Frame->Duty.duty_a = 0.5f;
    Frame->Duty.duty_b = 0.5f;
    Frame->Duty.duty_c = 0.5f;

    // 1. 校准电流传感器偏置，确保后续电流测量的准确性。校准期间不更新其他状态，不允许使能......
    //
    if (!pMotor->CurrentSense.offset_ready)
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
        return;
    }

    // 2. 将原始 ADC 采样转换为物理电流值，并进行必要的坐标变换。电流测量的准确性直接影响控制性能和系统稳定性......
    //
   Frame->BusVoltageV =
       (float)pSample->vbus_raw *
       pMotor->CurrentSense.config.vbus_lsb_to_volt;
		// Frame->BusVoltageV = 12.0f;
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

    if(!pMotor->run_request || pMotor->fault_flags != FOC_FAULT_NONE)
    {
        foc_motor_disable_power_stage(pMotor);
        return;
    }

    // 3. 更新电机状态，包括电角度、速度、位置等。状态更新的准确性和及时性对于实现高性能 FOC 控制至关重要......
    //
    Frame->CurrentAlphaBetaA.alpha = Frame->CurrentABCA.a;
    Frame->CurrentAlphaBetaA.beta =
        FOC_ONE_BY_SQRT3_F *
        (Frame->CurrentABCA.a + (2.0f * Frame->CurrentABCA.b));

    PhaseResistanceActive = pMotor->PhaseResistance.Enable;
    PhaseInductanceActive =
        (!PhaseResistanceActive) && pMotor->PhaseInductance.Enable;
    RotorAlignActive =
        pMotor->RotorAlignment.Enable &&
        (!PhaseResistanceActive) &&
        (!PhaseInductanceActive);
    HfiActive =
        (pMotor->Observer.config.type == FOC_OBSERVER_TYPE_HFI) &&
        (!RotorAlignActive) &&
        (!PhaseResistanceActive) &&
        (!PhaseInductanceActive);
    if (PhaseResistanceActive)
    {
        foc_rotor_alignment_reset_run(&pMotor->RotorAlignment);
        pMotor->PhaseInductance.Active = false;
        pMotor->PhaseInductance.VoltageRefV = 0.0f;
        pMotor->PhaseInductance.HasLastCurrent = false;
        pMotor->AngleState.OpenLoopAngle.valid = true;
        pMotor->AngleState.OpenLoopAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        pMotor->AngleState.OpenLoopAngle.electrical_angle_rad =
            foc_math_wrap_0_2pi(pMotor->PhaseResistance.AngleRad);
        pMotor->AngleState.OpenLoopAngle.electrical_speed_rad_s = 0.0f;
    }
    else if (PhaseInductanceActive)
    {
        foc_rotor_alignment_reset_run(&pMotor->RotorAlignment);
        pMotor->PhaseResistance.Active = false;
        pMotor->PhaseResistance.VoltageRefV = 0.0f;
        pMotor->AngleState.OpenLoopAngle.valid = true;
        pMotor->AngleState.OpenLoopAngle.source = FOC_PHASE_SOURCE_OPEN_LOOP;
        pMotor->AngleState.OpenLoopAngle.electrical_angle_rad =
            foc_math_wrap_0_2pi(pMotor->PhaseInductance.AngleRad);
        pMotor->AngleState.OpenLoopAngle.electrical_speed_rad_s = 0.0f;
    }
    else if (RotorAlignActive)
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

    ObserverControlReady =
        foc_motor_update_observer_angle(
            &pMotor->Observer,
            &Frame->CurrentAlphaBetaA,
            &pMotor->LastVoltageABV,
            pMotor->AngleState.OpenLoopAngle.electrical_angle_rad,
            pMotor->AngleState.OpenLoopAngle.electrical_speed_rad_s,
            &Frame->ObserverElectricalAngle);
    pMotor->AngleState.ObserverAngle = Frame->ObserverElectricalAngle;

    if (RotorAlignActive || PhaseResistanceActive || PhaseInductanceActive)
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
            if (!ObserverControlReady)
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

    ObserverMinusHall_rad =
        foc_math_wrap_pm_pi(Frame->ObserverElectricalAngle.electrical_angle_rad -
                            Frame->HallElectricalAngle.electrical_angle_rad);

    ObserverMinusOpenLoop_rad =
        foc_math_wrap_pm_pi(Frame->ObserverElectricalAngle.electrical_angle_rad -
                            pMotor->AngleState.OpenLoopAngle.electrical_angle_rad);


    // 4. 执行 FOC 电流环控制算法，计算 PWM 占空比并更新输出。电流环控制的性能直接影响电机的响应速度、效率和稳定性......
    //
    foc_math_park(&Frame->CurrentAlphaBetaA,
                  Frame->ControlElectricalAngle.electrical_angle_rad,
                  &Frame->CurrentDQMeasA);

    if (HfiActive)
    {
        foc_motor_update_hfi_debug(pMotor, Frame);
    }
    else
    {
        foc_motor_reset_hfi_debug(pMotor);
        Frame->HfiDebug = pMotor->HfiDebug;
    }

    if (pMotor->MotorParams.pole_pairs > 0.0f)
    {
        Frame->SpeedMeas_rad_s =
            Frame->ControlElectricalAngle.electrical_speed_rad_s /
            pMotor->MotorParams.pole_pairs;
        Frame->PositionMeas_rad =
            Frame->ControlElectricalAngle.electrical_angle_rad /
            pMotor->MotorParams.pole_pairs;
    }

    if ((!RotorAlignActive) &&
        (!PhaseResistanceActive) &&
        (!PhaseInductanceActive) &&
        ((pMotor->MotorParams.torque_constant_nm_per_a <= 0.0f) ||
         (pMotor->MotorParams.pole_pairs <= 0.0f)))
    {
        foc_motor_disable_power_stage(pMotor);
        return;
    }

    Frame->CurrentDQRefA.d = 0.0f;
    Frame->CurrentDQRefA.q = 0.0f;

    if ((!RotorAlignActive) &&
        (!PhaseResistanceActive) &&
        (!PhaseInductanceActive) &&
        (pMotor->MitController.Mode == FOC_MIT_MODE_TORQUE))
    {
        Frame->TauCmd_Nm = pMotor->MitController.TauRef_Nm;
    }
    else if ((!RotorAlignActive) &&
             (!PhaseResistanceActive) &&
             (!PhaseInductanceActive) &&
             (pMotor->MitController.Mode == FOC_MIT_MODE_SPEED))
    {
        Frame->TauCmd_Nm =
            pMotor->MitController.TauRef_Nm +
            (pMotor->MitController.Kd_Nm_per_rad_s *
             (pMotor->MitController.SpeedRef_rad_s - Frame->SpeedMeas_rad_s));
    }
    else if ((!RotorAlignActive) &&
             (!PhaseResistanceActive) &&
             (!PhaseInductanceActive) &&
             (pMotor->MitController.Mode == FOC_MIT_MODE_POSITION))
    {
        Frame->TauCmd_Nm =
            pMotor->MitController.TauRef_Nm +
            (pMotor->MitController.Kp_Nm_per_rad *
             (pMotor->MitController.PositionRef_rad - Frame->PositionMeas_rad)) +
            (pMotor->MitController.Kd_Nm_per_rad_s *
             (pMotor->MitController.SpeedRef_rad_s - Frame->SpeedMeas_rad_s));
    }

    if ((!RotorAlignActive) &&
        (!PhaseResistanceActive) &&
        (!PhaseInductanceActive))
    {
        Frame->CurrentDQRefA.q =
            foc_math_clampf(Frame->TauCmd_Nm /
                            pMotor->MotorParams.torque_constant_nm_per_a,
                            -pMotor->limits.max_iq_current_a,
                            pMotor->limits.max_iq_current_a);
    }

    Frame->VdDecouple =
        -Frame->ControlElectricalAngle.electrical_speed_rad_s *
        pMotor->MotorParams.lq_h *
        Frame->CurrentDQMeasA.q;
    Frame->VqDecouple =
        Frame->ControlElectricalAngle.electrical_speed_rad_s *
        ((pMotor->MotorParams.ld_h * Frame->CurrentDQMeasA.d) +
         pMotor->MotorParams.pm_flux_linkage_wb);

    Frame->VdDecouple = 0.0f;
    Frame->VqDecouple = 0.0f;

    if (RotorAlignActive)
    {
        Frame->CurrentDQRefA.d = RotorAlignOutput.id_ref_a;
        Frame->CurrentDQRefA.q = 0.0f;
    }
    else if (PhaseResistanceActive)
    {
        Frame->CurrentDQRefA.d = 0.0f;
        Frame->CurrentDQRefA.q = 0.0f;
    }
    else if (PhaseInductanceActive)
    {
        Frame->CurrentDQRefA.d = 0.0f;
        Frame->CurrentDQRefA.q = 0.0f;
    }
    else
    {
        Frame->CurrentDQRefA.d = 0.0f;
        Frame->CurrentDQRefA.q = CurrentDQRefA_q;
    }

    PiVoltageLimitV =
        Frame->BusVoltageV *
        pMotor->limits.max_modulation *
        FOC_ONE_BY_SQRT3_F;

    if ((!common_math_isfinite(PiVoltageLimitV)) || (PiVoltageLimitV <= 0.0f))
    {
        foc_motor_disable_power_stage(pMotor);
        return;
    }

    common_pi_set_limits(&pMotor->current_ctrl.DAxis,
                         PiVoltageLimitV,
                         PiVoltageLimitV);
    common_pi_set_limits(&pMotor->current_ctrl.QAxis,
                         PiVoltageLimitV,
                         PiVoltageLimitV);

    if (PhaseResistanceActive)
    {
        if (!pMotor->PhaseResistance.Active)
        {
            foc_current_controller_reset(&pMotor->current_ctrl);
        }

        PhaseResistanceInput.sample_period_s =
            pMotor->current_ctrl.sample_period_s;
        PhaseResistanceInput.voltage_limit_v = PiVoltageLimitV;
        PhaseResistanceInput.id_meas_a = Frame->CurrentDQMeasA.d;
        PhaseResistanceInput.iq_meas_a = Frame->CurrentDQMeasA.q;
        foc_phase_resistance_measurement_step(&pMotor->PhaseResistance,
                                              &pMotor->Identification,
                                              &PhaseResistanceInput,
                                              &PhaseResistanceOutput);

        if (pMotor->PhaseResistance.Fault)
        {
            foc_motor_disable_power_stage(pMotor);
            return;
        }

        Frame->VoltageDQOutV.d = PhaseResistanceOutput.vd_ref_v;
        Frame->VoltageDQOutV.q = PhaseResistanceOutput.vq_ref_v;
    }
    else if (PhaseInductanceActive)
    {
        if (!pMotor->PhaseInductance.Active)
        {
            foc_current_controller_reset(&pMotor->current_ctrl);
        }

        PhaseInductanceInput.sample_period_s =
            pMotor->current_ctrl.sample_period_s;
        PhaseInductanceInput.voltage_limit_v = PiVoltageLimitV;
        PhaseInductanceInput.id_meas_a = Frame->CurrentDQMeasA.d;
        PhaseInductanceInput.iq_meas_a = Frame->CurrentDQMeasA.q;
        foc_phase_inductance_measurement_step(&pMotor->PhaseInductance,
                                              &pMotor->Identification,
                                              &PhaseInductanceInput,
                                              &PhaseInductanceOutput);

        if (pMotor->PhaseInductance.Fault)
        {
            foc_motor_disable_power_stage(pMotor);
            return;
        }

        Frame->VoltageDQOutV.d = PhaseInductanceOutput.vd_ref_v;
        Frame->VoltageDQOutV.q = PhaseInductanceOutput.vq_ref_v;
    }
    else
    {
        pMotor->PhaseResistance.Active = false;
        pMotor->PhaseResistance.VoltageRefV = 0.0f;
        pMotor->PhaseInductance.Active = false;
        pMotor->PhaseInductance.VoltageRefV = 0.0f;
        pMotor->PhaseInductance.HasLastCurrent = false;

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
    }

    // Frame->VoltageDQOutV.d = 0.0f;
    // Frame->VoltageDQOutV.q = test;   // 先 1V 或 2V

    foc_math_inverse_park(&Frame->VoltageDQOutV,
                          Frame->ControlElectricalAngle.electrical_angle_rad,
                          &Frame->VoltageABOutV);

    if (HfiActive)
    {
        float sin_theta = 0.0f;
        float cos_theta = 1.0f;
        float sin_hfi = 0.0f;
        float injection_v = 0.0f;

        foc_math_sin_cos(Frame->ControlElectricalAngle.electrical_angle_rad,
                         &sin_theta,
                         &cos_theta);
        foc_math_sin_cos(pMotor->Observer.hfi_phase_rad, &sin_hfi, 0);
        injection_v = pMotor->Observer.config.hfi_voltage_v * sin_hfi;

        Frame->ObserverInjectionABV.alpha = injection_v * cos_theta;
        Frame->ObserverInjectionABV.beta = injection_v * sin_theta;
        pMotor->Observer.output.injection_v_ab = Frame->ObserverInjectionABV;
        Frame->VoltageABOutV.alpha += Frame->ObserverInjectionABV.alpha;
        Frame->VoltageABOutV.beta += Frame->ObserverInjectionABV.beta;
    }

    foc_math_svpwm(&Frame->VoltageABOutV,
                   Frame->BusVoltageV,
                   0.0f,
                   1.0f,
                   &Frame->Duty);

    // 更新最后的电压值供下次观测器使用
    pMotor->LastVoltageABV = Frame->VoltageABOutV;
    pMotor->TelemetrySnapshot.BusVoltageV = Frame->BusVoltageV;

    pMotor->TelemetrySnapshot.CurrentABCA.a = Frame->CurrentABCA.a;
    pMotor->TelemetrySnapshot.CurrentABCA.b = Frame->CurrentABCA.b;
    pMotor->TelemetrySnapshot.CurrentABCA.c = Frame->CurrentABCA.c;

    pMotor->TelemetrySnapshot.CurrentAlphaBetaA.alpha = Frame->CurrentAlphaBetaA.alpha;
    pMotor->TelemetrySnapshot.CurrentAlphaBetaA.beta = Frame->CurrentAlphaBetaA.beta;

    pMotor->TelemetrySnapshot.ControlElectricalAngle.valid =
        Frame->ControlElectricalAngle.valid;
    pMotor->TelemetrySnapshot.ControlElectricalAngle.source =
        Frame->ControlElectricalAngle.source;
    pMotor->TelemetrySnapshot.ControlElectricalAngle.electrical_angle_rad =
        Frame->ControlElectricalAngle.electrical_angle_rad;
    pMotor->TelemetrySnapshot.ControlElectricalAngle.electrical_speed_rad_s =
        Frame->ControlElectricalAngle.electrical_speed_rad_s;

    pMotor->TelemetrySnapshot.HallElectricalAngle.valid =
        Frame->HallElectricalAngle.valid;
    pMotor->TelemetrySnapshot.HallElectricalAngle.source =
        Frame->HallElectricalAngle.source;
    pMotor->TelemetrySnapshot.HallElectricalAngle.electrical_angle_rad =
        Frame->HallElectricalAngle.electrical_angle_rad;
    pMotor->TelemetrySnapshot.HallElectricalAngle.electrical_speed_rad_s =
        Frame->HallElectricalAngle.electrical_speed_rad_s;
    pMotor->TelemetrySnapshot.HallElectricalAngle.sensor_state =
        Frame->HallElectricalAngle.sensor_state;
    pMotor->TelemetrySnapshot.HallElectricalAngle.sensor_sector =
        Frame->HallElectricalAngle.sensor_sector;
    pMotor->TelemetrySnapshot.HallElectricalAngle.transition_direction =
        Frame->HallElectricalAngle.transition_direction;
    pMotor->TelemetrySnapshot.HallElectricalAngle.valid_transition_count =
        Frame->HallElectricalAngle.valid_transition_count;
    pMotor->TelemetrySnapshot.HallElectricalAngle.invalid_transition_count =
        Frame->HallElectricalAngle.invalid_transition_count;
    pMotor->TelemetrySnapshot.HallElectricalAngle.transition_valid =
        Frame->HallElectricalAngle.transition_valid;

    pMotor->TelemetrySnapshot.ObserverElectricalAngle.valid =
        Frame->ObserverElectricalAngle.valid;
    pMotor->TelemetrySnapshot.ObserverElectricalAngle.source =
        Frame->ObserverElectricalAngle.source;
    pMotor->TelemetrySnapshot.ObserverElectricalAngle.electrical_angle_rad =
        Frame->ObserverElectricalAngle.electrical_angle_rad;
    pMotor->TelemetrySnapshot.ObserverElectricalAngle.electrical_speed_rad_s =
        Frame->ObserverElectricalAngle.electrical_speed_rad_s;

    pMotor->TelemetrySnapshot.CurrentDQMeasA.d = Frame->CurrentDQMeasA.d;
    pMotor->TelemetrySnapshot.CurrentDQMeasA.q = Frame->CurrentDQMeasA.q;
    pMotor->TelemetrySnapshot.CurrentDQRefA.d = Frame->CurrentDQRefA.d;
    pMotor->TelemetrySnapshot.CurrentDQRefA.q = Frame->CurrentDQRefA.q;

    pMotor->TelemetrySnapshot.VdDecouple = Frame->VdDecouple;
    pMotor->TelemetrySnapshot.VqDecouple = Frame->VqDecouple;

    pMotor->TelemetrySnapshot.VoltageDQOutV.d = Frame->VoltageDQOutV.d;
    pMotor->TelemetrySnapshot.VoltageDQOutV.q = Frame->VoltageDQOutV.q;
    pMotor->TelemetrySnapshot.VoltageABOutV.alpha = Frame->VoltageABOutV.alpha;
    pMotor->TelemetrySnapshot.VoltageABOutV.beta = Frame->VoltageABOutV.beta;
    pMotor->TelemetrySnapshot.ObserverInjectionABV.alpha =
        Frame->ObserverInjectionABV.alpha;
    pMotor->TelemetrySnapshot.ObserverInjectionABV.beta =
        Frame->ObserverInjectionABV.beta;
    pMotor->TelemetrySnapshot.HfiDebug = Frame->HfiDebug;

    pMotor->TelemetrySnapshot.TauCmd_Nm = Frame->TauCmd_Nm;
    pMotor->TelemetrySnapshot.SpeedMeas_rad_s = Frame->SpeedMeas_rad_s;
    pMotor->TelemetrySnapshot.PositionMeas_rad = Frame->PositionMeas_rad;

    pMotor->TelemetrySnapshot.Duty.duty_a = Frame->Duty.duty_a;
    pMotor->TelemetrySnapshot.Duty.duty_b = Frame->Duty.duty_b;
    pMotor->TelemetrySnapshot.Duty.duty_c = Frame->Duty.duty_c;

    if(pMotor->port.pwm_write != NULL)
    {
        pMotor->port.pwm_write(pMotor->port.user_data, &Frame->Duty);
        return;
    }

}
