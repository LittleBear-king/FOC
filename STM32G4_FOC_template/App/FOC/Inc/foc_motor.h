/**
 * @file    foc_motor.h
 * @brief   Thin top-level FOC motor runtime interface.
 */
#ifndef FOC_MOTOR_H
#define FOC_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "foc_angle.h"
#include "foc_control.h"
#include "foc_current_sense.h"
#include "foc_identification.h"
#include "foc_observer.h"
#include "foc_port.h"
#include "foc_types.h"

typedef enum
{
    FOC_MIT_MODE_IDLE = 0U,
    FOC_MIT_MODE_TORQUE,
    FOC_MIT_MODE_SPEED,
    FOC_MIT_MODE_POSITION
} foc_mit_mode_t;

typedef struct
{
    float CarrierSin;
    float CarrierCos;
    float InjectionVoltageV;
    float IqLpfA;
    float IqHfA;
    float DemodRawA;
    float DemodLpfA;
    float DemodCosRawA;
    float DemodCosLpfA;
    float DemodAmpA;
    float DemodPhaseRad;
} foc_hfi_debug_t;

typedef struct
{
    float BusVoltageV;

    foc_abc_t CurrentABCA;
    foc_alpha_beta_t CurrentAlphaBetaA;
    foc_control_angle_t ControlElectricalAngle;
    foc_control_angle_t HallElectricalAngle;
    foc_control_angle_t ObserverElectricalAngle;

    foc_dq_t CurrentDQMeasA;
    foc_dq_t CurrentDQRefA;

    float VdDecouple;
    float VqDecouple;

    foc_dq_t VoltageDQOutV;
    foc_alpha_beta_t VoltageABOutV;
    foc_alpha_beta_t ObserverInjectionABV;
    foc_hfi_debug_t HfiDebug;

    float TauCmd_Nm;
    float SpeedMeas_rad_s;
    float PositionMeas_rad;

    foc_phase_duty_t Duty;
} foc_current_loop_frame_t;

typedef struct
{
    foc_feedback_source_t FeedbackSource;

    foc_control_angle_t OpenLoopAngle;
    foc_control_angle_t SensorAngle;
    foc_control_angle_t ObserverAngle;
    foc_control_angle_t ControlAngle;

    bool HandoffActive;
    float HandoffRatio;
} foc_angle_state_t;

typedef struct
{
    foc_mit_mode_t Mode;
    float TauRef_Nm;
    float SpeedRef_rad_s;
    float PositionRef_rad;
    float Kp_Nm_per_rad;
    float Kd_Nm_per_rad_s;
} foc_motor_mit_controller_t;

typedef struct
{
    foc_current_sense_t CurrentSense;
    foc_port_t port;

    bool run_request;
    uint32_t fault_flags;

    foc_motor_params_t MotorParams;
    foc_limits_t limits;

    foc_motor_mit_controller_t MitController;
    foc_rotor_alignment_t RotorAlignment;
    foc_phase_resistance_measurement_t PhaseResistance;
    foc_phase_inductance_measurement_t PhaseInductance;
    foc_identification_t Identification;
    foc_current_controller_t current_ctrl;
    foc_current_loop_frame_t CurrentLoopFrame;
    foc_angle_state_t AngleState;
    foc_observer_t Observer;
    foc_alpha_beta_t LastVoltageABV;
    foc_hfi_debug_t HfiDebug;
    foc_current_loop_frame_t TelemetrySnapshot;
} foc_motor_t;

void foc_motor_init(foc_motor_t *motor, const foc_port_t *port);

void foc_motor_reset(foc_motor_t *motor);

void foc_motor_set_run_request(foc_motor_t *motor, bool enable);

bool foc_motor_clear_faults(foc_motor_t *motor);

void foc_motor_latch_fault(foc_motor_t *motor, uint32_t fault_flags);

void foc_motor_background(foc_motor_t *motor, float command_unit);

void foc_motor_on_current_sample(foc_motor_t *motor,
                                 const foc_adc_raw_sample_t *sample);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MOTOR_H */
