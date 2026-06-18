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
#include "foc_observer.h"
#include "foc_port.h"

typedef enum
{
    FOC_MIT_MODE_IDLE = 0U,
    FOC_MIT_MODE_TORQUE,
    FOC_MIT_MODE_SPEED,
    FOC_MIT_MODE_POSITION
} foc_mit_mode_t;

typedef struct
{
    float BusVoltageV;                    /**< DC bus voltage used by this frame [V]. */

    foc_abc_t CurrentABCA;                /**< Phase current [A]. */
    foc_alpha_beta_t CurrentAlphaBetaA;   /**< Alpha-beta current [A]. */
    foc_control_angle_t ControlElectricalAngle;
    foc_control_angle_t HallElectricalAngle;
    foc_control_angle_t ObserverElectricalAngle;

    foc_dq_t CurrentDQMeasA;              /**< Measured dq current [A]. */
    foc_dq_t CurrentDQRefA;               /**< dq current reference [A]. */

    float VdDecouple;                     /**< d-axis feed-forward voltage [V]. */
    float VqDecouple;                     /**< q-axis feed-forward voltage [V]. */

    foc_dq_t VoltageDQOutV;               /**< dq voltage command [V]. */
    foc_alpha_beta_t VoltageABOutV;       /**< alpha-beta voltage command [V]. */

    float TauCmd_Nm;                      /**< Commanded torque for MIT mode [N*m]. */
    float SpeedMeas_rad_s;                /**< Mechanical speed used by MIT mode [rad/s]. */
    float PositionMeas_rad;               /**< Mechanical position used by MIT mode [rad]. */

    foc_phase_duty_t Duty;                /**< PWM duty command. */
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
    foc_mit_mode_t Mode;              /**< 当前 MIT 模式。 */
    float TauRef_Nm;          /**< Feed-forward torque command [N*m]. */
    float SpeedRef_rad_s;     /**< Mechanical speed command [rad/s]. */
    float PositionRef_rad;    /**< Mechanical position command [rad]. */
    float Kp_Nm_per_rad;      /**< Position stiffness [N*m/rad]. */
    float Kd_Nm_per_rad_s;    /**< Velocity damping [N*m/(rad/s)]. */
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
    foc_current_controller_t current_ctrl;
    foc_current_loop_frame_t CurrentLoopFrame;
    foc_angle_state_t AngleState;
    foc_observer_t Observer;
    foc_alpha_beta_t LastVoltageABV;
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
