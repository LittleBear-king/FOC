#pragma once

/*
 * Central switch for this STM32G4 ODrive port.
 *
 * Set ODRIVE_G4_BRINGUP_MODE to 1 while validating hardware, ADC timing and
 * open-loop current control. Set it to 0 before product/normal use.
 */
#define ODRIVE_G4_BRINGUP_MODE 1

/* Hardware constants from the original App/FOC bring-up project. */
#define ODRIVE_G4_CURRENT_LSB_TO_AMP            (0.02197f)
#define ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM   (0.756f)
#define ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H     (0.00038f)
#define ODRIVE_G4_MOTOR_POLE_PAIRS             (2)

/* TIM1 center-aligned PWM period. 160 MHz / (2 * 8000) = 10 kHz carrier. */
#define ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS         8000UL

/*
 * Open-loop lock-in defaults used only for bring-up configuration.
 *
 * ODRIVE_G4_TEST_OPEN_LOOP_CURRENT_CONTROL:
 *   0: open-loop electrical angle with direct Vdq voltage output.
 *   1: open-loop electrical angle with closed-loop Id/Iq current control.
 */
#define ODRIVE_G4_TEST_OPEN_LOOP_CURRENT_CONTROL 0
#define ODRIVE_G4_OPEN_LOOP_CURRENT_A           (0.5f)
#define ODRIVE_G4_OPEN_LOOP_VOLTAGE_V           (0.8f)
#define ODRIVE_G4_OPEN_LOOP_VEL_RAD_S           (20.0f)
#define ODRIVE_G4_OPEN_LOOP_ACCEL_RAD_S2        (40.0f)
#define ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S (600.0f)

/* Hall encoder bring-up defaults. Hall uses 6 sectors per electrical cycle. */
#define ODRIVE_G4_USE_HALL_ENCODER              1
#define ODRIVE_G4_HALL_ENCODER_CPR              (6 * ODRIVE_G4_MOTOR_POLE_PAIRS)
#define ODRIVE_G4_HALL_CALIB_RANGE              (0.05f)
#define ODRIVE_G4_HALL_CALIBRATION_CURRENT_A    (0.5f)
#define ODRIVE_G4_HALL_CALIBRATION_VEL_RAD_S    (20.0f)
#define ODRIVE_G4_HALL_CALIBRATION_ACCEL_RAD_S2 (40.0f)

/*
 * Hall feedback is very coarse during early bring-up. Keep controller gains low
 * and avoid false overspeed trips from the discrete Hall velocity estimate.
 */
#define ODRIVE_G4_HALL_BRINGUP_POS_GAIN         (1.0f)
#define ODRIVE_G4_HALL_BRINGUP_VEL_GAIN         (0.02f)
#define ODRIVE_G4_HALL_BRINGUP_VEL_INTEGRATOR_GAIN (0.05f)
#define ODRIVE_G4_HALL_BRINGUP_VEL_LIMIT_TURNS_PER_SEC (5.0f)
#define ODRIVE_G4_HALL_BRINGUP_DISABLE_OVERSPEED_ERROR 1

/* Fake VBUS is useful when testing without a powered DC bus. Keep off by default. */
#define ODRIVE_G4_FORCE_DEBUG_VBUS              0
#define ODRIVE_G4_DEBUG_VBUS_V                  (12.0f)

/* Export simple globals for J-Scope while checking ADC sample ordering. */
#define ODRIVE_G4_ENABLE_JSCOPE_DEBUG           ODRIVE_G4_BRINGUP_MODE

/*
 * This board keeps TIM1 CH1/2/3 in PWM1 because that matches the power-stage
 * polarity that already runs voltage open-loop cleanly. With low-side current
 * sensing, the valid all-low-side sampling window is therefore at the opposite
 * TIM1 update edge from ODrive v3's PWM2 setup.
 */
#define ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN 1

#if ODRIVE_G4_BRINGUP_MODE
/*
 * TIM1 is center-aligned, so update events alternate between overflow and
 * underflow only if (RCR + 1) is odd. Keep RCR even: 0, 2, 4, ...
 */
#define ODRIVE_G4_TIM_1_8_RCR                   2UL
#define ODRIVE_G4_MIN_DC_VOLTAGE                (0.0f)
#define ODRIVE_G4_RELAX_BUS_LIMITS_FOR_BRINGUP  1
#define ODRIVE_G4_USE_PRECALIBRATED_CONFIG      1
#define ODRIVE_G4_USE_BRINGUP_LOCKIN_CONFIG     1
#define ODRIVE_G4_ALLOW_LOCKIN_WITHOUT_ENCODER  1
#define ODRIVE_G4_LOCKIN_VOLTAGE_MODE           (!ODRIVE_G4_TEST_OPEN_LOOP_CURRENT_CONTROL)
#define ODRIVE_G4_FREEZE_DC_CALIB_WHILE_ARMED   1
#define ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT 0
#else
#define ODRIVE_G4_TIM_1_8_RCR                   2UL
#define ODRIVE_G4_MIN_DC_VOLTAGE                (8.0f)
#define ODRIVE_G4_RELAX_BUS_LIMITS_FOR_BRINGUP  0
#define ODRIVE_G4_USE_PRECALIBRATED_CONFIG      0
#define ODRIVE_G4_USE_BRINGUP_LOCKIN_CONFIG     0
#define ODRIVE_G4_ALLOW_LOCKIN_WITHOUT_ENCODER  0
#define ODRIVE_G4_LOCKIN_VOLTAGE_MODE           0
#define ODRIVE_G4_FREEZE_DC_CALIB_WHILE_ARMED   0
#define ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT 0
#endif

#if ((ODRIVE_G4_TIM_1_8_RCR % 2UL) != 0UL)
#error "ODRIVE_G4_TIM_1_8_RCR must be even so TIM1 update events keep alternating overflow/underflow sampling edges."
#endif
