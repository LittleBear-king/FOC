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

/*
 * Motor profile: WGG6013-9, KTH7824 mounted on rotor shaft.
 *
 * Datasheet gives phase-to-phase values:
 *   Rpp = 0.074 ohm
 *   Lpp = 0.046 mH
 * ODrive motor config uses per-phase equivalent values, so use half.
 */
#define ODRIVE_G4_MOTOR_PROFILE_WGG6013_9       1
#define ODRIVE_G4_MOTOR_POLE_PAIRS              (14)
#define ODRIVE_G4_MOTOR_PHASE_TO_PHASE_RESISTANCE_OHM (0.074f)
#define ODRIVE_G4_MOTOR_PHASE_TO_PHASE_INDUCTANCE_H   (0.000046f)
#define ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM    (ODRIVE_G4_MOTOR_PHASE_TO_PHASE_RESISTANCE_OHM * 0.5f)
#define ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H      (ODRIVE_G4_MOTOR_PHASE_TO_PHASE_INDUCTANCE_H * 0.5f)
#define ODRIVE_G4_MOTOR_TORQUE_CONSTANT_NM_PER_A (0.47f)
#define ODRIVE_G4_MOTOR_CALIBRATION_CURRENT_A   (2.0f)
#define ODRIVE_G4_MOTOR_CURRENT_LIMIT_A         (5.0f)
#define ODRIVE_G4_MOTOR_REQUESTED_CURRENT_RANGE_A (30.0f)

/* TIM1 center-aligned PWM period. 160 MHz / (2 * 8000) = 10 kHz carrier. */
#define ODRIVE_G4_TIM_1_8_PERIOD_CLOCKS         8000UL

/*
 * Open-loop lock-in defaults used only for bring-up configuration.
 *
 * ODRIVE_G4_TEST_OPEN_LOOP_CURRENT_CONTROL:
 *   0: open-loop electrical angle with direct Vdq voltage output.
 *   1: open-loop electrical angle with closed-loop Id/Iq current control.
 */
#define ODRIVE_G4_TEST_OPEN_LOOP_CURRENT_CONTROL 1
#define ODRIVE_G4_OPEN_LOOP_CURRENT_A           (0.5f)
#define ODRIVE_G4_OPEN_LOOP_VOLTAGE_V           (0.8f)
#define ODRIVE_G4_OPEN_LOOP_VEL_RAD_S           (20.0f)
#define ODRIVE_G4_OPEN_LOOP_ACCEL_RAD_S2        (40.0f)
#define ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S (600.0f)

/* KTH7824 SPI absolute encoder bring-up defaults. */
#define ODRIVE_G4_USE_KTH7824_ENCODER           1
#define ODRIVE_G4_KTH7824_ENCODER_CPR           65536
#define ODRIVE_G4_KTH7824_ENCODER_BANDWIDTH_RAD_S (200.0f)
#define ODRIVE_G4_KTH7824_CALIB_RANGE           (0.02f)
#define ODRIVE_G4_KTH7824_CALIBRATION_CURRENT_A (2.0f)
#define ODRIVE_G4_KTH7824_CALIBRATION_VEL_RAD_S (20.0f)
#define ODRIVE_G4_KTH7824_CALIBRATION_ACCEL_RAD_S2 (40.0f)

/* Hall encoder bring-up defaults. Hall uses 6 sectors per electrical cycle. */
#define ODRIVE_G4_USE_HALL_ENCODER              (!ODRIVE_G4_USE_KTH7824_ENCODER)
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
 * Flash-backed NVM layout.
 *
 * STM32G431CB has 128 KiB internal Flash. The linker script exposes only the
 * first 112 KiB to the firmware image, leaving the final 16 KiB for persistent
 * configuration storage. The NVM driver splits that reserved area into two
 * equal slots and commits by writing a magic value last.
 */
#define ODRIVE_G4_FLASH_TOTAL_SIZE_BYTES        (128UL * 1024UL)
#define ODRIVE_G4_NVM_RESERVED_SIZE_BYTES       (16UL * 1024UL)
#define ODRIVE_G4_NVM_SLOT_COUNT                2UL
#define ODRIVE_G4_NVM_FORMAT_VERSION            1UL
#define ODRIVE_G4_ENABLE_DEBUG_NVM_COMMANDS     ODRIVE_G4_BRINGUP_MODE

/*
 * CANopenNode import switch.
 *
 * Keep disabled until the STM32G4 FDCAN adapter, object dictionary and ODrive
 * application bridge are wired together. The project currently contains the
 * upstream CANopenNode source under Middlewares/Third_Party/CANopenNode/.
 */
#define ODRIVE_G4_ENABLE_CANOPEN_NODE           1
#define ODRIVE_G4_CANOPEN_NODE_ID               1U
#define ODRIVE_G4_CANOPEN_BAUDRATE              1000000UL
#define ODRIVE_G4_CANOPEN_HEARTBEAT_MS          1000U
#define ODRIVE_G4_CANOPEN_TPDO_PERIOD_MS        10U
#define ODRIVE_G4_CANOPEN_USE_EXTENDED_ID       1
#define ODRIVE_G4_CANOPEN_ENABLE_CIA402         1
#define ODRIVE_G4_CANOPEN_ENABLE_DEBUG_OD       ODRIVE_G4_BRINGUP_MODE
#define ODRIVE_G4_CANOPEN_ENABLE_ODRIVE_BRIDGE  ODRIVE_G4_CANOPEN_ENABLE_CIA402
#define ODRIVE_G4_CANOPEN_POSITION_UNITS_PER_TURN (10000.0f)
#define ODRIVE_G4_CANOPEN_VELOCITY_UNITS_PER_TURN_PER_SEC (10000.0f)
#define ODRIVE_G4_CANOPEN_TORQUE_UNITS_PER_NM   (1000.0f)

/*
 * FDCAN GPIO is board-specific and currently not assigned in the hardware
 * inventory. Keep the peripheral/stack enabled, but leave AF pin setup disabled
 * until the actual CAN RX/TX pins are confirmed.
 */
#define ODRIVE_G4_FDCAN_CONFIGURE_GPIO_AF       1
#define ODRIVE_G4_FDCAN_GPIO_PORT               GPIOA
#define ODRIVE_G4_FDCAN_RX_PIN                  GPIO_PIN_11
#define ODRIVE_G4_FDCAN_TX_PIN                  GPIO_PIN_12
#define ODRIVE_G4_DISABLE_USB_FOR_FDCAN_PA11_PA12 ODRIVE_G4_FDCAN_CONFIGURE_GPIO_AF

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
#define ODRIVE_G4_TIM_1_8_RCR                   0UL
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
