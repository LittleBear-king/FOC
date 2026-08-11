#pragma once

/*
 * 平台配置选择器。
 *  - STM32G4：本文件内的 ODRIVE_G4_* 配置（默认）。
 *  - AT32M412：定义 ODRIVE_PLATFORM_AT32 后切换到 product_config_at32.h。
 * 通过 CMake 编译宏选择平台，避免修改 MotorControl 代码。
 */

#ifdef ODRIVE_PLATFORM_AT32
#include "product_config_at32.h"
#else

/* Task stack sizes (bytes) */
#define ODRIVE_AXIS_THREAD_STACK_SIZE_BYTES       2048UL
#define ODRIVE_STARTUP_THREAD_STACK_SIZE_BYTES    2048UL
#define ODRIVE_CANOPEN_THREAD_STACK_SIZE_BYTES    1024UL

/* ========================================================================== */
/* 电流采样                                                                   */
/* ========================================================================== */

#define ODRIVE_G4_CURRENT_LSB_TO_AMP              (0.02197f)


/* ========================================================================== */
/* 电机参数：WGG6013-9                                                       */
/* ========================================================================== */

#define ODRIVE_G4_MOTOR_PROFILE_WGG6013_9         1
#define ODRIVE_G4_MOTOR_POLE_PAIRS                (14)

#define ODRIVE_G4_MOTOR_PHASE_TO_PHASE_RESISTANCE_OHM  (0.074f)
#define ODRIVE_G4_MOTOR_PHASE_TO_PHASE_INDUCTANCE_H    (0.000046f)

#define ODRIVE_G4_MOTOR_PHASE_RESISTANCE_OHM \
    (ODRIVE_G4_MOTOR_PHASE_TO_PHASE_RESISTANCE_OHM * 0.5f)
#define ODRIVE_G4_MOTOR_PHASE_INDUCTANCE_H \
    (ODRIVE_G4_MOTOR_PHASE_TO_PHASE_INDUCTANCE_H * 0.5f)

#define ODRIVE_G4_MOTOR_TORQUE_CONSTANT_NM_PER_A  (0.47f)
#define ODRIVE_G4_MOTOR_CALIBRATION_CURRENT_A     (2.0f)
#define ODRIVE_G4_MOTOR_CURRENT_LIMIT_A           (5.0f)
#define ODRIVE_G4_MOTOR_REQUESTED_CURRENT_RANGE_A (30.0f)


/* ========================================================================== */
/* PWM与电流环                                                                */
/* ========================================================================== */

#define ODRIVE_CONTROL_TIMER_CLOCK_HZ                160000000UL
#define ODRIVE_APB1_TIMER_CLOCK_HZ                   160000000UL
#define ODRIVE_PWM_PERIOD_TICKS                      8000UL
#define ODRIVE_PWM_REPETITION_COUNTER                2UL
#define ODRIVE_G4_REAL_CURRENT_ON_COUNTING_DOWN     1
#define ODRIVE_G4_USE_SECOND_ADC_SAMPLE_FOR_CURRENT 0
#define ODRIVE_G4_CURRENT_CONTROL_BANDWIDTH_RAD_S   (600.0f)


/* ========================================================================== */
/* 开环与校准                                                                 */
/* ========================================================================== */

#define ODRIVE_G4_OPEN_LOOP_CURRENT_A             (0.5f)
#define ODRIVE_CONTROL_OPEN_LOOP_VOLTAGE_V         (0.8f)
#define ODRIVE_G4_OPEN_LOOP_VEL_RAD_S             (20.0f)
#define ODRIVE_G4_OPEN_LOOP_ACCEL_RAD_S2          (40.0f)

#define ODRIVE_G4_USE_PRECALIBRATED_CONFIG        1
#define ODRIVE_G4_USE_PRODUCT_LOCKIN_CONFIG       1
#define ODRIVE_CONTROL_ALLOW_LOCKIN_WITHOUT_ENCODER 0
#define ODRIVE_CONTROL_LOCKIN_VOLTAGE_MODE          0
#define ODRIVE_CONTROL_FREEZE_DC_CALIB_WHILE_ARMED  1


/* ========================================================================== */
/* KTH7824绝对值编码器                                                        */
/* ========================================================================== */

#define ODRIVE_G4_USE_KTH7824_ENCODER               1
#define ODRIVE_G4_KTH7824_ENCODER_CPR               65536
#define ODRIVE_G4_KTH7824_ENCODER_BANDWIDTH_RAD_S   (200.0f)
#define ODRIVE_G4_KTH7824_CALIB_RANGE               (0.02f)
#define ODRIVE_G4_KTH7824_CALIBRATION_CURRENT_A     (2.0f)
#define ODRIVE_G4_KTH7824_CALIBRATION_VEL_RAD_S     (20.0f)
#define ODRIVE_G4_KTH7824_CALIBRATION_ACCEL_RAD_S2  (40.0f)


/* ========================================================================== */
/* Hall编码器兼容参数                                                         */
/* ========================================================================== */

#define ODRIVE_G4_USE_HALL_ENCODER                 0
#define ODRIVE_G4_HALL_ENCODER_CPR \
    (6 * ODRIVE_G4_MOTOR_POLE_PAIRS)
#define ODRIVE_G4_HALL_CALIB_RANGE                 (0.05f)
#define ODRIVE_G4_HALL_CALIBRATION_CURRENT_A       (0.5f)
#define ODRIVE_G4_HALL_CALIBRATION_VEL_RAD_S       (20.0f)
#define ODRIVE_G4_HALL_CALIBRATION_ACCEL_RAD_S2    (40.0f)

#define ODRIVE_G4_HALL_POS_GAIN                    (1.0f)
#define ODRIVE_G4_HALL_VEL_GAIN                    (0.02f)
#define ODRIVE_G4_HALL_VEL_INTEGRATOR_GAIN         (0.05f)
#define ODRIVE_G4_HALL_VEL_LIMIT_TURNS_PER_SEC     (5.0f)
#define ODRIVE_G4_HALL_ENABLE_OVERSPEED_ERROR      0


/* ========================================================================== */
/* 母线与保护                                                                 */
/* ========================================================================== */

#define ODRIVE_G4_MIN_DC_VOLTAGE                   (8.0f)


/* ========================================================================== */
/* Flash配置存储                                                              */
/* ========================================================================== */

#define ODRIVE_G4_FLASH_TOTAL_SIZE_BYTES           (128UL * 1024UL)
#define ODRIVE_G4_NVM_RESERVED_SIZE_BYTES          (16UL * 1024UL)
#define ODRIVE_G4_NVM_SLOT_COUNT                   2UL
#define ODRIVE_G4_NVM_FORMAT_VERSION               1UL


/* ========================================================================== */
/* CANopen                                                                    */
/* ========================================================================== */

#define ODRIVE_G4_ENABLE_CANOPEN_NODE              1
#define ODRIVE_G4_CANOPEN_NODE_ID                  1U
#define ODRIVE_G4_CANOPEN_BAUDRATE                 1000000UL
#define ODRIVE_G4_CANOPEN_HEARTBEAT_MS             1000U
#define ODRIVE_G4_CANOPEN_TPDO_PERIOD_MS           10U
#define ODRIVE_G4_CANOPEN_COMMAND_TIMEOUT_MS        100U
#define ODRIVE_G4_CANOPEN_USE_EXTENDED_ID          1

#define ODRIVE_G4_CANOPEN_ENABLE_CIA402            1
#define ODRIVE_G4_CANOPEN_ENABLE_ODRIVE_BRIDGE \
    ODRIVE_G4_CANOPEN_ENABLE_CIA402

#define ODRIVE_G4_CANOPEN_POSITION_UNITS_PER_TURN \
    (10000.0f)
#define ODRIVE_G4_CANOPEN_VELOCITY_UNITS_PER_TURN_PER_SEC \
    (10000.0f)
#define ODRIVE_G4_CANOPEN_TORQUE_UNITS_PER_NM      (1000.0f)


/* ========================================================================== */
/* FDCAN引脚                                                                  */
/* ========================================================================== */

#define ODRIVE_G4_FDCAN_CONFIGURE_GPIO_AF          1
#define ODRIVE_G4_FDCAN_GPIO_PORT                  GPIOA
#define ODRIVE_G4_FDCAN_RX_PIN                     GPIO_PIN_11
#define ODRIVE_G4_FDCAN_TX_PIN                     GPIO_PIN_12
#define ODRIVE_G4_DISABLE_USB_FOR_FDCAN_PA11_PA12 \
    ODRIVE_G4_FDCAN_CONFIGURE_GPIO_AF


/* ========================================================================== */
/* 编译期检查                                                                 */
/* ========================================================================== */

#if ((ODRIVE_PWM_REPETITION_COUNTER % 2UL) != 0UL)
#error "ODRIVE_PWM_REPETITION_COUNTER must be even"
#endif

#endif /* ODRIVE_PLATFORM_AT32 */
