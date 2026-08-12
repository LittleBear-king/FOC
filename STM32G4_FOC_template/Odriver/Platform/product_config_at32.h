#pragma once

/*
 * AT32M412 平台配置（AT32M412-LV-Motor-EV V1.0 评估板）。
 *
 * 与 STM32G4 的 product_config.h 平行，通过 ODRIVE_PLATFORM_AT32 宏选择。
 * 时序目标：保持与 STM32G4 相同的电流环频率（约 3333 Hz）。
 *   - TMR1 时钟 = 180 MHz（SYSTEM_CORE_CLOCK，APB1 分频 1）
 *   - PWM 周期 = 9000 ticks，RCR = 2
 *   - 控制周期 = 2 * 9000 * 3 / 180e6 = 300 us
 */

/* ========================================================================== */
/* 任务栈大小（字节）                                                         */
/* ========================================================================== */
/* 注意：AT32M412xB 只有 16KB RAM，比 STM32G431 的 32KB 小。
   当前值沿用 STM32G4；完整装配（含 CANopen/NVM）后需重新核算 RAM。 */

#define ODRIVE_AT32_AXIS_THREAD_STACK_SIZE_BYTES       2048UL
#define ODRIVE_AT32_STARTUP_THREAD_STACK_SIZE_BYTES    2048UL
#define ODRIVE_AT32_CANOPEN_THREAD_STACK_SIZE_BYTES    1024UL

/* 平台无关接口宏（axis.hpp / application 层依赖这些确切名称） */
#define ODRIVE_AXIS_THREAD_STACK_SIZE_BYTES \
    ODRIVE_AT32_AXIS_THREAD_STACK_SIZE_BYTES
#define ODRIVE_STARTUP_THREAD_STACK_SIZE_BYTES \
    ODRIVE_AT32_STARTUP_THREAD_STACK_SIZE_BYTES
#define ODRIVE_CANOPEN_THREAD_STACK_SIZE_BYTES \
    ODRIVE_AT32_CANOPEN_THREAD_STACK_SIZE_BYTES

/* ========================================================================== */
/* 电流采样                                                                   */
/* ========================================================================== */
/* AT32 EV 板为 TWO_SHUNT + MOSFET RDS(ON) 采样：
   R_SHUNT(RDS) = 0.0026 ohm，OP_GAIN = 10.781，CURR_OFFSET_VOLT = 1.6548 V。
   12bit / 3.3V：LSB 电流 = (3.3/4095) / (0.0026*10.781) ≈ 0.02875 A。
   数值在阶段 C 硬件标定时再确认。 */

#define ODRIVE_AT32_CURRENT_LSB_TO_AMP              (0.02875f)


/* ========================================================================== */
/* 电机参数：上板实测标定值（2026-08，R=0.2563Ω/相，L=85.3µH/相）            */
/* 注：与 WGG6013-9 数据手册值不同，以串口 'f' 实测为准                      */
/* ========================================================================== */

#define ODRIVE_AT32_MOTOR_PROFILE_WGG6013_9         1
#define ODRIVE_AT32_MOTOR_POLE_PAIRS                (14)

#define ODRIVE_AT32_MOTOR_PHASE_TO_PHASE_RESISTANCE_OHM  (0.5126f)
#define ODRIVE_AT32_MOTOR_PHASE_TO_PHASE_INDUCTANCE_H    (0.0001706f)

#define ODRIVE_AT32_MOTOR_PHASE_RESISTANCE_OHM \
    (ODRIVE_AT32_MOTOR_PHASE_TO_PHASE_RESISTANCE_OHM * 0.5f)
#define ODRIVE_AT32_MOTOR_PHASE_INDUCTANCE_H \
    (ODRIVE_AT32_MOTOR_PHASE_TO_PHASE_INDUCTANCE_H * 0.5f)

#define ODRIVE_AT32_MOTOR_TORQUE_CONSTANT_NM_PER_A  (0.47f)
#define ODRIVE_AT32_MOTOR_CALIBRATION_CURRENT_A     (2.0f)
#define ODRIVE_AT32_MOTOR_CURRENT_LIMIT_A           (5.0f)
#define ODRIVE_AT32_MOTOR_REQUESTED_CURRENT_RANGE_A (30.0f)

/* 闭环带载测试速度（串口 'v' 命令）[turn/s] */
#define ODRIVE_AT32_CLOSED_LOOP_TEST_VEL_TURN_S     (2.0f)


/* ========================================================================== */
/* PWM与电流环                                                                */
/* ========================================================================== */

#define ODRIVE_AT32_CONTROL_TIMER_CLOCK_HZ                180000000UL
#define ODRIVE_AT32_APB1_TIMER_CLOCK_HZ                   180000000UL
#define ODRIVE_AT32_PWM_PERIOD_TICKS                      9000UL
#define ODRIVE_AT32_PWM_REPETITION_COUNTER                2UL
#define ODRIVE_AT32_REAL_CURRENT_ON_COUNTING_DOWN         1
#define ODRIVE_AT32_USE_SECOND_ADC_SAMPLE_FOR_CURRENT     0
#define ODRIVE_AT32_CURRENT_CONTROL_BANDWIDTH_RAD_S       (600.0f)


/* ========================================================================== */
/* 开环与校准                                                                 */
/* ========================================================================== */

#define ODRIVE_AT32_OPEN_LOOP_CURRENT_A             (0.5f)
#define ODRIVE_AT32_OPEN_LOOP_VOLTAGE_V             (0.8f)
#define ODRIVE_AT32_OPEN_LOOP_VEL_RAD_S             (20.0f)
#define ODRIVE_AT32_OPEN_LOOP_ACCEL_RAD_S2          (40.0f)

#define ODRIVE_AT32_USE_PRECALIBRATED_CONFIG        1
#define ODRIVE_AT32_USE_PRODUCT_LOCKIN_CONFIG       1
#define ODRIVE_AT32_ALLOW_LOCKIN_WITHOUT_ENCODER    0
#define ODRIVE_AT32_LOCKIN_VOLTAGE_MODE             0
#define ODRIVE_AT32_FREEZE_DC_CALIB_WHILE_ARMED     1


/* ========================================================================== */
/* KTH7824绝对值编码器（AT32 EV 板 SPI2：PB13/14/15，CS PA15）                */
/* ========================================================================== */

#define ODRIVE_AT32_USE_KTH7824_ENCODER               1
#define ODRIVE_AT32_KTH7824_ENCODER_CPR               65536
#define ODRIVE_AT32_KTH7824_ENCODER_BANDWIDTH_RAD_S   (200.0f)
#define ODRIVE_AT32_KTH7824_CALIB_RANGE               (0.02f)
#define ODRIVE_AT32_KTH7824_CALIBRATION_CURRENT_A     (2.0f)
#define ODRIVE_AT32_KTH7824_CALIBRATION_VEL_RAD_S     (20.0f)
#define ODRIVE_AT32_KTH7824_CALIBRATION_ACCEL_RAD_S2  (40.0f)


/* ========================================================================== */
/* Hall编码器兼容参数（AT32 板暂不使用，保留占位）                            */
/* ========================================================================== */

#define ODRIVE_AT32_USE_HALL_ENCODER                 0
#define ODRIVE_AT32_HALL_ENCODER_CPR \
    (6 * ODRIVE_AT32_MOTOR_POLE_PAIRS)
#define ODRIVE_AT32_HALL_CALIB_RANGE                 (0.05f)
#define ODRIVE_AT32_HALL_CALIBRATION_CURRENT_A       (0.5f)
#define ODRIVE_AT32_HALL_CALIBRATION_VEL_RAD_S       (20.0f)
#define ODRIVE_AT32_HALL_CALIBRATION_ACCEL_RAD_S2    (40.0f)

#define ODRIVE_AT32_HALL_POS_GAIN                    (1.0f)
#define ODRIVE_AT32_HALL_VEL_GAIN                    (0.02f)
#define ODRIVE_AT32_HALL_VEL_INTEGRATOR_GAIN         (0.05f)
#define ODRIVE_AT32_HALL_VEL_LIMIT_TURNS_PER_SEC     (5.0f)
#define ODRIVE_AT32_HALL_ENABLE_OVERSPEED_ERROR      0


/* ========================================================================== */
/* 母线与保护                                                                 */
/* ========================================================================== */

#define ODRIVE_AT32_MIN_DC_VOLTAGE                   (8.0f)


/* ========================================================================== */
/* Flash配置存储（阶段 G 实现；先按 128KB Flash / 16KB RAM 规划）              */
/* ========================================================================== */

#define ODRIVE_AT32_FLASH_TOTAL_SIZE_BYTES           (128UL * 1024UL)
#define ODRIVE_AT32_NVM_RESERVED_SIZE_BYTES          (16UL * 1024UL)
#define ODRIVE_AT32_NVM_SLOT_COUNT                   2UL
#define ODRIVE_AT32_NVM_FORMAT_VERSION               1UL


/* ========================================================================== */
/* CANopen（阶段 G 实现；骨架阶段先关闭）                                     */
/* ========================================================================== */

#define ODRIVE_AT32_ENABLE_CANOPEN_NODE              0
#define ODRIVE_AT32_CANOPEN_NODE_ID                  1U
#define ODRIVE_AT32_CANOPEN_BAUDRATE                 1000000UL


/* ========================================================================== */
/* 平台无关接口宏（platform.hpp / MotorControl 依赖这些确切名称）             */
/* ========================================================================== */

#define ODRIVE_CONTROL_TIMER_CLOCK_HZ    ODRIVE_AT32_CONTROL_TIMER_CLOCK_HZ
#define ODRIVE_APB1_TIMER_CLOCK_HZ       ODRIVE_AT32_APB1_TIMER_CLOCK_HZ
#define ODRIVE_PWM_PERIOD_TICKS          ODRIVE_AT32_PWM_PERIOD_TICKS
#define ODRIVE_PWM_REPETITION_COUNTER    ODRIVE_AT32_PWM_REPETITION_COUNTER

#define ODRIVE_CONTROL_LOCKIN_VOLTAGE_MODE   ODRIVE_AT32_LOCKIN_VOLTAGE_MODE
#define ODRIVE_CONTROL_OPEN_LOOP_VOLTAGE_V   ODRIVE_AT32_OPEN_LOOP_VOLTAGE_V
#define ODRIVE_CONTROL_ALLOW_LOCKIN_WITHOUT_ENCODER \
    ODRIVE_AT32_ALLOW_LOCKIN_WITHOUT_ENCODER
#define ODRIVE_CONTROL_FREEZE_DC_CALIB_WHILE_ARMED \
    ODRIVE_AT32_FREEZE_DC_CALIB_WHILE_ARMED
