#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cmsis_os.h"
#include "stm32g4xx_hal.h"
#include "tim.h"

#include <Platform/product_config.h>


/* ========================================================================== */
/* 板卡基本信息                                                               */
/* ========================================================================== */

#define HW_VERSION_MAJOR          3
#define HW_VERSION_MINOR          6
#define HW_VERSION_VOLTAGE        24

#define AXIS_COUNT                1
#define GPIO_COUNT                17

#define VBUS_S_DIVIDER_RATIO      25.390625f
#define SHUNT_RESISTANCE          (0.001f)
#define DEFAULT_BRAKE_RESISTANCE  (0.47f)
#define DEFAULT_ERROR_PIN         0
#define DEFAULT_MIN_DC_VOLTAGE    ODRIVE_G4_MIN_DC_VOLTAGE

#define CURRENT_SENSE_MIN_VOLT    (0.05f)
#define CURRENT_SENSE_MAX_VOLT    (3.25f)

#ifndef FLASH_OTP_BASE
#define FLASH_OTP_BASE UID_BASE
#endif


/* ========================================================================== */
/* 控制定时器                                                                 */
/* ========================================================================== */

#define TIM_TIME_BASE             TIM17
#define TIM_1_8_CLOCK_HZ          ODRIVE_CONTROL_TIMER_CLOCK_HZ
#define TIM_APB1_CLOCK_HZ         ODRIVE_APB1_TIMER_CLOCK_HZ
#define TIM_1_8_PERIOD_CLOCKS     ODRIVE_PWM_PERIOD_TICKS
#define TIM_1_8_RCR               ODRIVE_PWM_REPETITION_COUNTER

#ifndef osKernelSysTickFrequency
#define osKernelSysTickFrequency configTICK_RATE_HZ
#endif


/* ========================================================================== */
/* 默认GPIO功能                                                               */
/* ========================================================================== */

#ifdef __cplusplus
#include <MotorControl/odrive_types.hpp>

#define DEFAULT_GPIO_MODES \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_UART_A, \
    ODriveIntf::GPIO_MODE_UART_A, \
    ODriveIntf::GPIO_MODE_ANALOG_IN, \
    ODriveIntf::GPIO_MODE_ANALOG_IN, \
    ODriveIntf::GPIO_MODE_ANALOG_IN, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_ENC0, \
    ODriveIntf::GPIO_MODE_ENC0, \
    ODriveIntf::GPIO_MODE_DIGITAL_PULL_DOWN, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL, \
    ODriveIntf::GPIO_MODE_DIGITAL_PULL_DOWN, \
    ODriveIntf::GPIO_MODE_CAN_A, \
    ODriveIntf::GPIO_MODE_CAN_A,
#endif


/* ========================================================================== */
/* ADC与控制环调试数据                                                        */
/* ========================================================================== */

typedef struct {
    uint32_t config_mismatch_flags;
    uint32_t system_core_clock_hz;
    uint32_t tim1_arr_runtime;
    uint32_t tim1_rcr_runtime;

    uint32_t injected_count;
    uint32_t timer_update_count;
    uint32_t timer_update_missed_count;
    uint32_t control_loop_count;
    uint32_t adc_bad_timing_count;

    uint32_t current_valid_count;
    uint32_t current_invalid_count;

    uint32_t pwm_update_count;
    uint32_t pwm_applied_count;
    uint32_t pwm_error_count;
    uint32_t pwm_fallback_count;
    uint32_t pwm_control_law_status;

    uint32_t pwm_ccr[3];
    uint32_t timestamp;
    uint32_t output_timestamp;
    bool counting_down;
    bool pwm_is_armed;
    float pwm_timings[3];

    uint16_t phase_raw[3];
    uint16_t vbus_raw;
    uint16_t command_raw;

    float phase_current_a[3];
    float phase_current_calibrated_a[3];
    float current_alpha_beta_a[2];
    float current_sum_a;
    float offset_raw[3];
    float dc_calib_a[3];

    float vbus_voltage_v;
    float odrive_current_meas_period_us;
    float configured_sample_period_us;
    uint32_t current_sense_fault_flags;
    bool current_ready;
} odrive_board_adc_debug_t;


/* ========================================================================== */
/* C接口                                                                      */
/* ========================================================================== */

#ifdef __cplusplus
extern "C" {
#endif

extern volatile odrive_board_adc_debug_t odrive_board_adc_debug;

void system_init(void);
bool board_init(void);
void start_timers(void);
void start_adc_pwm(void);

void safety_critical_arm_brake_resistor(void);
void safety_critical_disarm_brake_resistor(void);
void safety_critical_apply_brake_resistor_timings(
    uint32_t low_off, uint32_t high_on);

void vbus_sense_adc_cb(uint32_t adc_value);
void odrive_tim1_update_irqhandler(void);
void odrive_adc_injected_callback(void);
void odrive_background_task_1ms(void);

#ifdef __cplusplus
}
#endif


/* ========================================================================== */
/* C++板级对象                                                                */
/* ========================================================================== */

#ifdef __cplusplus

#include <array>

#include <Drivers/STM32/stm32_gpio.hpp>
#include <Drivers/STM32/stm32_spi_arbiter.hpp>

struct GpioFunction {
    int mode = 0;
    uint8_t alternate_function = 0xff;
};

extern Stm32Gpio gpios[GPIO_COUNT];
extern std::array<GpioFunction, 3> alternate_functions[GPIO_COUNT];
extern Stm32SpiArbiter& ext_spi_arbiter;

extern UART_HandleTypeDef* uart_a;
extern UART_HandleTypeDef* uart_b;
extern UART_HandleTypeDef* uart_c;

#endif
