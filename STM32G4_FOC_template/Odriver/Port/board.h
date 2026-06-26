#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "stm32g4xx_hal.h"
#include "cmsis_os.h"
#include "tim.h"
#include "arm_math.h"

#ifdef __cplusplus
#include <autogen/interfaces.hpp>
#endif

#ifndef COUNT_IRQ
#define COUNT_IRQ(irqn) ((void)(irqn))
#endif

#ifndef GET_IRQ_COUNTER
#define GET_IRQ_COUNTER(irqn) (0UL)
#endif

#ifndef osKernelSysTickFrequency
#define osKernelSysTickFrequency configTICK_RATE_HZ
#endif

#define TIM_TIME_BASE TIM17

#define HW_VERSION_MAJOR        3
#define HW_VERSION_MINOR        6
#define HW_VERSION_VOLTAGE      24

#define AXIS_COUNT              1
#define GPIO_COUNT              17
#define CAN_FREQ                2000000UL

#define VBUS_S_DIVIDER_RATIO    25.390625f

#define SHUNT_RESISTANCE        (0.001f)
#define DEFAULT_BRAKE_RESISTANCE (0.47f)
#define DEFAULT_ERROR_PIN       0
#define DEFAULT_MIN_DC_VOLTAGE  0.0f
#define CURRENT_SENSE_MIN_VOLT  0.05f
#define CURRENT_SENSE_MAX_VOLT  3.25f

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

#ifndef FLASH_OTP_BASE
#define FLASH_OTP_BASE UID_BASE
#endif

#ifdef HAL_FDCAN_MODULE_ENABLED
#include "fdcan.h"
typedef FDCAN_HandleTypeDef CAN_HandleTypeDef;
#else
struct CAN_HandleTypeDef;
#endif

/*
 * Keep these timing constants aligned with CubeMX clock tree and TIM1 config:
 * SYSCLK/HCLK/APB1/APB2 timer clocks are 160 MHz on this board.
 */
#define TIM_1_8_CLOCK_HZ        160000000UL
#define TIM_APB1_CLOCK_HZ       160000000UL
#define TIM_1_8_PERIOD_CLOCKS   8000UL
#define TIM_1_8_RCR             2UL
#define TIM1_INIT_COUNT         0UL

#define CONTROL_TIMER_PERIOD_TICKS \
    (2UL * TIM_1_8_PERIOD_CLOCKS * (TIM_1_8_RCR + 1UL))
#define MAX_CONTROL_LOOP_UPDATE_TO_CURRENT_UPDATE_DELTA \
    (TIM_1_8_PERIOD_CLOCKS / 2UL)

static const float current_meas_period =
    ((float)CONTROL_TIMER_PERIOD_TICKS / (float)TIM_1_8_CLOCK_HZ);
static const int current_meas_hz =
    (int)((float)TIM_1_8_CLOCK_HZ / (float)CONTROL_TIMER_PERIOD_TICKS);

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
    float current_alpha_beta_a[2];
    float offset_raw[3];
    float vbus_voltage_v;
    float odrive_current_meas_period_us;
    float configured_sample_period_us;
    uint32_t current_sense_fault_flags;
    bool current_ready;
} odrive_board_adc_debug_t;

#ifdef __cplusplus
extern "C" {
#endif

extern volatile odrive_board_adc_debug_t odrive_board_adc_debug;

extern float vbus_voltage;
extern float ibus_;
extern bool brake_resistor_armed;
extern bool brake_resistor_saturated;
extern float brake_resistor_current;

void odrive_board_low_level_init(void);
void odrive_tim1_update_irqhandler(void);
void odrive_adc_injected_callback(void);
void odrive_background_task_1ms(void);
void MX_USB_DEVICE_Init(void);
void system_init(void);
bool board_init(void);
void start_timers(void);

static inline bool board_read_config(void) { return true; }
static inline bool board_write_config(void) { return true; }
static inline void board_clear_config(void) { }
static inline bool board_apply_config(void) { return true; }

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
#include <array>
#include <Drivers/STM32/stm32_gpio.hpp>
#include <Drivers/STM32/stm32_spi_arbiter.hpp>
#include <MotorControl/pwm_input.hpp>
#include "g4_gate_driver.hpp"

using TGateDriver = G4GateDriver;
using TOpAmp = G4GateDriver;

class Axis;

#include <MotorControl/thermistor.hpp>
#include <MotorControl/motor.hpp>
#include <MotorControl/encoder.hpp>

extern std::array<Axis, AXIS_COUNT> axes;
extern Motor motors[AXIS_COUNT];
extern OnboardThermistorCurrentLimiter fet_thermistors[AXIS_COUNT];
extern Encoder encoders[AXIS_COUNT];
extern Stm32Gpio gpios[GPIO_COUNT];

struct GpioFunction {
    int mode = 0;
    uint8_t alternate_function = 0xff;
};

extern std::array<GpioFunction, 3> alternate_functions[GPIO_COUNT];

extern Stm32SpiArbiter& ext_spi_arbiter;

extern UART_HandleTypeDef* uart_a;
extern UART_HandleTypeDef* uart_b;
extern UART_HandleTypeDef* uart_c;

extern PwmInput pwm0_input;

struct CriticalSectionContext {
    CriticalSectionContext(const CriticalSectionContext&) = delete;
    CriticalSectionContext& operator=(const CriticalSectionContext&) = delete;

    CriticalSectionContext() : primask_(__get_PRIMASK()) {
        __disable_irq();
    }

    ~CriticalSectionContext() {
        if (primask_ == 0U) {
            __enable_irq();
        }
    }

    uint32_t primask_;
    bool exit_ = false;
};

#define ODRIVE_CRITICAL_SECTION_DEFINED 1

#define CRITICAL_SECTION() \
    for (CriticalSectionContext __critical_section_context; \
         !__critical_section_context.exit_; \
         __critical_section_context.exit_ = true)
#endif
