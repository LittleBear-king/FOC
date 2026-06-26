#include <board.h>

#include <algorithm>
#include <cmath>
#include <stdint.h>

#include <adc.h>
#include <cmsis_os.h>
#include <tim.h>
#include <utils.hpp>

#include "odrive_main.h"

const float adc_full_scale = static_cast<float>(1UL << 12UL);
const float adc_ref_voltage = 3.3f;
const uint32_t stack_size_analog_thread = 1024;

float vbus_voltage = 12.0f;
float ibus_ = 0.0f;
bool brake_resistor_armed = false;
bool brake_resistor_saturated = false;
float brake_resistor_current = 0.0f;
uint16_t adc_measurements_[ADC_CHANNEL_COUNT] = {};
osThreadId analog_thread = 0;

void safety_critical_arm_brake_resistor()
{
    CRITICAL_SECTION() {
        for (auto& axis : axes) {
            axis.motor_.I_bus_ = 0.0f;
        }
        brake_resistor_armed = true;
    }
}

void safety_critical_disarm_brake_resistor()
{
    const bool was_armed = brake_resistor_armed;

    CRITICAL_SECTION() {
        brake_resistor_armed = false;
    }

    if (was_armed) {
        for (auto& axis : axes) {
            axis.motor_.disarm();
        }
    }
}

void safety_critical_apply_brake_resistor_timings(uint32_t low_off, uint32_t high_on)
{
    (void)low_off;
    (void)high_on;
}

void start_adc_pwm()
{
    for (auto& axis : axes) {
        axis.motor_.disarm();
    }

    for (Motor& motor : motors) {
        const uint32_t half_period = TIM_1_8_PERIOD_CLOCKS / 2U;
        motor.timer_->Instance->CCR1 = half_period;
        motor.timer_->Instance->CCR2 = half_period;
        motor.timer_->Instance->CCR3 = half_period;

        (void)HAL_TIM_PWM_Start(motor.timer_, TIM_CHANNEL_1);
        (void)HAL_TIM_PWM_Start(motor.timer_, TIM_CHANNEL_2);
        (void)HAL_TIM_PWM_Start(motor.timer_, TIM_CHANNEL_3);
        (void)HAL_TIMEx_PWMN_Start(motor.timer_, TIM_CHANNEL_1);
        (void)HAL_TIMEx_PWMN_Start(motor.timer_, TIM_CHANNEL_2);
        (void)HAL_TIMEx_PWMN_Start(motor.timer_, TIM_CHANNEL_3);
    }

    osDelay(2);
    start_timers();

    if (odrv.config_.enable_brake_resistor) {
        safety_critical_arm_brake_resistor();
    }
}

void start_general_purpose_adc()
{
    for (uint16_t& measurement : adc_measurements_) {
        measurement = 0;
    }
}

uint16_t channel_from_gpio(Stm32Gpio gpio)
{
    if (gpio.port_ == GPIOA) {
        if (gpio.pin_mask_ == GPIO_PIN_0) {
            return 1;
        }
        if ((gpio.pin_mask_ == GPIO_PIN_2) || (gpio.pin_mask_ == GPIO_PIN_6)) {
            return 3;
        }
    } else if (gpio.port_ == GPIOB) {
        if (gpio.pin_mask_ == GPIO_PIN_1) {
            return 12;
        }
        if (gpio.pin_mask_ == GPIO_PIN_12) {
            return 11;
        }
    }

    return UINT16_MAX;
}

float get_adc_relative_voltage_ch(uint16_t channel)
{
    if (channel < ADC_CHANNEL_COUNT) {
        return static_cast<float>(adc_measurements_[channel]) / adc_full_scale;
    }

    return -1.0f;
}

float get_adc_relative_voltage(Stm32Gpio gpio)
{
    return get_adc_relative_voltage_ch(channel_from_gpio(gpio));
}

float get_adc_voltage(Stm32Gpio gpio)
{
    return get_adc_relative_voltage(gpio) * adc_ref_voltage;
}

extern "C" void vbus_sense_adc_cb(uint32_t adc_value)
{
    vbus_voltage = static_cast<float>(adc_value) * adc_ref_voltage *
                   VBUS_S_DIVIDER_RATIO / adc_full_scale;
}

void update_brake_current()
{
    float ibus_sum = 0.0f;
    for (auto& axis : axes) {
        if (axis.motor_.is_armed_) {
            ibus_sum += axis.motor_.I_bus_;
        }
    }

    float brake_current = 0.0f;
    if (odrv.config_.enable_brake_resistor) {
        if (!(odrv.config_.brake_resistance > 0.0f)) {
            odrv.disarm_with_error(ODrive::ERROR_INVALID_BRAKE_RESISTANCE);
            return;
        }

        brake_current = std::max(-ibus_sum - odrv.config_.max_regen_current, 0.0f);
    }

    brake_resistor_current = brake_current;
    ibus_ += odrv.ibus_report_filter_k_ * (ibus_sum - ibus_);

    if (ibus_sum > odrv.config_.dc_max_positive_current) {
        odrv.disarm_with_error(ODrive::ERROR_DC_BUS_OVER_CURRENT);
        return;
    }
    if (ibus_sum < odrv.config_.dc_max_negative_current) {
        odrv.disarm_with_error(ODrive::ERROR_DC_BUS_OVER_REGEN_CURRENT);
    }
}

static void update_analog_endpoint(const PWMMapping_t* map, int gpio)
{
    const float fraction = get_adc_voltage(get_gpio(gpio)) / adc_ref_voltage;
    const float value = map->min + (fraction * (map->max - map->min));
    fibre::set_endpoint_from_float(map->endpoint, value);
}

static void analog_polling_thread(const void*)
{
    for (;;) {
        for (int i = 0; i < GPIO_COUNT; ++i) {
            PWMMapping_t* map = &odrv.config_.analog_mappings[i];
            if (fibre::is_endpoint_ref_valid(map->endpoint)) {
                update_analog_endpoint(map, i);
            }
        }
        osDelay(10);
    }
}

void start_analog_thread()
{
    osThreadDef(analog_thread_def,
                analog_polling_thread,
                osPriorityLow,
                0,
                stack_size_analog_thread / sizeof(StackType_t));
    analog_thread = osThreadCreate(osThread(analog_thread_def), nullptr);
}
