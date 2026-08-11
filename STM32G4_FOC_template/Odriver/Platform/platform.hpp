#pragma once

#include <cstdint>

#include <Platform/product_config.h>
#include <MotorControl/odrive_types.hpp>

class Axis;

inline constexpr uint32_t control_timer_clock_hz =
    ODRIVE_CONTROL_TIMER_CLOCK_HZ;
inline constexpr uint32_t pwm_period_ticks = ODRIVE_PWM_PERIOD_TICKS;
inline constexpr uint32_t control_timer_rcr =
    ODRIVE_PWM_REPETITION_COUNTER;
inline constexpr uint32_t control_timer_period_ticks =
    2UL * pwm_period_ticks * (control_timer_rcr + 1UL);
inline constexpr uint32_t max_control_update_delta_ticks = pwm_period_ticks / 2UL;
inline constexpr float current_meas_period =
    static_cast<float>(control_timer_period_ticks) /
    static_cast<float>(control_timer_clock_hz);
inline constexpr int current_meas_hz =
    static_cast<int>(control_timer_clock_hz / control_timer_period_ticks);

namespace motorcontrol_platform {

using Callback = void (*)(void* context);
using SpiCallback = void (*)(void* context, bool success);

void pwm_start();
void pwm_set(const uint16_t timings[3], bool enable_on_update);
void pwm_disable();
bool pwm_enabled();

bool current_sense_configure(float requested_gain, float* actual_gain);
bool current_sample_valid(uint32_t sample);
float current_sample_to_voltage(uint32_t sample);

bool gate_driver_init();
void gate_driver_check();
bool gate_driver_ready();
uint32_t gate_driver_error();
void gate_driver_enable(bool enabled);

void encoder_incremental_start();
int16_t encoder_incremental_read();
void encoder_incremental_write(int32_t count);
bool encoder_index_subscribe(Callback callback, void* context);
void encoder_index_unsubscribe();
uint8_t encoder_hall_read();
float encoder_analog_read(uint16_t gpio_num);
void encoder_spi_configure(int mode, uint16_t cs_gpio_num);
bool encoder_spi_start(
    uint16_t* tx, uint16_t* rx, SpiCallback callback, void* context);
bool encoder_kth7824_init(float pole_pairs);
bool encoder_kth7824_read(uint16_t* raw_angle);

uint32_t enter_critical();
void exit_critical(uint32_t state);
void* start_thread(void (*entry)(void*), void* context,
                   int32_t priority, uint32_t stack_size_bytes);
void wait_for_signal(uint32_t signal);
void delay_ms(uint32_t milliseconds);
uint32_t monotonic_millis();
uint32_t monotonic_micros();
uint32_t task_timer_sample();
bool gpio_read(uint16_t pin);
bool gpio_write(uint16_t pin, bool state);
bool gpio_configure(uint16_t index, ODriveIntf::GpioMode mode);
bool gpio_subscribe(uint16_t pin, bool rising, bool falling,
                    void (*callback)(void*), void* context);
void gpio_unsubscribe(uint16_t pin);
uint16_t gpio_to_analog_channel(uint16_t pin);
float read_analog_relative(uint16_t channel);
void store_analog_sample(uint16_t channel, uint16_t raw_value);
bool brake_resistor_required();
bool brake_resistor_armed();
void update_brake_current();
void write_mechanical_brake(uint16_t pin, bool state);
Axis* axis_by_index(int32_t index);

} // namespace motorcontrol_platform

class MotorControlCriticalSection {
public:
    MotorControlCriticalSection()
        : state_(motorcontrol_platform::enter_critical()) {}

    ~MotorControlCriticalSection() {
        motorcontrol_platform::exit_critical(state_);
    }

    MotorControlCriticalSection(const MotorControlCriticalSection&) = delete;
    MotorControlCriticalSection& operator=(const MotorControlCriticalSection&) = delete;

    uint32_t state_;
    bool exit_ = false;
};

#ifndef CRITICAL_SECTION
#define ODRIVE_CRITICAL_SECTION_DEFINED 1
#define CRITICAL_SECTION() \
    for (MotorControlCriticalSection motorcontrol_critical_section; \
         !motorcontrol_critical_section.exit_; \
         motorcontrol_critical_section.exit_ = true)
#endif
