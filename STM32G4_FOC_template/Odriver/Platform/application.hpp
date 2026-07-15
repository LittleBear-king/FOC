#ifndef ODRIVE_APPLICATION_HPP
#define ODRIVE_APPLICATION_HPP

// Hardware configuration
#include <Platform/stm32g431.hpp>

#ifdef __cplusplus
#include <cmath>
#include <task_timer.hpp>
extern "C" {
#endif

// OS includes
#include <cmsis_os.h>

// extern const float elec_rad_per_enc;
#ifdef __cplusplus
}

struct SystemStats {
    bool fully_booted;
    uint32_t uptime; // [ms]
    uint32_t min_heap_space; // FreeRTOS heap [Bytes]
    uint32_t max_stack_usage_axis; // minimum remaining space since startup [Bytes]
    uint32_t max_stack_usage_startup;

    uint32_t stack_size_axis;
    uint32_t stack_size_startup;

    int32_t prio_axis;
    int32_t prio_startup;

};

// @brief general user configurable board configuration
struct BoardConfig {
    ODriveIntf::GpioMode gpio_modes[GPIO_COUNT] = {
        DEFAULT_GPIO_MODES
    };

    bool enable_uart_a = true;
    bool enable_uart_b = false;
    bool enable_uart_c = false;
    uint32_t uart_a_baudrate = 115200;
    uint32_t uart_b_baudrate = 115200;
    uint32_t uart_c_baudrate = 115200;
    bool enable_can_a = true;
    bool enable_i2c_a = false;
    float max_regen_current = 0.0f;
    float brake_resistance = DEFAULT_BRAKE_RESISTANCE;
    bool enable_brake_resistor = false;
    float dc_bus_undervoltage_trip_level = DEFAULT_MIN_DC_VOLTAGE;      //<! [V] minimum voltage below which the motor stops operating
    float dc_bus_overvoltage_trip_level = 1.07f * HW_VERSION_VOLTAGE;   //<! [V] maximum voltage above which the motor stops operating.
                                                                        //<! This protects against cases in which the power supply fails to dissipate
                                                                        //<! the brake power if the brake resistor is disabled.
                                                                        //<! The default is 26V for the 24V board version and 52V for the 48V board version.

    /**
     * If enabled, if the measured DC voltage exceeds `dc_bus_overvoltage_ramp_start`,
     * the ODrive will sink more power than usual into the the brake resistor
     * in an attempt to bring the voltage down again.
     * 
     * The brake duty cycle is increased by the following amount:
     *  vbus_voltage == dc_bus_overvoltage_ramp_start  =>  brake_duty_cycle += 0%
     *  vbus_voltage == dc_bus_overvoltage_ramp_end  =>  brake_duty_cycle += 100%
     * 
     * Remarks:
     *  - This feature is active even when all motors are disarmed.
     *  - This feature is disabled if `brake_resistance` is non-positive.
     */
    bool enable_dc_bus_overvoltage_ramp = false;
    float dc_bus_overvoltage_ramp_start = 1.07f * HW_VERSION_VOLTAGE; //!< See `enable_dc_bus_overvoltage_ramp`.
                                                                      //!< Do not set this lower than your usual vbus_voltage,
                                                                      //!< unless you like fried brake resistors.
    float dc_bus_overvoltage_ramp_end = 1.07f * HW_VERSION_VOLTAGE; //!< See `enable_dc_bus_overvoltage_ramp`.
                                                                    //!< Must be larger than `dc_bus_overvoltage_ramp_start`,
                                                                    //!< otherwise the ramp feature is disabled.

    float dc_max_positive_current = INFINITY; // Max current [A] the power supply can source
    float dc_max_negative_current = -0.01f; // Max current [A] the power supply can sink. You most likely want a non-positive value here. Set to -INFINITY to disable.
    uint32_t error_gpio_pin = DEFAULT_ERROR_PIN;
};

struct ApplicationTaskTimes {
    TaskTimer sampling;
    TaskTimer control_loop_misc;
    TaskTimer control_loop_checks;
    TaskTimer dc_calib_wait;
};


// Forward Declarations
class Axis;
class Motor;

// TODO: move
// this is technically not thread-safe but practically it might be
#define DEFINE_ENUM_FLAG_OPERATORS(ENUMTYPE) \
inline ENUMTYPE operator | (ENUMTYPE a, ENUMTYPE b) { return static_cast<ENUMTYPE>(static_cast<std::underlying_type_t<ENUMTYPE>>(a) | static_cast<std::underlying_type_t<ENUMTYPE>>(b)); } \
inline ENUMTYPE operator & (ENUMTYPE a, ENUMTYPE b) { return static_cast<ENUMTYPE>(static_cast<std::underlying_type_t<ENUMTYPE>>(a) & static_cast<std::underlying_type_t<ENUMTYPE>>(b)); } \
inline ENUMTYPE operator ^ (ENUMTYPE a, ENUMTYPE b) { return static_cast<ENUMTYPE>(static_cast<std::underlying_type_t<ENUMTYPE>>(a) ^ static_cast<std::underlying_type_t<ENUMTYPE>>(b)); } \
inline ENUMTYPE &operator |= (ENUMTYPE &a, ENUMTYPE b) { a = a | b; return a; } \
inline ENUMTYPE &operator &= (ENUMTYPE &a, ENUMTYPE b) { a = a & b; return a; } \
inline ENUMTYPE &operator ^= (ENUMTYPE &a, ENUMTYPE b) { a = a ^ b; return a; } \
inline ENUMTYPE operator ~ (ENUMTYPE a) { return static_cast<ENUMTYPE>(~static_cast<std::underlying_type_t<ENUMTYPE>>(a)); }

#include "odrive_types.hpp"

// ODrive specific includes
#include <utils.hpp>
#include <encoder.hpp>
#include <sensorless_estimator.hpp>
#include <controller.hpp>
#include <current_limiter.hpp>
#include <thermistor.hpp>
#include <trapTraj.hpp>
#include <endstop.hpp>
#include <mechanical_brake.hpp>
#include <axis.hpp>

#include <array>

extern std::array<Axis, AXIS_COUNT> axes;
extern Motor motors[AXIS_COUNT];
extern OnboardThermistorCurrentLimiter fet_thermistors[AXIS_COUNT];
extern Encoder encoders[AXIS_COUNT];

inline Stm32Gpio get_gpio(size_t gpio_num) {
    return (gpio_num < GPIO_COUNT) ? gpios[gpio_num] : GPIO_COUNT ? gpios[0] : Stm32Gpio::none;
}

// general system functions defined in main.cpp
class ODrive {
public:
    using Error = ODriveIntf::Error;
    static constexpr Error ERROR_NONE = ODriveIntf::ERROR_NONE;
    static constexpr Error ERROR_CONTROL_ITERATION_MISSED = ODriveIntf::ERROR_CONTROL_ITERATION_MISSED;
    static constexpr Error ERROR_DC_BUS_UNDER_VOLTAGE = ODriveIntf::ERROR_DC_BUS_UNDER_VOLTAGE;
    static constexpr Error ERROR_DC_BUS_OVER_VOLTAGE = ODriveIntf::ERROR_DC_BUS_OVER_VOLTAGE;
    static constexpr Error ERROR_DC_BUS_OVER_REGEN_CURRENT = ODriveIntf::ERROR_DC_BUS_OVER_REGEN_CURRENT;
    static constexpr Error ERROR_DC_BUS_OVER_CURRENT = ODriveIntf::ERROR_DC_BUS_OVER_CURRENT;
    static constexpr Error ERROR_BRAKE_DEADTIME_VIOLATION = ODriveIntf::ERROR_BRAKE_DEADTIME_VIOLATION;
    static constexpr Error ERROR_BRAKE_DUTY_CYCLE_NAN = ODriveIntf::ERROR_BRAKE_DUTY_CYCLE_NAN;
    static constexpr Error ERROR_INVALID_BRAKE_RESISTANCE = ODriveIntf::ERROR_INVALID_BRAKE_RESISTANCE;

    ODrive();

    bool save_configuration();
    void erase_configuration();
    void reboot();
    void enter_dfu_mode();
    bool any_error();
    void clear_errors();

    void do_fast_checks();
    void sampling_cb();
    void control_loop_cb(uint32_t timestamp);

    Axis& get_axis(int num) { return axes[num]; }

    uint64_t get_drv_fault();
    void disarm_with_error(Error error);

    Error error_ = ERROR_NONE;
    float vbus_voltage_ = 12.0f;
    float ibus_ = 0.0f;
    float ibus_report_filter_k_ = 1.0f;

    uint64_t serial_number_ = 0U;

    // Hardware version is compared with OTP on startup to ensure that we're
    // running on the right board version.
    const uint8_t hw_version_major_ = HW_VERSION_MAJOR;
    const uint8_t hw_version_minor_ = HW_VERSION_MINOR;
    const uint8_t hw_version_variant_ = HW_VERSION_VOLTAGE;

    // the corresponding macros are defined in the autogenerated version.h
    const uint8_t fw_version_major_ = 0;
    const uint8_t fw_version_minor_ = 0;
    const uint8_t fw_version_revision_ = 0;
    const uint8_t fw_version_unreleased_ = 1;

    bool brake_resistor_armed_ = false;
    bool brake_resistor_saturated_ = false;
    float brake_resistor_current_ = 0.0f;

    SystemStats system_stats_{};

    BoardConfig config_;
    uint32_t user_config_loaded_ = 0;
    bool misconfigured_ = false;

    uint32_t last_update_timestamp_ = 0;
    uint32_t n_evt_sampling_ = 0;
    uint32_t n_evt_control_loop_ = 0;
    bool task_timers_armed_ = false;
    ApplicationTaskTimes task_times_;
    bool otp_valid_ = false;
};

extern ODrive odrv; // defined in main.cpp

#endif // __cplusplus

#endif /* ODRIVE_APPLICATION_HPP */
