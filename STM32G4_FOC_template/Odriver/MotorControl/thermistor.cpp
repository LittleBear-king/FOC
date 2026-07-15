#include "thermistor.hpp"
#include <Platform/platform.hpp>
#include <algorithm>
#include <cmath>

ThermistorCurrentLimiter::ThermistorCurrentLimiter(
    uint16_t adc_channel, const float* coefficients, size_t coefficient_count)
    : adc_channel_(adc_channel),
      coefficients_(coefficients),
      coefficient_count_(coefficient_count)
{
}

void ThermistorCurrentLimiter::update()
{
    if (!config_.enabled) {
        return;
    }

    const float voltage = motorcontrol_platform::read_analog_relative(adc_channel_);
    float power = 1.0f;
    temperature_ = 0.0f;
    for (size_t i = 0; i < coefficient_count_; ++i) {
        temperature_ += coefficients_[i] * power;
        power *= voltage;
    }
}

bool ThermistorCurrentLimiter::do_checks() const
{
    return !config_.enabled ||
           (std::isfinite(temperature_) && temperature_ < config_.temp_limit_upper);
}

float ThermistorCurrentLimiter::get_current_limit(float base_current_lim) const
{
    if (!config_.enabled || temperature_ <= config_.temp_limit_lower) {
        return base_current_lim;
    }
    if (temperature_ >= config_.temp_limit_upper) {
        return 0.0f;
    }
    const float range = config_.temp_limit_upper - config_.temp_limit_lower;
    return base_current_lim * (config_.temp_limit_upper - temperature_) / range;
}

OffboardThermistorCurrentLimiter::OffboardThermistorCurrentLimiter()
    : ThermistorCurrentLimiter(UINT16_MAX,
                               config_.thermistor_poly_coeffs,
                               num_coeffs_)
{
}

bool OffboardThermistorCurrentLimiter::apply_config()
{
    static_cast<ThermistorCurrentLimiter::Config_t&>(
        ThermistorCurrentLimiter::config_) = config_;
    decode_pin();
    return !config_.enabled || adc_channel_ != UINT16_MAX;
}

void OffboardThermistorCurrentLimiter::decode_pin()
{
    adc_channel_ = motorcontrol_platform::gpio_to_analog_channel(config_.gpio_pin);
}
