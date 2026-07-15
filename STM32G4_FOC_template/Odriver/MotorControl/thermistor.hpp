#pragma once

#include <cstddef>
#include <cstdint>

#include "current_limiter.hpp"

class Motor;

class ThermistorCurrentLimiter : public CurrentLimiter {
public:
    struct Config_t {
        bool enabled = false;
        float temp_limit_lower = 100.0f;
        float temp_limit_upper = 120.0f;
    };

    ThermistorCurrentLimiter(uint16_t adc_channel,
                             const float* coefficients,
                             size_t coefficient_count);
    void update();
    bool do_checks() const;
    float get_current_limit(float base_current_lim) const override;

    Config_t config_;
    Motor* motor_ = nullptr;

protected:
    uint16_t adc_channel_;
    const float* coefficients_;
    size_t coefficient_count_;
    float temperature_ = 0.0f;
};

class OnboardThermistorCurrentLimiter : public ThermistorCurrentLimiter {
public:
    OnboardThermistorCurrentLimiter(uint16_t adc_channel,
                                    const float* coefficients,
                                    size_t coefficient_count)
        : ThermistorCurrentLimiter(adc_channel, coefficients, coefficient_count) {}
};

class OffboardThermistorCurrentLimiter : public ThermistorCurrentLimiter {
public:
    static constexpr size_t num_coeffs_ = 4;

    struct OffboardConfig_t : Config_t {
        uint16_t gpio_pin = 0;
        float thermistor_poly_coeffs[num_coeffs_] = {};
        OffboardThermistorCurrentLimiter* parent = nullptr;
    };

    OffboardThermistorCurrentLimiter();
    bool apply_config();
    void decode_pin();

    OffboardConfig_t config_;
};
