#pragma once

#include <Drivers/gate_driver.hpp>
#include "odrive_g4_config.h"

class G4GateDriver : public GateDriverBase, public OpAmpBase {
public:
    enum FaultType_e : uint32_t {
        FaultType_NoFault = 0,
        FaultType_NotReady = (1UL << 0),
    };

    bool config(float requested_gain, float* actual_gain)
    {
        (void)requested_gain;

        /*
         * The STM32G4 board uses fixed low-side shunts plus internal OPAMPs,
         * not a programmable DRV8301 gain stage. Keep ODrive's current
         * conversion path by reporting the equivalent gain that matches the
         * old App/FOC bring-up scale:
         *
         *   current[A] = adc_delta[LSB] * 0.02197
         *   current[A] = adc_delta[LSB] * (3.3 / 4096) / gain / Rshunt
         *
         * With Rshunt = 1 mOhm this gives gain ~= 36.68 V/V.
         */
        constexpr float adc_ref_voltage = 3.3f;
        constexpr float adc_full_scale = 4096.0f;
        constexpr float shunt_resistance = 0.001f;
        constexpr float current_lsb_to_amp = ODRIVE_G4_CURRENT_LSB_TO_AMP;
        constexpr float equivalent_gain =
            adc_ref_voltage / (adc_full_scale * shunt_resistance * current_lsb_to_amp);

        if (actual_gain != nullptr) {
            *actual_gain = equivalent_gain;
        }
        configured_ = true;
        actual_gain_ = equivalent_gain;
        return true;
    }

    bool init()
    {
        ready_ = configured_;
        return ready_;
    }

    void do_checks()
    {
    }

    bool set_enabled(bool enabled) final
    {
        enabled_ = enabled;
        return true;
    }

    bool is_ready() final
    {
        return ready_;
    }

    FaultType_e get_error()
    {
        return ready_ ? FaultType_NoFault : FaultType_NotReady;
    }

    float get_midpoint() final
    {
        return 1.65f;
    }

    float get_max_output_swing() final
    {
        return 1.35f;
    }

private:
    bool configured_ = false;
    bool ready_ = false;
    bool enabled_ = false;
    float actual_gain_ = 0.0f;
};
