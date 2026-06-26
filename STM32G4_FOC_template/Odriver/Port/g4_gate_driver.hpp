#pragma once

#include <Drivers/gate_driver.hpp>

class G4GateDriver : public GateDriverBase, public OpAmpBase {
public:
    enum FaultType_e : uint32_t {
        FaultType_NoFault = 0,
        FaultType_NotReady = (1UL << 0),
    };

    bool config(float requested_gain, float* actual_gain)
    {
        if (actual_gain != nullptr) {
            *actual_gain = requested_gain;
        }
        configured_ = true;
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
        return 0.5f;
    }

    float get_max_output_swing() final
    {
        return 0.5f;
    }

private:
    bool configured_ = false;
    bool ready_ = false;
    bool enabled_ = false;
};
