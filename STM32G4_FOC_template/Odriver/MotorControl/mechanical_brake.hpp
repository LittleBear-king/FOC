#pragma once

#include <cstdint>

class Axis;

class MechanicalBrake {
public:
    struct Config_t {
        uint16_t gpio_num = 0;
        bool is_active_low = false;
        MechanicalBrake* parent = nullptr;
    };

    void engage();
    void release();

    Config_t config_;
    Axis* axis_ = nullptr;
};
