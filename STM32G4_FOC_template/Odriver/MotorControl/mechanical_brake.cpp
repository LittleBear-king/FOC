#include "mechanical_brake.hpp"
#include <Platform/platform.hpp>

void MechanicalBrake::engage()
{
    motorcontrol_platform::write_mechanical_brake(
        config_.gpio_num, !config_.is_active_low);
}

void MechanicalBrake::release()
{
    motorcontrol_platform::write_mechanical_brake(
        config_.gpio_num, config_.is_active_low);
}
