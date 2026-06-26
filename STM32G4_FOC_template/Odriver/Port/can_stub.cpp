#include <communication/can/odrive_can.hpp>

bool ODriveCAN::apply_config()
{
    config_.parent = this;
    error_ = ERROR_NONE;
    return true;
}

bool ODriveCAN::start_server(CAN_HandleTypeDef* handle)
{
    (void)handle;
    return false;
}

bool ODriveCAN::reinit()
{
    return false;
}

void ODriveCAN::can_server_thread()
{
}

bool ODriveCAN::set_baud_rate(uint32_t baud_rate)
{
    config_.baud_rate = baud_rate;
    return true;
}

void ODriveCAN::process_rx_fifo(uint32_t fifo)
{
    (void)fifo;
}

bool ODriveCAN::send_message(const can_Message_t& message)
{
    (void)message;
    return false;
}

bool ODriveCAN::subscribe(const MsgIdFilterSpecs& filter,
                          on_can_message_cb_t callback,
                          void* ctx,
                          CanSubscription** handle)
{
    (void)filter;
    (void)callback;
    (void)ctx;
    if (handle) {
        *handle = nullptr;
    }
    return false;
}

bool ODriveCAN::unsubscribe(CanSubscription* handle)
{
    (void)handle;
    return false;
}
