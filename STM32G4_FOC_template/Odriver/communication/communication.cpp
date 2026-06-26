#include "communication.h"

#include <stdint.h>
#include <fibre/../../protocol.hpp>
#include <usart.h>

uint64_t serial_number;
char serial_number_str[13];

namespace fibre {

bool is_endpoint_ref_valid(endpoint_ref_t endpoint_ref)
{
    (void)endpoint_ref;
    return false;
}

bool set_endpoint_from_float(endpoint_ref_t endpoint_ref, float value)
{
    (void)endpoint_ref;
    (void)value;
    return false;
}

} // namespace fibre

extern "C" int _write(int file, const char* data, int len) __attribute__((used));

extern "C" void init_communication(void)
{
}

int _write(int file, const char* data, int len)
{
    (void)file;

    for (int i = 0; i < len; ++i) {
        while ((USART3->ISR & USART_ISR_TXE_TXFNF) == 0U) {
        }
        USART3->TDR = static_cast<uint8_t>(data[i]);
    }

    return len;
}
