#include "interface_uart.h"

#include <algorithm>
#include <fibre/async_stream.hpp>
#include <fibre/../../stream_utils.hpp>

osThreadId uart_thread = 0;
const uint32_t stack_size_uart_thread = 512;
bool uart0_stdout_pending = false;

namespace {

class NullUartSink : public fibre::AsyncStreamSink {
public:
    void start_write(fibre::cbufptr_t buffer,
                     fibre::TransferHandle* handle,
                     fibre::Callback<void, fibre::WriteResult> completer) final
    {
        if (handle) {
            *handle = reinterpret_cast<fibre::TransferHandle>(this);
        }
        completer.invoke({fibre::kStreamOk, buffer.end()});
    }

    void cancel_write(fibre::TransferHandle transfer_handle) final
    {
        (void)transfer_handle;
    }
};

NullUartSink uart_null_sink;

} // namespace

fibre::BufferedStreamSink<64> uart0_stdout_sink(uart_null_sink);

extern "C" void start_uart_server(UART_HandleTypeDef* huart)
{
    (void)huart;
}

extern "C" void uart_poll(void)
{
}
