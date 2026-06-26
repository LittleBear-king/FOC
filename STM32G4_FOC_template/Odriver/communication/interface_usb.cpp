#include "interface_usb.h"

#include <algorithm>
#include <fibre/async_stream.hpp>
#include <usbd_cdc_if.h>

osThreadId usb_thread = 0;
const uint32_t stack_size_usb_thread = 1024;
USBStats_t usb_stats_ = {};

namespace {

class NullUsbSink : public fibre::AsyncStreamSink {
public:
    void start_write(fibre::cbufptr_t buffer,
                     fibre::TransferHandle* handle,
                     fibre::Callback<void, fibre::WriteResult> completer) final
    {
        if (handle) {
            *handle = reinterpret_cast<fibre::TransferHandle>(this);
        }

        if (buffer.size() == 0U) {
            completer.invoke({fibre::kStreamOk, buffer.end()});
            return;
        }

        const size_t chunk = std::min(buffer.size(), static_cast<size_t>(APP_TX_DATA_SIZE));
        uint8_t status = CDC_Transmit_FS(const_cast<uint8_t*>(buffer.begin()),
                                         static_cast<uint16_t>(chunk));
        completer.invoke({status == USBD_OK ? fibre::kStreamOk : fibre::kStreamError,
                          buffer.begin() + (status == USBD_OK ? chunk : 0U)});
    }

    void cancel_write(fibre::TransferHandle transfer_handle) final
    {
        (void)transfer_handle;
    }
};

NullUsbSink usb_null_sink;

} // namespace

fibre::BufferedStreamSink<64> usb_cdc_stdout_sink(usb_null_sink);
bool usb_cdc_stdout_pending = false;

extern "C" void usb_rx_process_packet(uint8_t *buf, uint32_t len, uint8_t endpoint_pair)
{
    (void)buf;
    (void)endpoint_pair;
    usb_stats_.rx_cnt += (len != 0U) ? 1U : 0U;
}

extern "C" void start_usb_server(void)
{
}
