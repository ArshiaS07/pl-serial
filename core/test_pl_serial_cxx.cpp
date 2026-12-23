/**
 * @file  test_pl_serial_cxx.cpp
 * @brief Use of the C library from C++.
 *
 * Port fields are accessed from C++ to detect differences in structure layout.
 */
#include "pl_check.h"
#include "pl_serial.h"
#include "test_fake_backend.h"

#include <array>
#include <cstdint>

namespace
{

void record_events(void *ctx, std::uint32_t events)
{
    *static_cast<std::uint32_t *>(ctx) |= events;
}

} // namespace

int main()
{
    alignas(std::uint16_t) std::array<std::uint8_t, 16> rx{};
    alignas(std::uint16_t) std::array<std::uint8_t, 8>  tx{};

    const pl_serial_buffers_t buffers{
        .rx = rx.data(), .rx_size = rx.size(), .tx = tx.data(), .tx_size = tx.size()};
    const pl_serial_config_t config{.baud = 115200,
                                    .data_bits = 9,
                                    .parity = PL_SERIAL_PARITY_NONE,
                                    .stop_bits = PL_SERIAL_STOP_BITS_1,
                                    .flow_tx = PL_SERIAL_FLOW_RTS_CTS,
                                    .flow_rx = PL_SERIAL_FLOW_NONE};
    fake_backend_t           fake{};
    pl_serial_port_t         port;
    std::uint32_t            events = 0;

    pl_serial_init(&port, &fake_backend, &fake, &buffers);
    pl_serial_callback_set(&port, PL_SERIAL_EVENT_FAULT, record_events, &events);
    PL_CHECK_EQ(pl_serial_configure(&port, &config), PL_SERIAL_OK);
    PL_CHECK_EQ(fake.config.flow_tx, PL_SERIAL_FLOW_RTS_CTS);
    PL_CHECK_EQ(pl_serial_start(&port), PL_SERIAL_OK);

    const std::array<std::uint16_t, 2> sent{0x1FF, 0x001};
    std::array<std::uint16_t, 2>       received{};
    PL_CHECK(pl_serial_write_all(&port, sent.data(), sent.size()));
    PL_CHECK_EQ(port.tx.head.load(), sizeof sent);
    PL_CHECK(pl_ringbuf_write_all(&port.rx, sent.data(), sizeof sent));
    PL_CHECK_EQ(pl_serial_read(&port, received.data(), received.size()), received.size());
    PL_CHECK(received == sent);

    PL_CHECK(port.running);
    pl_serial_backend_count(&port, PL_SERIAL_COUNT_BREAK, 5);
    PL_CHECK_EQ(port.counts[PL_SERIAL_COUNT_BREAK].load(), 5);
    PL_CHECK(!port.faulted.load());
    pl_serial_backend_fault(&port);
    PL_CHECK(port.faulted.load());
    PL_CHECK_EQ(events, PL_SERIAL_EVENT_FAULT);
    pl_serial_stop(&port);
    return PL_CHECK_RESULT();
}
