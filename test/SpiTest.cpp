// etl::SpiMaster on the simulated SPI peripheral of the Mock architecture (etl::MockSpi).
#include "libstd_harness/bdd.h"

#define __Mock_Mock__
#include <etl/ioports.h>
#include <etl/spi.h>

#include <array>
#include <cstdint>
#include <vector>

namespace {

using etl::MockSpi;
using Spi = etl::SpiMaster<>;

template <uint8_t Divider> using SpiDividedBy = etl::SpiMaster<Divider>;
template <etl::SpiMode Mode> using SpiInMode = etl::SpiMaster<4, Mode>;

// SPCR: SPE (0x40), MSTR (0x10), then DORD (0x20), CPOL (0x08), CPHA (0x04), SPR1:0. SPSR: SPI2X (0x01)
static_assert(Spi::controlBits == 0x50 && Spi::statusBits == 0x00);
static_assert(SpiDividedBy<2>::controlBits == 0x50 && SpiDividedBy<2>::statusBits == 0x01);
static_assert(SpiDividedBy<8>::controlBits == 0x51 && SpiDividedBy<8>::statusBits == 0x01);
static_assert(SpiDividedBy<16>::controlBits == 0x51 && SpiDividedBy<16>::statusBits == 0x00);
static_assert(SpiDividedBy<32>::controlBits == 0x52 && SpiDividedBy<32>::statusBits == 0x01);
static_assert(SpiDividedBy<64>::controlBits == 0x52 && SpiDividedBy<64>::statusBits == 0x00);
static_assert(SpiDividedBy<128>::controlBits == 0x53 && SpiDividedBy<128>::statusBits == 0x00);
static_assert(SpiInMode<etl::SpiMode::Mode1>::controlBits == 0x54);
static_assert(SpiInMode<etl::SpiMode::Mode2>::controlBits == 0x58);
static_assert(SpiInMode<etl::SpiMode::Mode3>::controlBits == 0x5c);
static_assert((etl::SpiMaster<4, etl::SpiMode::Mode0, etl::SpiBitOrder::LsbFirst>::controlBits) == 0x70);
static_assert(SpiDividedBy<2>::clockFrequency == etl::Device::McuFrequency / 2);
static_assert(Spi::mode == etl::SpiMode::Mode0 && Spi::bitOrder == etl::SpiBitOrder::MsbFirst && Spi::clockDivider == 4);

uint16_t direction() { return etl::SpiPins::Ss::Port::getDirectionRegister(); }
uint16_t output() { return etl::SpiPins::Ss::Port::getOutputRegister(); }

} // namespace

const auto spi_master_scenario = bdd::scenario("SPI master", "[spi]", [] {
    bdd::given("a device after reset", [&] {
        etl::Device::initialize();
        MockSpi::reset();

        bdd::when("the master is started", [&] {
            Spi::start();

            bdd::then("the peripheral is an enabled master with the settings of the template", [&] {
                bdd::require(MockSpi::control == 0x50);
                bdd::require(MockSpi::status == 0x00);
            });

            bdd::then("SS is an output driven high, so that the peripheral cannot fall back to slave mode", [&] {
                bdd::require((direction() & etl::SpiPins::Ss::bitmask()) != 0);
                bdd::require((output() & etl::SpiPins::Ss::bitmask()) != 0);
            });

            bdd::then("MOSI and SCK are outputs and MISO is an input", [&] {
                bdd::require((direction() & etl::SpiPins::Mosi::bitmask()) != 0);
                bdd::require((direction() & etl::SpiPins::Sck::bitmask()) != 0);
                bdd::require((direction() & etl::SpiPins::Miso::bitmask()) == 0);
            });

            bdd::when("bytes are transferred with injected responses", [&] {
                MockSpi::responses = {0xa5, 0x3c};
                const uint8_t first = Spi::transfer(0x12);
                const uint8_t second = Spi::transfer(0x34);
                const uint8_t third = Spi::transfer(0x56);

                bdd::then("each transfer returns the next response, then the level of an idle MISO", [&] {
                    bdd::require(first == 0xa5);
                    bdd::require(second == 0x3c);
                    bdd::require(third == 0xff);
                });

                bdd::then("the bytes sent are recorded in order", [&] {
                    bdd::require(MockSpi::sent == std::vector<uint8_t>{0x12, 0x34, 0x56});
                    bdd::require(MockSpi::exchangesWhileDisabled == 0);
                });
            });

            bdd::when("a block is written", [&] {
                const std::array<uint8_t, 4> block{1, 2, 3, 4};
                MockSpi::responses = {9, 9, 9, 9, 0x77};
                Spi::write(block.data(), block.size());

                bdd::then("its bytes are sent and what was received meanwhile is discarded", [&] {
                    bdd::require(MockSpi::sent == std::vector<uint8_t>{1, 2, 3, 4});
                    bdd::require(Spi::transfer(0) == 0x77);
                });
            });

            bdd::when("a block is read", [&] {
                std::array<uint8_t, 3> block{};
                MockSpi::responses = {0x10, 0x20, 0x30};
                Spi::read(block.data(), block.size(), 0xee);

                bdd::then("it holds the bytes received, and the filler was sent for each", [&] {
                    bdd::require(block == std::array<uint8_t, 3>{0x10, 0x20, 0x30});
                    bdd::require(MockSpi::sent == std::vector<uint8_t>{0xee, 0xee, 0xee});
                });
            });

            bdd::when("a device model is wired to the bus", [&] {
                // A device which answers each byte with the complement of the previous one
                static uint8_t previous;
                previous = 0;
                MockSpi::device = [](uint8_t out) {
                    const uint8_t in = static_cast<uint8_t>(~previous);
                    previous = out;
                    return in;
                };
                MockSpi::responses = {0x42};

                bdd::then("the model answers the transfers, before any injected response", [&] {
                    bdd::require(Spi::transfer(0x0f) == 0xff);
                    bdd::require(Spi::transfer(0x00) == 0xf0);
                    bdd::require(MockSpi::responses.size() == 1);
                });
            });

            bdd::when("the master is stopped", [&] {
                Spi::stop();

                bdd::then("the peripheral is disabled and the mock reports later transfers", [&] {
                    bdd::require(MockSpi::control == 0);
                    Spi::transfer(0);
                    bdd::require(MockSpi::exchangesWhileDisabled == 1);
                });
            });
        });

        bdd::when("a master with another clock, mode and bit order is started", [&] {
            etl::SpiMaster<8, etl::SpiMode::Mode3, etl::SpiBitOrder::LsbFirst>::start();

            bdd::then("the control and status registers hold these settings", [&] {
                bdd::require(MockSpi::control == 0x7d);
                bdd::require(MockSpi::status == 0x01);
            });
        });
    });
});
