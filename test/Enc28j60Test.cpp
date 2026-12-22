// etl::Enc28j60 against Enc28j60Simu, the model of the controller, through etl::SpiMaster on the Mock
// architecture. The driver and the model exchange SPI bytes only.
//
// What these scenarios prove is limited by the model: read the header of Enc28j60Simu.h. Nothing here ran
// on a controller.
#include "libstd_harness/bdd.h"

#define __Mock_Mock__
#include <etl/ioports.h>
#include <etl/spi.h>

#include <etl/drivers/enc28j60.h>

#include "Enc28j60Simu.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace {

using etl::MockSpi;
using Frame = std::vector<uint8_t>;
using Address = std::array<uint8_t, 6>;

Enc28j60Simu model;
unsigned chipSelectOutputs = 0;

/// The CS input of the model, as the pin type the driver takes.
struct ChipSelect {
    static void set() { model.deselect(); }
    static void clear() { model.select(); }
    static void setOutput() { ++chipSelectOutputs; }
};

constexpr etl::MacAddress station{{0x02, 0x00, 0x5e, 0x12, 0x34, 0x56}};
constexpr Address stationAddress{0x02, 0x00, 0x5e, 0x12, 0x34, 0x56};
constexpr Address otherStation{0x02, 0x00, 0x5e, 0x12, 0x34, 0x57};
constexpr Address broadcast{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
constexpr Address allNodes{0x33, 0x33, 0x00, 0x00, 0x00, 0x01};
constexpr Address solicitedNode{0x33, 0x33, 0xff, 0x12, 0x34, 0x56};
constexpr Address ipv4Multicast{0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb};
constexpr uint16_t ipv6 = 0x86dd;
constexpr uint16_t ipv4 = 0x0800;
constexpr uint16_t arp = 0x0806;

using Spi = etl::SpiMaster<2>;
using Ethernet = etl::Enc28j60<ChipSelect, Spi, station>;
using EthernetAllMulticast = etl::Enc28j60<ChipSelect, Spi, station, etl::Enc28j60Filter::AllMulticast>;
using IntVector = etl::InterruptVector<1>;

static_assert(Ethernet::macAddress.octets[5] == 0x56);
static_assert(Ethernet::receiveEnd + 1 == Ethernet::scratchStart);
static_assert(Ethernet::scratchStart + Ethernet::scratchSize == Ethernet::transmitStart);
// 33:33 and 0x86DD as two big-endian words: ~(0x3333 + 0x86dd)
static_assert(etl::enc28j60::patternChecksum(std::array<uint8_t, 4>{0x33, 0x33, 0x86, 0xdd}.data(), 4) == 0x45ef);

uint64_t microseconds() { return etl::Device::totalDelayTicks() / (etl::Device::McuFrequency / 1000000); }

/// A new controller behind a started SPI master.
void powerOn() {
    etl::Device::initialize();
    etl::Device::resetDelayTicksLog();
    MockSpi::reset();
    model = Enc28j60Simu{};
    model.microseconds = microseconds;
    chipSelectOutputs = 0;
    MockSpi::device = [](uint8_t out) { return model.transfer(out); };
    Spi::start();
}

/// An Ethernet frame without its CRC: addresses, ethertype, then a payload which depends on seed.
Frame frame(const Address &destination, uint16_t ethertype, std::size_t length, uint8_t seed = 0) {
    Frame bytes(destination.begin(), destination.end());
    bytes.insert(bytes.end(), otherStation.begin(), otherStation.end());
    bytes.push_back(static_cast<uint8_t>(ethertype >> 8));
    bytes.push_back(static_cast<uint8_t>(ethertype & 0xff));
    while (bytes.size() < length) {
        bytes.push_back(static_cast<uint8_t>(seed + 7 * bytes.size()));
    }
    return bytes;
}

/// The whole current frame, read in one piece.
template <typename Driver = Ethernet> Frame current() {
    Frame bytes(Driver::frameLength());
    bdd::require(Driver::receive(0, static_cast<uint16_t>(bytes.size()), bytes.data()) == bytes.size());
    return bytes;
}

/// Sends a frame in one piece and waits for the controller.
etl::Enc28j60Transmit send(const Frame &bytes) {
    bdd::require(Ethernet::transmitBegin());
    bdd::require(Ethernet::transmitWrite(bytes.data(), static_cast<uint16_t>(bytes.size())));
    bdd::require(Ethernet::transmitEnd());
    return Ethernet::transmitWait();
}

} // namespace

const auto enc28j60_start_scenario = bdd::scenario("ENC28J60 initialisation", "[enc28j60]", [] {
    bdd::given("a controller after power-on", [&] {
        powerOn();

        bdd::when("the driver is started", [&] {
            const bool started = Ethernet::start();

            bdd::then("it succeeds after one reset, with CS configured and released", [&] {
                bdd::require(started);
                bdd::require(model.resets == 1);
                bdd::require(chipSelectOutputs == 1);
                bdd::require_false(model.isSelected());
            });

            bdd::then("it broke no rule of the data sheet or of the errata sheet", [&] {
                bdd::require(model.violations.total() == 0);
                // Errata: 1 ms at least between the reset and the next instruction
                bdd::require(model.violations.accessBeforeResetDelay == 0);
                bdd::require(microseconds() >= 1000);
            });

            bdd::then("the receive ring starts at 0 and ends on an odd address, where the read pointer is", [&] {
                bdd::require(model.receiveStart() == 0x0000);
                bdd::require(model.receiveEnd() == 0x17ff);
                bdd::require(model.receiveReadPointer() == 0x17ff);
                bdd::require(model.receptionEnabled());
            });

            bdd::then("the transmit buffer follows the scratch area, up to the end of the memory", [&] {
                bdd::require(model.controlRegister(0, 0x04) == 0x00); // ETXSTL
                bdd::require(model.controlRegister(0, 0x05) == 0x1a); // ETXSTH
            });

            bdd::then("the MAC is configured for half duplex with padding, CRC and frame length checks", [&] {
                bdd::require(model.controlRegister(2, 0x00) == 0x01); // MACON1: MARXEN
                bdd::require(model.controlRegister(2, 0x02) == 0x32); // MACON3: PADCFG0, TXCRCEN, FRMLNEN
                bdd::require(model.controlRegister(2, 0x03) == 0x40); // MACON4: DEFER
                bdd::require(model.controlRegister(2, 0x04) == 0x12); // MABBIPG
                bdd::require(model.controlRegister(2, 0x06) == 0x12); // MAIPGL
                bdd::require(model.controlRegister(2, 0x07) == 0x0c); // MAIPGH
                bdd::require(model.controlRegister(2, 0x0a) == 0xee); // MAMXFL = 1518
                bdd::require(model.controlRegister(2, 0x0b) == 0x05);
                bdd::require(model.phyRegister(0x00) == 0x0000); // PHCON1: half duplex
                bdd::require(model.phyRegister(0x10) == 0x0100); // PHCON2: HDLDIS
            });

            bdd::then("the station address is the one of the template",
                      [&] { bdd::require(model.macAddress() == stationAddress); });

            bdd::then("unicast, pattern match and CRC filters select the IPv6 multicast frames", [&] {
                bdd::require(model.receiveFilters() == 0xb0);
                bdd::require(model.controlRegister(1, 0x08) == 0x03); // EPMM0: bytes 0 and 1
                bdd::require(model.controlRegister(1, 0x09) == 0x30); // EPMM1: bytes 12 and 13
                bdd::require(model.controlRegister(1, 0x10) == 0xef); // EPMCSL
                bdd::require(model.controlRegister(1, 0x11) == 0x45); // EPMCSH
                bdd::require(model.controlRegister(1, 0x14) == 0x00); // EPMOL
            });

            bdd::then("the revision and the link state are read", [&] {
                bdd::require(Ethernet::revision() == 6);
                bdd::require(Ethernet::linkUp());
                model.behaviour.linkUp = false;
                bdd::require_false(Ethernet::linkUp());
            });

            bdd::then("no interrupt is enabled and no frame is pending", [&] {
                bdd::require(model.interruptEnables() == 0);
                bdd::require(Ethernet::pendingFrames() == 0);
                bdd::require(Ethernet::transmitStatus() == etl::Enc28j60Transmit::Idle);
            });
        });

        bdd::when("a driver accepting every multicast frame is started", [&] {
            bdd::require(EthernetAllMulticast::start());

            bdd::then("unicast, multicast and CRC filters are enabled", [&] {
                bdd::require(model.receiveFilters() == 0xa2);
                bdd::require(model.violations.total() == 0);
            });
        });

        bdd::when("the oscillator of the controller never starts", [&] {
            model.behaviour.clockReady = false;
            const bool started = Ethernet::start();

            bdd::then("start gives up after its guard delay, without touching the MAC", [&] {
                bdd::require_false(started);
                bdd::require(model.violations.macAccessWithoutClock == 0);
                bdd::require_false(model.receptionEnabled());
                bdd::require(microseconds() >= 5000);
            });
        });

        bdd::when("the PHY stays busy", [&] {
            model.behaviour.phyStuck = true;

            bdd::then("start gives up after its guard delay", [&] {
                bdd::require_false(Ethernet::start());
                bdd::require_false(model.receptionEnabled());
            });
        });

        bdd::when("nothing drives MISO", [&] {
            MockSpi::device = nullptr;

            bdd::then("start fails whether the line floats high or low", [&] {
                MockSpi::idleLevel = 0xff;
                bdd::require_false(Ethernet::start());
                MockSpi::idleLevel = 0x00;
                bdd::require_false(Ethernet::start());
            });
        });

        bdd::when("the driver is started twice", [&] {
            bdd::require(Ethernet::start());
            bdd::require(model.receive(frame(stationAddress, ipv6, 60)));
            bdd::require(Ethernet::start());

            bdd::then("the second start resets the controller and forgets the frames", [&] {
                bdd::require(model.resets == 2);
                bdd::require(Ethernet::pendingFrames() == 0);
                bdd::require_false(Ethernet::nextFrame());
                bdd::require(model.violations.total() == 0);
            });
        });
    });
});

const auto enc28j60_registers_scenario = bdd::scenario("ENC28J60 registers and PHY", "[enc28j60]", [] {
    bdd::given("a started driver", [&] {
        powerOn();
        bdd::require(Ethernet::start());

        bdd::when("a register of another bank is read twice", [&] {
            // start() ends in bank 3, with the wait for the PHY
            bdd::require(model.selectedBank() == 3);
            MockSpi::sent.clear();
            Ethernet::pendingFrames(); // EPKTCNT, bank 1
            const auto first = MockSpi::sent;
            MockSpi::sent.clear();
            Ethernet::pendingFrames();

            bdd::then("the bank is selected once, by clearing the bank bit which differs", [&] {
                bdd::require(model.selectedBank() == 1);
                // BFC ECON1 with BSEL1, then RCR EPKTCNT and the byte which clocks its value out
                bdd::require(first == Frame{0xbf, 0x02, 0x19, 0x00});
                bdd::require(MockSpi::sent == Frame{0x19, 0x00});
            });
        });

        bdd::when("a register common to the banks is read", [&] {
            MockSpi::sent.clear();
            Ethernet::transmitStatus(); // ECON1, then EIR

            bdd::then("no bank is selected", [&] {
                bdd::require(model.selectedBank() == 3);
                bdd::require(MockSpi::sent == Frame{0x1f, 0x00, 0x1c, 0x00});
            });
        });

        bdd::when("a MAC register is read", [&] {
            MockSpi::sent.clear();
            uint16_t identifier = 0;
            const bool done = Ethernet::readPhy(0x03, identifier); // PHID2

            bdd::then("its value follows a dummy byte, and the PHY register is the one of the model", [&] {
                bdd::require(done);
                bdd::require(identifier == 0x1400);
                bdd::require(model.violations.total() == 0);
                // The last instructions read MIRDL and MIRDH: RCR, dummy byte, value
                const Frame tail(MockSpi::sent.end() - 6, MockSpi::sent.end());
                bdd::require(tail == Frame{0x18, 0x00, 0x00, 0x19, 0x00, 0x00});
            });
        });

        bdd::when("a PHY register is written", [&] {
            const bool done = Ethernet::writePhy(0x14, 0x0476); // PHLCON

            bdd::then("the PHY holds the value, and it reads back", [&] {
                bdd::require(done);
                bdd::require(model.phyRegister(0x14) == 0x0476);
                uint16_t value = 0;
                bdd::require(Ethernet::readPhy(0x14, value));
                bdd::require(value == 0x0476);
                bdd::require(model.violations.total() == 0);
            });
        });

        bdd::when("the PHY takes several polls to complete", [&] {
            model.behaviour.phyBusyReads = 20;

            bdd::then("the access still succeeds", [&] {
                uint16_t value = 0;
                bdd::require(Ethernet::readPhy(0x02, value));
                bdd::require(value == 0x0083);
            });
        });

        bdd::when("the PHY becomes stuck", [&] {
            model.behaviour.phyStuck = true;

            bdd::then("PHY accesses report the time-out instead of waiting for ever", [&] {
                uint16_t value = 0;
                bdd::require_false(Ethernet::readPhy(0x02, value));
                bdd::require_false(Ethernet::writePhy(0x14, 0x0476));
                bdd::require_false(Ethernet::linkUp());
            });
        });
    });
});

const auto enc28j60_receive_scenario = bdd::scenario("ENC28J60 reception", "[enc28j60]", [] {
    bdd::given("a started driver", [&] {
        powerOn();
        bdd::require(Ethernet::start());

        bdd::then("there is no frame to read", [&] {
            bdd::require(Ethernet::pendingFrames() == 0);
            bdd::require_false(Ethernet::nextFrame());
            bdd::require(Ethernet::frameLength() == 0);
            bdd::require(Ethernet::peek(0) == 0);
        });

        bdd::when("a frame arrives for the station", [&] {
            const Frame arrived = frame(stationAddress, ipv6, 100, 3);
            bdd::require(model.receive(arrived));

            bdd::then("it is pending until the driver takes it", [&] {
                bdd::require(Ethernet::pendingFrames() == 1);
                bdd::require(Ethernet::frameLength() == 0);
            });

            bdd::when("it becomes the current frame", [&] {
                bdd::require(Ethernet::nextFrame());

                bdd::then("its length excludes the CRC and its status is the one of the controller", [&] {
                    bdd::require(Ethernet::frameLength() == 100);
                    bdd::require(Ethernet::frameOk());
                    bdd::require_false(Ethernet::frameIsMulticast());
                    bdd::require_false(Ethernet::frameIsBroadcast());
                });

                bdd::then("it reads whole from the controller memory", [&] { bdd::require(current() == arrived); });

                bdd::then("single bytes are peeked at any offset", [&] {
                    bdd::require(Ethernet::peek(0) == 0x02);
                    bdd::require(Ethernet::peek(12) == 0x86);
                    bdd::require(Ethernet::peek(13) == 0xdd);
                    bdd::require(Ethernet::peek(99) == arrived[99]);
                    bdd::require(Ethernet::peek(5) == 0x56);
                });

                bdd::then("a part of it is read without the rest", [&] {
                    std::array<uint8_t, 12> part{};
                    part.fill(0xaa);
                    bdd::require(Ethernet::receive(20, 10, part.data() + 1) == 10);
                    bdd::require(part[0] == 0xaa && part[11] == 0xaa);
                    bdd::require(Frame(part.begin() + 1, part.begin() + 11) ==
                                 Frame(arrived.begin() + 20, arrived.begin() + 30));
                });

                bdd::then("reads stop at the end of the frame, before its CRC", [&] {
                    std::array<uint8_t, 8> part{};
                    bdd::require(Ethernet::receive(96, 8, part.data()) == 4);
                    bdd::require(part[3] == arrived[99] && part[4] == 0);
                    bdd::require(Ethernet::receive(100, 1, part.data()) == 0);
                    bdd::require(Ethernet::receive(5000, 1, part.data()) == 0);
                    bdd::require(Ethernet::peek(100) == 0);
                });

                bdd::then("it stays pending in the controller", [&] {
                    bdd::require(Ethernet::pendingFrames() == 1);
                    bdd::require(model.receiveReadPointer() == 0x17ff);
                });

                bdd::when("it is released", [&] {
                    Ethernet::releaseFrame();

                    bdd::then("its memory is free again, up to an odd read pointer", [&] {
                        bdd::require(Ethernet::pendingFrames() == 0);
                        // 6 bytes of header, 100 of frame, 4 of CRC: the next packet starts at 110
                        bdd::require(model.receiveReadPointer() == 109);
                        bdd::require(model.violations.total() == 0);
                    });

                    bdd::then("there is no current frame any more", [&] {
                        bdd::require(Ethernet::frameLength() == 0);
                        bdd::require_false(Ethernet::frameOk());
                        bdd::require_false(Ethernet::nextFrame());
                        Ethernet::releaseFrame();
                        bdd::require(model.receiveReadPointer() == 109);
                    });
                });
            });
        });

        bdd::when("a frame of odd length arrives", [&] {
            bdd::require(model.receive(frame(stationAddress, ipv6, 77, 1)));
            bdd::require(model.receive(frame(stationAddress, ipv6, 64, 2)));

            bdd::then("the next one starts on an even address and both read back", [&] {
                bdd::require(Ethernet::nextFrame());
                bdd::require(current() == frame(stationAddress, ipv6, 77, 1));
                bdd::require(Ethernet::nextFrame());
                // 6 + 77 + 4 = 87, padded to 88
                bdd::require(model.receiveReadPointer() == 87);
                bdd::require(current() == frame(stationAddress, ipv6, 64, 2));
                bdd::require(model.violations.total() == 0);
            });
        });

        bdd::when("several frames arrive before the driver reads them", [&] {
            for (uint8_t index = 0; index < 4; ++index) {
                bdd::require(model.receive(frame(stationAddress, ipv6, 60 + 10 * index, index)));
            }

            bdd::then("they are read in their order of arrival, taking the next one releasing the current one", [&] {
                bdd::require(Ethernet::pendingFrames() == 4);
                for (uint8_t index = 0; index < 4; ++index) {
                    bdd::require(Ethernet::nextFrame());
                    bdd::require(Ethernet::pendingFrames() == 4 - index);
                    bdd::require(current() == frame(stationAddress, ipv6, 60 + 10 * index, index));
                }
                bdd::require_false(Ethernet::nextFrame());
                bdd::require(Ethernet::pendingFrames() == 0);
                bdd::require(model.violations.total() == 0);
            });
        });

        bdd::when("frames fill the ring up to its last bytes", [&] {
            // Each takes 6 + 1218 + 4 = 1228 bytes: five of them end 4 bytes before the end of the ring
            for (uint8_t index = 0; index < 4; ++index) {
                bdd::require(model.receive(frame(stationAddress, ipv6, 1218, index)));
            }
            for (uint8_t index = 0; index < 4; ++index) {
                bdd::require(Ethernet::nextFrame());
                bdd::require(current() == frame(stationAddress, ipv6, 1218, index));
            }
            Ethernet::releaseFrame();
            bdd::require(model.receive(frame(stationAddress, ipv6, 1218, 4)));
            bdd::require(model.receiveWritePointer() == 0x17fc);

            bdd::when("the next frame wraps around, its header included", [&] {
                const Frame wrapped = frame(stationAddress, ipv6, 1218, 5);
                bdd::require(model.receive(wrapped));
                bdd::require(model.receiveWritePointer() == 1224);
                bdd::require(Ethernet::nextFrame());
                bdd::require(current() == frame(stationAddress, ipv6, 1218, 4));
                bdd::require(Ethernet::nextFrame());

                bdd::then("the read pointer was left on the odd address before it",
                          [&] { bdd::require(model.receiveReadPointer() == 0x17fb); });

                bdd::then("it reads whole, in pieces and byte by byte across the end of the ring", [&] {
                    bdd::require(Ethernet::frameLength() == 1218);
                    bdd::require(current() == wrapped);
                    std::array<uint8_t, 40> part{};
                    bdd::require(Ethernet::receive(1200, 40, part.data()) == 18);
                    bdd::require(Frame(part.begin(), part.begin() + 18) == Frame(wrapped.begin() + 1200, wrapped.end()));
                    bdd::require(Ethernet::peek(0) == wrapped[0]);
                    bdd::require(Ethernet::peek(1217) == wrapped[1217]);
                });

                bdd::then("releasing it moves the read pointer past the start of the ring", [&] {
                    Ethernet::releaseFrame();
                    bdd::require(model.receiveReadPointer() == 1223);
                    bdd::require(Ethernet::pendingFrames() == 0);
                    bdd::require(model.violations.total() == 0);
                });
            });
        });

        bdd::when("a frame ends exactly at the end of the ring", [&] {
            // 3 * (6 + 1514 + 4) + 2 * (6 + 776 + 4) = 6144, the size of the ring
            const std::array<std::size_t, 5> lengths{1514, 1514, 1514, 776, 776};
            for (std::size_t index = 0; index < lengths.size(); ++index) {
                if (index == 4) {
                    // The ring never fills completely: free what was read first
                    for (uint8_t read = 0; read < 3; ++read) {
                        bdd::require(Ethernet::nextFrame());
                    }
                }
                bdd::require(model.receive(frame(stationAddress, ipv6, lengths[index], static_cast<uint8_t>(index))));
            }
            bdd::require(model.receiveWritePointer() == 0);
            bdd::require(Ethernet::nextFrame());
            bdd::require(Ethernet::nextFrame());
            bdd::require(current() == frame(stationAddress, ipv6, 776, 4));

            bdd::then("releasing it puts the read pointer on the end of the ring, which is odd, not before address 0", [&] {
                Ethernet::releaseFrame();
                bdd::require(model.receiveReadPointer() == 0x17ff);
                bdd::require(model.violations.evenReadPointer == 0);
                bdd::require(model.violations.total() == 0);
            });

            bdd::then("the following frame is read from the start of the ring", [&] {
                const Frame following = frame(stationAddress, ipv6, 90, 9);
                bdd::require(model.receive(following));
                bdd::require(Ethernet::nextFrame());
                bdd::require(current() == following);
            });
        });

        bdd::when("frames arrive until the ring is full", [&] {
            unsigned stored = 0;
            while (model.receive(frame(stationAddress, ipv6, 1000, static_cast<uint8_t>(stored)))) {
                ++stored;
            }

            bdd::then("the controller drops the next ones, and the stored ones read back", [&] {
                bdd::require(stored == 6); // 6 * 1010 <= 6142 < 7 * 1010
                bdd::require(Ethernet::pendingFrames() == 6);
                for (unsigned index = 0; index < stored; ++index) {
                    bdd::require(Ethernet::nextFrame());
                    bdd::require(current() == frame(stationAddress, ipv6, 1000, static_cast<uint8_t>(index)));
                }
            });

            bdd::then("reception resumes once frames are released", [&] {
                bdd::require(Ethernet::nextFrame());
                bdd::require_false(model.receive(frame(stationAddress, ipv6, 1000, 6)));
                bdd::require(Ethernet::nextFrame());
                bdd::require(model.receive(frame(stationAddress, ipv6, 1000, 6)));
                for (unsigned index = 1; index < 7; ++index) {
                    bdd::require(current() == frame(stationAddress, ipv6, 1000, static_cast<uint8_t>(index)));
                    bdd::require(Ethernet::nextFrame() == (index < 6));
                }
                bdd::require(model.violations.total() == 0);
            });
        });

        bdd::when("the header of the pending packet is not a possible one", [&] {
            bdd::require(model.receive(frame(stationAddress, ipv6, 100)));

            bdd::then("an odd next packet pointer is a fault, which lasts until the driver is started again", [&] {
                model.memory[0] = 0x6f;
                bdd::require_false(Ethernet::nextFrame());
                bdd::require(Ethernet::fault());
                bdd::require(Ethernet::frameLength() == 0);
                model.memory[0] = 0x6e;
                bdd::require_false(Ethernet::nextFrame());
                bdd::require(Ethernet::start());
                bdd::require_false(Ethernet::fault());
                bdd::require(model.receive(frame(stationAddress, ipv6, 100)));
                bdd::require(Ethernet::nextFrame());
            });

            bdd::then("a next packet pointer beyond the ring is a fault", [&] {
                model.memory[1] = 0x18;
                bdd::require_false(Ethernet::nextFrame());
                bdd::require(Ethernet::fault());
            });

            bdd::then("a byte count beyond the longest frame is a fault", [&] {
                model.memory[2] = 0xef; // 1519
                model.memory[3] = 0x05;
                bdd::require_false(Ethernet::nextFrame());
                bdd::require(Ethernet::fault());
            });

            bdd::then("a byte count shorter than a CRC is a fault", [&] {
                model.memory[2] = 3;
                model.memory[3] = 0;
                bdd::require_false(Ethernet::nextFrame());
                bdd::require(Ethernet::fault());
            });
        });
    });
});

const auto enc28j60_filters_scenario = bdd::scenario("ENC28J60 receive filters", "[enc28j60]", [] {
    bdd::given("a driver started with the IPv6 filters", [&] {
        powerOn();
        bdd::require(Ethernet::start());

        bdd::then("a frame for another station is dropped by the controller", [&] {
            bdd::require_false(model.receive(frame(otherStation, ipv6, 100)));
            bdd::require(Ethernet::pendingFrames() == 0);
        });

        bdd::then("a frame for the station is accepted whatever its ethertype", [&] {
            bdd::require(model.receive(frame(stationAddress, ipv4, 60)));
            bdd::require(model.receive(frame(stationAddress, arp, 60)));
            bdd::require(Ethernet::pendingFrames() == 2);
        });

        bdd::then("a frame for the station with a bad CRC is dropped", [&] {
            bdd::require_false(model.receive(frame(stationAddress, ipv6, 100), false));
            bdd::require(Ethernet::pendingFrames() == 0);
        });

        bdd::then("an IPv6 frame for the all-nodes group is accepted, and flagged as multicast", [&] {
            const Frame arrived = frame(allNodes, ipv6, 86);
            bdd::require(model.receive(arrived));
            bdd::require(Ethernet::nextFrame());
            bdd::require(Ethernet::frameIsMulticast());
            bdd::require_false(Ethernet::frameIsBroadcast());
            bdd::require(current() == arrived);
        });

        bdd::then("an IPv6 frame for the solicited-node group of the station is accepted", [&] {
            bdd::require(model.receive(frame(solicitedNode, ipv6, 86)));
            bdd::require(Ethernet::pendingFrames() == 1);
        });

        bdd::then("a minimum size IPv6 multicast frame is accepted",
                  [&] { bdd::require(model.receive(frame(allNodes, ipv6, 60))); });

        bdd::then("broadcast frames are dropped", [&] {
            bdd::require_false(model.receive(frame(broadcast, arp, 60)));
            bdd::require_false(model.receive(frame(broadcast, ipv6, 60)));
        });

        bdd::then("IPv4 multicast frames are dropped", [&] {
            bdd::require_false(model.receive(frame(ipv4Multicast, ipv4, 100)));
            bdd::require_false(model.receive(frame(ipv4Multicast, ipv6, 100)));
        });

        bdd::then("a 33:33 destination with another ethertype is dropped", [&] {
            bdd::require_false(model.receive(frame(allNodes, ipv4, 100)));
            bdd::require_false(model.receive(frame(allNodes, 0xdd86, 100)));
        });

        bdd::then("a multicast IPv6 frame with a bad CRC is dropped", [&] {
            bdd::require_false(model.receive(frame(allNodes, ipv6, 86), false));
            bdd::require(model.violations.total() == 0);
        });
    });

    bdd::given("a driver started with the multicast filter", [&] {
        powerOn();
        bdd::require(EthernetAllMulticast::start());

        bdd::then("every multicast and broadcast frame is accepted", [&] {
            bdd::require(model.receive(frame(allNodes, ipv6, 86)));
            bdd::require(model.receive(frame(ipv4Multicast, ipv4, 100)));
            bdd::require(model.receive(frame(broadcast, arp, 60)));
            bdd::require(EthernetAllMulticast::pendingFrames() == 3);
            bdd::require(EthernetAllMulticast::nextFrame());
            bdd::require(EthernetAllMulticast::frameIsMulticast());
            bdd::require(EthernetAllMulticast::nextFrame());
            bdd::require(EthernetAllMulticast::nextFrame());
            bdd::require(EthernetAllMulticast::frameIsBroadcast());
            bdd::require(current<EthernetAllMulticast>() == frame(broadcast, arp, 60));
        });

        bdd::then("frames for the station are accepted and those for another one dropped", [&] {
            bdd::require(model.receive(frame(stationAddress, ipv4, 60)));
            bdd::require_false(model.receive(frame(otherStation, ipv6, 100)));
            bdd::require_false(model.receive(frame(stationAddress, ipv6, 100), false));
            bdd::require(model.violations.total() == 0);
        });
    });
});

const auto enc28j60_transmit_scenario = bdd::scenario("ENC28J60 transmission", "[enc28j60]", [] {
    bdd::given("a started driver", [&] {
        powerOn();
        bdd::require(Ethernet::start());
        const Frame whole = frame(otherStation, ipv6, 200, 11);

        bdd::when("a frame is assembled in several pieces", [&] {
            bdd::require(Ethernet::transmitBegin());
            bdd::require(Ethernet::transmitWrite(whole.data(), 14));
            bdd::require(Ethernet::transmitWrite(whole.data() + 14, 40));
            bdd::require(Ethernet::transmitWrite(whole.data() + 54, 0));
            bdd::require(Ethernet::transmitWrite(whole.data() + 54, 146));

            bdd::then("nothing is sent before the end of the frame", [&] {
                bdd::require(Ethernet::transmitLength() == 200);
                bdd::require(model.sent.empty());
                bdd::require(Ethernet::transmitStatus() == etl::Enc28j60Transmit::Idle);
            });

            bdd::when("the frame is ended", [&] {
                bdd::require(Ethernet::transmitEnd());

                bdd::then("the controller sends it while the driver reports it as pending, then as sent", [&] {
                    bdd::require(Ethernet::transmitStatus() == etl::Enc28j60Transmit::Pending);
                    bdd::require_false(Ethernet::transmitBegin());
                    bdd::require(Ethernet::transmitWait() == etl::Enc28j60Transmit::Sent);
                    bdd::require(Ethernet::transmitStatus() == etl::Enc28j60Transmit::Sent);
                    bdd::require(model.sent.size() == 1);
                    bdd::require(model.sent[0].bytes == whole);
                });

                bdd::then("its control byte leaves padding and CRC to the MAC", [&] {
                    bdd::require(Ethernet::transmitWait() == etl::Enc28j60Transmit::Sent);
                    bdd::require(model.sent[0].control == 0);
                    bdd::require(model.sent[0].padded);
                    bdd::require(model.sent[0].crcAppended);
                    bdd::require(model.violations.total() == 0);
                });

                bdd::then("it cannot be written to any more", [&] {
                    bdd::require_false(Ethernet::transmitWrite(whole.data(), 1));
                    bdd::require_false(Ethernet::transmitEnd());
                });
            });

            bdd::when("earlier bytes are overwritten before the end", [&] {
                const std::array<uint8_t, 2> patch{0xbe, 0xef};
                bdd::require(Ethernet::transmitWriteAt(18, patch.data(), 2));
                const std::array<uint8_t, 3> more{1, 2, 3};
                bdd::require(Ethernet::transmitWrite(more.data(), 3));
                bdd::require(Ethernet::transmitEnd());
                bdd::require(Ethernet::transmitWait() == etl::Enc28j60Transmit::Sent);

                bdd::then("the frame holds the patch, and what was written after it follows the frame", [&] {
                    Frame expected = whole;
                    expected[18] = 0xbe;
                    expected[19] = 0xef;
                    expected.insert(expected.end(), more.begin(), more.end());
                    bdd::require(model.sent[0].bytes == expected);
                });
            });

            bdd::then("a patch outside of what was written is refused", [&] {
                const std::array<uint8_t, 2> patch{0xbe, 0xef};
                bdd::require_false(Ethernet::transmitWriteAt(199, patch.data(), 2));
                bdd::require_false(Ethernet::transmitWriteAt(201, patch.data(), 0));
                bdd::require(Ethernet::transmitWriteAt(198, patch.data(), 2));
            });

            bdd::when("the frame is cancelled", [&] {
                Ethernet::transmitCancel();

                bdd::then("nothing is sent, and another frame can start", [&] {
                    bdd::require_false(Ethernet::transmitEnd());
                    bdd::require(send(frame(otherStation, ipv6, 60)) == etl::Enc28j60Transmit::Sent);
                    bdd::require(model.sent.size() == 1);
                    bdd::require(model.sent[0].bytes == frame(otherStation, ipv6, 60));
                });
            });
        });

        bdd::then("a frame cannot be written or ended before it is started", [&] {
            bdd::require_false(Ethernet::transmitWrite(whole.data(), 14));
            bdd::require_false(Ethernet::transmitWriteAt(0, whole.data(), 0));
            bdd::require_false(Ethernet::transmitEnd());
            bdd::require(model.sent.empty());
        });

        bdd::then("an empty frame is not sent", [&] {
            bdd::require(Ethernet::transmitBegin());
            bdd::require_false(Ethernet::transmitEnd());
            bdd::require(model.sent.empty());
        });

        bdd::then("a frame of the maximum length is sent, and a longer one refused", [&] {
            const Frame longest = frame(otherStation, ipv6, Ethernet::maxFrameLength, 5);
            bdd::require(Ethernet::transmitBegin());
            bdd::require(Ethernet::transmitWrite(longest.data(), 1500));
            bdd::require_false(Ethernet::transmitWrite(longest.data() + 1500, 15));
            bdd::require(Ethernet::transmitLength() == 1500);
            bdd::require(Ethernet::transmitWrite(longest.data() + 1500, 14));
            bdd::require_false(Ethernet::transmitWrite(longest.data(), 1));
            bdd::require(Ethernet::transmitEnd());
            bdd::require(Ethernet::transmitWait() == etl::Enc28j60Transmit::Sent);
            bdd::require(model.sent[0].bytes == longest);
            bdd::require(model.violations.total() == 0);
        });

        bdd::then("frames are sent one after the other", [&] {
            for (uint8_t index = 0; index < 3; ++index) {
                bdd::require(send(frame(otherStation, ipv6, 60 + index, index)) == etl::Enc28j60Transmit::Sent);
            }
            bdd::require(model.sent.size() == 3);
            bdd::require(model.sent[2].bytes == frame(otherStation, ipv6, 62, 2));
            bdd::require(model.violations.total() == 0);
        });

        bdd::then("reception goes on while a frame is assembled", [&] {
            const Frame arrived = frame(stationAddress, ipv6, 120, 8);
            bdd::require(model.receive(arrived));
            bdd::require(Ethernet::transmitBegin());
            bdd::require(Ethernet::transmitWrite(whole.data(), 100));
            bdd::require(Ethernet::nextFrame());
            bdd::require(current() == arrived);
            bdd::require(Ethernet::transmitWrite(whole.data() + 100, 100));
            Ethernet::releaseFrame();
            bdd::require(Ethernet::transmitEnd());
            bdd::require(Ethernet::transmitWait() == etl::Enc28j60Transmit::Sent);
            bdd::require(model.sent[0].bytes == whole);
            bdd::require(model.violations.total() == 0);
        });

        bdd::when("the controller aborts a transmission", [&] {
            model.behaviour.transmitAborts = true;
            const auto aborted = send(whole);

            bdd::then("the driver reports it", [&] {
                bdd::require(aborted == etl::Enc28j60Transmit::Aborted);
                bdd::require(Ethernet::transmitStatus() == etl::Enc28j60Transmit::Aborted);
                bdd::require(model.sent.empty());
            });

            bdd::then("the next frame is sent: the stalled transmit logic was reset first (errata)", [&] {
                model.behaviour.transmitAborts = false;
                bdd::require(send(whole) == etl::Enc28j60Transmit::Sent);
                bdd::require(model.sent.size() == 1);
                bdd::require(model.sent[0].bytes == whole);
                bdd::require(model.violations.total() == 0);
            });
        });

        bdd::when("an aborted transmission leaves its request set (errata)", [&] {
            model.behaviour.transmitAborts = true;
            model.behaviour.abortKeepsRequest = true;
            bdd::require(Ethernet::transmitBegin());
            bdd::require(Ethernet::transmitWrite(whole.data(), static_cast<uint16_t>(whole.size())));
            bdd::require(Ethernet::transmitEnd());
            bdd::require(Ethernet::transmitWait() == etl::Enc28j60Transmit::Aborted); // not a time-out
            bdd::require(Ethernet::transmitStatus() == etl::Enc28j60Transmit::Aborted);

            bdd::then("the next frame can be started and is sent", [&] {
                model.behaviour.transmitAborts = false;
                bdd::require(send(whole) == etl::Enc28j60Transmit::Sent);
                bdd::require(model.sent.size() == 1);
                bdd::require(model.sent[0].bytes == whole);
            });
        });

        bdd::when("the controller never ends a transmission", [&] {
            model.behaviour.transmitStalls = true;
            const uint64_t before = microseconds();
            const auto stalled = send(whole);

            // One path only: each one waits for the whole guard delay
            bdd::then("the wait gives up after its guard delay and stops the transmission: the next frame is sent", [&] {
                bdd::require(stalled == etl::Enc28j60Transmit::TimedOut);
                bdd::require(microseconds() - before >= 500000);
                bdd::require(model.sent.empty());
                bdd::require(Ethernet::transmitStatus() == etl::Enc28j60Transmit::Idle);
                model.behaviour.transmitStalls = false;
                bdd::require(send(whole) == etl::Enc28j60Transmit::Sent);
                bdd::require(model.sent.size() == 1);
                bdd::require(model.violations.total() == 0);
            });
        });
    });
});

const auto enc28j60_scratch_scenario = bdd::scenario("ENC28J60 scratch area", "[enc28j60]", [] {
    bdd::given("a started driver", [&] {
        powerOn();
        bdd::require(Ethernet::start());
        const std::array<uint8_t, 5> record{0xde, 0xad, 0xbe, 0xef, 0x42};

        bdd::when("bytes are written to the scratch area", [&] {
            bdd::require(Ethernet::scratchWrite(64, record.data(), record.size()));

            bdd::then("they are in the controller memory, between the receive ring and the transmit buffer", [&] {
                bdd::require(model.memory[0x1840] == 0xde);
                bdd::require(model.memory[0x1844] == 0x42);
            });

            bdd::then("they read back, whole or byte by byte", [&] {
                std::array<uint8_t, 5> copy{};
                bdd::require(Ethernet::scratchRead(64, copy.data(), copy.size()));
                bdd::require(copy == record);
                bdd::require(Ethernet::scratchPeek(66) == 0xbe);
                bdd::require(model.violations.total() == 0);
            });
        });

        bdd::then("the area is bounded", [&] {
            std::array<uint8_t, 5> copy{1, 2, 3, 4, 5};
            bdd::require(Ethernet::scratchWrite(Ethernet::scratchSize - 5, record.data(), 5));
            bdd::require_false(Ethernet::scratchWrite(Ethernet::scratchSize - 4, record.data(), 5));
            bdd::require_false(Ethernet::scratchRead(Ethernet::scratchSize - 4, copy.data(), 5));
            bdd::require(copy[0] == 1);
            bdd::require_false(Ethernet::scratchWrite(Ethernet::scratchSize + 1, record.data(), 0));
            bdd::require(Ethernet::scratchPeek(Ethernet::scratchSize - 1) == 0x42);
            bdd::require(Ethernet::scratchPeek(Ethernet::scratchSize) == 0);
            bdd::require(model.memory[Ethernet::transmitStart] == 0);
        });

        bdd::then("a frame being assembled is not disturbed by the scratch area", [&] {
            const Frame whole = frame(otherStation, ipv6, 120, 4);
            bdd::require(Ethernet::transmitBegin());
            bdd::require(Ethernet::transmitWrite(whole.data(), 50));
            bdd::require(Ethernet::scratchWrite(0, record.data(), record.size()));
            bdd::require(Ethernet::scratchPeek(4) == 0x42);
            bdd::require(Ethernet::transmitWrite(whole.data() + 50, 70));
            bdd::require(Ethernet::transmitEnd());
            bdd::require(Ethernet::transmitWait() == etl::Enc28j60Transmit::Sent);
            bdd::require(model.sent[0].bytes == whole);
            bdd::require(Ethernet::scratchPeek(0) == 0xde);
        });

        bdd::then("the current frame is not disturbed by the scratch area", [&] {
            const Frame arrived = frame(stationAddress, ipv6, 80, 6);
            bdd::require(model.receive(arrived));
            bdd::require(Ethernet::nextFrame());
            bdd::require(Ethernet::scratchWrite(8, record.data(), record.size()));
            bdd::require(Ethernet::scratchPeek(8) == 0xde);
            bdd::require(current() == arrived);
        });
    });
});

const auto enc28j60_interrupt_scenario = bdd::scenario("ENC28J60 INT line", "[enc28j60]", [] {
    bdd::given("a started driver whose INT line raises an interrupt", [&] {
        powerOn();
        bdd::require(Ethernet::start());
        etl::Interrupt<IntVector>::detach();
        model.onInterrupt = [] { etl::Interrupt<IntVector>::raise(); };
        static_cast<void>(Ethernet::interruptPending());

        bdd::when("the interrupt is not enabled", [&] {
            bdd::require(model.receive(frame(stationAddress, ipv6, 60)));

            bdd::then("the INT line stays high and frames are found by polling", [&] {
                bdd::require(model.interruptLine());
                bdd::require_false(Ethernet::interruptPending());
                bdd::require(Ethernet::pendingFrames() == 1);
                bdd::require(Ethernet::nextFrame());
            });
        });

        bdd::when("the interrupt is enabled", [&] {
            Ethernet::enableInterrupt<IntVector>();

            bdd::then("the controller drives INT for received packets only", [&] {
                bdd::require(model.interruptEnables() == 0xc0); // INTIE and PKTIE
                bdd::require(model.interruptLine());
                bdd::require_false(Ethernet::interruptPending());
            });

            bdd::when("a frame arrives", [&] {
                bdd::require(model.receive(frame(stationAddress, ipv6, 60, 1)));

                bdd::then("the handler records the interrupt, which is reported once", [&] {
                    bdd::require_false(model.interruptLine());
                    bdd::require(Ethernet::interruptPending());
                    bdd::require_false(Ethernet::interruptPending());
                });

                bdd::then("INT is released once the frames are read, and the next frame interrupts again", [&] {
                    bdd::require(model.receive(frame(stationAddress, ipv6, 60, 2)));
                    bdd::require(Ethernet::interruptPending());
                    bdd::require(Ethernet::nextFrame());
                    bdd::require(Ethernet::nextFrame());
                    bdd::require_false(model.interruptLine());
                    bdd::require_false(Ethernet::nextFrame());
                    bdd::require(model.interruptLine());
                    bdd::require_false(Ethernet::interruptPending());
                    bdd::require(model.receive(frame(stationAddress, ipv6, 60, 3)));
                    bdd::require(Ethernet::interruptPending());
                    bdd::require(model.violations.total() == 0);
                });
            });

            bdd::when("the interrupt is disabled again", [&] {
                Ethernet::disableInterrupt();
                bdd::require(model.receive(frame(stationAddress, ipv6, 60)));

                bdd::then("frames no longer interrupt", [&] {
                    bdd::require(model.interruptEnables() == 0);
                    bdd::require_false(Ethernet::interruptPending());
                    bdd::require(Ethernet::pendingFrames() == 1);
                });
            });
        });
    });
});
