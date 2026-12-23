// The port and pin templates of the devices with PORT / VPORT registers, on the model of test/avrxt/mock_registers.h.
#include "libstd_harness/bdd.h"

#include "avrxt/mock_registers.h"
#include <etl/architecture/gpio_AVRxt.h>

#include <type_traits>
#include <vector>

namespace {

using avrxt_mock::Access;
using avrxt_mock::readVirtual;
using avrxt_mock::Register;
using avrxt_mock::wrote;
using avrxt_mock::wroteVirtual;

using RegistersA = avrxt_mock::Registers<0>;
using RegistersB = avrxt_mock::Registers<1>;
using PortA = etl::AvrxtPort<RegistersA>;
using PortB = etl::AvrxtPort<RegistersB>;
using PinA0 = etl::AvrxtPin<PortA, 0>;
using PinA1 = etl::AvrxtPin<PortA, 1>;
using PinA2 = etl::AvrxtPin<PortA, 2>;
using PinA7 = etl::AvrxtPin<PortA, 7>;
using PinB3 = etl::AvrxtPin<PortB, 3>;
using InputB6 = etl::AvrxtInputPin<PortB, 6>;

// The compile-time information which user templates rely on, as on the classic devices
static_assert(PinA7::bit() == 7 && PinA7::bitmask() == 0x80 && PinB3::bitmask() == 0x08 && InputB6::bit() == 6);
static_assert(std::is_same_v<PinA0::Port, PinA7::Port> && std::is_same_v<PinA0::Port, PortA>);
static_assert(!std::is_same_v<PinA0::Port, PinB3::Port> && std::is_same_v<InputB6::Port, PortB>);

// An input-only pin has no operation which needs an output driver
template <typename Pin>
concept Drivable = requires {
    Pin::set();
    Pin::clear();
    Pin::toggle();
    Pin::setOutput();
};
static_assert(Drivable<PinB3> && !Drivable<InputB6>);
static_assert(requires {
    InputB6::test();
    InputB6::enablePullUp();
    InputB6::setInputSense(etl::InputSense::FallingEdge);
});

// The README example, with the member names of the library
template <typename PinRed, typename PinGreen, typename PinBlue> struct RGBLed {
    static void setColor(uint8_t color) {
        PinRed::set((color & 1) != 0);
        PinGreen::set((color & 2) != 0);
        PinBlue::set((color & 4) != 0);
    }
};

void resetPorts() {
    RegistersA::reset();
    RegistersB::reset();
}

std::vector<Access> &logA() { return RegistersA::model().log; }

} // namespace

const auto avrxt_pin_scenario = bdd::scenario("AVRxt pins change one bit of their port", "[AVRxt][GPIO]", [] {
    bdd::given("a port whose pins 5 and 7 are outputs, pin 7 high", [&] {
        resetPorts();
        auto &port = RegistersA::model();
        port.dir = 0b1010'0000;
        port.out = 0b1000'0000;
        port.log.clear();

        bdd::when("pin 0 is made an output and set", [&] {
            PinA0::setOutput();
            PinA0::set();
            bdd::then("only its direction and output bits change, through VPORT", [&] {
                bdd::require(port.dir == 0b1010'0001);
                bdd::require(port.out == 0b1000'0001);
                bdd::require(port.levels() == 0b1000'0001);
                for (const Access &access : port.log) {
                    bdd::require(access.virtualPort);
                }
            });
            bdd::and_when("it is cleared, then made an input again", [&] {
                PinA0::clear();
                bdd::require(port.out == 0b1000'0000);
                PinA0::setInput();
                bdd::then("the port is as before", [&] {
                    bdd::require(port.dir == 0b1010'0000);
                    bdd::require(port.out == 0b1000'0000);
                });
            });
        });

        bdd::when("pin 7 is toggled", [&] {
            PinA7::toggle();
            bdd::then("it is one write of its mask to VPORT.IN, and nothing is read", [&] {
                bdd::require(port.log == std::vector<Access>{wroteVirtual(Register::In, 0x80)});
                bdd::require(port.out == 0);
            });
            bdd::and_when("it is toggled again", [&] {
                PinA7::toggle();
                bdd::then("it is high again", [&] { bdd::require(port.out == 0b1000'0000); });
            });
        });

        bdd::when("a pin is set from a boolean", [&] {
            PinA7::set(false);
            bdd::require(port.out == 0);
            PinA7::set(true);
            bdd::then("it takes that state", [&] { bdd::require(port.out == 0b1000'0000); });
        });

        bdd::when("pin 7 is pulsed", [&] {
            PinA7::clear();
            port.log.clear();
            PinA7::pulseHigh();
            bdd::then("the output goes high, then low", [&] {
                bdd::require(port.log ==
                             std::vector<Access>{readVirtual(Register::Out, 0x00), wroteVirtual(Register::Out, 0x80),
                                                 readVirtual(Register::Out, 0x80), wroteVirtual(Register::Out, 0x00)});
            });
            bdd::and_when("it is pulsed low first", [&] {
                port.log.clear();
                PinA7::pulseLow();
                bdd::then("the output goes low, then high", [&] {
                    bdd::require(port.log.size() == 4);
                    bdd::require(port.log[1] == wroteVirtual(Register::Out, 0x00));
                    bdd::require(port.log[3] == wroteVirtual(Register::Out, 0x80));
                });
            });
        });

        bdd::when("a pin of another port is set", [&] {
            PinB3::setOutput();
            PinB3::set();
            bdd::then("this port is not accessed", [&] {
                bdd::require(port.log.empty());
                bdd::require(RegistersB::model().out == 0b0000'1000);
                bdd::require(RegistersB::model().dir == 0b0000'1000);
            });
        });

        bdd::when("the pins are those of a user template", [&] {
            PortA::setOutput(0b0000'0111);
            RGBLed<PinA0, PinA1, PinA2>::setColor(0b101);
            bdd::then("each one takes its state", [&] { bdd::require(port.out == 0b1000'0101); });
        });
    });
});

const auto avrxt_port_scenario = bdd::scenario("AVRxt port operations are single writes", "[AVRxt][GPIO]", [] {
    bdd::given("a port with outputs 0b1100'0011", [&] {
        resetPorts();
        auto &port = RegistersA::model();
        port.dir = 0xFF;
        port.out = 0b1100'0011;
        port.log.clear();

        bdd::when("bits are set", [&] {
            PortA::setBits(0b0000'0101);
            bdd::then("the mask is written once to OUTSET, and nothing is read", [&] {
                bdd::require(logA() == std::vector<Access>{wrote(Register::OutSet, 0b0000'0101)});
                bdd::require(port.out == 0b1100'0111);
            });
        });
        bdd::when("bits are cleared", [&] {
            PortA::clearBits(0b1000'0001);
            bdd::then("the mask is written once to OUTCLR", [&] {
                bdd::require(logA() == std::vector<Access>{wrote(Register::OutClr, 0b1000'0001)});
                bdd::require(port.out == 0b0100'0010);
            });
        });
        bdd::when("bits are toggled", [&] {
            PortA::toggleBits(0b0000'0110);
            bdd::then("the mask is written once to OUTTGL", [&] {
                bdd::require(logA() == std::vector<Access>{wrote(Register::OutTgl, 0b0000'0110)});
                bdd::require(port.out == 0b1100'0101);
            });
        });
        bdd::when("masked bits are changed", [&] {
            PortA::changeBits(0b0000'1111, 0b0000'0110);
            bdd::then("the output is read once and the differing bits are written once to OUTTGL", [&] {
                bdd::require(logA() == std::vector<Access>{readVirtual(Register::Out, 0b1100'0011),
                                                           wrote(Register::OutTgl, 0b0000'0101)});
                bdd::require(port.out == 0b1100'0110);
            });
        });
        bdd::when("the value of a change has bits outside the mask", [&] {
            PortA::changeBits(0b0000'0011, 0b0011'0001);
            bdd::then("they are ignored", [&] { bdd::require(port.out == 0b1100'0001); });
        });
        bdd::when("the port is assigned", [&] {
            PortA::assign(0b0101'0101);
            bdd::then("the value is written once to VPORT.OUT",
                      [&] { bdd::require(logA() == std::vector<Access>{wroteVirtual(Register::Out, 0b0101'0101)}); });
        });
        bdd::when("bits are pulsed", [&] {
            PortA::pulseHigh(0b0000'1100);
            PortA::pulseLow(0b0000'0011);
            bdd::then("each pulse is a write to OUTSET and one to OUTCLR, in its order", [&] {
                bdd::require(logA() ==
                             std::vector<Access>{wrote(Register::OutSet, 0b0000'1100), wrote(Register::OutClr, 0b0000'1100),
                                                 wrote(Register::OutClr, 0b0000'0011), wrote(Register::OutSet, 0b0000'0011)});
                bdd::require(port.out == 0b1100'0011);
            });
        });
        bdd::when("directions are changed", [&] {
            PortA::setInput(0b1111'0000);
            PortA::setOutput(0b0001'0000);
            bdd::then("the masks are written to DIRCLR and DIRSET", [&] {
                bdd::require(logA() ==
                             std::vector<Access>{wrote(Register::DirClr, 0b1111'0000), wrote(Register::DirSet, 0b0001'0000)});
                bdd::require(port.dir == 0b0001'1111);
            });
        });
    });
});

const auto avrxt_input_scenario = bdd::scenario("AVRxt pins read the levels of the port", "[AVRxt][GPIO]", [] {
    bdd::given("a port whose low nibble is driven to 0b1010 from outside, and whose high nibble outputs 0b0110", [&] {
        resetPorts();
        auto &port = RegistersB::model();
        port.dir = 0xF0;
        port.out = 0b0110'0000;
        port.drive(0b0000'1010);
        port.log.clear();

        bdd::then("the port reads inputs and outputs through VPORT.IN", [&] {
            bdd::require(PortB::getPIN() == 0b0110'1010);
            bdd::require(port.log == std::vector<Access>{readVirtual(Register::In, 0b0110'1010)});
            bdd::require(PortB::testBits(0b0010'1010));
            bdd::require_false(PortB::testBits(0b0010'1011));
            bdd::require(PortB::test(1));
            bdd::require_false(PortB::test(0));
        });
        bdd::then("a pin reads its own level", [&] {
            bdd::require(PinB3::test());
            bdd::require(InputB6::test());
            bdd::require_false(etl::AvrxtPin<PortB, 2>::test());
        });
        bdd::when("the level of an input changes", [&] {
            port.drive(0b0000'0010);
            bdd::then("the pin follows", [&] { bdd::require_false(PinB3::test()); });
        });
    });
});

const auto avrxt_pin_control_scenario = bdd::scenario("AVRxt pin control registers", "[AVRxt][GPIO]", [] {
    bdd::given("a port after a reset", [&] {
        resetPorts();
        auto &port = RegistersB::model();

        bdd::when("the pull-up of pin 3 is enabled", [&] {
            PinB3::enablePullUp();
            bdd::then("PULLUPEN is set in PIN3CTRL, and in no other register", [&] {
                bdd::require(port.control[3] == 0x08);
                for (unsigned pin = 0; pin < 8; ++pin) {
                    bdd::require(pin == 3 || port.control[pin] == 0);
                }
                bdd::require(port.out == 0 && port.dir == 0);
            });
            bdd::and_when("an input sense is selected", [&] {
                PinB3::setInputSense(etl::InputSense::FallingEdge);
                bdd::then("the pull-up is kept", [&] { bdd::require(port.control[3] == 0x0B); });
                bdd::and_when("another one replaces it", [&] {
                    PinB3::setInputSense(etl::InputSense::InputDisabled);
                    bdd::then("only the sense field changes", [&] { bdd::require(port.control[3] == 0x0C); });
                });
                bdd::and_when("the pull-up is disabled", [&] {
                    PinB3::disablePullUp();
                    bdd::then("the sense is kept", [&] { bdd::require(port.control[3] == 0x03); });
                });
            });
        });

        bdd::when("an input-only pin is configured", [&] {
            InputB6::enablePullUp();
            InputB6::setInputSense(etl::InputSense::BothEdges);
            bdd::then("its own register is written", [&] { bdd::require(port.control[6] == 0x09); });
        });

        bdd::when("a pin driven low from outside is inverted", [&] {
            port.drive(0b0000'0000);
            bdd::require_false(PinB3::test());
            PinB3::enableInversion();
            bdd::then("INVEN is set and the pin reads high", [&] {
                bdd::require(port.control[3] == 0x80);
                bdd::require(PinB3::test());
            });
            bdd::and_when("the inversion is disabled", [&] {
                PinB3::disableInversion();
                bdd::then("it reads low again", [&] {
                    bdd::require(port.control[3] == 0);
                    bdd::require_false(PinB3::test());
                });
            });
        });

        bdd::when("an inverted pin is an output set high", [&] {
            PinB3::enableInversion();
            PinB3::setOutput();
            PinB3::set();
            bdd::then("the model drives the pin low, and the pin reads its output value", [&] {
                bdd::require((port.levels() & 0x08) == 0);
                bdd::require(PinB3::test());
            });
        });
    });
});
