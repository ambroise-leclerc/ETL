#include "libstd_harness/bdd.h"

#define __Mock_Mock__
#include <algorithm>
#include <etl/ioports.h>

using namespace etl;

const auto gpio_basic_tests_scenario = bdd::scenario("GPIO basic tests", "[GPIO]", [] {
    bdd::given("an MCU with default output gpios", [&] {
        Device::initialize();
        Port0::setOutput(0b1111111111111111);
        Port0::assign(0b0000000000000000);
        Device::pragma(Pragma("BitLink")
                           .reg(Pin0::Port::getOutputRegister())
                           .bit(Pin0::bit())
                           .reg(Pin0::Port::getInputRegister())
                           .bit(Pin0::bit()));
        Device::pragma(Pragma("BitLink")
                           .reg(Pin1::Port::getOutputRegister())
                           .bit(Pin1::bit())
                           .reg(Pin1::Port::getInputRegister())
                           .bit(Pin1::bit()));
        Device::pragma(Pragma("BitLink")
                           .reg(Pin2::Port::getOutputRegister())
                           .bit(Pin2::bit())
                           .reg(Pin2::Port::getInputRegister())
                           .bit(Pin2::bit()));
        bdd::when("Pins output value change", [&] {
            Pin0::set();
            Pin2::set();
            bdd::require(Port0::testBits(0b101));
            Pin1::set(Pin0::test());
            bdd::require(Port0::testBits(0b111));
            Pin0::clear();
            Pin2::set(Pin0::test());
            bdd::require(Port0::testBits(0b10));
            bdd::then("", [&] {});
        });
    });
});
