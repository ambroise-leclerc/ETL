#include <catch.hpp>

#include <etl/adc.h>

namespace {

using Adc10 = etl::Adc<>;
using Adc8 = etl::Adc<etl::AdcReference::Internal1V1, etl::AdcResolution::Bits8>;

// Prescaler: the smallest factor that keeps the ADC clock in its datasheet range
static_assert(Adc10::prescaler == 128 && Adc10::clock == 125000);
static_assert(Adc8::prescaler == 16 && Adc8::clock == 1000000);
template <uint32_t Frequency> using AdcAt = etl::Adc<etl::AdcReference::Vcc, etl::AdcResolution::Bits10, Frequency>;
static_assert(AdcAt<8000000>::prescaler == 64);
static_assert(AdcAt<1000000>::prescaler == 8);
static_assert(AdcAt<100000>::prescaler == 2);
static_assert(AdcAt<25600000>::prescaler == 128);

static_assert(std::is_same_v<Adc10::Result, uint16_t>);
static_assert(std::is_same_v<Adc8::Result, uint8_t>);
static_assert(etl::AdcSource<etl::Pin3>);
static_assert(!etl::AdcSource<etl::Pin8>);
static_assert(!etl::AdcSource<etl::AdcInput<8>>);

int conversions = 0;
uint16_t converted = 0;
void onConversion() {
    ++conversions;
    converted = Adc10::result();
}

} // namespace

SCENARIO("ADC conversions", "[adc]") {
    using etl::MockAdc;

    GIVEN("an enabled 10-bit converter") {
        MockAdc::reset();
        Adc10::enable();
        MockAdc::inputs[3] = 0x2a5;

        THEN("it is powered, with its prescaler, reference and the ground selected") {
            REQUIRE(MockAdc::adcsra == 0x87);
            REQUIRE(MockAdc::admux == 0x4f);
            REQUIRE(Adc10::ready());
        }

        WHEN("a pin is read") {
            const auto value = Adc10::read<etl::Pin3>();
            THEN("its value is converted") {
                REQUIRE(MockAdc::admux == 0x43);
                REQUIRE(value == 0x2a5);
                REQUIRE(Adc10::read<etl::AdcInput<3>>() == 0x2a5);
                REQUIRE(Adc10::read() == 0x2a5);
            }
        }

        WHEN("a conversion is started") {
            Adc10::select<etl::Pin3>();
            Adc10::start();
            THEN("the result is available once it completes") {
                REQUIRE_FALSE(Adc10::ready());
                MockAdc::complete();
                REQUIRE(Adc10::ready());
                REQUIRE(Adc10::result() == 0x2a5);
            }
        }

        WHEN("the conversion complete interrupt is enabled") {
            conversions = 0;
            etl::Interrupt<Adc10::ConversionComplete>::attach<onConversion>();
            Adc10::select<etl::Pin3>();
            Adc10::enableInterrupt();
            REQUIRE((MockAdc::adcsra & etl::AdcControl::interruptEnable) != 0);
            Adc10::start();
            MockAdc::complete();

            THEN("the handler receives the result") {
                REQUIRE(conversions == 1);
                REQUIRE(converted == 0x2a5);
            }
            AND_WHEN("it is disabled again") {
                Adc10::disableInterrupt();
                Adc10::start();
                MockAdc::complete();
                THEN("the handler is not called") { REQUIRE(conversions == 1); }
            }
            etl::Interrupt<Adc10::ConversionComplete>::detach();
        }

        WHEN("a conversion completes while interrupts are masked, and another one is started") {
            conversions = 0;
            etl::Interrupt<Adc10::ConversionComplete>::attach<onConversion>();
            Adc10::enableInterrupt();
            etl::Interrupts::disable();
            Adc10::select<etl::Pin3>();
            Adc10::start();
            MockAdc::complete();
            Adc10::start();
            REQUIRE(conversions == 0);

            THEN("the pending interrupt is delivered when they are enabled again") {
                etl::Interrupts::enable();
                REQUIRE(conversions == 1);
            }
            etl::Interrupts::enable();
            etl::Interrupt<Adc10::ConversionComplete>::detach();
        }

        WHEN("the converter is disabled") {
            Adc10::enableInterrupt();
            Adc10::start();
            Adc10::disable();
            THEN("it is off, with no running conversion nor interrupt") {
                REQUIRE((MockAdc::adcsra & (etl::AdcControl::enable | etl::AdcControl::interruptEnable)) == 0);
                REQUIRE(Adc10::ready());
            }
        }
    }

    GIVEN("an 8-bit converter on the internal reference") {
        MockAdc::reset();
        Adc8::enable();
        MockAdc::inputs[8] = 0x2a5;

        THEN("the temperature sensor is read left adjusted, keeping the high bits") {
            REQUIRE(Adc8::read<etl::AdcTemperature>() == 0xa9);
            REQUIRE(MockAdc::admux == 0xe8);
            REQUIRE((MockAdc::adcsra & 0x07) == 4);
        }
    }

    GIVEN("a converter which has not been enabled") {
        MockAdc::reset();
        MockAdc::inputs[3] = 0x2a5;
        THEN("no conversion takes place") {
            Adc10::select<etl::Pin3>();
            Adc10::start();
            REQUIRE(Adc10::ready());
            MockAdc::complete();
            REQUIRE(Adc10::result() == 0);
        }
    }

    GIVEN("analog pins") {
        MockAdc::reset();
        Adc10::disableDigitalInput<etl::Pin0, etl::Pin5>();
        THEN("their digital input buffers can be turned off and on") {
            REQUIRE(MockAdc::didr0 == 0x21);
            Adc10::enableDigitalInput<etl::Pin0>();
            REQUIRE(MockAdc::didr0 == 0x20);
        }
    }
}
