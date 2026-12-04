// Every ADC operation, on sources that exist on all supported MCUs.
#include <etl.h>

using Converter = etl::Adc<>;
using Fast = etl::Adc<etl::AdcReference::External, etl::AdcResolution::Bits8>;

volatile uint16_t value;
volatile uint8_t coarse;

int main() {
    Converter::enable();
    value = Converter::read<etl::AdcInput<0>>();
    value = Converter::read<etl::AdcBandgap>();

    Converter::select<etl::AdcInput<1>>();
    Converter::start();
    while (!Converter::ready()) {}
    value = Converter::result();

    Converter::disableDigitalInput<etl::AdcInput<0>, etl::AdcInput<1>>();
    Converter::enableDigitalInput<etl::AdcInput<1>>();
#if defined(__AVR_ATmega32U4__)
    value = Converter::read<etl::PinB6>(); // ADC13: MUX5 and DIDR2
    Converter::disableDigitalInput<etl::PinB6>();
#endif
    Converter::disable();

    Fast::enable();
    coarse = Fast::read<etl::AdcGround>();

    etl::Interrupt<Converter::ConversionComplete>::attach<[] { value = Converter::result(); }>();
    Converter::enable();
    Converter::select<etl::AdcInput<0>>();
    Converter::enableInterrupt();
    sei();
    Converter::start();
    for (;;) {}
}
