// Text output on the USART, where there is one, and on a RAM-less display. The conversions are also checked at
// compile time with the 16 bits int of the target.
#include <etl.h>
#include <etl/drivers/gfx/text_sink.hpp>
#include <etl/text_stream.h>

#include <avr/interrupt.h>
#include <charconv>

// The AVR Dx headers name the general purpose register GPR_GPR0
#if !defined(GPIOR0) && defined(GPR_GPR0)
#define GPIOR0 GPR_GPR0
#endif

namespace {

constexpr bool conversions() {
    char buffer[8]{};
    const auto written = std::to_chars(buffer, buffer + sizeof(buffer), -32767 - 1);
    int value = 0;
    if (written.ptr != buffer + 6 || std::from_chars(buffer, written.ptr, value).ec != std::errc{} || value != -32767 - 1)
        return false;
    unsigned unsignedValue = 7;
    const char tooBig[] = {'6', '5', '5', '3', '6'};
    return std::from_chars(tooBig, tooBig + 5, unsignedValue).ec == std::errc::result_out_of_range && unsignedValue == 7;
}
static_assert(conversions());

class Panel : public etl::gfx::DisplayBase<Panel, 84, 48> {
public:
    void writePixel(uint16_t x, uint16_t y, uint8_t r, uint8_t, uint8_t) {
        GPIOR0 = static_cast<uint8_t>(x);
        GPIOR0 = static_cast<uint8_t>(y);
        GPIOR0 = r;
    }
};

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega644A__) || defined(__AVR_ATmega644P__)
using Serial = etl::Uart0<9600, etl::FrameFormat::_8N1, char>;
#endif

} // namespace

volatile uint16_t measure;

int main() {
    Panel panel;
    etl::TextStream screen{etl::gfx::DisplayTextSink<Panel>{panel}};
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega644A__) || defined(__AVR_ATmega644P__)
    Serial::start();
    sei();
    etl::TextStream<etl::UartSink<Serial>> log;
#endif

    for (;;) {
        const uint16_t value = measure;
        screen << "ADC " << value << " 0x" << etl::hex(value) << '\n';
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega644A__) || defined(__AVR_ATmega644P__)
        log << "ADC " << value << '\n';
#endif
    }
}
