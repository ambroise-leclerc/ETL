// Compiled for every supported MCU by the CI: the device header must build, and a handler can be
// attached to a timer vector, and the ADC can be read.
#include <etl.h>

volatile uint8_t ticks;
volatile uint16_t sample;

int main() {
    etl::Interrupt<etl::Timer0::Overflow>::attach<[] { ticks = ticks + 1; }>();
    etl::Adc<>::enable();
    sample = etl::Adc<>::read<etl::AdcInput<0>>();
    for (;;) {}
}
