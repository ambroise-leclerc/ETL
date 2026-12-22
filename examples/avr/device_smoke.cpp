// Compiled for every supported MCU by the CI: the device header must build, and a handler can be
// attached to a vector. On the classic devices it is a timer vector, and the ADC can be read; on the
// devices with PORT / VPORT registers (tinyAVR 0/1/2, AVR Dx/Ex) ETL provides GPIO and delays only.
#include <etl.h>
#include <etl/delay.h>

volatile uint8_t ticks;

#if defined(__AVR_XMEGA__)

int main() {
    // The handler of a port clears the flags of its pins itself
    etl::Interrupt<etl::InterruptVector<PORTA_PORT_vect_num>>::attach<[] {
        ticks = ticks + 1;
        VPORTA.INTFLAGS = etl::PinA1::bitmask();
    }>();
    etl::PinA1::enablePullUp();
    etl::PinA1::setInputSense(etl::InputSense::FallingEdge);
    etl::PinB0::setOutput();
    etl::PortB::setBits(etl::PinB0::bitmask() | etl::PinB1::bitmask());
    etl::Device::enableInterrupts();
    for (;;) {
        etl::PinB0::toggle();
        etl::delayMicroseconds<100>();
    }
}

#else

volatile uint16_t sample;

int main() {
    etl::Interrupt<etl::Timer0::Overflow>::attach<[] { ticks = ticks + 1; }>();
    etl::Adc<>::enable();
    sample = etl::Adc<>::read<etl::AdcInput<0>>();
    for (;;) {}
}

#endif
