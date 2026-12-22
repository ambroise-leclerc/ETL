// Compiled only, for the devices with PORT / VPORT registers: tools/check_avr_codegen.py --family avrxt checks the
// instructions of these functions.
#include <etl.h>

// As in the README: the pins of a template parameter cost nothing
template <typename PinRed, typename PinGreen, typename PinBlue> struct RGBLed {
    static void setColor(uint8_t color) {
        PinRed::set(color & 1);
        PinGreen::set(color & 2);
        PinBlue::set(color & 4);
    }
};

extern "C" {
void etl_pin_set() { etl::PinB0::set(); }
void etl_pin_clear() { etl::PinB0::clear(); }
void etl_pin_toggle() { etl::PinB0::toggle(); }
void etl_pin_set_output() { etl::PinB0::setOutput(); }
void etl_pin_set_input() { etl::PinB0::setInput(); }
void etl_pin_pulse_high() { etl::PinB0::pulseHigh(); }
void etl_pin_pulse_low() { etl::PinB0::pulseLow(); }
void etl_rgb_led() { RGBLed<etl::PinA7, etl::PinB0, etl::PinB1>::setColor(0b101); }

void etl_port_set_bits() { etl::PortB::setBits(0b101); }
void etl_port_clear_bits() { etl::PortB::clearBits(0b101); }
void etl_port_toggle_bits() { etl::PortB::toggleBits(0b101); }
void etl_port_set_output() { etl::PortB::setOutput(0b101); }
void etl_port_set_input() { etl::PortB::setInput(0b101); }
void etl_port_change_bits() { etl::PortB::changeBits(0b111, 0b101); }
void etl_port_assign() { etl::PortB::assign(0b101); }
}
