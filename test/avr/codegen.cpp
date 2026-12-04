// Compiled only: tools/check_avr_codegen.py checks the instructions of these functions.
#include <etl.h>

extern "C" {
void etl_pin_set() { etl::PinB0::set(); }
void etl_pin_clear() { etl::PinB0::clear(); }
void etl_pin_toggle() { etl::PinB0::toggle(); }
void etl_pin_set_output() { etl::PinB0::setOutput(); }
void etl_pin_set_input() { etl::PinB0::setInput(); }
void etl_pin_pulse_high() { etl::PinB0::pulseHigh(); }
void etl_pin_pulse_low() { etl::PinB0::pulseLow(); }
}
