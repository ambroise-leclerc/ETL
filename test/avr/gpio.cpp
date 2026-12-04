// ioports on the simulated target: register state, plus the PORTB trace checked by CTest (VCD).
#include "../libstd_harness/harness.h"

#include <etl.h>

TEST_CASE("ioports pins") {
    using etl::PinB0;
    using etl::PinB1;
    PORTB = 0;
    PinB0::setOutput();
    PinB1::setOutput();
    CHECK_EQ(DDRB & 3, 3);

    PinB0::set();   // PORTB = 1
    CHECK(PinB0::test());
    PinB1::set();   // 3
    PinB0::clear(); // 2
    CHECK(!PinB0::test());
    CHECK(PinB1::test());
    // toggle() is "sbi PINB", which flips that bit only on the device. simavr 1.6 writes back the whole
    // register, so the other pins are low while toggling.
    PinB1::clear(); // 0
    PinB0::toggle(); // 1
    CHECK_EQ(PORTB, 1);
    PinB0::toggle(); // 0
    CHECK_EQ(PORTB, 0);
    PinB0::pulseHigh(); // 1, then 0
    CHECK_EQ(PORTB, 0);
    PinB1::set(); // 2
    etl::PortB::clearBits(3); // 0
    CHECK_EQ(PORTB, 0);
}
