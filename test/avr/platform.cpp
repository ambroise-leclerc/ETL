/// @brief Default AVR critical sections: SREG is restored, not blindly re-enabled
#include "../libstd_harness/harness.h"

#include <etlstd/platform.h>

#include <avr/interrupt.h>
#include <avr/io.h>

static bool enabled() { return (SREG & (1 << SREG_I)) != 0; }

static void nested() {
    const auto outer = etlstd_critical_enter();
    const auto inner = etlstd_critical_enter();
    CHECK(!enabled());
    etlstd_critical_leave(inner);
    CHECK(!enabled());
    etlstd_critical_leave(outer);
}

TEST_CASE("nested critical sections") {
    cli();
    nested();
    CHECK(!enabled());
    sei();
    nested();
    CHECK(enabled());
    cli();
}
