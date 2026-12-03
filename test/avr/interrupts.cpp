// Timer0 interrupts attached with etl::Interrupt, and the global interrupt flag.
#include "../libstd_harness/harness.h"

#include <etl.h>
#include <util/delay.h>

static volatile uint16_t overflows;
static volatile uint16_t matches;

static void onOverflow() { overflows = overflows + 1; }
static void onCompare() { matches = matches + 1; }

TEST_CASE("Timer0 interrupts") {
    etl::Interrupt<etl::Timer0::Overflow>::attach<onOverflow>();
    etl::Interrupt<etl::Timer0::CompareMatchA>::attach<onCompare>();
    etl::Timer0::setOutputCompareValueA(100);
    etl::Timer0::setInterruptMask(etl::Timer0::OVERFLOW | etl::Timer0::COMPARE_MATCH_A);
    etl::Timer0::setPrescaler(etl::Timer0::NO_PRESCALER);

    // Flag cleared: pending interrupts are not served
    cli();
    _delay_ms(1);
    CHECK_EQ(overflows, 0);
    CHECK_EQ(matches, 0);

    sei();
    _delay_ms(2);
    cli();
    CHECK(overflows > 10);
    CHECK(matches > 10);

    const uint16_t stopped = overflows;
    _delay_ms(1);
    CHECK_EQ(overflows, stopped);
}
