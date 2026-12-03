// Timer0 interrupts attached with etl::Interrupt, and the global interrupt flag.
#include "../libstd_harness/harness.h"

#include <etl.h>

// Delays are counted in timer periods, so that the test holds for any F_CPU. Timer0 runs unprescaled.
static constexpr unsigned long TimerPeriod = 256;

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
    __builtin_avr_delay_cycles(4 * TimerPeriod);
    CHECK_EQ(overflows, 0);
    CHECK_EQ(matches, 0);

    sei();
    __builtin_avr_delay_cycles(20 * TimerPeriod);
    cli();
    CHECK(overflows > 10);
    CHECK(matches > 10);

    const uint16_t stopped = overflows;
    __builtin_avr_delay_cycles(4 * TimerPeriod);
    CHECK_EQ(overflows, stopped);
}
