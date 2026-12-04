/// @brief AVR atomic critical sections: SREG is restored, and updates shared with an interrupt are not lost
#include "../../libstd_harness/harness.h"

#include <atomic>
#include <stdint.h>

#include <avr/interrupt.h>
#include <avr/io.h>

static std::atomic<uint32_t> total;
static volatile uint16_t interrupts;
static constexpr uint16_t Additions = 2000;

#if !defined(TIMER0_OVF_vect)
#define TIMER0_OVF_vect TIM0_OVF_vect // ATtiny84
#endif

ISR(TIMER0_OVF_vect) {
    total.fetch_add(0x10000UL);
    interrupts = interrupts + 1;
}

static bool enabled() { return (SREG & (1 << SREG_I)) != 0; }

TEST_CASE("the interrupt state is restored") {
    std::atomic<uint32_t> value{1};
    cli();
    value.fetch_add(2);
    CHECK(!enabled());
    sei();
    value.fetch_add(4);
    CHECK(enabled());
    uint32_t expected = 7;
    CHECK(value.compare_exchange_strong(expected, 9));
    CHECK(enabled());
    cli();
    CHECK_EQ(value.load(), 9U);
    std::atomic_flag flag;
    CHECK(!flag.test_and_set());
    CHECK(flag.test_and_set());
    CHECK(!enabled());
}

// Both writers update the same four bytes: a torn read-modify-write would lose one of the additions
TEST_CASE("updates shared with an interrupt") {
    total = 0;
    TCCR0B = 1 << CS00;
    TIMSK0 = 1 << TOIE0;
    sei();
    for (uint16_t i = 0; i < Additions; ++i)
        total.fetch_add(1);
    cli();
    TIMSK0 = 0;
    TCCR0B = 0;
    const uint32_t sum = total.load();
    CHECK(interrupts > 10);
    CHECK_EQ(static_cast<uint16_t>(sum), Additions);
    CHECK_EQ(static_cast<uint16_t>(sum >> 16), interrupts);
}
