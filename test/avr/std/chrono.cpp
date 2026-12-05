/// @brief steady_clock and this_thread::sleep_for on platform hooks implemented with Timer1
#include "../../libstd_harness/harness.h"

#define ETLSTD_CLOCK_FREQUENCY (F_CPU / 64)

#include <chrono>
#include <thread>

#include <avr/interrupt.h>
#include <avr/io.h>

using namespace std::chrono_literals;
using std::chrono::steady_clock;

// Timer1 with a prescaler of 64, extended in software. It is polled, so no interrupt is involved: the overflow
// flag has to be seen once per period of 65536 ticks, which the polling sleep guarantees.
static uint16_t overflows;

extern "C" uint32_t etlstd_ticks_per_second() noexcept { return ETLSTD_CLOCK_FREQUENCY; }

extern "C" uint32_t etlstd_ticks() noexcept {
    const auto state = etlstd_critical_enter();
    uint16_t low = TCNT1;
    if ((TIFR1 & (1 << TOV1)) != 0) {
        TIFR1 = 1 << TOV1;
        ++overflows;
        low = TCNT1;
    }
    // Copied rather than shifted and or-ed: avr-gcc 15.2 fails with an internal error on that expression
    const uint16_t halves[2] = {low, overflows};
    uint32_t ticks;
    __builtin_memcpy(&ticks, halves, sizeof(ticks));
    etlstd_critical_leave(state);
    return ticks;
}

// Strictly more ticks than asked: the first one may be almost over
extern "C" bool etlstd_sleep_ticks(uint32_t ticks) noexcept {
    const uint32_t start = etlstd_ticks();
    while (etlstd_ticks() - start <= ticks) {}
    return true;
}

static bool enabled() { return (SREG & (1 << SREG_I)) != 0; }

TEST_CASE("sleep_for waits at least the duration") {
    TCCR1B = (1 << CS11) | (1 << CS10);
    auto start = steady_clock::now();
    std::this_thread::sleep_for(10ms);
    auto elapsed = steady_clock::now() - start;
    CHECK(elapsed >= 10ms);
    CHECK(elapsed < 11ms);

    // Longer than a period of the 16-bit timer
    start = steady_clock::now();
    std::this_thread::sleep_for(600ms);
    elapsed = steady_clock::now() - start;
    CHECK(elapsed >= 600ms);
    CHECK(elapsed < 601ms);

    start = steady_clock::now();
    std::this_thread::sleep_for(0ms);
    std::this_thread::sleep_for(-5ms);
    CHECK(steady_clock::now() - start < 1ms);
}

TEST_CASE("sleep_for leaves the interrupt state") {
    cli();
    std::this_thread::sleep_for(1ms);
    CHECK(!enabled());
    sei();
    std::this_thread::sleep_for(1ms);
    CHECK(enabled());
    cli();
}
