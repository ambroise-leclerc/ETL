/// @brief AVR atomic critical sections: SREG is restored, and updates shared with an interrupt are not lost; a wait
/// which an interrupt ends; compare-exchange through atomic_ref and the non-member functions, and with padding bits
#include "../../libstd_harness/harness.h"

#include <atomic>
#include <stdint.h>
#include <string.h>

#include <avr/interrupt.h>
#include <avr/io.h>

static std::atomic<uint32_t> total;
static volatile uint16_t interrupts;
static std::atomic<uint8_t> ticked;
static constexpr uint16_t Additions = 2000;

#if !defined(TIMER0_OVF_vect)
#define TIMER0_OVF_vect TIM0_OVF_vect // ATtiny84
#endif

ISR(TIMER0_OVF_vect) {
    total.fetch_add(0x10000UL);
    interrupts = interrupts + 1;
    ticked.store(1, std::memory_order_relaxed);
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

// There is no scheduler: wait polls the value, which only an interrupt handler can change
TEST_CASE("a wait ends when an interrupt changes the value") {
    ticked = 0;
    TCCR0B = 1 << CS00;
    TIMSK0 = 1 << TOIE0;
    sei();
    ticked.wait(0);
    // The value differs already: these return at once
    ticked.wait(0, std::memory_order_acquire);
    std::atomic_wait(&ticked, static_cast<uint8_t>(0));
    std::atomic_wait_explicit(&ticked, static_cast<uint8_t>(0), std::memory_order_relaxed);
    cli();
    TIMSK0 = 0;
    TCCR0B = 0;
    CHECK_EQ(ticked.load(), 1);
    ticked.notify_one();
    ticked.notify_all();
    std::atomic_notify_one(&ticked);
    std::atomic_notify_all(&ticked);
}

TEST_CASE("compare-exchange through atomic_ref and the non-member functions") {
    uint16_t plain = 0x1234;
    const std::atomic_ref<uint16_t> reference(plain);
    uint16_t expected = 0x1234;
    CHECK(reference.compare_exchange_strong(expected, 0x5678, std::memory_order_seq_cst, std::memory_order_relaxed));
    CHECK_EQ(plain, 0x5678);
    expected = 1;
    CHECK(!reference.compare_exchange_strong(expected, 2));
    CHECK_EQ(expected, 0x5678);
    while (!reference.compare_exchange_weak(expected, 0x9ABC)) {}
    CHECK_EQ(plain, 0x9ABC);
    reference.wait(0);
    CHECK(!reference.is_lock_free());

    std::atomic<uint32_t> wide{5};
    uint32_t wanted = 5;
    CHECK(std::atomic_compare_exchange_strong(&wide, &wanted, static_cast<uint32_t>(6)));
    CHECK(!std::atomic_compare_exchange_strong_explicit(&wide, &wanted, static_cast<uint32_t>(7),
                                                       std::memory_order_seq_cst, std::memory_order_seq_cst));
    CHECK_EQ(wanted, 6U);
    while (!std::atomic_compare_exchange_weak(&wide, &wanted, static_cast<uint32_t>(8))) {}
    while (!std::atomic_compare_exchange_weak_explicit(&wide, &wanted, static_cast<uint32_t>(9),
                                                       std::memory_order_acq_rel, std::memory_order_acquire)) {
        wanted = 8;
    }
    CHECK_EQ(wide.load(), 9U);
    CHECK(!wide.is_lock_free());
}

// Five padding bits: they take no part in the comparison ([atomics.types.operations])
struct Flags {
    unsigned char low : 3;
};

TEST_CASE("padding bits take no part in compare-exchange") {
    Flags stored;
    memset(&stored, 0xFF, sizeof(stored));
    stored.low = 5;
    std::atomic<Flags> object(stored);
    Flags expected;
    memset(&expected, 0, sizeof(expected));
    expected.low = 5;
    Flags desired;
    memset(&desired, 0xFF, sizeof(desired));
    desired.low = 2;
    CHECK(object.compare_exchange_strong(expected, desired));
    CHECK_EQ(object.load().low, 2);
    Flags different;
    memset(&different, 0, sizeof(different));
    different.low = 3;
    CHECK(!object.compare_exchange_strong(different, desired));
    CHECK_EQ(different.low, 2);
    // Another value, whatever its padding bits: the wait returns at once
    Flags other;
    memset(&other, 0xFF, sizeof(other));
    other.low = 7;
    object.wait(other);
}
