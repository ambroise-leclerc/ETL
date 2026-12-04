/// @file libstd/src/platform/critical.cpp
/// @brief Default critical sections: SREG is saved, then restored

#include <etlstd/platform.h>

#ifdef __AVR__
#include <avr/interrupt.h>
#include <avr/io.h>

extern "C" [[gnu::weak]] etlstd_irq_state_t etlstd_critical_enter() noexcept {
    const uint8_t state = SREG;
    cli();
    return state;
}

extern "C" [[gnu::weak]] void etlstd_critical_leave(etlstd_irq_state_t state) noexcept {
    __asm__ __volatile__("" ::: "memory");  // the section's writes stay inside it
    SREG = state;
}
#else
// A host program has no interrupts
extern "C" [[gnu::weak]] etlstd_irq_state_t etlstd_critical_enter() noexcept { return 0; }
extern "C" [[gnu::weak]] void etlstd_critical_leave(etlstd_irq_state_t) noexcept {}
#endif
