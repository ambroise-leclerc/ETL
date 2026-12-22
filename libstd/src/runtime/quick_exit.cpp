/// @file quick_exit.cpp
/// @author Ambroise Leclerc
/// @brief at_quick_exit and quick_exit, which avr-libc lacks
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.

#if defined(__AVR__)
#include <exception>
#include <stdlib.h>

#include <etlstd/platform.h>

namespace {
constexpr unsigned char capacity = 32; // the minimum number of registrations C++ requires
void (*handlers[capacity])();
unsigned char count = 0;
} // namespace

// Interrupts may register handlers: the registry is only touched in a critical section, which is left
// before a handler runs
extern "C" int at_quick_exit(void (*handler)()) noexcept {
    const auto state = etlstd_critical_enter();
    const bool full = count == capacity;
    if (!full)
        handlers[count++] = handler;
    etlstd_critical_leave(state);
    return full ? 1 : 0;
}

namespace {
void (*takeHandler())() {
    const auto state = etlstd_critical_enter();
    void (*handler)() = count != 0 ? handlers[--count] : nullptr;
    etlstd_critical_leave(state);
    return handler;
}
} // namespace

// Reverse order of registration; an exception leaving a handler calls std::terminate. AVR GCC does not enforce
// noexcept in a function without a handler of its own (docs/avr-exceptions.md), hence the explicit one.
extern "C" void quick_exit(int status) noexcept {
#if defined(__cpp_exceptions)
    try {
#endif
        while (void (*handler)() = takeHandler())
            handler();
#if defined(__cpp_exceptions)
    } catch (...) { std::terminate(); }
#endif
    _Exit(status);
}
#endif
