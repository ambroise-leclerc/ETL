/// @file quick_exit.cpp
/// @author Ambroise Leclerc
/// @brief at_quick_exit and quick_exit, which avr-libc lacks
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.

#if defined(__AVR__)
#include <stdlib.h>

namespace {
constexpr unsigned char capacity = 32; // the minimum number of registrations C++ requires
void (*handlers[capacity])();
unsigned char count = 0;
} // namespace

extern "C" int at_quick_exit(void (*handler)()) noexcept {
    if (count == capacity)
        return 1;
    handlers[count++] = handler;
    return 0;
}

// Reverse order of registration; an exception leaving a handler calls std::terminate (noexcept)
extern "C" void quick_exit(int status) noexcept {
    while (count != 0)
        handlers[--count]();
    _Exit(status);
}
#endif
