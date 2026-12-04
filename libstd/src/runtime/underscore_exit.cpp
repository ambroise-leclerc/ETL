/// @file underscore_exit.cpp
/// @author Ambroise Leclerc
/// @brief _Exit, which avr-libc lacks
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.

#if defined(__AVR__)
#include <stdlib.h>

// No exit handler and no static destructor: what avr-libc does at the end of exit()
extern "C" [[gnu::weak]] void _Exit(int) noexcept {
    __asm__ __volatile__("cli");
    for (;;) {}
}
#endif
