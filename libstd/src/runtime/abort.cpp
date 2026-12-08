/// @file libstd/src/runtime/abort.cpp
/// @brief abort for AVR ([support.start.term])
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
// Every definition of the runtime is weak: a program may replace it.
//
// The abort of avr-libc goes through the code of exit: it runs the atexit functions and the destructors of the
// static objects, which abort must not do. This one stops the processor as _Exit does.

#if defined(__AVR__)
#include <stdlib.h>

extern "C" [[gnu::weak]] void abort() noexcept {
    __asm__ __volatile__("cli");
    for (;;) {}
}
#endif
