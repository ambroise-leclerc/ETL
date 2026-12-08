/// @file libstd/src/abi/exception_heap_margin.cpp
/// @brief Heap margin of the full profile, linked when the toolchain supports exceptions
// avr-libc lets the heap grow up to __malloc_margin bytes from the stack pointer, 32 by default. Unwinding needs more
// stack than that: after an exhausted new, throwing std::bad_alloc would overwrite the heap. The margin is only raised:
// a larger one, set by a static constructor which ran before, is kept. A program may set any value in main().

#include <stddef.h>

// Weak: a program without the avr-libc heap does not link it for this
extern "C" size_t __malloc_margin __attribute__((weak));

extern "C" [[gnu::constructor]] void __etl_exception_heap_margin() {
    if (&__malloc_margin != nullptr && __malloc_margin < 128) {
        __malloc_margin = 128;
    }
}
