/// @file stdlib.h
/// @author Ambroise Leclerc
/// @brief avr-libc <stdlib.h>, with the termination functions C++ requires.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#if defined(__AVR__) && defined(__cplusplus)
// avr-libc declares abort without noexcept, which a redeclaration cannot add: declare it first.
#pragma push_macro("abort")
#define abort __etl_libc_abort
#include_next <stdlib.h>
#pragma pop_macro("abort")
extern "C" {
[[noreturn]] void abort() noexcept;
// Not provided by avr-libc: defined by the ETL runtime
[[noreturn]] void _Exit(int status) noexcept;
[[noreturn]] void quick_exit(int status) noexcept;
int at_quick_exit(void (*handler)()) noexcept;
}
#else
#include_next <stdlib.h>
#endif
