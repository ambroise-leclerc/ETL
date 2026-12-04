// Wrapper of the C <locale.h>: avr-libc declares its functions without extern "C". Wrapping the header
// itself, rather than its inclusion in <clocale>, gives C linkage whatever the inclusion order.
#pragma once

#if defined(__AVR__) && defined(__cplusplus)
extern "C" {
#include_next <locale.h>
}
#else
#include_next <locale.h>
#endif
