// <climits> alone: self-contained, expected macros and namespace declarations.
#include <climits>

#ifndef CHAR_BIT
#error "CHAR_BIT is missing"
#endif
#ifndef SCHAR_MIN
#error "SCHAR_MIN is missing"
#endif
#ifndef SCHAR_MAX
#error "SCHAR_MAX is missing"
#endif
#ifndef UCHAR_MAX
#error "UCHAR_MAX is missing"
#endif
#ifndef CHAR_MIN
#error "CHAR_MIN is missing"
#endif
#ifndef CHAR_MAX
#error "CHAR_MAX is missing"
#endif
#ifndef MB_LEN_MAX
#error "MB_LEN_MAX is missing"
#endif
#ifndef SHRT_MIN
#error "SHRT_MIN is missing"
#endif
#ifndef SHRT_MAX
#error "SHRT_MAX is missing"
#endif
#ifndef USHRT_MAX
#error "USHRT_MAX is missing"
#endif
#ifndef INT_MIN
#error "INT_MIN is missing"
#endif
#ifndef INT_MAX
#error "INT_MAX is missing"
#endif
#ifndef UINT_MAX
#error "UINT_MAX is missing"
#endif
#ifndef LONG_MIN
#error "LONG_MIN is missing"
#endif
#ifndef LONG_MAX
#error "LONG_MAX is missing"
#endif
#ifndef ULONG_MAX
#error "ULONG_MAX is missing"
#endif
#ifndef LLONG_MIN
#error "LLONG_MIN is missing"
#endif
#ifndef LLONG_MAX
#error "LLONG_MAX is missing"
#endif
#ifndef ULLONG_MAX
#error "ULLONG_MAX is missing"
#endif

static_assert(CHAR_BIT == __CHAR_BIT__);
static_assert(SCHAR_MAX == __SCHAR_MAX__);
static_assert(SHRT_MAX == __SHRT_MAX__);
static_assert(INT_MAX == __INT_MAX__);
static_assert(LONG_MAX == __LONG_MAX__);
static_assert(LLONG_MAX == __LONG_LONG_MAX__);
static_assert(INT_MIN == -INT_MAX - 1);
static_assert(LLONG_MIN == -LLONG_MAX - 1 && ULLONG_MAX == 2ULL * LLONG_MAX + 1);
static_assert(UINT_MAX == 2U * INT_MAX + 1U);
#ifdef __AVR__
static_assert(INT_MAX == 32767 && LONG_MAX == 2147483647L);
#endif
