// <cstdint> alone: self-contained, expected macros and namespace declarations.
#include <cstdint>

template <typename T, typename U> constexpr bool same = __is_same(T, U);
// The C library types are authoritative: compilers may disagree with them (Clang with glibc).
static_assert(same<std::int8_t, ::int8_t>);
static_assert(same<std::int_fast8_t, ::int_fast8_t>);
static_assert(same<std::int_least8_t, ::int_least8_t>);
static_assert(sizeof(std::int8_t) * __CHAR_BIT__ == 8);
static_assert(sizeof(std::int_fast8_t) * __CHAR_BIT__ >= 8);
static_assert(sizeof(std::int_least8_t) * __CHAR_BIT__ >= 8);
static_assert(same<std::int16_t, ::int16_t>);
static_assert(same<std::int_fast16_t, ::int_fast16_t>);
static_assert(same<std::int_least16_t, ::int_least16_t>);
static_assert(sizeof(std::int16_t) * __CHAR_BIT__ == 16);
static_assert(sizeof(std::int_fast16_t) * __CHAR_BIT__ >= 16);
static_assert(sizeof(std::int_least16_t) * __CHAR_BIT__ >= 16);
static_assert(same<std::int32_t, ::int32_t>);
static_assert(same<std::int_fast32_t, ::int_fast32_t>);
static_assert(same<std::int_least32_t, ::int_least32_t>);
static_assert(sizeof(std::int32_t) * __CHAR_BIT__ == 32);
static_assert(sizeof(std::int_fast32_t) * __CHAR_BIT__ >= 32);
static_assert(sizeof(std::int_least32_t) * __CHAR_BIT__ >= 32);
static_assert(same<std::int64_t, ::int64_t>);
static_assert(same<std::int_fast64_t, ::int_fast64_t>);
static_assert(same<std::int_least64_t, ::int_least64_t>);
static_assert(sizeof(std::int64_t) * __CHAR_BIT__ == 64);
static_assert(sizeof(std::int_fast64_t) * __CHAR_BIT__ >= 64);
static_assert(sizeof(std::int_least64_t) * __CHAR_BIT__ >= 64);
static_assert(same<std::intmax_t, ::intmax_t> && sizeof(std::intmax_t) >= sizeof(long long));
static_assert(same<std::intptr_t, ::intptr_t> && sizeof(std::intptr_t) == sizeof(void *));
static_assert(same<std::uint8_t, ::uint8_t>);
static_assert(same<std::uint_fast8_t, ::uint_fast8_t>);
static_assert(same<std::uint_least8_t, ::uint_least8_t>);
static_assert(sizeof(std::uint8_t) * __CHAR_BIT__ == 8);
static_assert(sizeof(std::uint_fast8_t) * __CHAR_BIT__ >= 8);
static_assert(sizeof(std::uint_least8_t) * __CHAR_BIT__ >= 8);
static_assert(same<std::uint16_t, ::uint16_t>);
static_assert(same<std::uint_fast16_t, ::uint_fast16_t>);
static_assert(same<std::uint_least16_t, ::uint_least16_t>);
static_assert(sizeof(std::uint16_t) * __CHAR_BIT__ == 16);
static_assert(sizeof(std::uint_fast16_t) * __CHAR_BIT__ >= 16);
static_assert(sizeof(std::uint_least16_t) * __CHAR_BIT__ >= 16);
static_assert(same<std::uint32_t, ::uint32_t>);
static_assert(same<std::uint_fast32_t, ::uint_fast32_t>);
static_assert(same<std::uint_least32_t, ::uint_least32_t>);
static_assert(sizeof(std::uint32_t) * __CHAR_BIT__ == 32);
static_assert(sizeof(std::uint_fast32_t) * __CHAR_BIT__ >= 32);
static_assert(sizeof(std::uint_least32_t) * __CHAR_BIT__ >= 32);
static_assert(same<std::uint64_t, ::uint64_t>);
static_assert(same<std::uint_fast64_t, ::uint_fast64_t>);
static_assert(same<std::uint_least64_t, ::uint_least64_t>);
static_assert(sizeof(std::uint64_t) * __CHAR_BIT__ == 64);
static_assert(sizeof(std::uint_fast64_t) * __CHAR_BIT__ >= 64);
static_assert(sizeof(std::uint_least64_t) * __CHAR_BIT__ >= 64);
static_assert(same<std::uintmax_t, ::uintmax_t> && sizeof(std::uintmax_t) >= sizeof(long long));
static_assert(same<std::uintptr_t, ::uintptr_t> && sizeof(std::uintptr_t) == sizeof(void *));

#ifndef INT8_MIN
#error "INT8_MIN is missing"
#endif
#ifndef INT8_MAX
#error "INT8_MAX is missing"
#endif
#ifndef INT_FAST8_MIN
#error "INT_FAST8_MIN is missing"
#endif
#ifndef INT_FAST8_MAX
#error "INT_FAST8_MAX is missing"
#endif
#ifndef INT_LEAST8_MIN
#error "INT_LEAST8_MIN is missing"
#endif
#ifndef INT_LEAST8_MAX
#error "INT_LEAST8_MAX is missing"
#endif
#ifndef UINT8_MAX
#error "UINT8_MAX is missing"
#endif
#ifndef UINT_FAST8_MAX
#error "UINT_FAST8_MAX is missing"
#endif
#ifndef UINT_LEAST8_MAX
#error "UINT_LEAST8_MAX is missing"
#endif
#ifndef INT8_C
#error "INT8_C is missing"
#endif
#ifndef UINT8_C
#error "UINT8_C is missing"
#endif
#ifndef INT16_MIN
#error "INT16_MIN is missing"
#endif
#ifndef INT16_MAX
#error "INT16_MAX is missing"
#endif
#ifndef INT_FAST16_MIN
#error "INT_FAST16_MIN is missing"
#endif
#ifndef INT_FAST16_MAX
#error "INT_FAST16_MAX is missing"
#endif
#ifndef INT_LEAST16_MIN
#error "INT_LEAST16_MIN is missing"
#endif
#ifndef INT_LEAST16_MAX
#error "INT_LEAST16_MAX is missing"
#endif
#ifndef UINT16_MAX
#error "UINT16_MAX is missing"
#endif
#ifndef UINT_FAST16_MAX
#error "UINT_FAST16_MAX is missing"
#endif
#ifndef UINT_LEAST16_MAX
#error "UINT_LEAST16_MAX is missing"
#endif
#ifndef INT16_C
#error "INT16_C is missing"
#endif
#ifndef UINT16_C
#error "UINT16_C is missing"
#endif
#ifndef INT32_MIN
#error "INT32_MIN is missing"
#endif
#ifndef INT32_MAX
#error "INT32_MAX is missing"
#endif
#ifndef INT_FAST32_MIN
#error "INT_FAST32_MIN is missing"
#endif
#ifndef INT_FAST32_MAX
#error "INT_FAST32_MAX is missing"
#endif
#ifndef INT_LEAST32_MIN
#error "INT_LEAST32_MIN is missing"
#endif
#ifndef INT_LEAST32_MAX
#error "INT_LEAST32_MAX is missing"
#endif
#ifndef UINT32_MAX
#error "UINT32_MAX is missing"
#endif
#ifndef UINT_FAST32_MAX
#error "UINT_FAST32_MAX is missing"
#endif
#ifndef UINT_LEAST32_MAX
#error "UINT_LEAST32_MAX is missing"
#endif
#ifndef INT32_C
#error "INT32_C is missing"
#endif
#ifndef UINT32_C
#error "UINT32_C is missing"
#endif
#ifndef INT64_MIN
#error "INT64_MIN is missing"
#endif
#ifndef INT64_MAX
#error "INT64_MAX is missing"
#endif
#ifndef INT_FAST64_MIN
#error "INT_FAST64_MIN is missing"
#endif
#ifndef INT_FAST64_MAX
#error "INT_FAST64_MAX is missing"
#endif
#ifndef INT_LEAST64_MIN
#error "INT_LEAST64_MIN is missing"
#endif
#ifndef INT_LEAST64_MAX
#error "INT_LEAST64_MAX is missing"
#endif
#ifndef UINT64_MAX
#error "UINT64_MAX is missing"
#endif
#ifndef UINT_FAST64_MAX
#error "UINT_FAST64_MAX is missing"
#endif
#ifndef UINT_LEAST64_MAX
#error "UINT_LEAST64_MAX is missing"
#endif
#ifndef INT64_C
#error "INT64_C is missing"
#endif
#ifndef UINT64_C
#error "UINT64_C is missing"
#endif
#ifndef INTMAX_MIN
#error "INTMAX_MIN is missing"
#endif
#ifndef INTMAX_MAX
#error "INTMAX_MAX is missing"
#endif
#ifndef UINTMAX_MAX
#error "UINTMAX_MAX is missing"
#endif
#ifndef INTPTR_MIN
#error "INTPTR_MIN is missing"
#endif
#ifndef INTPTR_MAX
#error "INTPTR_MAX is missing"
#endif
#ifndef UINTPTR_MAX
#error "UINTPTR_MAX is missing"
#endif
#ifndef PTRDIFF_MIN
#error "PTRDIFF_MIN is missing"
#endif
#ifndef PTRDIFF_MAX
#error "PTRDIFF_MAX is missing"
#endif
#ifndef SIG_ATOMIC_MIN
#error "SIG_ATOMIC_MIN is missing"
#endif
#ifndef SIG_ATOMIC_MAX
#error "SIG_ATOMIC_MAX is missing"
#endif
#ifndef SIZE_MAX
#error "SIZE_MAX is missing"
#endif
#ifndef WCHAR_MIN
#error "WCHAR_MIN is missing"
#endif
#ifndef WCHAR_MAX
#error "WCHAR_MAX is missing"
#endif
#ifndef WINT_MIN
#error "WINT_MIN is missing"
#endif
#ifndef WINT_MAX
#error "WINT_MAX is missing"
#endif
#ifndef INTMAX_C
#error "INTMAX_C is missing"
#endif
#ifndef UINTMAX_C
#error "UINTMAX_C is missing"
#endif

static_assert(INT32_MAX == 2147483647L && UINT16_MAX == 65535U);
static_assert(UINT64_C(1) << 63 != 0);
