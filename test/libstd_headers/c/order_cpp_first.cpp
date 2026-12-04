// C and C++ forms of every compatibility header, C++ form first.
#include <cassert>
#include <assert.h>
#include <cctype>
#include <ctype.h>
#include <cerrno>
#include <errno.h>
#include <cfenv>
#if __has_include(<fenv.h>)
#include <fenv.h>
#endif
#include <cfloat>
#include <float.h>
#include <climits>
#include <limits.h>
#include <clocale>
#include <locale.h>
#include <cstddef>
#include <stddef.h>
#include <cstdint>
#include <stdint.h>

template <typename T, typename U> constexpr bool same = __is_same(T, U);
static_assert(same<std::size_t, ::size_t> && same<std::int16_t, ::int16_t>);
static_assert(__is_same(decltype(std::isdigit), decltype(::isdigit)));
static_assert(__is_same(decltype(std::setlocale), decltype(::setlocale)));

struct Pair {
    char first;
    char second;
};

int use(std::uint8_t value) {
    assert(value < UINT8_MAX);
    errno = 0;
    return value + CHAR_BIT + FLT_RADIX + static_cast<int>(offsetof(Pair, second));
}

// Rejected by the compiler if an earlier declaration did not have C linkage
#ifdef __AVR__
extern "C" char *setlocale(int category, const char *locale);
#endif
