// <clocale> alone: self-contained, expected macros and namespace declarations.
#include <clocale>

#if !defined(NULL) || !defined(LC_ALL) || !defined(LC_COLLATE) || !defined(LC_CTYPE) || !defined(LC_MONETARY) \
    || !defined(LC_NUMERIC) || !defined(LC_TIME)
#error "<clocale> macros are missing"
#endif

template <typename T, typename U> constexpr bool same = __is_same(T, U);
static_assert(same<std::lconv, ::lconv>);
static_assert(__is_same(decltype(std::setlocale), decltype(::setlocale)));
static_assert(__is_same(decltype(std::localeconv), decltype(::localeconv)));

// Rejected by the compiler if an earlier declaration did not have C linkage
#ifdef __AVR__
extern "C" char *setlocale(int category, const char *locale);
#endif
