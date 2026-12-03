// <cfenv> alone: self-contained, expected macros and namespace declarations.
#include <cfenv>

// avr-libc has no <fenv.h>: the header must still compile.
#if __has_include(<fenv.h>)
template <typename T, typename U> constexpr bool same = __is_same(T, U);
static_assert(same<std::fenv_t, ::fenv_t>);
static_assert(same<std::fexcept_t, ::fexcept_t>);
static_assert(__is_same(decltype(std::feclearexcept), decltype(::feclearexcept)));
static_assert(__is_same(decltype(std::fegetenv), decltype(::fegetenv)));
static_assert(__is_same(decltype(std::fegetexceptflag), decltype(::fegetexceptflag)));
static_assert(__is_same(decltype(std::fegetround), decltype(::fegetround)));
static_assert(__is_same(decltype(std::feholdexcept), decltype(::feholdexcept)));
static_assert(__is_same(decltype(std::feraiseexcept), decltype(::feraiseexcept)));
static_assert(__is_same(decltype(std::fesetenv), decltype(::fesetenv)));
static_assert(__is_same(decltype(std::fesetexceptflag), decltype(::fesetexceptflag)));
static_assert(__is_same(decltype(std::fesetround), decltype(::fesetround)));
static_assert(__is_same(decltype(std::fetestexcept), decltype(::fetestexcept)));
static_assert(__is_same(decltype(std::feupdateenv), decltype(::feupdateenv)));
#endif
