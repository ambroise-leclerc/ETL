// <cstddef> alone: self-contained, expected macros and namespace declarations.
#include <cstddef>

#if !defined(NULL) || !defined(offsetof)
#error "NULL and offsetof must be macros"
#endif

template <typename T, typename U> constexpr bool same = __is_same(T, U);
static_assert(same<std::size_t, __SIZE_TYPE__> && same<std::size_t, ::size_t>);
static_assert(same<std::ptrdiff_t, __PTRDIFF_TYPE__> && same<std::ptrdiff_t, ::ptrdiff_t>);
static_assert(same<std::nullptr_t, decltype(nullptr)>);
static_assert(same<std::max_align_t, ::max_align_t>);
static_assert(alignof(std::max_align_t) >= alignof(long long) && alignof(std::max_align_t) >= alignof(long double));
struct Layout {
    char first;
    char second;
};
static_assert(offsetof(Layout, second) == 1);
#ifdef __AVR__
static_assert(sizeof(std::size_t) == 2 && sizeof(std::ptrdiff_t) == 2);
#endif
