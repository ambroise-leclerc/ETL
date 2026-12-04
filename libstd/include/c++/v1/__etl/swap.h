#pragma once

// std::swap and the swappability traits ([utility.swap], [meta.unary.prop])

#include "traits_properties.h"

namespace std {

template <typename T>
    requires(is_move_constructible<T>::value && is_move_assignable<T>::value)
// NOLINTNEXTLINE(bugprone-exception-escape): noexcept only when the moves are
constexpr void swap(T &a, T &b) noexcept(is_nothrow_move_constructible<T>::value && is_nothrow_move_assignable<T>::value) {
    T tmp(std::move(a));
    a = std::move(b);
    b = std::move(tmp);
}

namespace __etl {
// Defined after the array overload, which its expressions must find for arrays of arrays
template <typename T> struct element_swap;
} // namespace __etl

template <typename T, size_t N>
    requires __etl::element_swap<T>::value
constexpr void swap(T (&a)[N], T (&b)[N]) noexcept(__etl::element_swap<T>::nothrow) {
    for (size_t i = 0; i < N; ++i)
        swap(a[i], b[i]);
}

namespace __etl {
// Evaluated here: finds both overloads above and, by argument-dependent lookup, those of the element type
template <typename T>
concept element_swappable = requires(T &a, T &b) { swap(a, b); };
template <typename T> inline constexpr bool element_nothrow_swappable = false;
template <element_swappable T>
inline constexpr bool element_nothrow_swappable<T> = noexcept(swap(std::declval<T &>(), std::declval<T &>()));
template <typename T> struct element_swap {
    static constexpr bool value = element_swappable<T>;
    static constexpr bool nothrow = element_nothrow_swappable<T>;
};
} // namespace __etl

namespace __etl {
template <typename T, typename U>
concept swappable_expressions = requires {
    swap(std::declval<T>(), std::declval<U>());
    swap(std::declval<U>(), std::declval<T>());
};
template <typename T, typename U> inline constexpr bool nothrow_swappable_expressions = false;
template <typename T, typename U>
    requires swappable_expressions<T, U>
inline constexpr bool nothrow_swappable_expressions<T, U> =
    noexcept(swap(std::declval<T>(), std::declval<U>())) && noexcept(swap(std::declval<U>(), std::declval<T>()));
} // namespace __etl

template <typename T, typename U> struct is_swappable_with : bool_constant<__etl::swappable_expressions<T, U>> {};
template <typename T, typename U>
struct is_nothrow_swappable_with : bool_constant<__etl::nothrow_swappable_expressions<T, U>> {};
// For a type that cannot be referenced, add_lvalue_reference leaves it unchanged and the expression is invalid
template <typename T>
struct is_swappable : is_swappable_with<typename add_lvalue_reference<T>::type, typename add_lvalue_reference<T>::type> {};
template <typename T>
struct is_nothrow_swappable
    : is_nothrow_swappable_with<typename add_lvalue_reference<T>::type, typename add_lvalue_reference<T>::type> {};
template <typename T, typename U> inline constexpr bool is_swappable_with_v = is_swappable_with<T, U>::value;
template <typename T, typename U> inline constexpr bool is_nothrow_swappable_with_v = is_nothrow_swappable_with<T, U>::value;
template <typename T> inline constexpr bool is_swappable_v = is_swappable<T>::value;
template <typename T> inline constexpr bool is_nothrow_swappable_v = is_nothrow_swappable<T>::value;

} // namespace std
