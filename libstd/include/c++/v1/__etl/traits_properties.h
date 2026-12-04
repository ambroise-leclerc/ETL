#pragma once

// Constructibility, assignability and destructibility ([meta.unary.prop])

#include "move.h"

#if defined(__has_builtin)
#if __has_builtin(__is_trivially_destructible)
#define ETL_TRIVIAL_DESTRUCTOR(T) __is_trivially_destructible(T)
#endif
#endif
#if !defined(ETL_TRIVIAL_DESTRUCTOR)
#define ETL_TRIVIAL_DESTRUCTOR(T) __has_trivial_destructor(T)
#endif

namespace std {

template <typename T, typename... Args> struct is_constructible : bool_constant<__is_constructible(T, Args...)> {};
template <typename T, typename... Args> inline constexpr bool is_constructible_v = __is_constructible(T, Args...);
template <typename T, typename... Args>
struct is_trivially_constructible : bool_constant<__is_trivially_constructible(T, Args...)> {};
template <typename T, typename... Args>
inline constexpr bool is_trivially_constructible_v = __is_trivially_constructible(T, Args...);
template <typename T, typename... Args>
struct is_nothrow_constructible : bool_constant<__is_nothrow_constructible(T, Args...)> {};
template <typename T, typename... Args>
inline constexpr bool is_nothrow_constructible_v = __is_nothrow_constructible(T, Args...);

template <typename T> struct is_default_constructible : bool_constant<is_constructible_v<T>> {};
template <typename T> inline constexpr bool is_default_constructible_v = is_default_constructible<T>::value;
template <typename T>
struct is_copy_constructible : bool_constant<is_constructible_v<T, typename add_lvalue_reference<const T>::type>> {};
template <typename T> inline constexpr bool is_copy_constructible_v = is_copy_constructible<T>::value;
template <typename T>
struct is_move_constructible : bool_constant<is_constructible_v<T, typename add_rvalue_reference<T>::type>> {};
template <typename T> inline constexpr bool is_move_constructible_v = is_move_constructible<T>::value;
template <typename T> struct is_trivially_default_constructible : bool_constant<is_trivially_constructible_v<T>> {};
template <typename T> inline constexpr bool is_trivially_default_constructible_v = is_trivially_default_constructible<T>::value;
template <typename T>
struct is_trivially_copy_constructible
    : bool_constant<is_trivially_constructible_v<T, typename add_lvalue_reference<const T>::type>> {};
template <typename T> inline constexpr bool is_trivially_copy_constructible_v = is_trivially_copy_constructible<T>::value;
template <typename T>
struct is_trivially_move_constructible
    : bool_constant<is_trivially_constructible_v<T, typename add_rvalue_reference<T>::type>> {};
template <typename T> inline constexpr bool is_trivially_move_constructible_v = is_trivially_move_constructible<T>::value;
template <typename T> struct is_nothrow_default_constructible : bool_constant<is_nothrow_constructible_v<T>> {};
template <typename T> inline constexpr bool is_nothrow_default_constructible_v = is_nothrow_default_constructible<T>::value;
template <typename T>
struct is_nothrow_copy_constructible
    : bool_constant<is_nothrow_constructible_v<T, typename add_lvalue_reference<const T>::type>> {};
template <typename T> inline constexpr bool is_nothrow_copy_constructible_v = is_nothrow_copy_constructible<T>::value;
template <typename T>
struct is_nothrow_move_constructible : bool_constant<is_nothrow_constructible_v<T, typename add_rvalue_reference<T>::type>> {};
template <typename T> inline constexpr bool is_nothrow_move_constructible_v = is_nothrow_move_constructible<T>::value;

template <typename T, typename U> struct is_assignable : bool_constant<__is_assignable(T, U)> {};
template <typename T, typename U> inline constexpr bool is_assignable_v = is_assignable<T, U>::value;
template <typename T>
struct is_copy_assignable
    : bool_constant<
          is_assignable<typename add_lvalue_reference<T>::type, typename add_lvalue_reference<const T>::type>::value> {};
template <typename T> inline constexpr bool is_copy_assignable_v = is_copy_assignable<T>::value;
template <typename T>
struct is_move_assignable
    : bool_constant<is_assignable<typename add_lvalue_reference<T>::type, typename add_rvalue_reference<T>::type>::value> {};
template <typename T> inline constexpr bool is_move_assignable_v = is_move_assignable<T>::value;
template <typename T, typename U> struct is_trivially_assignable : bool_constant<__is_trivially_assignable(T, U)> {};
template <typename T, typename U> inline constexpr bool is_trivially_assignable_v = is_trivially_assignable<T, U>::value;
template <typename T>
struct is_trivially_copy_assignable
    : bool_constant<is_trivially_assignable<typename add_lvalue_reference<T>::type,
                                            typename add_lvalue_reference<const T>::type>::value> {};
template <typename T> inline constexpr bool is_trivially_copy_assignable_v = is_trivially_copy_assignable<T>::value;
template <typename T>
struct is_trivially_move_assignable
    : bool_constant<
          is_trivially_assignable<typename add_lvalue_reference<T>::type, typename add_rvalue_reference<T>::type>::value> {};
template <typename T> inline constexpr bool is_trivially_move_assignable_v = is_trivially_move_assignable<T>::value;
template <typename T, typename U> struct is_nothrow_assignable : bool_constant<__is_nothrow_assignable(T, U)> {};
template <typename T, typename U> inline constexpr bool is_nothrow_assignable_v = is_nothrow_assignable<T, U>::value;
template <typename T>
struct is_nothrow_copy_assignable
    : bool_constant<
          is_nothrow_assignable<typename add_lvalue_reference<T>::type, typename add_lvalue_reference<const T>::type>::value> {
};
template <typename T> inline constexpr bool is_nothrow_copy_assignable_v = is_nothrow_copy_assignable<T>::value;
template <typename T>
struct is_nothrow_move_assignable
    : bool_constant<
          is_nothrow_assignable<typename add_lvalue_reference<T>::type, typename add_rvalue_reference<T>::type>::value> {};
template <typename T> inline constexpr bool is_nothrow_move_assignable_v = is_nothrow_move_assignable<T>::value;

namespace __etl {
template <typename T> struct remove_all {
    using type = T;
};
template <typename T> struct remove_all<T[]> : remove_all<T> {};
template <typename T, size_t N> struct remove_all<T[N]> : remove_all<T> {};

// A pseudo-destructor call is valid for scalar types; void, function and unbounded array types are not destructible
template <typename T> inline constexpr bool destructible_object = requires(T &object) { object.~T(); };
template <typename T> inline constexpr bool destructible_type = destructible_object<T>;
template <typename T> inline constexpr bool destructible_type<T &> = true;
template <typename T> inline constexpr bool destructible_type<T &&> = true;
template <typename T> inline constexpr bool destructible_type<T[]> = false;
template <typename T, size_t N> inline constexpr bool destructible_type<T[N]> = destructible_type<T>;

template <typename T>
inline constexpr bool nothrow_destructible_object = requires(T &object) { requires noexcept(object.~T()); };
template <typename T> inline constexpr bool nothrow_destructible_type = nothrow_destructible_object<T>;
template <typename T> inline constexpr bool nothrow_destructible_type<T &> = true;
template <typename T> inline constexpr bool nothrow_destructible_type<T &&> = true;
template <typename T> inline constexpr bool nothrow_destructible_type<T[]> = false;
template <typename T, size_t N> inline constexpr bool nothrow_destructible_type<T[N]> = nothrow_destructible_type<T>;

template <typename T, bool = destructible_type<T>> inline constexpr bool trivially_destructible_type = false;
template <typename T>
inline constexpr bool trivially_destructible_type<T, true> = ETL_TRIVIAL_DESTRUCTOR(typename remove_all<T>::type);
} // namespace __etl

template <typename T> struct is_destructible : bool_constant<__etl::destructible_type<T>> {};
template <typename T> inline constexpr bool is_destructible_v = is_destructible<T>::value;
template <typename T> struct is_trivially_destructible : bool_constant<__etl::trivially_destructible_type<T>> {};
template <typename T> inline constexpr bool is_trivially_destructible_v = is_trivially_destructible<T>::value;
template <typename T> struct is_nothrow_destructible : bool_constant<__etl::nothrow_destructible_type<T>> {};
template <typename T> inline constexpr bool is_nothrow_destructible_v = is_nothrow_destructible<T>::value;

} // namespace std

#undef ETL_TRIVIAL_DESTRUCTOR
