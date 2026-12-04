/// @file __etl/invoke.h
/// @author Ambroise Leclerc
/// @brief INVOKE ([func.require]), for the callable concepts.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "common_reference.h"

namespace std {
template <typename T> class reference_wrapper;

namespace __etl {
template <typename T> inline constexpr bool invoke_unwraps = false;
template <typename T> inline constexpr bool invoke_unwraps<reference_wrapper<T>> = true;

/// The object a pointer to member of C applies to, from the first argument
template <typename C, typename T>
concept member_class_object = __is_same(C, unqualified<T>) || __is_base_of(C, unqualified<T>);

template <typename C, typename T>
    requires member_class_object<C, T>
constexpr T &&member_object(T &&object) noexcept {
    return static_cast<T &&>(object);
}
template <typename C, typename T>
    requires(!member_class_object<C, T> && invoke_unwraps<unqualified<T>>)
constexpr auto member_object(T &&object) noexcept(noexcept(object.get())) -> decltype(object.get()) {
    return object.get();
}
template <typename C, typename T>
    requires(!member_class_object<C, T> && !invoke_unwraps<unqualified<T>>)
constexpr auto member_object(T &&object) noexcept(noexcept(*static_cast<T &&>(object)))
    -> decltype(*static_cast<T &&>(object)) {
    return *static_cast<T &&>(object);
}

template <typename T> inline constexpr bool is_member_pointer_type = false;
template <typename T, typename C> inline constexpr bool is_member_pointer_type<T C::*> = true;

template <typename F, typename... Args>
    requires(!is_member_pointer_type<unqualified<F>>)
constexpr auto invoke(F &&f, Args &&...args) noexcept(noexcept(static_cast<F &&>(f)(static_cast<Args &&>(args)...)))
    -> decltype(static_cast<F &&>(f)(static_cast<Args &&>(args)...)) {
    return static_cast<F &&>(f)(static_cast<Args &&>(args)...);
}

template <typename M, typename C, typename T, typename... Args>
    requires is_function<M>::value
constexpr auto invoke(M C::*member, T &&object, Args &&...args) noexcept(
    noexcept((__etl::member_object<C>(static_cast<T &&>(object)).*member)(static_cast<Args &&>(args)...)))
    -> decltype((__etl::member_object<C>(static_cast<T &&>(object)).*member)(static_cast<Args &&>(args)...)) {
    return (__etl::member_object<C>(static_cast<T &&>(object)).*member)(static_cast<Args &&>(args)...);
}

template <typename M, typename C, typename T>
    requires(!is_function<M>::value)
constexpr auto invoke(M C::*member, T &&object) noexcept(noexcept(__etl::member_object<C>(static_cast<T &&>(object))))
    -> decltype(__etl::member_object<C>(static_cast<T &&>(object)).*member) {
    return __etl::member_object<C>(static_cast<T &&>(object)).*member;
}
} // namespace __etl
} // namespace std
