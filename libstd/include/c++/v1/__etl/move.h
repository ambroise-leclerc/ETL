#pragma once

// std::move, std::forward and std::declval, needed by the traits themselves

#include "traits_add.h"

namespace std {

template <typename T> [[nodiscard]] constexpr typename remove_reference<T>::type &&move(T &&arg) noexcept {
    return static_cast<typename remove_reference<T>::type &&>(arg);
}

template <typename T> [[nodiscard]] constexpr T &&forward(typename remove_reference<T>::type &arg) noexcept {
    return static_cast<T &&>(arg);
}

template <typename T> [[nodiscard]] constexpr T &&forward(typename remove_reference<T>::type &&arg) noexcept {
    static_assert(!is_lvalue_reference<T>::value, "std::forward must not turn an rvalue into an lvalue");
    return static_cast<T &&>(arg);
}

namespace __etl {
template <typename T> struct declval {
    static constexpr bool never_use = false;
    static typename std::add_rvalue_reference<T>::type ret();
};
} // namespace __etl

template <typename T> typename add_rvalue_reference<T>::type declval() noexcept {
    static_assert(__etl::declval<T>::never_use, "std::declval() must not be evaluated");
    return __etl::declval<T>::ret();
}

} // namespace std
