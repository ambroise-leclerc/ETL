/// @file __etl/functional_reference_wrapper.h
/// @brief reference_wrapper, ref and cref ([refwrap]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "functional.h"

namespace std {

template <typename T> class reference_wrapper;

namespace __etl {
// FUN of [refwrap.const]: only an lvalue binds
template <typename T> void refwrap_bind(type_identity_t<T> &) noexcept;
template <typename T> void refwrap_bind(type_identity_t<T> &&) = delete;
} // namespace __etl

template <typename T> class reference_wrapper {
public:
    using type = T;

    template <typename U>
        requires(!is_same_v<remove_cvref_t<U>, reference_wrapper> && requires { __etl::refwrap_bind<T>(std::declval<U>()); })
    constexpr reference_wrapper(U &&u) noexcept(noexcept(__etl::refwrap_bind<T>(std::declval<U>()))) {
        T &reference = std::forward<U>(u);
        data_ = __builtin_addressof(reference);
    }
    constexpr reference_wrapper(const reference_wrapper &) noexcept = default;
    constexpr reference_wrapper &operator=(const reference_wrapper &) noexcept = default;

    constexpr operator T &() const noexcept { return *data_; }
    constexpr T &get() const noexcept { return *data_; }

    template <typename... Args>
    constexpr invoke_result_t<T &, Args...> operator()(Args &&...args) const noexcept(is_nothrow_invocable_v<T &, Args...>) {
        return __etl::invoke(get(), std::forward<Args>(args)...);
    }

private:
    T *data_ = nullptr;
};

template <typename T> reference_wrapper(T &) -> reference_wrapper<T>;

template <typename T> constexpr reference_wrapper<T> ref(T &value) noexcept { return reference_wrapper<T>(value); }
template <typename T> constexpr reference_wrapper<T> ref(reference_wrapper<T> value) noexcept { return value; }
template <typename T> void ref(const T &&) = delete;

template <typename T> constexpr reference_wrapper<const T> cref(const T &value) noexcept {
    return reference_wrapper<const T>(value);
}
template <typename T> constexpr reference_wrapper<const T> cref(reference_wrapper<T> value) noexcept {
    return reference_wrapper<const T>(value.get());
}
template <typename T> void cref(const T &&) = delete;

} // namespace std
