/// @file __etl/functional.h
/// @brief std::invoke and std::invoke_r ([func.invoke]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../type_traits"
#include "../utility"
#include "invoke.h"

namespace std {

template <typename F, typename... Args>
constexpr invoke_result_t<F, Args...> invoke(F &&f, Args &&...args) noexcept(is_nothrow_invocable_v<F, Args...>) {
    return __etl::invoke(std::forward<F>(f), std::forward<Args>(args)...);
}

template <typename R, typename F, typename... Args>
    requires is_invocable_r_v<R, F, Args...>
constexpr R invoke_r(F &&f, Args &&...args) noexcept(is_nothrow_invocable_r_v<R, F, Args...>) {
    if constexpr (is_void_v<R>) {
        static_cast<void>(__etl::invoke(std::forward<F>(f), std::forward<Args>(args)...));
    } else {
        return __etl::invoke(std::forward<F>(f), std::forward<Args>(args)...);
    }
}

} // namespace std
