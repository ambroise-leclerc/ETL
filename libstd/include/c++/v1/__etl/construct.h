/// @file __etl/construct.h
/// @brief construct_at and destroy ([specialized.construct], [specialized.destroy]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../new"
#include "../utility"

namespace std {

namespace __etl {
template <typename T> constexpr void *voidify(T &object) noexcept {
    return const_cast<void *>(static_cast<const volatile void *>(__builtin_addressof(object)));
}
} // namespace __etl

template <typename T, typename... Args>
    requires requires { ::new (static_cast<void *>(nullptr)) T(std::declval<Args>()...); }
constexpr T *construct_at(T *location,
                          Args &&...args) noexcept(noexcept(::new (static_cast<void *>(nullptr)) T(std::declval<Args>()...))) {
    if constexpr (is_array_v<T>) {
        // An array can only be value-initialized (LWG 3436): new T[1] yields the T* to return
        static_assert(sizeof...(Args) == 0, "construct_at takes no argument for an array");
        return ::new (__etl::voidify(*location)) T[1]();
    } else {
        return ::new (__etl::voidify(*location)) T(std::forward<Args>(args)...);
    }
}

template <typename T> constexpr void destroy_at(T *location) {
    if constexpr (is_array_v<T>) {
        for (auto &element : *location)
            std::destroy_at(__builtin_addressof(element));
    } else {
        location->~T();
    }
}

template <typename ForwardIt> constexpr void destroy(ForwardIt first, ForwardIt last) {
    for (; first != last; ++first)
        std::destroy_at(__builtin_addressof(*first));
}

template <typename ForwardIt, typename Size> constexpr ForwardIt destroy_n(ForwardIt first, Size n) {
    for (; n > 0; static_cast<void>(++first), --n)
        std::destroy_at(__builtin_addressof(*first));
    return first;
}

namespace __etl {
struct construct_at_fn {
    template <typename T, typename... Args>
        requires requires { ::new (static_cast<void *>(nullptr)) T(std::declval<Args>()...); }
    constexpr T *operator()(T *location, Args &&...args) const
        noexcept(noexcept(std::construct_at(location, std::declval<Args>()...))) {
        return std::construct_at(location, std::forward<Args>(args)...);
    }
};
struct destroy_at_fn {
    template <typename T>
        requires is_nothrow_destructible_v<T>
    constexpr void operator()(T *location) const noexcept {
        std::destroy_at(location);
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::construct_at_fn construct_at{};
inline constexpr __etl::destroy_at_fn destroy_at{};
} // namespace ranges

} // namespace std
