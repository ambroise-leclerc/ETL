/// @file __etl/default_delete.h
/// @brief Default destruction policy of unique_ptr ([unique.ptr.dltr]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../cstddef"
#include "../type_traits"

namespace std {

template <typename T> struct default_delete {
    constexpr default_delete() noexcept = default;

    template <typename U>
        requires is_convertible_v<U *, T *>
    constexpr default_delete(const default_delete<U> &) noexcept {}

    constexpr void operator()(T *pointer) const {
        static_assert(!is_void_v<T>, "deletion of a pointer to void");
        static_assert(sizeof(T) > 0, "deletion of a pointer to an incomplete type");
        delete pointer;
    }
};

template <typename T> struct default_delete<T[]> {
    constexpr default_delete() noexcept = default;

    template <typename U>
        requires is_convertible_v<U (*)[], T (*)[]>
    constexpr default_delete(const default_delete<U[]> &) noexcept {}

    template <typename U>
        requires is_convertible_v<U (*)[], T (*)[]>
    constexpr void operator()(U *pointer) const {
        static_assert(sizeof(U) > 0, "deletion of a pointer to an incomplete type");
        delete[] pointer;
    }
};

} // namespace std
