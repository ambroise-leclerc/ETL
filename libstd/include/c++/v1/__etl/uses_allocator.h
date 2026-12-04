/// @file __etl/uses_allocator.h
/// @brief allocator_arg_t and uses_allocator ([allocator.tag], [allocator.uses]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../type_traits"
#include "../utility"

namespace std {

struct allocator_arg_t {
    explicit allocator_arg_t() = default;
};
inline constexpr allocator_arg_t allocator_arg{};

namespace __etl {
template <typename T, typename Alloc> inline constexpr bool uses_allocator_impl = false;
template <typename T, typename Alloc>
    requires requires { typename T::allocator_type; }
inline constexpr bool uses_allocator_impl<T, Alloc> = is_convertible_v<Alloc, typename T::allocator_type>;
} // namespace __etl

template <typename T, typename Alloc> struct uses_allocator : bool_constant<__etl::uses_allocator_impl<T, Alloc>> {};
template <typename T, typename Alloc> inline constexpr bool uses_allocator_v = uses_allocator<T, Alloc>::value;

} // namespace std
