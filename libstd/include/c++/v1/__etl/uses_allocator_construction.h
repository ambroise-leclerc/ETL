/// @file __etl/uses_allocator_construction.h
/// @brief Uses-allocator construction ([allocator.uses.construction]). Included at the end of <tuple>.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../tuple"
#include "construct.h"

namespace std {

namespace __etl {
template <typename T> inline constexpr bool is_pair = false;
template <typename T1, typename T2> inline constexpr bool is_pair<std::pair<T1, T2>> = true;
template <typename T>
concept pair_type = is_pair<remove_cv_t<T>>;
template <typename A, typename B> void as_pair(const std::pair<A, B> &);
template <typename U>
concept converts_to_pair_base = requires(U &&u) { __etl::as_pair(u); };
} // namespace __etl

template <typename T, typename Alloc, typename... Args>
    requires(!__etl::pair_type<T>)
constexpr auto uses_allocator_construction_args(const Alloc &alloc, Args &&...args) noexcept {
    if constexpr (!uses_allocator_v<remove_cv_t<T>, Alloc> && is_constructible_v<T, Args...>) {
        return std::forward_as_tuple(std::forward<Args>(args)...);
    } else if constexpr (uses_allocator_v<remove_cv_t<T>, Alloc> &&
                         is_constructible_v<T, allocator_arg_t, const Alloc &, Args...>) {
        return tuple<allocator_arg_t, const Alloc &, Args &&...>(allocator_arg, alloc, std::forward<Args>(args)...);
    } else {
        static_assert(uses_allocator_v<remove_cv_t<T>, Alloc> && is_constructible_v<T, Args..., const Alloc &>,
                      "uses-allocator construction is not possible");
        return std::forward_as_tuple(std::forward<Args>(args)..., alloc);
    }
}

// The pair overloads call each other: declare them all first
template <__etl::pair_type T, typename Alloc, typename Tuple1, typename Tuple2>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, piecewise_construct_t, Tuple1 &&x, Tuple2 &&y) noexcept;
template <__etl::pair_type T, typename Alloc> constexpr auto uses_allocator_construction_args(const Alloc &alloc) noexcept;
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, U &&u, V &&v) noexcept;
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, pair<U, V> &p) noexcept;
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, const pair<U, V> &p) noexcept;
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, pair<U, V> &&p) noexcept;
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, const pair<U, V> &&p) noexcept;
template <__etl::pair_type T, typename Alloc, __etl::pair_like P>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, P &&p) noexcept;
template <__etl::pair_type T, typename Alloc, typename U>
    requires(!__etl::pair_like<U> && !__etl::converts_to_pair_base<U>)
constexpr auto uses_allocator_construction_args(const Alloc &alloc, U &&u) noexcept;

template <__etl::pair_type T, typename Alloc, typename Tuple1, typename Tuple2>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, piecewise_construct_t, Tuple1 &&x, Tuple2 &&y) noexcept {
    using pair_t = remove_cv_t<T>;
    return std::make_tuple(piecewise_construct,
                           std::apply(
                               [&alloc](auto &&...args) {
                                   return std::uses_allocator_construction_args<typename pair_t::first_type>(
                                       alloc, std::forward<decltype(args)>(args)...);
                               },
                               std::forward<Tuple1>(x)),
                           std::apply(
                               [&alloc](auto &&...args) {
                                   return std::uses_allocator_construction_args<typename pair_t::second_type>(
                                       alloc, std::forward<decltype(args)>(args)...);
                               },
                               std::forward<Tuple2>(y)));
}
template <__etl::pair_type T, typename Alloc> constexpr auto uses_allocator_construction_args(const Alloc &alloc) noexcept {
    return std::uses_allocator_construction_args<T>(alloc, piecewise_construct, tuple<>{}, tuple<>{});
}
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, U &&u, V &&v) noexcept {
    return std::uses_allocator_construction_args<T>(alloc, piecewise_construct, std::forward_as_tuple(std::forward<U>(u)),
                                                    std::forward_as_tuple(std::forward<V>(v)));
}
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, pair<U, V> &p) noexcept {
    return std::uses_allocator_construction_args<T>(alloc, piecewise_construct, std::forward_as_tuple(p.first),
                                                    std::forward_as_tuple(p.second));
}
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, const pair<U, V> &p) noexcept {
    return std::uses_allocator_construction_args<T>(alloc, piecewise_construct, std::forward_as_tuple(p.first),
                                                    std::forward_as_tuple(p.second));
}
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, pair<U, V> &&p) noexcept {
    return std::uses_allocator_construction_args<T>(alloc, piecewise_construct, std::forward_as_tuple(std::forward<U>(p.first)),
                                                    std::forward_as_tuple(std::forward<V>(p.second)));
}
template <__etl::pair_type T, typename Alloc, typename U, typename V>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, const pair<U, V> &&p) noexcept {
    return std::uses_allocator_construction_args<T>(alloc, piecewise_construct,
                                                    std::forward_as_tuple(std::forward<const U>(p.first)),
                                                    std::forward_as_tuple(std::forward<const V>(p.second)));
}
template <__etl::pair_type T, typename Alloc, __etl::pair_like P>
constexpr auto uses_allocator_construction_args(const Alloc &alloc, P &&p) noexcept {
    return std::uses_allocator_construction_args<T>(alloc, piecewise_construct,
                                                    std::forward_as_tuple(get<0>(std::forward<P>(p))),
                                                    std::forward_as_tuple(get<1>(std::forward<P>(p))));
}

namespace __etl {
// A source that only converts to the pair: the conversion happens first, then the allocator is used
template <typename Pair, typename Alloc, typename U> struct pair_from_allocator {
    const Alloc &alloc;
    U &u;
    constexpr Pair construct(const Pair &p) const { return std::make_obj_using_allocator<Pair>(alloc, p); }
    constexpr Pair construct(Pair &&p) const { return std::make_obj_using_allocator<Pair>(alloc, std::move(p)); }
    constexpr operator Pair() const { return construct(std::forward<U>(u)); }
};
} // namespace __etl

template <__etl::pair_type T, typename Alloc, typename U>
    requires(!__etl::pair_like<U> && !__etl::converts_to_pair_base<U>)
constexpr auto uses_allocator_construction_args(const Alloc &alloc, U &&u) noexcept {
    return std::make_tuple(__etl::pair_from_allocator<remove_cv_t<T>, Alloc, U>{alloc, u});
}

template <typename T, typename Alloc, typename... Args>
constexpr T make_obj_using_allocator(const Alloc &alloc, Args &&...args) {
    return std::make_from_tuple<T>(std::uses_allocator_construction_args<T>(alloc, std::forward<Args>(args)...));
}

template <typename T, typename Alloc, typename... Args>
constexpr T *uninitialized_construct_using_allocator(T *p, const Alloc &alloc, Args &&...args) {
    return std::apply([p](auto &&...xs) { return std::construct_at(p, std::forward<decltype(xs)>(xs)...); },
                      std::uses_allocator_construction_args<T>(alloc, std::forward<Args>(args)...));
}

} // namespace std
