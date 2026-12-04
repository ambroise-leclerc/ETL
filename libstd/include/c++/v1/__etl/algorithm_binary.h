/// @file __etl/algorithm_binary.h
/// @brief Binary searches on partitioned sequences ([alg.binary.search]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_sequence.h"

namespace std {

// [lower.bound]
template <typename ForwardIt, typename T, typename Compare>
constexpr ForwardIt lower_bound(ForwardIt first, ForwardIt last, const T &value, Compare comp) {
    return __etl::lower_bound_n<__etl::classic_ops>(first, std::distance(first, last), value, comp);
}
template <typename ForwardIt, typename T> constexpr ForwardIt lower_bound(ForwardIt first, ForwardIt last, const T &value) {
    return std::lower_bound(first, last, value, __etl::less_operator{});
}
// [upper.bound]
template <typename ForwardIt, typename T, typename Compare>
constexpr ForwardIt upper_bound(ForwardIt first, ForwardIt last, const T &value, Compare comp) {
    return __etl::upper_bound_n<__etl::classic_ops>(first, std::distance(first, last), value, comp);
}
template <typename ForwardIt, typename T> constexpr ForwardIt upper_bound(ForwardIt first, ForwardIt last, const T &value) {
    return std::upper_bound(first, last, value, __etl::less_operator{});
}
// [equal.range]
template <typename ForwardIt, typename T, typename Compare>
constexpr pair<ForwardIt, ForwardIt> equal_range(ForwardIt first, ForwardIt last, const T &value, Compare comp) {
    ForwardIt lower = std::lower_bound(first, last, value, comp);
    return {lower, std::upper_bound(lower, last, value, comp)};
}
template <typename ForwardIt, typename T>
constexpr pair<ForwardIt, ForwardIt> equal_range(ForwardIt first, ForwardIt last, const T &value) {
    return std::equal_range(first, last, value, __etl::less_operator{});
}
// [binary.search]
template <typename ForwardIt, typename T, typename Compare>
constexpr bool binary_search(ForwardIt first, ForwardIt last, const T &value, Compare comp) {
    first = std::lower_bound(first, last, value, comp);
    return first != last && !comp(value, *first);
}
template <typename ForwardIt, typename T> constexpr bool binary_search(ForwardIt first, ForwardIt last, const T &value) {
    return std::binary_search(first, last, value, __etl::less_operator{});
}

namespace __etl {
struct lower_bound_fn {
    template <forward_iterator I, sentinel_for<I> S, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<I, Proj>> Comp = ranges::less>
    constexpr I operator()(I first, S last, const T &value, Comp comp = {}, Proj proj = {}) const {
        const auto n = ranges::distance(first, last);
        return __etl::partition_point_n<range_ops>(std::move(first), n, [&](auto &&e) -> bool {
            return __etl::invoke(comp, __etl::invoke(proj, std::forward<decltype(e)>(e)), value);
        });
    }
    template <ranges::forward_range R, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, const T &value, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(comp), std::move(proj));
    }
};
struct upper_bound_fn {
    template <forward_iterator I, sentinel_for<I> S, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<I, Proj>> Comp = ranges::less>
    constexpr I operator()(I first, S last, const T &value, Comp comp = {}, Proj proj = {}) const {
        const auto n = ranges::distance(first, last);
        return __etl::partition_point_n<range_ops>(std::move(first), n, [&](auto &&e) -> bool {
            return !__etl::invoke(comp, value, __etl::invoke(proj, std::forward<decltype(e)>(e)));
        });
    }
    template <ranges::forward_range R, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, const T &value, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(comp), std::move(proj));
    }
};
struct equal_range_fn {
    template <forward_iterator I, sentinel_for<I> S, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<I, Proj>> Comp = ranges::less>
    constexpr ranges::subrange<I> operator()(I first, S last, const T &value, Comp comp = {}, Proj proj = {}) const {
        I lower = lower_bound_fn{}(std::move(first), last, value, comp, proj);
        I upper = upper_bound_fn{}(lower, std::move(last), value, comp, proj);
        return {std::move(lower), std::move(upper)};
    }
    template <ranges::forward_range R, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, const T &value, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(comp), std::move(proj));
    }
};
struct binary_search_fn {
    template <forward_iterator I, sentinel_for<I> S, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<I, Proj>> Comp = ranges::less>
    constexpr bool operator()(I first, S last, const T &value, Comp comp = {}, Proj proj = {}) const {
        I found = lower_bound_fn{}(std::move(first), last, value, comp, proj);
        return found != last && !__etl::invoke(comp, value, __etl::invoke(proj, *found));
    }
    template <ranges::forward_range R, typename T, typename Proj = identity,
              indirect_strict_weak_order<const T *, projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr bool operator()(R &&r, const T &value, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(comp), std::move(proj));
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::lower_bound_fn lower_bound{};
inline constexpr __etl::upper_bound_fn upper_bound{};
inline constexpr __etl::equal_range_fn equal_range{};
inline constexpr __etl::binary_search_fn binary_search{};
} // namespace ranges

} // namespace std
