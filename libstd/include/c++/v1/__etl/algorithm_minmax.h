/// @file __etl/algorithm_minmax.h
/// @brief Minimum, maximum and clamp ([alg.min.max], [alg.clamp]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_core.h"

namespace std {

namespace __etl {
// The first largest element for less; max_element and min_element differ by the argument order
template <typename I, typename S, typename Comp> constexpr I max_in(I first, S last, Comp comp) {
    if (first == last)
        return first;
    I largest = first;
    for (++first; first != last; ++first)
        if (comp(*largest, *first))
            largest = first;
    return largest;
}
template <typename I, typename S, typename Comp> constexpr I min_in(I first, S last, Comp comp) {
    return __etl::max_in(std::move(first), std::move(last), [&](auto &&a, auto &&b) -> bool { return comp(b, a); });
}
// The first smallest and the last largest, with at most 3n/2 comparisons
template <typename I, typename S, typename Comp> constexpr ranges::min_max_result<I> minmax_in(I first, S last, Comp comp) {
    ranges::min_max_result<I> result{first, first};
    if (first == last || ++first == last)
        return result;
    if (comp(*first, *result.min))
        result.min = first;
    else
        result.max = first;
    while (++first != last) {
        I i = first;
        if (++first == last) {
            if (comp(*i, *result.min))
                result.min = i;
            else if (!comp(*i, *result.max))
                result.max = i;
            break;
        }
        if (comp(*first, *i)) {
            if (comp(*first, *result.min))
                result.min = first;
            if (!comp(*i, *result.max))
                result.max = i;
        } else {
            if (comp(*i, *result.min))
                result.min = i;
            if (!comp(*first, *result.max))
                result.max = first;
        }
    }
    return result;
}
// The same over the values of a single pass range
template <typename T, typename I, typename S, typename Comp>
constexpr ranges::min_max_result<T> minmax_values(I first, S last, Comp comp) {
    ranges::min_max_result<T> result{T(*first), T(*first)};
    while (++first != last) {
        T value(*first);
        if (comp(value, result.min))
            result.min = std::move(value);
        else if (!comp(value, result.max))
            result.max = std::move(value);
    }
    return result;
}
} // namespace __etl

template <typename ForwardIt, typename Compare> constexpr ForwardIt max_element(ForwardIt first, ForwardIt last, Compare comp) {
    return __etl::max_in(first, last, [&](auto &&a, auto &&b) -> bool { return comp(a, b); });
}
template <typename ForwardIt> constexpr ForwardIt max_element(ForwardIt first, ForwardIt last) {
    return __etl::max_in(first, last, __etl::less_operator{});
}
template <typename ForwardIt, typename Compare> constexpr ForwardIt min_element(ForwardIt first, ForwardIt last, Compare comp) {
    return __etl::min_in(first, last, [&](auto &&a, auto &&b) -> bool { return comp(a, b); });
}
template <typename ForwardIt> constexpr ForwardIt min_element(ForwardIt first, ForwardIt last) {
    return __etl::min_in(first, last, __etl::less_operator{});
}
template <typename ForwardIt, typename Compare>
constexpr pair<ForwardIt, ForwardIt> minmax_element(ForwardIt first, ForwardIt last, Compare comp) {
    auto result = __etl::minmax_in(first, last, [&](auto &&a, auto &&b) -> bool { return comp(a, b); });
    return {result.min, result.max};
}
template <typename ForwardIt> constexpr pair<ForwardIt, ForwardIt> minmax_element(ForwardIt first, ForwardIt last) {
    return std::minmax_element(first, last, __etl::less_operator{});
}

template <typename T> constexpr const T &max(const T &a, const T &b) { return (a < b) ? b : a; }
template <typename T, typename Compare> constexpr const T &max(const T &a, const T &b, Compare comp) {
    return comp(a, b) ? b : a;
}
template <typename T> constexpr T max(initializer_list<T> values) { return *std::max_element(values.begin(), values.end()); }
template <typename T, typename Compare> constexpr T max(initializer_list<T> values, Compare comp) {
    return *std::max_element(values.begin(), values.end(), comp);
}
template <typename T> constexpr const T &min(const T &a, const T &b) { return (b < a) ? b : a; }
template <typename T, typename Compare> constexpr const T &min(const T &a, const T &b, Compare comp) {
    return comp(b, a) ? b : a;
}
template <typename T> constexpr T min(initializer_list<T> values) { return *std::min_element(values.begin(), values.end()); }
template <typename T, typename Compare> constexpr T min(initializer_list<T> values, Compare comp) {
    return *std::min_element(values.begin(), values.end(), comp);
}
template <typename T> constexpr pair<const T &, const T &> minmax(const T &a, const T &b) {
    return (b < a) ? pair<const T &, const T &>(b, a) : pair<const T &, const T &>(a, b);
}
template <typename T, typename Compare> constexpr pair<const T &, const T &> minmax(const T &a, const T &b, Compare comp) {
    return comp(b, a) ? pair<const T &, const T &>(b, a) : pair<const T &, const T &>(a, b);
}
template <typename T, typename Compare> constexpr pair<T, T> minmax(initializer_list<T> values, Compare comp) {
    auto result = std::minmax_element(values.begin(), values.end(), comp);
    return {*result.first, *result.second};
}
template <typename T> constexpr pair<T, T> minmax(initializer_list<T> values) {
    return std::minmax(values, __etl::less_operator{});
}
template <typename T, typename Compare> constexpr const T &clamp(const T &value, const T &low, const T &high, Compare comp) {
    return comp(value, low) ? low : comp(high, value) ? high : value;
}
template <typename T> constexpr const T &clamp(const T &value, const T &low, const T &high) {
    return std::clamp(value, low, high, __etl::less_operator{});
}

namespace __etl {
struct min_element_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_strict_weak_order<projected<I, Proj>> Comp = ranges::less>
    constexpr I operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        return __etl::min_in(std::move(first), std::move(last), projected_order(comp, proj));
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct max_element_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_strict_weak_order<projected<I, Proj>> Comp = ranges::less>
    constexpr I operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        return __etl::max_in(std::move(first), std::move(last), projected_order(comp, proj));
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct minmax_element_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_strict_weak_order<projected<I, Proj>> Comp = ranges::less>
    constexpr ranges::min_max_result<I> operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        return __etl::minmax_in(std::move(first), std::move(last), projected_order(comp, proj));
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::min_max_result<ranges::borrowed_iterator_t<R>> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};

// min and max differ by the order of the comparison arguments
template <bool Max> struct extremum_fn {
    template <typename T, typename Proj = identity, indirect_strict_weak_order<projected<const T *, Proj>> Comp = ranges::less>
    constexpr const T &operator()(const T &a, const T &b, Comp comp = {}, Proj proj = {}) const {
        if constexpr (Max)
            return __etl::invoke(comp, __etl::invoke(proj, a), __etl::invoke(proj, b)) ? b : a;
        else
            return __etl::invoke(comp, __etl::invoke(proj, b), __etl::invoke(proj, a)) ? b : a;
    }
    template <copyable T, typename Proj = identity, indirect_strict_weak_order<projected<const T *, Proj>> Comp = ranges::less>
    constexpr T operator()(initializer_list<T> values, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::subrange(values.begin(), values.end()), std::move(comp), std::move(proj));
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
        requires indirectly_copyable_storable<ranges::iterator_t<R>, ranges::range_value_t<R> *>
    constexpr ranges::range_value_t<R> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        auto first = ranges::begin(r);
        auto last = ranges::end(r);
        ranges::range_value_t<R> result(*first);
        auto order = projected_order(comp, proj);
        while (++first != last) {
            ranges::range_value_t<R> value(*first);
            if (Max ? order(result, value) : order(value, result))
                result = std::move(value);
        }
        return result;
    }
};
struct minmax_fn {
    template <typename T, typename Proj = identity, indirect_strict_weak_order<projected<const T *, Proj>> Comp = ranges::less>
    constexpr ranges::min_max_result<const T &> operator()(const T &a, const T &b, Comp comp = {}, Proj proj = {}) const {
        if (__etl::invoke(comp, __etl::invoke(proj, b), __etl::invoke(proj, a)))
            return {b, a};
        return {a, b};
    }
    template <copyable T, typename Proj = identity, indirect_strict_weak_order<projected<const T *, Proj>> Comp = ranges::less>
    constexpr ranges::min_max_result<T> operator()(initializer_list<T> values, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::subrange(values.begin(), values.end()), std::move(comp), std::move(proj));
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
        requires indirectly_copyable_storable<ranges::iterator_t<R>, ranges::range_value_t<R> *>
    constexpr ranges::min_max_result<ranges::range_value_t<R>> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        using T = ranges::range_value_t<R>;
        if constexpr (ranges::forward_range<R>) {
            auto result = __etl::minmax_in(ranges::begin(r), ranges::end(r), projected_order(comp, proj));
            return {T(*result.min), T(*result.max)};
        } else {
            return __etl::minmax_values<T>(ranges::begin(r), ranges::end(r), projected_order(comp, proj));
        }
    }
};
struct clamp_fn {
    template <typename T, typename Proj = identity, indirect_strict_weak_order<projected<const T *, Proj>> Comp = ranges::less>
    constexpr const T &operator()(const T &value, const T &low, const T &high, Comp comp = {}, Proj proj = {}) const {
        auto &&projected_value = __etl::invoke(proj, value);
        if (__etl::invoke(comp, projected_value, __etl::invoke(proj, low)))
            return low;
        if (__etl::invoke(comp, __etl::invoke(proj, high), projected_value))
            return high;
        return value;
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::extremum_fn<false> min{};
inline constexpr __etl::extremum_fn<true> max{};
template <typename T> using minmax_result = min_max_result<T>;
inline constexpr __etl::minmax_fn minmax{};
inline constexpr __etl::min_element_fn min_element{};
inline constexpr __etl::max_element_fn max_element{};
template <typename I> using minmax_element_result = min_max_result<I>;
inline constexpr __etl::minmax_element_fn minmax_element{};
inline constexpr __etl::clamp_fn clamp{};
} // namespace ranges

} // namespace std
