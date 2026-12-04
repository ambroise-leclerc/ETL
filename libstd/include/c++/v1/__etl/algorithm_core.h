/// @file __etl/algorithm_core.h
/// @brief Hidden kernels shared by the std and ranges algorithms.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../initializer_list"
#include "../utility"
#include "algorithm_results.h"
#include "invoke.h"
#include "iterator_concepts.h"
#include "iterator_move.h"
#include "iterator_operations.h"
#include "ranges_function_objects.h"
#include "ranges_view.h"

namespace std {
namespace __etl {

// The kernels are written once; these policies give the iterator operations of each of the two libraries
struct classic_ops {
    template <typename I> using value = typename iterator_traits<I>::value_type;
    template <typename I> using difference = typename iterator_traits<I>::difference_type;
    template <typename I, typename Tag>
    static constexpr bool models = is_base_of_v<Tag, typename iterator_traits<I>::iterator_category>;
    template <typename I> static constexpr bool forward = models<I, forward_iterator_tag>;
    template <typename I> static constexpr bool bidirectional = models<I, bidirectional_iterator_tag>;
    template <typename I> static constexpr bool random_access = models<I, random_access_iterator_tag>;

    // A proxy iterator returns a value, which std::move would leave dangling
    template <typename I> static constexpr decltype(auto) move(const I &i) {
        if constexpr (is_reference_v<decltype(*i)>)
            return std::move(*i);
        else
            return *i;
    }
    // [alg.swap]
    // NOLINTNEXTLINE(bugprone-exception-escape): throws what the swap of the elements throws
    template <typename I1, typename I2> static constexpr void swap(const I1 &a, const I2 &b) {
        using std::swap;
        swap(*a, *b);
    }
    template <typename I> static constexpr difference<I> distance(I first, I last) { return std::distance(first, last); }
    template <typename I> static constexpr void advance(I &i, difference<I> n) { std::advance(i, n); }
};

struct range_ops {
    template <typename I> using value = iter_value_t<I>;
    template <typename I> using difference = iter_difference_t<I>;
    template <typename I> static constexpr bool forward = forward_iterator<I>;
    template <typename I> static constexpr bool bidirectional = bidirectional_iterator<I>;
    template <typename I> static constexpr bool random_access = random_access_iterator<I>;

    template <typename I> static constexpr decltype(auto) move(const I &i) { return ranges::iter_move(i); }
    template <typename I1, typename I2> static constexpr void swap(const I1 &a, const I2 &b) { ranges::iter_swap(a, b); }
    template <typename I> static constexpr difference<I> distance(I first, I last) {
        return ranges::distance(std::move(first), std::move(last));
    }
    template <typename I> static constexpr void advance(I &i, difference<I> n) { ranges::advance(i, n); }
};

// The default predicates of the classic algorithms
struct equal_operator {
    template <typename T, typename U> constexpr bool operator()(T &&t, U &&u) const {
        return std::forward<T>(t) == std::forward<U>(u);
    }
};
struct less_operator {
    template <typename T, typename U> constexpr bool operator()(T &&t, U &&u) const {
        return std::forward<T>(t) < std::forward<U>(u);
    }
};

// Predicates composed with the projections, over the objects of the caller
template <typename Pred, typename Proj> struct projected_unary {
    Pred &pred;
    Proj &proj;
    template <typename T> constexpr decltype(auto) operator()(T &&t) const {
        return __etl::invoke(pred, __etl::invoke(proj, std::forward<T>(t)));
    }
};
template <typename Pred, typename Proj1, typename Proj2> struct projected_binary {
    Pred &pred;
    Proj1 &proj1;
    Proj2 &proj2;
    template <typename T, typename U> constexpr decltype(auto) operator()(T &&t, U &&u) const {
        return __etl::invoke(pred, __etl::invoke(proj1, std::forward<T>(t)), __etl::invoke(proj2, std::forward<U>(u)));
    }
};
template <typename Pred, typename Proj1, typename Proj2>
projected_binary(Pred &, Proj1 &, Proj2 &) -> projected_binary<Pred, Proj1, Proj2>;
template <typename Pred, typename Proj> projected_unary(Pred &, Proj &) -> projected_unary<Pred, Proj>;
// comp(proj(a), proj(b))
template <typename Comp, typename Proj> constexpr auto projected_order(Comp &comp, Proj &proj) {
    return projected_binary<Comp, Proj, Proj>{comp, proj, proj};
}
template <typename Pred> struct negated {
    Pred &pred;
    template <typename... Args> constexpr bool operator()(Args &&...args) const {
        return !__etl::invoke(pred, std::forward<Args>(args)...);
    }
};
template <typename Pred> negated(Pred &) -> negated<Pred>;
// proj(x) == value
template <typename T, typename Proj> struct equals_value {
    const T &value;
    Proj &proj;
    template <typename U> constexpr bool operator()(U &&u) const { return __etl::invoke(proj, std::forward<U>(u)) == value; }
};
template <typename T, typename Proj> equals_value(const T &, Proj &) -> equals_value<T, Proj>;

template <typename I, typename S, typename Pred> constexpr I find_first(I first, S last, Pred &pred) {
    for (; first != last; ++first)
        if (__etl::invoke(pred, *first))
            break;
    return first;
}

// The first occurrence of [pattern, pattern_end) in [first, last), or the empty range at the end
template <typename I, typename S, typename P, typename PS, typename Pred = equal_operator>
constexpr ranges::subrange<I> search_pattern(I first, S last, P pattern, PS pattern_end, Pred pred = {}) {
    if (pattern == pattern_end)
        return {first, first};
    for (;; ++first) {
        auto it = first;
        for (auto p = pattern;; ++it, static_cast<void>(++p)) {
            if (p == pattern_end)
                return {first, it};
            if (it == last)
                return {it, it};
            if (!pred(*it, *p))
                break;
        }
    }
}

// The first element of the partitioned range [first, first + n) for which pred is false
template <typename Ops, typename I, typename Pred>
constexpr I partition_point_n(I first, typename Ops::template difference<I> n, Pred pred) {
    while (n > 0) {
        const auto half = n / 2;
        I middle = first;
        Ops::advance(middle, half);
        if (pred(*middle)) {
            first = ++middle;
            n -= half + 1;
        } else {
            n = half;
        }
    }
    return first;
}
template <typename Ops, typename I, typename T, typename Comp>
constexpr I lower_bound_n(I first, typename Ops::template difference<I> n, const T &value, Comp &comp) {
    return __etl::partition_point_n<Ops>(std::move(first), n, [&](auto &&e) -> bool { return comp(e, value); });
}
template <typename Ops, typename I, typename T, typename Comp>
constexpr I upper_bound_n(I first, typename Ops::template difference<I> n, const T &value, Comp &comp) {
    return __etl::partition_point_n<Ops>(std::move(first), n, [&](auto &&e) -> bool { return !comp(value, e); });
}

template <typename I, typename O> constexpr ranges::in_out_result<I, O> swap_forward(I first, I last, O other) {
    for (; first != last; ++first, static_cast<void>(++other))
        classic_ops::swap(first, other);
    return {std::move(first), std::move(other)};
}
} // namespace __etl
} // namespace std
