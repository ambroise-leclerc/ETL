/// @file __etl/algorithm_partitions.h
/// @brief Partitions ([alg.partitions]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_binary.h"
#include "algorithm_modifying.h"

namespace std {

namespace __etl {
template <typename Ops, typename I, typename S, typename Pred>
constexpr ranges::subrange<I> partition_range(I first, S last, Pred pred) {
    if constexpr (Ops::template bidirectional<I>) {
        I end = ranges::next(first, last);
        I back = end;
        // At most n / 2 swaps
        for (;; ++first) {
            for (;; ++first) {
                if (first == back)
                    return {std::move(first), std::move(end)};
                if (!pred(*first))
                    break;
            }
            for (;;) {
                if (first == --back)
                    return {std::move(first), std::move(end)};
                if (pred(*back))
                    break;
            }
            Ops::swap(first, back);
        }
    } else {
        for (; first != last && pred(*first); ++first) {}
        if (first == last)
            return {first, first};
        I i = first;
        for (++i; i != last; ++i)
            if (pred(*i)) {
                Ops::swap(first, i);
                ++first;
            }
        return {std::move(first), std::move(i)};
    }
}
// Without a buffer: halves partitioned then rotated, pred applied once per element. Returns the partition point.
template <typename Ops, typename I, typename Pred>
I stable_partition_n(I first, typename Ops::template difference<I> n, Pred &pred, I &end) {
    if (n == 1) {
        end = first;
        const bool selected = static_cast<bool>(pred(*first));
        ++end;
        return selected ? end : first;
    }
    const auto half = n / 2;
    I middle = first;
    I left = __etl::stable_partition_n<Ops>(first, half, pred, middle);
    I right = __etl::stable_partition_n<Ops>(middle, n - half, pred, end);
    return __etl::rotate_range<Ops>(left, middle, right).begin();
}
template <typename Ops, typename I, typename S, typename Pred>
ranges::subrange<I> stable_partition_range(I first, S last, Pred pred) {
    I end = ranges::next(first, last);
    if (first == end)
        return {first, end};
    I reached = first;
    I point = __etl::stable_partition_n<Ops>(first, Ops::distance(first, end), pred, reached);
    return {std::move(point), std::move(end)};
}
template <typename I, typename S, typename O1, typename O2, typename Pred>
constexpr ranges::in_out_out_result<I, O1, O2> partition_copying(I first, S last, O1 yes, O2 no, Pred pred) {
    for (; first != last; ++first) {
        if (pred(*first)) {
            *yes = *first;
            ++yes;
        } else {
            *no = *first;
            ++no;
        }
    }
    return {std::move(first), std::move(yes), std::move(no)};
}
template <typename I, typename S, typename Pred> constexpr bool partitioned(I first, S last, Pred pred) {
    for (; first != last && pred(*first); ++first) {}
    for (; first != last; ++first)
        if (pred(*first))
            return false;
    return true;
}
} // namespace __etl

template <typename InputIt, typename Pred> constexpr bool is_partitioned(InputIt first, InputIt last, Pred pred) {
    return __etl::partitioned(first, last, [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); });
}
template <typename ForwardIt, typename Pred> constexpr ForwardIt partition(ForwardIt first, ForwardIt last, Pred pred) {
    return __etl::partition_range<__etl::classic_ops>(first, last,
                                                      [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); })
        .begin();
}
template <typename BidirIt, typename Pred> BidirIt stable_partition(BidirIt first, BidirIt last, Pred pred) {
    return __etl::stable_partition_range<__etl::classic_ops>(
               first, last, [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); })
        .begin();
}
template <typename InputIt, typename OutputIt1, typename OutputIt2, typename Pred>
constexpr pair<OutputIt1, OutputIt2> partition_copy(InputIt first, InputIt last, OutputIt1 out_true, OutputIt2 out_false,
                                                    Pred pred) {
    auto result = __etl::partition_copying(first, last, out_true, out_false,
                                           [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); });
    return {result.out1, result.out2};
}
template <typename ForwardIt, typename Pred> constexpr ForwardIt partition_point(ForwardIt first, ForwardIt last, Pred pred) {
    return __etl::partition_point_n<__etl::classic_ops>(first, std::distance(first, last),
                                                        [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); });
}

namespace __etl {
struct is_partitioned_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr bool operator()(I first, S last, Pred pred, Proj proj = {}) const {
        return __etl::partitioned(std::move(first), std::move(last), projected_unary{pred, proj});
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr bool operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct partition_fn {
    template <permutable I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr ranges::subrange<I> operator()(I first, S last, Pred pred, Proj proj = {}) const {
        return __etl::partition_range<range_ops>(std::move(first), std::move(last), projected_unary{pred, proj});
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires permutable<ranges::iterator_t<R>>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct stable_partition_fn {
    template <bidirectional_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
        requires permutable<I>
    ranges::subrange<I> operator()(I first, S last, Pred pred, Proj proj = {}) const {
        return __etl::stable_partition_range<range_ops>(std::move(first), std::move(last), projected_unary{pred, proj});
    }
    template <ranges::bidirectional_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires permutable<ranges::iterator_t<R>>
    ranges::borrowed_subrange_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct partition_copy_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O1, weakly_incrementable O2, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
        requires indirectly_copyable<I, O1> && indirectly_copyable<I, O2>
    constexpr ranges::in_out_out_result<I, O1, O2> operator()(I first, S last, O1 out_true, O2 out_false, Pred pred,
                                                              Proj proj = {}) const {
        return __etl::partition_copying(std::move(first), std::move(last), std::move(out_true), std::move(out_false),
                                        projected_unary{pred, proj});
    }
    template <ranges::input_range R, weakly_incrementable O1, weakly_incrementable O2, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires indirectly_copyable<ranges::iterator_t<R>, O1> && indirectly_copyable<ranges::iterator_t<R>, O2>
    constexpr ranges::in_out_out_result<ranges::borrowed_iterator_t<R>, O1, O2> operator()(R &&r, O1 out_true, O2 out_false,
                                                                                           Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(out_true), std::move(out_false), std::move(pred),
                       std::move(proj));
    }
};
struct partition_point_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr I operator()(I first, S last, Pred pred, Proj proj = {}) const {
        const auto n = ranges::distance(first, last);
        return __etl::partition_point_n<range_ops>(std::move(first), n, projected_unary{pred, proj});
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::is_partitioned_fn is_partitioned{};
inline constexpr __etl::partition_fn partition{};
inline constexpr __etl::stable_partition_fn stable_partition{};
template <typename I, typename O1, typename O2> using partition_copy_result = in_out_out_result<I, O1, O2>;
inline constexpr __etl::partition_copy_fn partition_copy{};
inline constexpr __etl::partition_point_fn partition_point{};
} // namespace ranges

} // namespace std
