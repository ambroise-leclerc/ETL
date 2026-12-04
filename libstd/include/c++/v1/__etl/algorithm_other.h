/// @file __etl/algorithm_other.h
/// @brief Folds, lexicographical comparisons and permutation generators.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../compare"
#include "algorithm_minmax.h"
#include "algorithm_modifying.h"

namespace std {

namespace __etl {
template <typename I1, typename S1, typename I2, typename S2, typename Less12, typename Less21>
constexpr bool lexicographical_less(I1 first1, S1 last1, I2 first2, S2 last2, Less12 less12, Less21 less21) {
    for (; first1 != last1 && first2 != last2; ++first1, static_cast<void>(++first2)) {
        if (less12(*first1, *first2))
            return true;
        if (less21(*first2, *first1))
            return false;
    }
    return first1 == last1 && first2 != last2;
}

// The next permutation in the order of comp; false, with the first one, after the last
template <typename Ops, typename I, typename Comp> constexpr bool permute(I first, I last, Comp comp) {
    if (first == last)
        return false;
    I i = last;
    if (first == --i)
        return false;
    for (;;) {
        I next = i;
        if (comp(*--i, *next)) {
            I swap_with = last;
            while (!comp(*i, *--swap_with)) {}
            Ops::swap(i, swap_with);
            __etl::reverse_range<Ops>(next, last);
            return true;
        }
        if (i == first) {
            __etl::reverse_range<Ops>(first, last);
            return false;
        }
    }
}

// [alg.fold]
template <typename F, typename T, typename I, typename U>
concept left_foldable_impl = movable<T> && movable<U> && convertible_to<T, U> && invocable<F &, U, iter_reference_t<I>> &&
                             assignable_from<U &, invoke_result_t<F &, U, iter_reference_t<I>>>;
template <typename F, typename T, typename I>
concept left_foldable =
    copy_constructible<F> && indirectly_readable<I> && invocable<F &, T, iter_reference_t<I>> &&
    convertible_to<invoke_result_t<F &, T, iter_reference_t<I>>, decay_t<invoke_result_t<F &, T, iter_reference_t<I>>>> &&
    left_foldable_impl<F, T, I, decay_t<invoke_result_t<F &, T, iter_reference_t<I>>>>;
template <typename F> struct flipped_fold {
    F f;
    template <typename T, typename U>
        requires invocable<F &, U, T>
    invoke_result_t<F &, U, T> operator()(T &&, U &&);
};
template <typename F, typename T, typename I>
concept right_foldable = left_foldable<flipped_fold<F>, T, I>;

struct fold_left_with_iter_fn {
    template <input_iterator I, sentinel_for<I> S, typename T, left_foldable<T, I> F>
    constexpr auto operator()(I first, S last, T init, F f) const {
        return run<I>(std::move(first), std::move(last), std::move(init), std::move(f));
    }
    template <ranges::input_range R, typename T, left_foldable<T, ranges::iterator_t<R>> F>
    constexpr auto operator()(R &&r, T init, F f) const {
        return run<ranges::borrowed_iterator_t<R>>(ranges::begin(r), ranges::end(r), std::move(init), std::move(f));
    }

private:
    template <typename Returned, typename I, typename S, typename T, typename F>
    static constexpr auto run(I first, S last, T init, F f) {
        using U = decay_t<invoke_result_t<F &, T, iter_reference_t<I>>>;
        using Result = ranges::in_value_result<Returned, U>;
        if (first == last)
            return Result{std::move(first), U(std::move(init))};
        U value = __etl::invoke(f, std::move(init), *first);
        for (++first; first != last; ++first)
            value = __etl::invoke(f, std::move(value), *first);
        return Result{std::move(first), std::move(value)};
    }
};
struct fold_left_fn {
    template <input_iterator I, sentinel_for<I> S, typename T, left_foldable<T, I> F>
    constexpr auto operator()(I first, S last, T init, F f) const {
        return fold_left_with_iter_fn{}(std::move(first), std::move(last), std::move(init), std::move(f)).value;
    }
    template <ranges::input_range R, typename T, left_foldable<T, ranges::iterator_t<R>> F>
    constexpr auto operator()(R &&r, T init, F f) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(init), std::move(f));
    }
};
struct fold_right_fn {
    template <bidirectional_iterator I, sentinel_for<I> S, typename T, right_foldable<T, I> F>
    constexpr auto operator()(I first, S last, T init, F f) const {
        using U = decay_t<invoke_result_t<F &, iter_reference_t<I>, T>>;
        if (first == last)
            return U(std::move(init));
        I tail = ranges::next(first, std::move(last));
        U value = __etl::invoke(f, *--tail, std::move(init));
        while (first != tail)
            value = __etl::invoke(f, *--tail, std::move(value));
        return value;
    }
    template <ranges::bidirectional_range R, typename T, right_foldable<T, ranges::iterator_t<R>> F>
    constexpr auto operator()(R &&r, T init, F f) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(init), std::move(f));
    }
};
} // namespace __etl

// [alg.lex.comparison]
template <typename InputIt1, typename InputIt2, typename Compare>
constexpr bool lexicographical_compare(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, Compare comp) {
    auto less = [&](auto &&a, auto &&b) -> bool { return comp(a, b); };
    return __etl::lexicographical_less(first1, last1, first2, last2, less, less);
}
template <typename InputIt1, typename InputIt2>
constexpr bool lexicographical_compare(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2) {
    return std::lexicographical_compare(first1, last1, first2, last2, __etl::less_operator{});
}
// [alg.three.way]
template <typename InputIt1, typename InputIt2, typename Cmp>
constexpr auto lexicographical_compare_three_way(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, Cmp comp)
    -> decltype(comp(*first1, *first2)) {
    using Order = decltype(comp(*first1, *first2));
    static_assert(is_same_v<Order, strong_ordering> || is_same_v<Order, weak_ordering> || is_same_v<Order, partial_ordering>,
                  "the comparison must return a comparison category type");
    for (; first1 != last1 && first2 != last2; ++first1, static_cast<void>(++first2)) {
        const Order order = comp(*first1, *first2);
        if (order != 0)
            return order;
    }
    return first1 != last1 ? Order::greater : first2 != last2 ? Order::less : Order::equivalent;
}
template <typename InputIt1, typename InputIt2>
constexpr auto lexicographical_compare_three_way(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2) {
    return std::lexicographical_compare_three_way(first1, last1, first2, last2, compare_three_way{});
}
// [alg.permutation.generators]
template <typename BidirIt, typename Compare> constexpr bool next_permutation(BidirIt first, BidirIt last, Compare comp) {
    return __etl::permute<__etl::classic_ops>(first, last, [&](auto &&a, auto &&b) -> bool { return comp(a, b); });
}
template <typename BidirIt> constexpr bool next_permutation(BidirIt first, BidirIt last) {
    return std::next_permutation(first, last, __etl::less_operator{});
}
template <typename BidirIt, typename Compare> constexpr bool prev_permutation(BidirIt first, BidirIt last, Compare comp) {
    return __etl::permute<__etl::classic_ops>(first, last, [&](auto &&a, auto &&b) -> bool { return comp(b, a); });
}
template <typename BidirIt> constexpr bool prev_permutation(BidirIt first, BidirIt last) {
    return std::prev_permutation(first, last, __etl::less_operator{});
}

namespace __etl {
struct lexicographical_compare_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, typename Proj1 = identity,
              typename Proj2 = identity,
              indirect_strict_weak_order<projected<I1, Proj1>, projected<I2, Proj2>> Comp = ranges::less>
    constexpr bool operator()(I1 first1, S1 last1, I2 first2, S2 last2, Comp comp = {}, Proj1 proj1 = {},
                              Proj2 proj2 = {}) const {
        return __etl::lexicographical_less(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                           projected_binary{comp, proj1, proj2}, projected_binary{comp, proj2, proj1});
    }
    template <ranges::input_range R1, ranges::input_range R2, typename Proj1 = identity, typename Proj2 = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R1>, Proj1>, projected<ranges::iterator_t<R2>, Proj2>>
                  Comp = ranges::less>
    constexpr bool operator()(R1 &&r1, R2 &&r2, Comp comp = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
template <bool Previous> struct permutation_fn {
    template <bidirectional_iterator I, sentinel_for<I> S, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<I, Comp, Proj>
    constexpr ranges::in_found_result<I> operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        I end = ranges::next(first, std::move(last));
        auto order = projected_order(comp, proj);
        const bool found = __etl::permute<range_ops>(std::move(first), end, [&](auto &&a, auto &&b) -> bool {
            if constexpr (Previous)
                return order(b, a);
            else
                return order(a, b);
        });
        return {std::move(end), found};
    }
    template <ranges::bidirectional_range R, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<ranges::iterator_t<R>, Comp, Proj>
    constexpr ranges::in_found_result<ranges::borrowed_iterator_t<R>> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::lexicographical_compare_fn lexicographical_compare{};
template <typename I> using next_permutation_result = in_found_result<I>;
inline constexpr __etl::permutation_fn<false> next_permutation{};
template <typename I> using prev_permutation_result = in_found_result<I>;
inline constexpr __etl::permutation_fn<true> prev_permutation{};
template <typename I, typename T> using fold_left_with_iter_result = in_value_result<I, T>;
inline constexpr __etl::fold_left_with_iter_fn fold_left_with_iter{};
inline constexpr __etl::fold_left_fn fold_left{};
inline constexpr __etl::fold_right_fn fold_right{};
} // namespace ranges

} // namespace std
