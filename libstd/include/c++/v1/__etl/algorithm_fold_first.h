/// @file __etl/algorithm_fold_first.h
/// @brief The folds which start from an element and return an optional ([alg.fold]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
//
// Apart from the other folds: the containers include those, without <optional>.
#pragma once

#include "../optional"
#include "algorithm_other.h"

namespace std {

namespace __etl {
struct fold_left_first_with_iter_fn {
    template <input_iterator I, sentinel_for<I> S, left_foldable<iter_value_t<I>, I> F>
        requires constructible_from<iter_value_t<I>, iter_reference_t<I>>
    constexpr auto operator()(I first, S last, F f) const {
        return run<I>(std::move(first), std::move(last), std::move(f));
    }
    template <ranges::input_range R, left_foldable<ranges::range_value_t<R>, ranges::iterator_t<R>> F>
        requires constructible_from<ranges::range_value_t<R>, ranges::range_reference_t<R>>
    constexpr auto operator()(R &&r, F f) const {
        return run<ranges::borrowed_iterator_t<R>>(ranges::begin(r), ranges::end(r), std::move(f));
    }

private:
    template <typename Returned, typename I, typename S, typename F> static constexpr auto run(I first, S last, F f) {
        using U = decltype(fold_left_fn{}(std::move(first), last, iter_value_t<I>(*first), f));
        using Result = ranges::in_value_result<Returned, optional<U>>;
        if (first == last)
            return Result{std::move(first), optional<U>()};
        optional<U> value(in_place, *first);
        for (++first; first != last; ++first)
            *value = __etl::invoke(f, std::move(*value), *first);
        return Result{std::move(first), std::move(value)};
    }
};
struct fold_left_first_fn {
    template <input_iterator I, sentinel_for<I> S, left_foldable<iter_value_t<I>, I> F>
        requires constructible_from<iter_value_t<I>, iter_reference_t<I>>
    constexpr auto operator()(I first, S last, F f) const {
        return fold_left_first_with_iter_fn{}(std::move(first), std::move(last), std::move(f)).value;
    }
    template <ranges::input_range R, left_foldable<ranges::range_value_t<R>, ranges::iterator_t<R>> F>
        requires constructible_from<ranges::range_value_t<R>, ranges::range_reference_t<R>>
    constexpr auto operator()(R &&r, F f) const {
        return fold_left_first_with_iter_fn{}(ranges::begin(r), ranges::end(r), std::move(f)).value;
    }
};
struct fold_right_last_fn {
    template <bidirectional_iterator I, sentinel_for<I> S, right_foldable<iter_value_t<I>, I> F>
        requires constructible_from<iter_value_t<I>, iter_reference_t<I>>
    constexpr auto operator()(I first, S last, F f) const {
        using U = decltype(fold_right_fn{}(first, last, iter_value_t<I>(*first), f));
        if (first == last)
            return optional<U>();
        I tail = ranges::prev(ranges::next(first, std::move(last)));
        return optional<U>(in_place, fold_right_fn{}(std::move(first), tail, iter_value_t<I>(*tail), std::move(f)));
    }
    template <ranges::bidirectional_range R, right_foldable<ranges::range_value_t<R>, ranges::iterator_t<R>> F>
        requires constructible_from<ranges::range_value_t<R>, ranges::range_reference_t<R>>
    constexpr auto operator()(R &&r, F f) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(f));
    }
};
} // namespace __etl

namespace ranges {
template <typename I, typename T> using fold_left_first_with_iter_result = in_value_result<I, T>;
inline constexpr __etl::fold_left_first_with_iter_fn fold_left_first_with_iter{};
inline constexpr __etl::fold_left_first_fn fold_left_first{};
inline constexpr __etl::fold_right_last_fn fold_right_last{};
} // namespace ranges

} // namespace std
