/// @file __etl/uninitialized_ranges.h
/// @brief The ranges algorithms on uninitialized storage and ranges::destroy ([specialized.algorithms]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_results.h"
#include "iterator_counted.h"
#include "iterator_operations.h"
#include "ranges_view.h"
#include "uninitialized.h"

namespace std {

namespace __etl {
// [specialized.algorithms.general]: the exposition-only concepts
template <typename I>
concept nothrow_input_iterator = input_iterator<I> && is_lvalue_reference_v<iter_reference_t<I>> &&
                                 same_as<remove_cvref_t<iter_reference_t<I>>, iter_value_t<I>>;
template <typename S, typename I>
concept nothrow_sentinel = sentinel_for<S, I>;
template <typename R>
concept nothrow_input_range = ranges::range<R> && nothrow_input_iterator<ranges::iterator_t<R>> &&
                              nothrow_sentinel<ranges::sentinel_t<R>, ranges::iterator_t<R>>;
template <typename I>
concept nothrow_forward_iterator = nothrow_input_iterator<I> && forward_iterator<I> && nothrow_sentinel<I, I>;
template <typename R>
concept nothrow_forward_range = nothrow_input_range<R> && nothrow_forward_iterator<ranges::iterator_t<R>>;

// Builds a T in each element of [first, last), and destroys them if a construction throws
template <typename O, typename S, typename Construct> O construct_range(O first, S last, Construct construct) {
    return __etl::construct_while(std::move(first), [&last](const O &it) { return it == last; }, construct, [] {});
}
// The same, driven by an input sequence: returns where both ended
template <typename I, typename S1, typename O, typename S2, typename Construct>
ranges::in_out_result<I, O> construct_from(I first, S1 last, O result, S2 result_last, Construct construct) {
    O end = __etl::construct_while(
        result, [&](const O &it) { return first == last || it == result_last; },
        [&](void *storage) { construct(storage, first); }, [&first] { ++first; });
    return __etl::hand_over(result, end, [&] { return ranges::in_out_result<I, O>{std::move(first), end}; });
}

struct uninitialized_default_construct_fn {
    template <nothrow_forward_iterator I, nothrow_sentinel<I> S>
        requires default_initializable<iter_value_t<I>>
    I operator()(I first, S last) const {
        return __etl::construct_range(std::move(first), std::move(last),
                                      [](void *storage) { ::new (storage) remove_reference_t<iter_reference_t<I>>; });
    }
    template <nothrow_forward_range R>
        requires default_initializable<ranges::range_value_t<R>>
    ranges::borrowed_iterator_t<R> operator()(R &&r) const {
        return (*this)(ranges::begin(r), ranges::end(r));
    }
};
struct uninitialized_default_construct_n_fn {
    template <nothrow_forward_iterator I>
        requires default_initializable<iter_value_t<I>>
    I operator()(I first, iter_difference_t<I> n) const {
        return __etl::construct_count(std::move(first), n,
                                      [](void *storage) { ::new (storage) remove_reference_t<iter_reference_t<I>>; });
    }
};
struct uninitialized_value_construct_fn {
    template <nothrow_forward_iterator I, nothrow_sentinel<I> S>
        requires default_initializable<iter_value_t<I>>
    I operator()(I first, S last) const {
        return __etl::construct_range(std::move(first), std::move(last),
                                      [](void *storage) { ::new (storage) remove_reference_t<iter_reference_t<I>>(); });
    }
    template <nothrow_forward_range R>
        requires default_initializable<ranges::range_value_t<R>>
    ranges::borrowed_iterator_t<R> operator()(R &&r) const {
        return (*this)(ranges::begin(r), ranges::end(r));
    }
};
struct uninitialized_value_construct_n_fn {
    template <nothrow_forward_iterator I>
        requires default_initializable<iter_value_t<I>>
    I operator()(I first, iter_difference_t<I> n) const {
        return __etl::construct_count(std::move(first), n,
                                      [](void *storage) { ::new (storage) remove_reference_t<iter_reference_t<I>>(); });
    }
};
struct uninitialized_copy_fn {
    template <input_iterator I, sentinel_for<I> S1, nothrow_forward_iterator O, nothrow_sentinel<O> S2>
        requires constructible_from<iter_value_t<O>, iter_reference_t<I>>
    ranges::in_out_result<I, O> operator()(I first, S1 last, O result, S2 result_last) const {
        return __etl::construct_from(
            std::move(first), std::move(last), std::move(result), std::move(result_last),
            [](void *storage, I &it) { ::new (storage) remove_reference_t<iter_reference_t<O>>(*it); });
    }
    template <ranges::input_range IR, nothrow_forward_range OR>
        requires constructible_from<ranges::range_value_t<OR>, ranges::range_reference_t<IR>>
    ranges::in_out_result<ranges::borrowed_iterator_t<IR>, ranges::borrowed_iterator_t<OR>> operator()(IR &&in,
                                                                                                       OR &&out) const {
        return (*this)(ranges::begin(in), ranges::end(in), ranges::begin(out), ranges::end(out));
    }
};
struct uninitialized_copy_n_fn {
    template <input_iterator I, nothrow_forward_iterator O, nothrow_sentinel<O> S>
        requires constructible_from<iter_value_t<O>, iter_reference_t<I>>
    ranges::in_out_result<I, O> operator()(I first, iter_difference_t<I> n, O result, S result_last) const {
        auto copied = uninitialized_copy_fn{}(counted_iterator<I>(std::move(first), n), default_sentinel, std::move(result),
                                              std::move(result_last));
        return {std::move(copied.in).base(), std::move(copied.out)};
    }
};
struct uninitialized_move_fn {
    template <input_iterator I, sentinel_for<I> S1, nothrow_forward_iterator O, nothrow_sentinel<O> S2>
        requires constructible_from<iter_value_t<O>, iter_rvalue_reference_t<I>>
    ranges::in_out_result<I, O> operator()(I first, S1 last, O result, S2 result_last) const {
        return __etl::construct_from(
            std::move(first), std::move(last), std::move(result), std::move(result_last),
            [](void *storage, I &it) { ::new (storage) remove_reference_t<iter_reference_t<O>>(ranges::iter_move(it)); });
    }
    template <ranges::input_range IR, nothrow_forward_range OR>
        requires constructible_from<ranges::range_value_t<OR>, ranges::range_rvalue_reference_t<IR>>
    ranges::in_out_result<ranges::borrowed_iterator_t<IR>, ranges::borrowed_iterator_t<OR>> operator()(IR &&in,
                                                                                                       OR &&out) const {
        return (*this)(ranges::begin(in), ranges::end(in), ranges::begin(out), ranges::end(out));
    }
};
struct uninitialized_move_n_fn {
    template <input_iterator I, nothrow_forward_iterator O, nothrow_sentinel<O> S>
        requires constructible_from<iter_value_t<O>, iter_rvalue_reference_t<I>>
    ranges::in_out_result<I, O> operator()(I first, iter_difference_t<I> n, O result, S result_last) const {
        auto moved = uninitialized_move_fn{}(counted_iterator<I>(std::move(first), n), default_sentinel, std::move(result),
                                             std::move(result_last));
        return {std::move(moved.in).base(), std::move(moved.out)};
    }
};
struct uninitialized_fill_fn {
    template <nothrow_forward_iterator I, nothrow_sentinel<I> S, typename T>
        requires constructible_from<iter_value_t<I>, const T &>
    I operator()(I first, S last, const T &value) const {
        return __etl::construct_range(std::move(first), std::move(last), [&value](void *storage) {
            ::new (storage) remove_reference_t<iter_reference_t<I>>(value);
        });
    }
    template <nothrow_forward_range R, typename T>
        requires constructible_from<ranges::range_value_t<R>, const T &>
    ranges::borrowed_iterator_t<R> operator()(R &&r, const T &value) const {
        return (*this)(ranges::begin(r), ranges::end(r), value);
    }
};
struct uninitialized_fill_n_fn {
    template <nothrow_forward_iterator I, typename T>
        requires constructible_from<iter_value_t<I>, const T &>
    I operator()(I first, iter_difference_t<I> n, const T &value) const {
        return __etl::construct_count(
            std::move(first), n, [&value](void *storage) { ::new (storage) remove_reference_t<iter_reference_t<I>>(value); });
    }
};

struct destroy_fn {
    template <nothrow_input_iterator I, nothrow_sentinel<I> S>
        requires destructible<iter_value_t<I>>
    constexpr I operator()(I first, S last) const noexcept {
        for (; first != last; ++first)
            std::destroy_at(__builtin_addressof(*first));
        return first;
    }
    template <nothrow_input_range R>
        requires destructible<ranges::range_value_t<R>>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r) const noexcept {
        return (*this)(ranges::begin(r), ranges::end(r));
    }
};
struct destroy_n_fn {
    template <nothrow_input_iterator I>
        requires destructible<iter_value_t<I>>
    constexpr I operator()(I first, iter_difference_t<I> n) const noexcept {
        for (; n > 0; static_cast<void>(++first), --n)
            std::destroy_at(__builtin_addressof(*first));
        return first;
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::uninitialized_default_construct_fn uninitialized_default_construct{};
inline constexpr __etl::uninitialized_default_construct_n_fn uninitialized_default_construct_n{};
inline constexpr __etl::uninitialized_value_construct_fn uninitialized_value_construct{};
inline constexpr __etl::uninitialized_value_construct_n_fn uninitialized_value_construct_n{};
template <typename I, typename O> using uninitialized_copy_result = in_out_result<I, O>;
inline constexpr __etl::uninitialized_copy_fn uninitialized_copy{};
template <typename I, typename O> using uninitialized_copy_n_result = in_out_result<I, O>;
inline constexpr __etl::uninitialized_copy_n_fn uninitialized_copy_n{};
template <typename I, typename O> using uninitialized_move_result = in_out_result<I, O>;
inline constexpr __etl::uninitialized_move_fn uninitialized_move{};
template <typename I, typename O> using uninitialized_move_n_result = in_out_result<I, O>;
inline constexpr __etl::uninitialized_move_n_fn uninitialized_move_n{};
inline constexpr __etl::uninitialized_fill_fn uninitialized_fill{};
inline constexpr __etl::uninitialized_fill_n_fn uninitialized_fill_n{};
inline constexpr __etl::destroy_fn destroy{};
inline constexpr __etl::destroy_n_fn destroy_n{};
} // namespace ranges

} // namespace std
