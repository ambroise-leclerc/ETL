/// @file __etl/algorithm_modifying.h
/// @brief Mutating sequence operations ([alg.modifying.operations]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_random.h"
#include "algorithm_sequence.h"

namespace std {

namespace __etl {
template <typename I, typename S, typename O> constexpr ranges::in_out_result<I, O> copy_loop(I first, S last, O out) {
    for (; first != last; ++first, static_cast<void>(++out))
        *out = *first;
    return {std::move(first), std::move(out)};
}
template <typename I, typename D, typename O> constexpr ranges::in_out_result<I, O> copy_count(I first, D n, O out) {
    for (; n > 0; --n, static_cast<void>(++first), static_cast<void>(++out))
        *out = *first;
    return {std::move(first), std::move(out)};
}
// copy and move backwards, from the end last to the end out
template <typename I, typename O> constexpr O copy_back(I first, I last, O out) {
    while (first != last)
        *--out = *--last;
    return out;
}
template <typename Ops, typename I, typename S, typename O>
constexpr ranges::in_out_result<I, O> move_loop(I first, S last, O out) {
    for (; first != last; ++first, static_cast<void>(++out))
        *out = Ops::move(first);
    return {std::move(first), std::move(out)};
}
template <typename Ops, typename I, typename O> constexpr O move_back(I first, I last, O out) {
    while (first != last) {
        --last;
        *--out = Ops::move(last);
    }
    return out;
}
template <typename I, typename S, typename O, typename Pred>
constexpr ranges::in_out_result<I, O> copy_matching(I first, S last, O out, Pred pred) {
    for (; first != last; ++first)
        if (pred(*first)) {
            *out = *first;
            ++out;
        }
    return {std::move(first), std::move(out)};
}
template <typename I, typename S, typename Pred, typename T>
constexpr I replace_matching(I first, S last, Pred pred, const T &value) {
    for (; first != last; ++first)
        if (pred(*first))
            *first = value;
    return first;
}
template <typename I, typename S, typename O, typename Pred, typename T>
constexpr ranges::in_out_result<I, O> replace_copying(I first, S last, O out, Pred pred, const T &value) {
    for (; first != last; ++first, static_cast<void>(++out)) {
        if (pred(*first))
            *out = value;
        else
            *out = *first;
    }
    return {std::move(first), std::move(out)};
}

// The new end; the second member is the old one
template <typename Ops, typename I, typename S, typename Pred>
constexpr ranges::subrange<I> remove_matching(I first, S last, Pred pred) {
    for (; first != last && !pred(*first); ++first) {}
    if (first == last)
        return {first, first};
    I i = first;
    for (++i; i != last; ++i)
        if (!pred(*i)) {
            *first = Ops::move(i);
            ++first;
        }
    return {std::move(first), std::move(i)};
}
template <typename Ops, typename I, typename S, typename Pred>
constexpr ranges::subrange<I> unique_run(I first, S last, Pred same) {
    first = __etl::adjacent_match(first, last, [&](auto &&a, auto &&b) -> bool { return same(a, b); });
    if (first == last)
        return {first, first};
    I i = first;
    ++i;
    for (++i; i != last; ++i)
        if (!same(*first, *i))
            *++first = Ops::move(i);
    ++first;
    return {std::move(first), std::move(i)};
}
template <typename Ops, typename I, typename S, typename O, typename Pred>
constexpr ranges::in_out_result<I, O> unique_copying(I first, S last, O out, Pred same) {
    if (first == last)
        return {std::move(first), std::move(out)};
    // Compare with the last element kept: from the input or the output when they can be read again
    if constexpr (Ops::template forward<I>) {
        I kept = first;
        *out = *first;
        ++out;
        for (++first; first != last; ++first)
            if (!same(*kept, *first)) {
                *out = *first;
                ++out;
                kept = first;
            }
    } else if constexpr (requires(O o) {
                             { *o } -> same_as<typename Ops::template value<I> &>;
                             requires Ops::template forward<O>;
                         }) {
        *out = *first;
        for (++first; first != last; ++first)
            if (!same(*out, *first))
                *++out = *first;
        ++out;
    } else {
        typename Ops::template value<I> kept = *first;
        *out = kept;
        ++out;
        for (++first; first != last; ++first)
            if (!same(kept, *first)) {
                kept = *first;
                *out = kept;
                ++out;
            }
    }
    return {std::move(first), std::move(out)};
}

template <typename Ops, typename I> constexpr void reverse_range(I first, I last) {
    if constexpr (Ops::template random_access<I>) {
        if (first == last)
            return;
        for (--last; first < last; ++first, --last)
            Ops::swap(first, last);
    } else {
        while (first != last && first != --last) {
            Ops::swap(first, last);
            ++first;
        }
    }
}
// Swaps forward only, for forward iterators; returns the new position of *first and the end
template <typename Ops, typename I, typename S> constexpr ranges::subrange<I> rotate_range(I first, I middle, S last) {
    if (first == middle) {
        I end = ranges::next(middle, last);
        return {end, end};
    }
    if (middle == last)
        return {first, middle};
    I next = middle;
    do {
        Ops::swap(first, next);
        ++first;
        ++next;
        if (first == middle)
            middle = next;
    } while (next != last);
    I result = first;
    I end = next;
    next = middle;
    while (next != end) {
        Ops::swap(first, next);
        ++first;
        ++next;
        if (first == middle)
            middle = next;
        else if (next == end)
            next = middle;
    }
    return {std::move(result), std::move(end)};
}

// [alg.shift]: the new end of the elements shifted to the beginning
template <typename Ops, typename I, typename S>
constexpr I shift_towards_front(I first, S last, typename Ops::template difference<I> n) {
    if (n <= 0)
        return ranges::next(first, last);
    I source = first;
    for (; n > 0; --n, static_cast<void>(++source))
        if (source == last)
            return first;
    for (; source != last; ++source, static_cast<void>(++first))
        *first = Ops::move(source);
    return first;
}
// The new beginning of the elements shifted to the end
template <typename Ops, typename I, typename S>
constexpr I shift_towards_back(I first, S last, typename Ops::template difference<I> n) {
    if (n <= 0)
        return first;
    I end = ranges::next(first, last);
    if constexpr (Ops::template bidirectional<I>) {
        I source = end;
        for (; n > 0; --n, static_cast<void>(--source))
            if (source == first)
                return end;
        I target = end;
        while (source != first) {
            --source;
            *--target = Ops::move(source);
        }
        return target;
    } else {
        I result = first;
        for (; n > 0; --n, static_cast<void>(++result))
            if (result == end)
                return end;
        // head runs 2n elements ahead of first, n ahead of tail, to find the end in time
        I head = result;
        I tail = first;
        while (tail != result) {
            if (head == end) {
                // Less than n elements remain: they move without being carried
                __etl::move_loop<Ops>(first, std::move(tail), result);
                return result;
            }
            ++head;
            ++tail;
        }
        // [first, result) carries n elements, exchanged with those they replace
        for (;;) {
            for (I carried = first; carried != result; ++carried, static_cast<void>(++head), static_cast<void>(++tail)) {
                if (head == end) {
                    auto moved = __etl::move_loop<Ops>(carried, result, std::move(tail));
                    __etl::move_loop<Ops>(first, std::move(carried), std::move(moved.out));
                    return result;
                }
                Ops::swap(carried, tail);
            }
        }
    }
}

template <typename Ops, typename I, typename S, typename G> I shuffle_range(I first, S last, G &g) {
    if (first == last)
        return first;
    using D = typename Ops::template difference<I>;
    using U = make_unsigned_t<D>;
    I i = first;
    D n = 1;
    for (++i; i != last; ++i, static_cast<void>(++n)) {
        const D j = static_cast<D>(__etl::uniform_below(g, static_cast<U>(static_cast<U>(n) + 1)));
        if (j != n) {
            I other = first;
            Ops::advance(other, j);
            Ops::swap(i, other);
        }
    }
    return i;
}
// Selection sampling of a forward population (stable), reservoir sampling into a random access output
template <typename Ops, typename I, typename S, typename O, typename D, typename G>
O sample_range(I first, S last, O out, D n, G &g) {
    // The population may be longer than what D, or even its difference type, can count
    using Count = common_type_t<make_unsigned_t<D>, make_unsigned_t<typename Ops::template difference<I>>, unsigned long>;
    if constexpr (Ops::template forward<I>) {
        Count left = 0;
        for (I i = first; i != last; ++i)
            ++left;
        if (n > 0 && static_cast<Count>(n) > left)
            n = static_cast<D>(left);
        for (; n > 0; ++first, static_cast<void>(--left))
            if (__etl::uniform_below(g, left) < static_cast<Count>(n)) {
                *out = *first;
                ++out;
                --n;
            }
        return out;
    } else {
        using Index = typename Ops::template difference<O>;
        Count count = 0;
        const Count wanted = n > 0 ? static_cast<Count>(n) : 0;
        for (; first != last && count < wanted; ++first, static_cast<void>(++count))
            out[static_cast<Index>(count)] = *first;
        const Count kept = count;
        for (; first != last; ++first, static_cast<void>(++count)) {
            const Count j = __etl::uniform_below(g, static_cast<Count>(count + 1));
            if (j < wanted)
                out[static_cast<Index>(j)] = *first;
        }
        return out + static_cast<Index>(kept);
    }
}
} // namespace __etl

// [alg.copy]
template <typename InputIt, typename OutputIt> constexpr OutputIt copy(InputIt first, InputIt last, OutputIt result) {
    return __etl::copy_loop(first, last, result).out;
}
template <typename InputIt, typename Size, typename OutputIt>
constexpr OutputIt copy_n(InputIt first, Size n, OutputIt result) {
    auto count = n + 0;
    if (count > 0) {
        *result = *first;
        ++result;
        // The input is not advanced past the last element copied
        for (--count; count > 0; --count, static_cast<void>(++result))
            *result = *++first;
    }
    return result;
}
template <typename InputIt, typename OutputIt, typename Pred>
constexpr OutputIt copy_if(InputIt first, InputIt last, OutputIt result, Pred pred) {
    return __etl::copy_matching(first, last, result, [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); }).out;
}
template <typename BidirIt1, typename BidirIt2>
constexpr BidirIt2 copy_backward(BidirIt1 first, BidirIt1 last, BidirIt2 result) {
    return __etl::copy_back(first, last, result);
}
// [alg.move]
template <typename InputIt, typename OutputIt> constexpr OutputIt move(InputIt first, InputIt last, OutputIt result) {
    return __etl::move_loop<__etl::classic_ops>(first, last, result).out;
}
template <typename BidirIt1, typename BidirIt2>
constexpr BidirIt2 move_backward(BidirIt1 first, BidirIt1 last, BidirIt2 result) {
    return __etl::move_back<__etl::classic_ops>(first, last, result);
}
// [alg.swap]
template <typename ForwardIt1, typename ForwardIt2> constexpr void iter_swap(ForwardIt1 a, ForwardIt2 b) {
    __etl::classic_ops::swap(a, b);
}
template <typename ForwardIt1, typename ForwardIt2>
constexpr ForwardIt2 swap_ranges(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2) {
    return __etl::swap_forward(first1, last1, first2).out;
}
// [alg.transform]
template <typename InputIt, typename OutputIt, typename UnaryOp>
constexpr OutputIt transform(InputIt first, InputIt last, OutputIt result, UnaryOp op) {
    for (; first != last; ++first, static_cast<void>(++result))
        *result = op(*first);
    return result;
}
template <typename InputIt1, typename InputIt2, typename OutputIt, typename BinaryOp>
constexpr OutputIt transform(InputIt1 first1, InputIt1 last1, InputIt2 first2, OutputIt result, BinaryOp op) {
    for (; first1 != last1; ++first1, static_cast<void>(++first2), static_cast<void>(++result))
        *result = op(*first1, *first2);
    return result;
}
// [alg.replace]
template <typename ForwardIt, typename T>
constexpr void replace(ForwardIt first, ForwardIt last, const T &old_value, const T &new_value) {
    __etl::replace_matching(first, last, [&](auto &&e) -> bool { return e == old_value; }, new_value);
}
template <typename ForwardIt, typename Pred, typename T>
constexpr void replace_if(ForwardIt first, ForwardIt last, Pred pred, const T &new_value) {
    __etl::replace_matching(first, last, [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); }, new_value);
}
template <typename InputIt, typename OutputIt, typename T>
constexpr OutputIt replace_copy(InputIt first, InputIt last, OutputIt result, const T &old_value, const T &new_value) {
    return __etl::replace_copying(first, last, result, [&](auto &&e) -> bool { return e == old_value; }, new_value).out;
}
template <typename InputIt, typename OutputIt, typename Pred, typename T>
constexpr OutputIt replace_copy_if(InputIt first, InputIt last, OutputIt result, Pred pred, const T &new_value) {
    return __etl::replace_copying(
               first, last, result, [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); }, new_value)
        .out;
}
// [alg.fill], [alg.generate]
template <typename ForwardIt, typename T> constexpr void fill(ForwardIt first, ForwardIt last, const T &value) {
    for (; first != last; ++first)
        *first = value;
}
template <typename OutputIt, typename Size, typename T> constexpr OutputIt fill_n(OutputIt first, Size n, const T &value) {
    for (auto count = n + 0; count > 0; --count, static_cast<void>(++first))
        *first = value;
    return first;
}
template <typename ForwardIt, typename Generator> constexpr void generate(ForwardIt first, ForwardIt last, Generator gen) {
    for (; first != last; ++first)
        *first = gen();
}
template <typename OutputIt, typename Size, typename Generator>
constexpr OutputIt generate_n(OutputIt first, Size n, Generator gen) {
    for (auto count = n + 0; count > 0; --count, static_cast<void>(++first))
        *first = gen();
    return first;
}
// [alg.remove]
template <typename ForwardIt, typename T> constexpr ForwardIt remove(ForwardIt first, ForwardIt last, const T &value) {
    return __etl::remove_matching<__etl::classic_ops>(first, last, [&](auto &&e) -> bool { return e == value; }).begin();
}
template <typename ForwardIt, typename Pred> constexpr ForwardIt remove_if(ForwardIt first, ForwardIt last, Pred pred) {
    return __etl::remove_matching<__etl::classic_ops>(first, last,
                                                      [&](auto &&e) -> bool { return pred(std::forward<decltype(e)>(e)); })
        .begin();
}
template <typename InputIt, typename OutputIt, typename T>
constexpr OutputIt remove_copy(InputIt first, InputIt last, OutputIt result, const T &value) {
    return __etl::copy_matching(first, last, result, [&](auto &&e) -> bool { return !(e == value); }).out;
}
template <typename InputIt, typename OutputIt, typename Pred>
constexpr OutputIt remove_copy_if(InputIt first, InputIt last, OutputIt result, Pred pred) {
    return __etl::copy_matching(first, last, result, [&](auto &&e) -> bool { return !pred(std::forward<decltype(e)>(e)); }).out;
}
// [alg.unique]
template <typename ForwardIt, typename Pred> constexpr ForwardIt unique(ForwardIt first, ForwardIt last, Pred pred) {
    return __etl::unique_run<__etl::classic_ops>(first, last, pred).begin();
}
template <typename ForwardIt> constexpr ForwardIt unique(ForwardIt first, ForwardIt last) {
    return std::unique(first, last, __etl::equal_operator{});
}
template <typename InputIt, typename OutputIt, typename Pred>
constexpr OutputIt unique_copy(InputIt first, InputIt last, OutputIt result, Pred pred) {
    return __etl::unique_copying<__etl::classic_ops>(first, last, result, pred).out;
}
template <typename InputIt, typename OutputIt> constexpr OutputIt unique_copy(InputIt first, InputIt last, OutputIt result) {
    return std::unique_copy(first, last, result, __etl::equal_operator{});
}
// [alg.reverse]
template <typename BidirIt> constexpr void reverse(BidirIt first, BidirIt last) {
    __etl::reverse_range<__etl::classic_ops>(first, last);
}
template <typename BidirIt, typename OutputIt> constexpr OutputIt reverse_copy(BidirIt first, BidirIt last, OutputIt result) {
    for (; first != last; ++result)
        *result = *--last;
    return result;
}
// [alg.rotate]
template <typename ForwardIt> constexpr ForwardIt rotate(ForwardIt first, ForwardIt middle, ForwardIt last) {
    return __etl::rotate_range<__etl::classic_ops>(first, middle, last).begin();
}
template <typename ForwardIt, typename OutputIt>
constexpr OutputIt rotate_copy(ForwardIt first, ForwardIt middle, ForwardIt last, OutputIt result) {
    return std::copy(first, middle, std::copy(middle, last, result));
}
// [alg.random.sample], [alg.random.shuffle]
template <typename PopulationIt, typename SampleIt, typename Distance, typename G>
SampleIt sample(PopulationIt first, PopulationIt last, SampleIt out, Distance n, G &&g) {
    return __etl::sample_range<__etl::classic_ops>(first, last, out, n, g);
}
template <typename RandomIt, typename G> void shuffle(RandomIt first, RandomIt last, G &&g) {
    __etl::shuffle_range<__etl::classic_ops>(first, last, g);
}
// [alg.shift]
template <typename ForwardIt>
constexpr ForwardIt shift_left(ForwardIt first, ForwardIt last, typename iterator_traits<ForwardIt>::difference_type n) {
    return __etl::shift_towards_front<__etl::classic_ops>(first, last, n);
}
template <typename ForwardIt>
constexpr ForwardIt shift_right(ForwardIt first, ForwardIt last, typename iterator_traits<ForwardIt>::difference_type n) {
    return __etl::shift_towards_back<__etl::classic_ops>(first, last, n);
}

namespace __etl {
struct copy_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O>
        requires indirectly_copyable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result) const {
        return __etl::copy_loop(std::move(first), std::move(last), std::move(result));
    }
    template <ranges::input_range R, weakly_incrementable O>
        requires indirectly_copyable<ranges::iterator_t<R>, O>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result));
    }
};
struct copy_n_fn {
    template <input_iterator I, weakly_incrementable O>
        requires indirectly_copyable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, iter_difference_t<I> n, O result) const {
        return __etl::copy_count(std::move(first), n, std::move(result));
    }
};
struct copy_if_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
        requires indirectly_copyable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result, Pred pred, Proj proj = {}) const {
        return __etl::copy_matching(std::move(first), std::move(last), std::move(result), projected_unary{pred, proj});
    }
    template <ranges::input_range R, weakly_incrementable O, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires indirectly_copyable<ranges::iterator_t<R>, O>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result, Pred pred,
                                                                                  Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result), std::move(pred), std::move(proj));
    }
};
struct copy_backward_fn {
    template <bidirectional_iterator I1, sentinel_for<I1> S1, bidirectional_iterator I2>
        requires indirectly_copyable<I1, I2>
    constexpr ranges::in_out_result<I1, I2> operator()(I1 first, S1 last, I2 result) const {
        I1 end = ranges::next(first, std::move(last));
        I2 out = __etl::copy_back(std::move(first), end, std::move(result));
        return {std::move(end), std::move(out)};
    }
    template <ranges::bidirectional_range R, bidirectional_iterator I>
        requires indirectly_copyable<ranges::iterator_t<R>, I>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, I> operator()(R &&r, I result) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result));
    }
};
struct move_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O>
        requires indirectly_movable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result) const {
        return __etl::move_loop<range_ops>(std::move(first), std::move(last), std::move(result));
    }
    template <ranges::input_range R, weakly_incrementable O>
        requires indirectly_movable<ranges::iterator_t<R>, O>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result));
    }
};
struct move_backward_fn {
    template <bidirectional_iterator I1, sentinel_for<I1> S1, bidirectional_iterator I2>
        requires indirectly_movable<I1, I2>
    constexpr ranges::in_out_result<I1, I2> operator()(I1 first, S1 last, I2 result) const {
        I1 end = ranges::next(first, std::move(last));
        I2 out = __etl::move_back<range_ops>(std::move(first), end, std::move(result));
        return {std::move(end), std::move(out)};
    }
    template <ranges::bidirectional_range R, bidirectional_iterator I>
        requires indirectly_movable<ranges::iterator_t<R>, I>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, I> operator()(R &&r, I result) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result));
    }
};
struct swap_ranges_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2>
        requires indirectly_swappable<I1, I2>
    constexpr ranges::in_in_result<I1, I2> operator()(I1 first1, S1 last1, I2 first2, S2 last2) const {
        for (; first1 != last1 && first2 != last2; ++first1, static_cast<void>(++first2))
            ranges::iter_swap(first1, first2);
        return {std::move(first1), std::move(first2)};
    }
    template <ranges::input_range R1, ranges::input_range R2>
        requires indirectly_swappable<ranges::iterator_t<R1>, ranges::iterator_t<R2>>
    constexpr ranges::in_in_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>> operator()(R1 &&r1,
                                                                                                                R2 &&r2) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2));
    }
};

struct transform_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O, copy_constructible F, typename Proj = identity>
        requires indirectly_writable<O, indirect_result_t<F &, projected<I, Proj>>>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result, F op, Proj proj = {}) const {
        for (; first != last; ++first, static_cast<void>(++result))
            *result = __etl::invoke(op, __etl::invoke(proj, *first));
        return {std::move(first), std::move(result)};
    }
    template <ranges::input_range R, weakly_incrementable O, copy_constructible F, typename Proj = identity>
        requires indirectly_writable<O, indirect_result_t<F &, projected<ranges::iterator_t<R>, Proj>>>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result, F op, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result), std::move(op), std::move(proj));
    }
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, weakly_incrementable O,
              copy_constructible F, typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_writable<O, indirect_result_t<F &, projected<I1, Proj1>, projected<I2, Proj2>>>
    constexpr ranges::in_in_out_result<I1, I2, O> operator()(I1 first1, S1 last1, I2 first2, S2 last2, O result, F op,
                                                             Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        for (; first1 != last1 && first2 != last2; ++first1, static_cast<void>(++first2), static_cast<void>(++result))
            *result = __etl::invoke(op, __etl::invoke(proj1, *first1), __etl::invoke(proj2, *first2));
        return {std::move(first1), std::move(first2), std::move(result)};
    }
    template <ranges::input_range R1, ranges::input_range R2, weakly_incrementable O, copy_constructible F,
              typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_writable<
            O, indirect_result_t<F &, projected<ranges::iterator_t<R1>, Proj1>, projected<ranges::iterator_t<R2>, Proj2>>>
    constexpr ranges::in_in_out_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>, O>
    operator()(R1 &&r1, R2 &&r2, O result, F op, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(result), std::move(op),
                       std::move(proj1), std::move(proj2));
    }
};

struct replace_fn {
    template <input_iterator I, sentinel_for<I> S, typename T1, typename T2, typename Proj = identity>
        requires indirectly_writable<I, const T2 &> &&
                 indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T1 *>
    constexpr I operator()(I first, S last, const T1 &old_value, const T2 &new_value, Proj proj = {}) const {
        return __etl::replace_matching(std::move(first), std::move(last), equals_value{old_value, proj}, new_value);
    }
    template <ranges::input_range R, typename T1, typename T2, typename Proj = identity>
        requires indirectly_writable<ranges::iterator_t<R>, const T2 &> &&
                 indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T1 *>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, const T1 &old_value, const T2 &new_value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), old_value, new_value, std::move(proj));
    }
};
struct replace_if_fn {
    template <input_iterator I, sentinel_for<I> S, typename T, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
        requires indirectly_writable<I, const T &>
    constexpr I operator()(I first, S last, Pred pred, const T &new_value, Proj proj = {}) const {
        return __etl::replace_matching(std::move(first), std::move(last), projected_unary{pred, proj}, new_value);
    }
    template <ranges::input_range R, typename T, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires indirectly_writable<ranges::iterator_t<R>, const T &>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Pred pred, const T &new_value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), new_value, std::move(proj));
    }
};
struct replace_copy_fn {
    template <input_iterator I, sentinel_for<I> S, typename T1, typename T2, output_iterator<const T2 &> O,
              typename Proj = identity>
        requires indirectly_copyable<I, O> && indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T1 *>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result, const T1 &old_value, const T2 &new_value,
                                                     Proj proj = {}) const {
        return __etl::replace_copying(std::move(first), std::move(last), std::move(result), equals_value{old_value, proj},
                                      new_value);
    }
    template <ranges::input_range R, typename T1, typename T2, output_iterator<const T2 &> O, typename Proj = identity>
        requires indirectly_copyable<ranges::iterator_t<R>, O> &&
                 indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T1 *>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result, const T1 &old_value,
                                                                                  const T2 &new_value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result), old_value, new_value, std::move(proj));
    }
};
struct replace_copy_if_fn {
    template <input_iterator I, sentinel_for<I> S, typename T, output_iterator<const T &> O, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
        requires indirectly_copyable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result, Pred pred, const T &new_value,
                                                     Proj proj = {}) const {
        return __etl::replace_copying(std::move(first), std::move(last), std::move(result), projected_unary{pred, proj},
                                      new_value);
    }
    template <ranges::input_range R, typename T, output_iterator<const T &> O, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires indirectly_copyable<ranges::iterator_t<R>, O>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result, Pred pred,
                                                                                  const T &new_value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result), std::move(pred), new_value, std::move(proj));
    }
};

struct fill_fn {
    template <typename T, output_iterator<const T &> O, sentinel_for<O> S>
    constexpr O operator()(O first, S last, const T &value) const {
        for (; first != last; ++first)
            *first = value;
        return first;
    }
    template <typename T, ranges::output_range<const T &> R>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, const T &value) const {
        return (*this)(ranges::begin(r), ranges::end(r), value);
    }
};
struct fill_n_fn {
    template <typename T, output_iterator<const T &> O>
    constexpr O operator()(O first, iter_difference_t<O> n, const T &value) const {
        for (; n > 0; --n, static_cast<void>(++first))
            *first = value;
        return first;
    }
};
struct generate_fn {
    template <input_or_output_iterator O, sentinel_for<O> S, copy_constructible F>
        requires invocable<F &> && indirectly_writable<O, invoke_result_t<F &>>
    constexpr O operator()(O first, S last, F gen) const {
        for (; first != last; ++first)
            *first = __etl::invoke(gen);
        return first;
    }
    template <typename R, copy_constructible F>
        requires invocable<F &> && ranges::output_range<R, invoke_result_t<F &>>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, F gen) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(gen));
    }
};
struct generate_n_fn {
    template <input_or_output_iterator O, copy_constructible F>
        requires invocable<F &> && indirectly_writable<O, invoke_result_t<F &>>
    constexpr O operator()(O first, iter_difference_t<O> n, F gen) const {
        for (; n > 0; --n, static_cast<void>(++first))
            *first = __etl::invoke(gen);
        return first;
    }
};

struct remove_if_fn {
    template <permutable I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr ranges::subrange<I> operator()(I first, S last, Pred pred, Proj proj = {}) const {
        return __etl::remove_matching<range_ops>(std::move(first), std::move(last), projected_unary{pred, proj});
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires permutable<ranges::iterator_t<R>>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct remove_fn {
    template <permutable I, sentinel_for<I> S, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T *>
    constexpr ranges::subrange<I> operator()(I first, S last, const T &value, Proj proj = {}) const {
        return __etl::remove_matching<range_ops>(std::move(first), std::move(last), equals_value{value, proj});
    }
    template <ranges::forward_range R, typename T, typename Proj = identity>
        requires permutable<ranges::iterator_t<R>> &&
                 indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T *>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, const T &value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(proj));
    }
};
struct remove_copy_if_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
        requires indirectly_copyable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result, Pred pred, Proj proj = {}) const {
        projected_unary matches{pred, proj};
        return __etl::copy_matching(std::move(first), std::move(last), std::move(result), negated{matches});
    }
    template <ranges::input_range R, weakly_incrementable O, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
        requires indirectly_copyable<ranges::iterator_t<R>, O>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result, Pred pred,
                                                                                  Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result), std::move(pred), std::move(proj));
    }
};
struct remove_copy_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O, typename T, typename Proj = identity>
        requires indirectly_copyable<I, O> && indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T *>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result, const T &value, Proj proj = {}) const {
        equals_value matches{value, proj};
        return __etl::copy_matching(std::move(first), std::move(last), std::move(result), negated{matches});
    }
    template <ranges::input_range R, weakly_incrementable O, typename T, typename Proj = identity>
        requires indirectly_copyable<ranges::iterator_t<R>, O> &&
                 indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T *>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result, const T &value,
                                                                                  Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result), value, std::move(proj));
    }
};
struct unique_fn {
    template <permutable I, sentinel_for<I> S, typename Proj = identity,
              indirect_equivalence_relation<projected<I, Proj>> C = ranges::equal_to>
    constexpr ranges::subrange<I> operator()(I first, S last, C comp = {}, Proj proj = {}) const {
        return __etl::unique_run<range_ops>(std::move(first), std::move(last), projected_order(comp, proj));
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_equivalence_relation<projected<ranges::iterator_t<R>, Proj>> C = ranges::equal_to>
        requires permutable<ranges::iterator_t<R>>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, C comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct unique_copy_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O, typename Proj = identity,
              indirect_equivalence_relation<projected<I, Proj>> C = ranges::equal_to>
        requires indirectly_copyable<I, O> &&
                 (forward_iterator<I> || (input_iterator<O> && same_as<iter_value_t<I>, iter_value_t<O>>) ||
                  indirectly_copyable_storable<I, O>)
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result, C comp = {}, Proj proj = {}) const {
        return __etl::unique_copying<range_ops>(std::move(first), std::move(last), std::move(result),
                                                projected_order(comp, proj));
    }
    template <ranges::input_range R, weakly_incrementable O, typename Proj = identity,
              indirect_equivalence_relation<projected<ranges::iterator_t<R>, Proj>> C = ranges::equal_to>
        requires indirectly_copyable<ranges::iterator_t<R>, O> &&
                 (forward_iterator<ranges::iterator_t<R>> ||
                  (input_iterator<O> && same_as<ranges::range_value_t<R>, iter_value_t<O>>) ||
                  indirectly_copyable_storable<ranges::iterator_t<R>, O>)
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result, C comp = {},
                                                                                  Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result), std::move(comp), std::move(proj));
    }
};

struct reverse_fn {
    template <bidirectional_iterator I, sentinel_for<I> S>
        requires permutable<I>
    constexpr I operator()(I first, S last) const {
        I end = ranges::next(first, std::move(last));
        __etl::reverse_range<range_ops>(std::move(first), end);
        return end;
    }
    template <ranges::bidirectional_range R>
        requires permutable<ranges::iterator_t<R>>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r) const {
        return (*this)(ranges::begin(r), ranges::end(r));
    }
};
struct reverse_copy_fn {
    template <bidirectional_iterator I, sentinel_for<I> S, weakly_incrementable O>
        requires indirectly_copyable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, S last, O result) const {
        I end = ranges::next(first, std::move(last));
        for (I i = end; i != first; ++result)
            *result = *--i;
        return {std::move(end), std::move(result)};
    }
    template <ranges::bidirectional_range R, weakly_incrementable O>
        requires indirectly_copyable<ranges::iterator_t<R>, O>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, O result) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(result));
    }
};
struct rotate_fn {
    template <permutable I, sentinel_for<I> S> constexpr ranges::subrange<I> operator()(I first, I middle, S last) const {
        return __etl::rotate_range<range_ops>(std::move(first), std::move(middle), std::move(last));
    }
    template <ranges::forward_range R>
        requires permutable<ranges::iterator_t<R>>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, ranges::iterator_t<R> middle) const {
        return (*this)(ranges::begin(r), std::move(middle), ranges::end(r));
    }
};
struct rotate_copy_fn {
    template <forward_iterator I, sentinel_for<I> S, weakly_incrementable O>
        requires indirectly_copyable<I, O>
    constexpr ranges::in_out_result<I, O> operator()(I first, I middle, S last, O result) const {
        auto back = __etl::copy_loop(middle, std::move(last), std::move(result));
        auto front = __etl::copy_loop(std::move(first), std::move(middle), std::move(back.out));
        return {std::move(back.in), std::move(front.out)};
    }
    template <ranges::forward_range R, weakly_incrementable O>
        requires indirectly_copyable<ranges::iterator_t<R>, O>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R>, O> operator()(R &&r, ranges::iterator_t<R> middle,
                                                                                  O result) const {
        return (*this)(ranges::begin(r), std::move(middle), ranges::end(r), std::move(result));
    }
};
struct sample_fn {
    template <input_iterator I, sentinel_for<I> S, weakly_incrementable O, typename Gen>
        requires(forward_iterator<I> || random_access_iterator<O>) && indirectly_copyable<I, O> &&
                uniform_bit_generator<remove_reference_t<Gen>>
    O operator()(I first, S last, O out, iter_difference_t<I> n, Gen &&g) const {
        return __etl::sample_range<range_ops>(std::move(first), std::move(last), std::move(out), n, g);
    }
    template <ranges::input_range R, weakly_incrementable O, typename Gen>
        requires(ranges::forward_range<R> || random_access_iterator<O>) && indirectly_copyable<ranges::iterator_t<R>, O> &&
                uniform_bit_generator<remove_reference_t<Gen>>
    O operator()(R &&r, O out, ranges::range_difference_t<R> n, Gen &&g) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(out), n, std::forward<Gen>(g));
    }
};
struct shuffle_fn {
    template <random_access_iterator I, sentinel_for<I> S, typename Gen>
        requires permutable<I> && uniform_bit_generator<remove_reference_t<Gen>>
    I operator()(I first, S last, Gen &&g) const {
        return __etl::shuffle_range<range_ops>(std::move(first), std::move(last), g);
    }
    template <ranges::random_access_range R, typename Gen>
        requires permutable<ranges::iterator_t<R>> && uniform_bit_generator<remove_reference_t<Gen>>
    ranges::borrowed_iterator_t<R> operator()(R &&r, Gen &&g) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::forward<Gen>(g));
    }
};
struct shift_left_fn {
    template <permutable I, sentinel_for<I> S>
    constexpr ranges::subrange<I> operator()(I first, S last, iter_difference_t<I> n) const {
        I end = __etl::shift_towards_front<range_ops>(first, std::move(last), n);
        return {std::move(first), std::move(end)};
    }
    template <ranges::forward_range R>
        requires permutable<ranges::iterator_t<R>>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, ranges::range_difference_t<R> n) const {
        return (*this)(ranges::begin(r), ranges::end(r), n);
    }
};
struct shift_right_fn {
    template <permutable I, sentinel_for<I> S>
    constexpr ranges::subrange<I> operator()(I first, S last, iter_difference_t<I> n) const {
        I end = ranges::next(first, last);
        I begin = __etl::shift_towards_back<range_ops>(std::move(first), std::move(last), n);
        return {std::move(begin), std::move(end)};
    }
    template <ranges::forward_range R>
        requires permutable<ranges::iterator_t<R>>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, ranges::range_difference_t<R> n) const {
        return (*this)(ranges::begin(r), ranges::end(r), n);
    }
};
} // namespace __etl

namespace ranges {
template <typename I, typename O> using copy_result = in_out_result<I, O>;
inline constexpr __etl::copy_fn copy{};
template <typename I, typename O> using copy_n_result = in_out_result<I, O>;
inline constexpr __etl::copy_n_fn copy_n{};
template <typename I, typename O> using copy_if_result = in_out_result<I, O>;
inline constexpr __etl::copy_if_fn copy_if{};
template <typename I1, typename I2> using copy_backward_result = in_out_result<I1, I2>;
inline constexpr __etl::copy_backward_fn copy_backward{};
template <typename I, typename O> using move_result = in_out_result<I, O>;
inline constexpr __etl::move_fn move{};
template <typename I1, typename I2> using move_backward_result = in_out_result<I1, I2>;
inline constexpr __etl::move_backward_fn move_backward{};
template <typename I1, typename I2> using swap_ranges_result = in_in_result<I1, I2>;
inline constexpr __etl::swap_ranges_fn swap_ranges{};
template <typename I, typename O> using unary_transform_result = in_out_result<I, O>;
template <typename I1, typename I2, typename O> using binary_transform_result = in_in_out_result<I1, I2, O>;
inline constexpr __etl::transform_fn transform{};
inline constexpr __etl::replace_fn replace{};
inline constexpr __etl::replace_if_fn replace_if{};
template <typename I, typename O> using replace_copy_result = in_out_result<I, O>;
inline constexpr __etl::replace_copy_fn replace_copy{};
template <typename I, typename O> using replace_copy_if_result = in_out_result<I, O>;
inline constexpr __etl::replace_copy_if_fn replace_copy_if{};
inline constexpr __etl::fill_fn fill{};
inline constexpr __etl::fill_n_fn fill_n{};
inline constexpr __etl::generate_fn generate{};
inline constexpr __etl::generate_n_fn generate_n{};
inline constexpr __etl::remove_fn remove{};
inline constexpr __etl::remove_if_fn remove_if{};
template <typename I, typename O> using remove_copy_result = in_out_result<I, O>;
inline constexpr __etl::remove_copy_fn remove_copy{};
template <typename I, typename O> using remove_copy_if_result = in_out_result<I, O>;
inline constexpr __etl::remove_copy_if_fn remove_copy_if{};
inline constexpr __etl::unique_fn unique{};
template <typename I, typename O> using unique_copy_result = in_out_result<I, O>;
inline constexpr __etl::unique_copy_fn unique_copy{};
inline constexpr __etl::reverse_fn reverse{};
template <typename I, typename O> using reverse_copy_result = in_out_result<I, O>;
inline constexpr __etl::reverse_copy_fn reverse_copy{};
inline constexpr __etl::rotate_fn rotate{};
template <typename I, typename O> using rotate_copy_result = in_out_result<I, O>;
inline constexpr __etl::rotate_copy_fn rotate_copy{};
inline constexpr __etl::sample_fn sample{};
inline constexpr __etl::shuffle_fn shuffle{};
inline constexpr __etl::shift_left_fn shift_left{};
inline constexpr __etl::shift_right_fn shift_right{};
} // namespace ranges

} // namespace std
