/// @file __etl/algorithm_sequence.h
/// @brief Non-modifying sequence operations ([alg.nonmodifying]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_core.h"

namespace std {

namespace __etl {
template <typename I, typename S, typename F> constexpr I for_each_loop(I first, S last, F &f) {
    for (; first != last; ++first)
        f(*first);
    return first;
}
template <typename D, typename I, typename S, typename Pred> constexpr D count_matches(I first, S last, Pred pred) {
    D n = 0;
    for (; first != last; ++first)
        if (pred(*first))
            ++n;
    return n;
}
template <typename I1, typename S1, typename I2, typename S2, typename Pred>
constexpr ranges::in_in_result<I1, I2> mismatch_loop(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred) {
    for (; first1 != last1 && first2 != last2 && pred(*first1, *first2); ++first1, static_cast<void>(++first2)) {}
    return {std::move(first1), std::move(first2)};
}
// true when [first1, last1) is matched by the sequence at first2
template <typename I1, typename S1, typename I2, typename Pred>
constexpr bool equal_prefix(I1 first1, S1 last1, I2 first2, Pred pred) {
    for (; first1 != last1; ++first1, static_cast<void>(++first2))
        if (!pred(*first1, *first2))
            return false;
    return true;
}
template <typename I1, typename S1, typename I2, typename S2, typename Pred>
constexpr bool equal_both(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred) {
    for (; first1 != last1 && first2 != last2; ++first1, static_cast<void>(++first2))
        if (!pred(*first1, *first2))
            return false;
    return first1 == last1 && first2 == last2;
}

// same compares two elements of the first sequence, cross one of the first with one of the second
template <typename I1, typename S1, typename I2, typename S2, typename Same, typename Cross>
constexpr bool permutation_of(I1 first1, S1 last1, I2 first2, S2 last2, Same same, Cross cross) {
    // The common prefix costs one comparison per element
    for (; first1 != last1 && first2 != last2 && cross(*first1, *first2); ++first1, static_cast<void>(++first2)) {}
    {
        I1 i = first1;
        I2 j = first2;
        for (; i != last1 && j != last2; ++i, static_cast<void>(++j)) {}
        if (i != last1 || j != last2)
            return false;
    }
    for (I1 i = first1; i != last1; ++i) {
        I1 seen = first1;
        while (seen != i && !same(*seen, *i))
            ++seen;
        if (seen != i)
            continue; // already counted
        size_t in2 = 0;
        for (I2 j = first2; j != last2; ++j)
            if (cross(*i, *j))
                ++in2;
        if (in2 == 0)
            return false;
        size_t in1 = 1;
        I1 other = i;
        for (++other; other != last1; ++other)
            if (same(*i, *other))
                ++in1;
        if (in1 != in2)
            return false;
    }
    return true;
}

// matches(element) is true for an element of the run
template <typename I, typename S, typename D, typename Pred>
constexpr ranges::subrange<I> search_run(I first, S last, D count, Pred matches) {
    if (count <= 0)
        return {first, first};
    for (; first != last; ++first) {
        if (!matches(*first))
            continue;
        I start = first;
        for (D n = 1;; ++n) {
            if (n == count)
                return {start, ++first};
            if (++first == last)
                return {first, first};
            if (!matches(*first))
                break;
        }
    }
    return {first, first};
}

template <typename I1, typename S1, typename I2, typename S2, typename Pred>
constexpr ranges::subrange<I1> find_end_pattern(I1 first, S1 last, I2 pattern, S2 pattern_end, Pred pred) {
    I1 end = ranges::next(first, last);
    ranges::subrange<I1> found{end, end};
    if (pattern == pattern_end)
        return found;
    for (;;) {
        auto next = __etl::search_pattern(first, end, pattern, pattern_end, pred);
        if (next.empty())
            return found;
        first = next.begin();
        ++first;
        found = std::move(next);
    }
}

template <typename I, typename S, typename J, typename S2, typename Pred>
constexpr I find_any(I first, S last, J set, S2 set_end, Pred pred) {
    for (; first != last; ++first)
        for (J it = set; it != set_end; ++it)
            if (pred(*first, *it))
                return first;
    return first;
}

template <typename I, typename S, typename Pred> constexpr I adjacent_match(I first, S last, Pred pred) {
    if (first == last)
        return first;
    I next = first;
    for (++next; next != last; ++next, static_cast<void>(++first))
        if (pred(*first, *next))
            return first;
    return next;
}
} // namespace __etl

// [alg.all.of], [alg.any.of], [alg.none.of]
template <typename InputIt, typename Pred> constexpr bool all_of(InputIt first, InputIt last, Pred pred) {
    __etl::negated<Pred> failing{pred};
    return __etl::find_first(first, last, failing) == last;
}
template <typename InputIt, typename Pred> constexpr bool any_of(InputIt first, InputIt last, Pred pred) {
    return __etl::find_first(first, last, pred) != last;
}
template <typename InputIt, typename Pred> constexpr bool none_of(InputIt first, InputIt last, Pred pred) {
    return __etl::find_first(first, last, pred) == last;
}

// [alg.foreach]
template <typename InputIt, typename Function> constexpr Function for_each(InputIt first, InputIt last, Function f) {
    __etl::for_each_loop(first, last, f);
    return f;
}
template <typename InputIt, typename Size, typename Function> constexpr InputIt for_each_n(InputIt first, Size n, Function f) {
    for (auto count = n + 0; count > 0; --count, static_cast<void>(++first))
        f(*first);
    return first;
}

// [alg.find]
template <typename InputIt, typename T> constexpr InputIt find(InputIt first, InputIt last, const T &value) {
    for (; first != last; ++first)
        if (*first == value)
            break;
    return first;
}
template <typename InputIt, typename Pred> constexpr InputIt find_if(InputIt first, InputIt last, Pred pred) {
    return __etl::find_first(first, last, pred);
}
template <typename InputIt, typename Pred> constexpr InputIt find_if_not(InputIt first, InputIt last, Pred pred) {
    __etl::negated<Pred> failing{pred};
    return __etl::find_first(first, last, failing);
}

// [alg.find.end]
template <typename ForwardIt1, typename ForwardIt2, typename Pred>
constexpr ForwardIt1 find_end(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2, ForwardIt2 last2, Pred pred) {
    return __etl::find_end_pattern(first1, last1, first2, last2, pred).begin();
}
template <typename ForwardIt1, typename ForwardIt2>
constexpr ForwardIt1 find_end(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2, ForwardIt2 last2) {
    return __etl::find_end_pattern(first1, last1, first2, last2, __etl::equal_operator{}).begin();
}

// [alg.find.first.of]
template <typename InputIt, typename ForwardIt, typename Pred>
constexpr InputIt find_first_of(InputIt first1, InputIt last1, ForwardIt first2, ForwardIt last2, Pred pred) {
    return __etl::find_any(first1, last1, first2, last2, pred);
}
template <typename InputIt, typename ForwardIt>
constexpr InputIt find_first_of(InputIt first1, InputIt last1, ForwardIt first2, ForwardIt last2) {
    return __etl::find_any(first1, last1, first2, last2, __etl::equal_operator{});
}

// [alg.adjacent.find]
template <typename ForwardIt, typename Pred> constexpr ForwardIt adjacent_find(ForwardIt first, ForwardIt last, Pred pred) {
    return __etl::adjacent_match(first, last, pred);
}
template <typename ForwardIt> constexpr ForwardIt adjacent_find(ForwardIt first, ForwardIt last) {
    return __etl::adjacent_match(first, last, __etl::equal_operator{});
}

// [alg.count]
template <typename InputIt, typename T>
constexpr typename iterator_traits<InputIt>::difference_type count(InputIt first, InputIt last, const T &value) {
    return __etl::count_matches<typename iterator_traits<InputIt>::difference_type>(
        first, last, [&](auto &&e) -> bool { return e == value; });
}
template <typename InputIt, typename Pred>
constexpr typename iterator_traits<InputIt>::difference_type count_if(InputIt first, InputIt last, Pred pred) {
    return __etl::count_matches<typename iterator_traits<InputIt>::difference_type>(first, last, pred);
}

// [mismatch]
template <typename InputIt1, typename InputIt2, typename Pred>
constexpr pair<InputIt1, InputIt2> mismatch(InputIt1 first1, InputIt1 last1, InputIt2 first2, Pred pred) {
    for (; first1 != last1 && pred(*first1, *first2); ++first1, static_cast<void>(++first2)) {}
    return {first1, first2};
}
template <typename InputIt1, typename InputIt2>
constexpr pair<InputIt1, InputIt2> mismatch(InputIt1 first1, InputIt1 last1, InputIt2 first2) {
    return std::mismatch(first1, last1, first2, __etl::equal_operator{});
}
template <typename InputIt1, typename InputIt2, typename Pred>
constexpr pair<InputIt1, InputIt2> mismatch(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, Pred pred) {
    auto end = __etl::mismatch_loop(first1, last1, first2, last2, pred);
    return {end.in1, end.in2};
}
template <typename InputIt1, typename InputIt2>
constexpr pair<InputIt1, InputIt2> mismatch(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2) {
    return std::mismatch(first1, last1, first2, last2, __etl::equal_operator{});
}

// [alg.equal]
template <typename InputIt1, typename InputIt2, typename Pred>
constexpr bool equal(InputIt1 first1, InputIt1 last1, InputIt2 first2, Pred pred) {
    return __etl::equal_prefix(first1, last1, first2, pred);
}
template <typename InputIt1, typename InputIt2> constexpr bool equal(InputIt1 first1, InputIt1 last1, InputIt2 first2) {
    return __etl::equal_prefix(first1, last1, first2, __etl::equal_operator{});
}
template <typename InputIt1, typename InputIt2, typename Pred>
constexpr bool equal(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, Pred pred) {
    if constexpr (__etl::classic_ops::random_access<InputIt1> && __etl::classic_ops::random_access<InputIt2>) {
        if (last1 - first1 != last2 - first2)
            return false;
    }
    return __etl::equal_both(first1, last1, first2, last2, pred);
}
template <typename InputIt1, typename InputIt2>
constexpr bool equal(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2) {
    return std::equal(first1, last1, first2, last2, __etl::equal_operator{});
}

// [alg.is.permutation]
template <typename ForwardIt1, typename ForwardIt2, typename Pred>
constexpr bool is_permutation(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2, ForwardIt2 last2, Pred pred) {
    if constexpr (__etl::classic_ops::random_access<ForwardIt1> && __etl::classic_ops::random_access<ForwardIt2>) {
        if (last1 - first1 != last2 - first2)
            return false;
    }
    return __etl::permutation_of(first1, last1, first2, last2, pred, pred);
}
template <typename ForwardIt1, typename ForwardIt2>
constexpr bool is_permutation(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2, ForwardIt2 last2) {
    return std::is_permutation(first1, last1, first2, last2, __etl::equal_operator{});
}
template <typename ForwardIt1, typename ForwardIt2, typename Pred>
constexpr bool is_permutation(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2, Pred pred) {
    ForwardIt2 last2 = first2;
    std::advance(last2, std::distance(first1, last1));
    return __etl::permutation_of(first1, last1, first2, last2, pred, pred);
}
template <typename ForwardIt1, typename ForwardIt2>
constexpr bool is_permutation(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2) {
    return std::is_permutation(first1, last1, first2, __etl::equal_operator{});
}

// [alg.search]
template <typename ForwardIt1, typename ForwardIt2, typename Pred>
constexpr ForwardIt1 search(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2, ForwardIt2 last2, Pred pred) {
    return __etl::search_pattern(first1, last1, first2, last2, pred).begin();
}
template <typename ForwardIt1, typename ForwardIt2>
constexpr ForwardIt1 search(ForwardIt1 first1, ForwardIt1 last1, ForwardIt2 first2, ForwardIt2 last2) {
    return __etl::search_pattern(first1, last1, first2, last2).begin();
}
template <typename ForwardIt, typename Searcher>
constexpr ForwardIt search(ForwardIt first, ForwardIt last, const Searcher &searcher) {
    return searcher(first, last).first;
}
template <typename ForwardIt, typename Size, typename T, typename Pred>
constexpr ForwardIt search_n(ForwardIt first, ForwardIt last, Size count, const T &value, Pred pred) {
    return __etl::search_run(first, last, count + 0, [&](auto &&e) -> bool { return pred(e, value); }).begin();
}
template <typename ForwardIt, typename Size, typename T>
constexpr ForwardIt search_n(ForwardIt first, ForwardIt last, Size count, const T &value) {
    return std::search_n(first, last, count, value, __etl::equal_operator{});
}

namespace __etl {
struct all_of_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr bool operator()(I first, S last, Pred pred, Proj proj = {}) const {
        for (; first != last; ++first)
            if (!__etl::invoke(pred, __etl::invoke(proj, *first)))
                return false;
        return true;
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr bool operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct any_of_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr bool operator()(I first, S last, Pred pred, Proj proj = {}) const {
        for (; first != last; ++first)
            if (__etl::invoke(pred, __etl::invoke(proj, *first)))
                return true;
        return false;
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr bool operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct none_of_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr bool operator()(I first, S last, Pred pred, Proj proj = {}) const {
        return !any_of_fn{}(std::move(first), std::move(last), std::move(pred), std::move(proj));
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr bool operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};

struct for_each_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirectly_unary_invocable<projected<I, Proj>> Fun>
    constexpr ranges::in_fun_result<I, Fun> operator()(I first, S last, Fun f, Proj proj = {}) const {
        for (; first != last; ++first)
            __etl::invoke(f, __etl::invoke(proj, *first));
        return {std::move(first), std::move(f)};
    }
    template <ranges::input_range R, typename Proj = identity,
              indirectly_unary_invocable<projected<ranges::iterator_t<R>, Proj>> Fun>
    constexpr ranges::in_fun_result<ranges::borrowed_iterator_t<R>, Fun> operator()(R &&r, Fun f, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(f), std::move(proj));
    }
};
struct for_each_n_fn {
    template <input_iterator I, typename Proj = identity, indirectly_unary_invocable<projected<I, Proj>> Fun>
    constexpr ranges::in_fun_result<I, Fun> operator()(I first, iter_difference_t<I> n, Fun f, Proj proj = {}) const {
        for (; n > 0; --n, static_cast<void>(++first))
            __etl::invoke(f, __etl::invoke(proj, *first));
        return {std::move(first), std::move(f)};
    }
};

struct find_fn {
    template <input_iterator I, sentinel_for<I> S, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T *>
    constexpr I operator()(I first, S last, const T &value, Proj proj = {}) const {
        equals_value matches{value, proj};
        return __etl::find_first(std::move(first), std::move(last), matches);
    }
    template <ranges::input_range R, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T *>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, const T &value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(proj));
    }
};
struct find_if_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr I operator()(I first, S last, Pred pred, Proj proj = {}) const {
        projected_unary matches{pred, proj};
        return __etl::find_first(std::move(first), std::move(last), matches);
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct find_if_not_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr I operator()(I first, S last, Pred pred, Proj proj = {}) const {
        for (; first != last; ++first)
            if (!__etl::invoke(pred, __etl::invoke(proj, *first)))
                break;
        return first;
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};

// [alg.find.last]
template <typename I, typename S, typename Pred> constexpr ranges::subrange<I> find_last_match(I first, S last, Pred pred) {
    if constexpr (bidirectional_iterator<I> && same_as<I, S>) {
        for (I it = last; it != first;)
            if (pred(*--it))
                return {std::move(it), std::move(last)};
        return {last, last};
    } else {
        I found{};
        bool any = false;
        for (; first != last; ++first)
            if (pred(*first)) {
                found = first;
                any = true;
            }
        return {any ? std::move(found) : first, first};
    }
}
struct find_last_fn {
    template <forward_iterator I, sentinel_for<I> S, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T *>
    constexpr ranges::subrange<I> operator()(I first, S last, const T &value, Proj proj = {}) const {
        return __etl::find_last_match(std::move(first), std::move(last), equals_value{value, proj});
    }
    template <ranges::forward_range R, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T *>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, const T &value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(proj));
    }
};
struct find_last_if_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr ranges::subrange<I> operator()(I first, S last, Pred pred, Proj proj = {}) const {
        return __etl::find_last_match(std::move(first), std::move(last), projected_unary{pred, proj});
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};
struct find_last_if_not_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr ranges::subrange<I> operator()(I first, S last, Pred pred, Proj proj = {}) const {
        projected_unary matches{pred, proj};
        return __etl::find_last_match(std::move(first), std::move(last), negated{matches});
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};

struct find_end_fn {
    template <forward_iterator I1, sentinel_for<I1> S1, forward_iterator I2, sentinel_for<I2> S2,
              typename Pred = ranges::equal_to, typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr ranges::subrange<I1> operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                                              Proj2 proj2 = {}) const {
        return __etl::find_end_pattern(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                       projected_binary{pred, proj1, proj2});
    }
    template <ranges::forward_range R1, ranges::forward_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr ranges::borrowed_subrange_t<R1> operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {},
                                                         Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(pred),
                       std::move(proj1), std::move(proj2));
    }
};
struct find_first_of_fn {
    template <input_iterator I1, sentinel_for<I1> S1, forward_iterator I2, sentinel_for<I2> S2,
              typename Pred = ranges::equal_to, typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr I1 operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                            Proj2 proj2 = {}) const {
        return __etl::find_any(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                               projected_binary{pred, proj1, proj2});
    }
    template <ranges::input_range R1, ranges::forward_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr ranges::borrowed_iterator_t<R1> operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {},
                                                         Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(pred),
                       std::move(proj1), std::move(proj2));
    }
};
struct adjacent_find_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_binary_predicate<projected<I, Proj>, projected<I, Proj>> Pred = ranges::equal_to>
    constexpr I operator()(I first, S last, Pred pred = {}, Proj proj = {}) const {
        return __etl::adjacent_match(std::move(first), std::move(last), projected_order(pred, proj));
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_binary_predicate<projected<ranges::iterator_t<R>, Proj>, projected<ranges::iterator_t<R>, Proj>> Pred =
                  ranges::equal_to>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Pred pred = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};

struct count_fn {
    template <input_iterator I, sentinel_for<I> S, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T *>
    constexpr iter_difference_t<I> operator()(I first, S last, const T &value, Proj proj = {}) const {
        return __etl::count_matches<iter_difference_t<I>>(std::move(first), std::move(last), equals_value{value, proj});
    }
    template <ranges::input_range R, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T *>
    constexpr ranges::range_difference_t<R> operator()(R &&r, const T &value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(proj));
    }
};
struct count_if_fn {
    template <input_iterator I, sentinel_for<I> S, typename Proj = identity, indirect_unary_predicate<projected<I, Proj>> Pred>
    constexpr iter_difference_t<I> operator()(I first, S last, Pred pred, Proj proj = {}) const {
        return __etl::count_matches<iter_difference_t<I>>(std::move(first), std::move(last), projected_unary{pred, proj});
    }
    template <ranges::input_range R, typename Proj = identity,
              indirect_unary_predicate<projected<ranges::iterator_t<R>, Proj>> Pred>
    constexpr ranges::range_difference_t<R> operator()(R &&r, Pred pred, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(pred), std::move(proj));
    }
};

struct mismatch_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, typename Pred = ranges::equal_to,
              typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr ranges::in_in_result<I1, I2> operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {},
                                                      Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return __etl::mismatch_loop(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                    projected_binary{pred, proj1, proj2});
    }
    template <ranges::input_range R1, ranges::input_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr ranges::in_in_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>>
    operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(pred),
                       std::move(proj1), std::move(proj2));
    }
};
struct equal_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, typename Pred = ranges::equal_to,
              typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr bool operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                              Proj2 proj2 = {}) const {
        if constexpr (sized_sentinel_for<S1, I1> && sized_sentinel_for<S2, I2>) {
            if (last1 - first1 != last2 - first2)
                return false;
        }
        return __etl::equal_both(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                 projected_binary{pred, proj1, proj2});
    }
    template <ranges::input_range R1, ranges::input_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr bool operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        if constexpr (ranges::sized_range<R1> && ranges::sized_range<R2>) {
            if (ranges::distance(r1) != ranges::distance(r2))
                return false;
        }
        return __etl::equal_both(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2),
                                 projected_binary{pred, proj1, proj2});
    }
};
struct is_permutation_fn {
    template <forward_iterator I1, sentinel_for<I1> S1, forward_iterator I2, sentinel_for<I2> S2, typename Proj1 = identity,
              typename Proj2 = identity,
              indirect_equivalence_relation<projected<I1, Proj1>, projected<I2, Proj2>> Pred = ranges::equal_to>
    constexpr bool operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                              Proj2 proj2 = {}) const {
        if constexpr (sized_sentinel_for<S1, I1> && sized_sentinel_for<S2, I2>) {
            if (last1 - first1 != last2 - first2)
                return false;
        }
        return __etl::permutation_of(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                     projected_order(pred, proj1), projected_binary{pred, proj1, proj2});
    }
    template <ranges::forward_range R1, ranges::forward_range R2, typename Proj1 = identity, typename Proj2 = identity,
              indirect_equivalence_relation<projected<ranges::iterator_t<R1>, Proj1>, projected<ranges::iterator_t<R2>, Proj2>>
                  Pred = ranges::equal_to>
    constexpr bool operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        if constexpr (ranges::sized_range<R1> && ranges::sized_range<R2>) {
            if (ranges::distance(r1) != ranges::distance(r2))
                return false;
        }
        return __etl::permutation_of(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2),
                                     projected_order(pred, proj1), projected_binary{pred, proj1, proj2});
    }
};

struct search_fn {
    template <forward_iterator I1, sentinel_for<I1> S1, forward_iterator I2, sentinel_for<I2> S2,
              typename Pred = ranges::equal_to, typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr ranges::subrange<I1> operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                                              Proj2 proj2 = {}) const {
        return __etl::search_pattern(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                     projected_binary{pred, proj1, proj2});
    }
    template <ranges::forward_range R1, ranges::forward_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr ranges::borrowed_subrange_t<R1> operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {},
                                                         Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(pred),
                       std::move(proj1), std::move(proj2));
    }
};
struct search_n_fn {
    template <forward_iterator I, sentinel_for<I> S, typename T, typename Pred = ranges::equal_to, typename Proj = identity>
        requires indirectly_comparable<I, const T *, Pred, Proj>
    constexpr ranges::subrange<I> operator()(I first, S last, iter_difference_t<I> count, const T &value, Pred pred = {},
                                             Proj proj = {}) const {
        return __etl::search_run(std::move(first), std::move(last), count, [&](auto &&e) -> bool {
            return __etl::invoke(pred, __etl::invoke(proj, std::forward<decltype(e)>(e)), value);
        });
    }
    template <ranges::forward_range R, typename T, typename Pred = ranges::equal_to, typename Proj = identity>
        requires indirectly_comparable<ranges::iterator_t<R>, const T *, Pred, Proj>
    constexpr ranges::borrowed_subrange_t<R> operator()(R &&r, ranges::range_difference_t<R> count, const T &value,
                                                        Pred pred = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), count, value, std::move(pred), std::move(proj));
    }
};

// [alg.contains]
struct contains_fn {
    template <input_iterator I, sentinel_for<I> S, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<I, Proj>, const T *>
    constexpr bool operator()(I first, S last, const T &value, Proj proj = {}) const {
        equals_value matches{value, proj};
        return __etl::find_first(std::move(first), last, matches) != last;
    }
    template <ranges::input_range R, typename T, typename Proj = identity>
        requires indirect_binary_predicate<ranges::equal_to, projected<ranges::iterator_t<R>, Proj>, const T *>
    constexpr bool operator()(R &&r, const T &value, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), value, std::move(proj));
    }
};
struct contains_subrange_fn {
    template <forward_iterator I1, sentinel_for<I1> S1, forward_iterator I2, sentinel_for<I2> S2,
              typename Pred = ranges::equal_to, typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr bool operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                              Proj2 proj2 = {}) const {
        return first2 == last2 || !search_fn{}(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                               std::move(pred), std::move(proj1), std::move(proj2))
                                       .empty();
    }
    template <ranges::forward_range R1, ranges::forward_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr bool operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(pred),
                       std::move(proj1), std::move(proj2));
    }
};

// [alg.starts.with], [alg.ends.with]
struct starts_with_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, typename Pred = ranges::equal_to,
              typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr bool operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                              Proj2 proj2 = {}) const {
        return __etl::mismatch_loop(std::move(first1), std::move(last1), std::move(first2), last2,
                                    projected_binary{pred, proj1, proj2})
                   .in2 == last2;
    }
    template <ranges::input_range R1, ranges::input_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr bool operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(pred),
                       std::move(proj1), std::move(proj2));
    }
};
struct ends_with_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, typename Pred = ranges::equal_to,
              typename Proj1 = identity, typename Proj2 = identity>
        requires(forward_iterator<I1> || sized_sentinel_for<S1, I1>) && (forward_iterator<I2> || sized_sentinel_for<S2, I2>) &&
                indirectly_comparable<I1, I2, Pred, Proj1, Proj2>
    constexpr bool operator()(I1 first1, S1 last1, I2 first2, S2 last2, Pred pred = {}, Proj1 proj1 = {},
                              Proj2 proj2 = {}) const {
        const auto n1 = length(first1, last1);
        const auto n2 = length(first2, last2);
        return compare_tail(std::move(first1), std::move(last1), n1, std::move(first2), std::move(last2), n2, pred, proj1,
                            proj2);
    }
    template <ranges::input_range R1, ranges::input_range R2, typename Pred = ranges::equal_to, typename Proj1 = identity,
              typename Proj2 = identity>
        requires(ranges::forward_range<R1> || ranges::sized_range<R1>) &&
                (ranges::forward_range<R2> || ranges::sized_range<R2>) &&
                indirectly_comparable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, Pred, Proj1, Proj2>
    constexpr bool operator()(R1 &&r1, R2 &&r2, Pred pred = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        const auto n1 = ranges::distance(r1);
        const auto n2 = ranges::distance(r2);
        return compare_tail(ranges::begin(r1), ranges::end(r1), n1, ranges::begin(r2), ranges::end(r2), n2, pred, proj1, proj2);
    }

private:
    template <typename I, typename S> static constexpr iter_difference_t<I> length(const I &first, const S &last) {
        if constexpr (sized_sentinel_for<S, I>)
            return last - first;
        else
            return ranges::distance(first, last);
    }
    template <typename I1, typename S1, typename I2, typename S2, typename Pred, typename Proj1, typename Proj2>
    static constexpr bool compare_tail(I1 first1, S1 last1, iter_difference_t<I1> n1, I2 first2, S2 last2,
                                       iter_difference_t<I2> n2, Pred &pred, Proj1 &proj1, Proj2 &proj2) {
        if (n1 < n2)
            return false;
        ranges::advance(first1, n1 - static_cast<iter_difference_t<I1>>(n2));
        return __etl::equal_both(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                 projected_binary{pred, proj1, proj2});
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::all_of_fn all_of{};
inline constexpr __etl::any_of_fn any_of{};
inline constexpr __etl::none_of_fn none_of{};
template <typename I, typename F> using for_each_result = in_fun_result<I, F>;
inline constexpr __etl::for_each_fn for_each{};
template <typename I, typename F> using for_each_n_result = in_fun_result<I, F>;
inline constexpr __etl::for_each_n_fn for_each_n{};
inline constexpr __etl::find_fn find{};
inline constexpr __etl::find_if_fn find_if{};
inline constexpr __etl::find_if_not_fn find_if_not{};
inline constexpr __etl::find_last_fn find_last{};
inline constexpr __etl::find_last_if_fn find_last_if{};
inline constexpr __etl::find_last_if_not_fn find_last_if_not{};
inline constexpr __etl::find_end_fn find_end{};
inline constexpr __etl::find_first_of_fn find_first_of{};
inline constexpr __etl::adjacent_find_fn adjacent_find{};
inline constexpr __etl::count_fn count{};
inline constexpr __etl::count_if_fn count_if{};
template <typename I1, typename I2> using mismatch_result = in_in_result<I1, I2>;
inline constexpr __etl::mismatch_fn mismatch{};
inline constexpr __etl::equal_fn equal{};
inline constexpr __etl::is_permutation_fn is_permutation{};
inline constexpr __etl::search_fn search{};
inline constexpr __etl::search_n_fn search_n{};
inline constexpr __etl::contains_fn contains{};
inline constexpr __etl::contains_subrange_fn contains_subrange{};
inline constexpr __etl::starts_with_fn starts_with{};
inline constexpr __etl::ends_with_fn ends_with{};
} // namespace ranges

} // namespace std
