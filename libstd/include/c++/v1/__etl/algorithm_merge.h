/// @file __etl/algorithm_merge.h
/// @brief Merges and set operations on sorted ranges ([alg.merge], [alg.set.operations]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_binary.h"
#include "algorithm_modifying.h"

namespace std {

namespace __etl {
template <typename I1, typename S1, typename I2, typename S2, typename O, typename Pred>
constexpr ranges::in_in_out_result<I1, I2, O> merge_loop(I1 first1, S1 last1, I2 first2, S2 last2, O out, Pred less) {
    for (; first1 != last1 && first2 != last2; ++out) {
        if (less(*first2, *first1)) {
            *out = *first2;
            ++first2;
        } else {
            *out = *first1;
            ++first1;
        }
    }
    auto rest1 = __etl::copy_loop(std::move(first1), std::move(last1), std::move(out));
    auto rest2 = __etl::copy_loop(std::move(first2), std::move(last2), std::move(rest1.out));
    return {std::move(rest1.in), std::move(rest2.in), std::move(rest2.out)};
}
// [includes]: less1(element of 2, element of 1), less2 the other way round
template <typename I1, typename S1, typename I2, typename S2, typename Less21, typename Less12>
constexpr bool includes_loop(I1 first1, S1 last1, I2 first2, S2 last2, Less21 less21, Less12 less12) {
    for (; first2 != last2; ++first1) {
        if (first1 == last1 || less21(*first2, *first1))
            return false;
        if (!less12(*first1, *first2))
            ++first2;
    }
    return true;
}
template <typename I1, typename S1, typename I2, typename S2, typename O, typename Less12, typename Less21>
constexpr ranges::in_in_out_result<I1, I2, O> union_loop(I1 first1, S1 last1, I2 first2, S2 last2, O out, Less12 less12,
                                                         Less21 less21) {
    for (; first1 != last1 && first2 != last2; ++out) {
        if (less21(*first2, *first1)) {
            *out = *first2;
            ++first2;
        } else {
            *out = *first1;
            if (!less12(*first1, *first2))
                ++first2;
            ++first1;
        }
    }
    auto rest1 = __etl::copy_loop(std::move(first1), std::move(last1), std::move(out));
    auto rest2 = __etl::copy_loop(std::move(first2), std::move(last2), std::move(rest1.out));
    return {std::move(rest1.in), std::move(rest2.in), std::move(rest2.out)};
}
// ConsumeAll: ranges::set_intersection returns the ends of both inputs, the std overload stops at the first one
template <bool ConsumeAll, typename I1, typename S1, typename I2, typename S2, typename O, typename Less12, typename Less21>
constexpr ranges::in_in_out_result<I1, I2, O> intersection_loop(I1 first1, S1 last1, I2 first2, S2 last2, O out, Less12 less12,
                                                                Less21 less21) {
    while (first1 != last1 && first2 != last2) {
        if (less12(*first1, *first2)) {
            ++first1;
        } else if (less21(*first2, *first1)) {
            ++first2;
        } else {
            *out = *first1;
            ++out;
            ++first1;
            ++first2;
        }
    }
    if constexpr (ConsumeAll) {
        while (first1 != last1)
            ++first1;
        while (first2 != last2)
            ++first2;
    }
    return {std::move(first1), std::move(first2), std::move(out)};
}
template <typename I1, typename S1, typename I2, typename S2, typename O, typename Less12, typename Less21>
constexpr ranges::in_out_result<I1, O> difference_loop(I1 first1, S1 last1, I2 first2, S2 last2, O out, Less12 less12,
                                                       Less21 less21) {
    while (first1 != last1 && first2 != last2) {
        if (less12(*first1, *first2)) {
            *out = *first1;
            ++out;
            ++first1;
        } else {
            if (!less21(*first2, *first1))
                ++first1;
            ++first2;
        }
    }
    return __etl::copy_loop(std::move(first1), std::move(last1), std::move(out));
}
template <typename I1, typename S1, typename I2, typename S2, typename O, typename Less12, typename Less21>
constexpr ranges::in_in_out_result<I1, I2, O> symmetric_loop(I1 first1, S1 last1, I2 first2, S2 last2, O out, Less12 less12,
                                                             Less21 less21) {
    while (first1 != last1 && first2 != last2) {
        if (less12(*first1, *first2)) {
            *out = *first1;
            ++out;
            ++first1;
        } else if (less21(*first2, *first1)) {
            *out = *first2;
            ++out;
            ++first2;
        } else {
            ++first1;
            ++first2;
        }
    }
    auto rest1 = __etl::copy_loop(std::move(first1), std::move(last1), std::move(out));
    auto rest2 = __etl::copy_loop(std::move(first2), std::move(last2), std::move(rest1.out));
    return {std::move(rest1.in), std::move(rest2.in), std::move(rest2.out)};
}

// Merges [first, middle) of length n1 and [middle, last) of length n2 without a buffer: rotations, O(n log n) comparisons
template <typename Ops, typename I, typename Comp>
void inplace_merge_n(I first, I middle, I last, typename Ops::template difference<I> n1,
                     typename Ops::template difference<I> n2, Comp &comp) {
    while (n1 > 0 && n2 > 0) {
        if (n1 == 1 && n2 == 1) {
            if (comp(*middle, *first))
                Ops::swap(first, middle);
            return;
        }
        I cut1 = first;
        I cut2 = middle;
        typename Ops::template difference<I> left1 = 0, left2 = 0;
        if (n1 > n2) {
            left1 = n1 / 2;
            Ops::advance(cut1, left1);
            // The pivot is dereferenced at each comparison: a const T & would not suit every projection
            cut2 = __etl::partition_point_n<Ops>(middle, n2, [&](auto &&e) -> bool { return comp(e, *cut1); });
            left2 = Ops::distance(middle, cut2);
        } else {
            left2 = n2 / 2;
            Ops::advance(cut2, left2);
            cut1 = __etl::partition_point_n<Ops>(first, n1, [&](auto &&e) -> bool { return !comp(*cut2, e); });
            left1 = Ops::distance(first, cut1);
        }
        I joint = __etl::rotate_range<Ops>(cut1, middle, cut2).begin();
        // Recursion on the shorter part bounds the depth by log2
        if (left1 + left2 < (n1 - left1) + (n2 - left2)) {
            __etl::inplace_merge_n<Ops>(first, cut1, joint, left1, left2, comp);
            first = joint;
            middle = cut2;
            n1 -= left1;
            n2 -= left2;
        } else {
            __etl::inplace_merge_n<Ops>(joint, cut2, last, n1 - left1, n2 - left2, comp);
            last = joint;
            middle = cut1;
            n1 = left1;
            n2 = left2;
        }
    }
}
} // namespace __etl

template <typename InputIt1, typename InputIt2, typename OutputIt, typename Compare>
constexpr OutputIt merge(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result, Compare comp) {
    return __etl::merge_loop(first1, last1, first2, last2, result, [&](auto &&a, auto &&b) -> bool { return comp(a, b); }).out;
}
template <typename InputIt1, typename InputIt2, typename OutputIt>
constexpr OutputIt merge(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result) {
    return std::merge(first1, last1, first2, last2, result, __etl::less_operator{});
}
template <typename BidirIt, typename Compare> void inplace_merge(BidirIt first, BidirIt middle, BidirIt last, Compare comp) {
    __etl::inplace_merge_n<__etl::classic_ops>(first, middle, last, std::distance(first, middle), std::distance(middle, last),
                                               comp);
}
template <typename BidirIt> void inplace_merge(BidirIt first, BidirIt middle, BidirIt last) {
    std::inplace_merge(first, middle, last, __etl::less_operator{});
}
template <typename InputIt1, typename InputIt2, typename Compare>
constexpr bool includes(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, Compare comp) {
    auto less = [&](auto &&a, auto &&b) -> bool { return comp(a, b); };
    return __etl::includes_loop(first1, last1, first2, last2, less, less);
}
template <typename InputIt1, typename InputIt2>
constexpr bool includes(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2) {
    return std::includes(first1, last1, first2, last2, __etl::less_operator{});
}
template <typename InputIt1, typename InputIt2, typename OutputIt, typename Compare>
constexpr OutputIt set_union(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result, Compare comp) {
    auto less = [&](auto &&a, auto &&b) -> bool { return comp(a, b); };
    return __etl::union_loop(first1, last1, first2, last2, result, less, less).out;
}
template <typename InputIt1, typename InputIt2, typename OutputIt>
constexpr OutputIt set_union(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result) {
    return std::set_union(first1, last1, first2, last2, result, __etl::less_operator{});
}
template <typename InputIt1, typename InputIt2, typename OutputIt, typename Compare>
constexpr OutputIt set_intersection(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result,
                                    Compare comp) {
    auto less = [&](auto &&a, auto &&b) -> bool { return comp(a, b); };
    return __etl::intersection_loop<false>(first1, last1, first2, last2, result, less, less).out;
}
template <typename InputIt1, typename InputIt2, typename OutputIt>
constexpr OutputIt set_intersection(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result) {
    return std::set_intersection(first1, last1, first2, last2, result, __etl::less_operator{});
}
template <typename InputIt1, typename InputIt2, typename OutputIt, typename Compare>
constexpr OutputIt set_difference(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result,
                                  Compare comp) {
    auto less = [&](auto &&a, auto &&b) -> bool { return comp(a, b); };
    return __etl::difference_loop(first1, last1, first2, last2, result, less, less).out;
}
template <typename InputIt1, typename InputIt2, typename OutputIt>
constexpr OutputIt set_difference(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result) {
    return std::set_difference(first1, last1, first2, last2, result, __etl::less_operator{});
}
template <typename InputIt1, typename InputIt2, typename OutputIt, typename Compare>
constexpr OutputIt set_symmetric_difference(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result,
                                            Compare comp) {
    auto less = [&](auto &&a, auto &&b) -> bool { return comp(a, b); };
    return __etl::symmetric_loop(first1, last1, first2, last2, result, less, less).out;
}
template <typename InputIt1, typename InputIt2, typename OutputIt>
constexpr OutputIt set_symmetric_difference(InputIt1 first1, InputIt1 last1, InputIt2 first2, InputIt2 last2, OutputIt result) {
    return std::set_symmetric_difference(first1, last1, first2, last2, result, __etl::less_operator{});
}

namespace __etl {
struct merge_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, weakly_incrementable O,
              typename Comp = ranges::less, typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<I1, I2, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<I1, I2, O> operator()(I1 first1, S1 last1, I2 first2, S2 last2, O out, Comp comp = {},
                                                             Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return __etl::merge_loop(std::move(first1), std::move(last1), std::move(first2), std::move(last2), std::move(out),
                                 projected_binary{comp, proj2, proj1});
    }
    template <ranges::input_range R1, ranges::input_range R2, weakly_incrementable O, typename Comp = ranges::less,
              typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>, O>
    operator()(R1 &&r1, R2 &&r2, O out, Comp comp = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(out), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
struct set_union_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, weakly_incrementable O,
              typename Comp = ranges::less, typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<I1, I2, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<I1, I2, O> operator()(I1 first1, S1 last1, I2 first2, S2 last2, O out, Comp comp = {},
                                                             Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return __etl::union_loop(std::move(first1), std::move(last1), std::move(first2), std::move(last2), std::move(out),
                                 projected_binary{comp, proj1, proj2}, projected_binary{comp, proj2, proj1});
    }
    template <ranges::input_range R1, ranges::input_range R2, weakly_incrementable O, typename Comp = ranges::less,
              typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>, O>
    operator()(R1 &&r1, R2 &&r2, O out, Comp comp = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(out), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
struct set_intersection_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, weakly_incrementable O,
              typename Comp = ranges::less, typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<I1, I2, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<I1, I2, O> operator()(I1 first1, S1 last1, I2 first2, S2 last2, O out, Comp comp = {},
                                                             Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return __etl::intersection_loop<true>(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                              std::move(out), projected_binary{comp, proj1, proj2},
                                              projected_binary{comp, proj2, proj1});
    }
    template <ranges::input_range R1, ranges::input_range R2, weakly_incrementable O, typename Comp = ranges::less,
              typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>, O>
    operator()(R1 &&r1, R2 &&r2, O out, Comp comp = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(out), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
struct set_difference_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, weakly_incrementable O,
              typename Comp = ranges::less, typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<I1, I2, O, Comp, Proj1, Proj2>
    constexpr ranges::in_out_result<I1, O> operator()(I1 first1, S1 last1, I2 first2, S2 last2, O out, Comp comp = {},
                                                      Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return __etl::difference_loop(std::move(first1), std::move(last1), std::move(first2), std::move(last2), std::move(out),
                                      projected_binary{comp, proj1, proj2}, projected_binary{comp, proj2, proj1});
    }
    template <ranges::input_range R1, ranges::input_range R2, weakly_incrementable O, typename Comp = ranges::less,
              typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, O, Comp, Proj1, Proj2>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R1>, O> operator()(R1 &&r1, R2 &&r2, O out, Comp comp = {},
                                                                                   Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(out), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
struct set_symmetric_difference_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, weakly_incrementable O,
              typename Comp = ranges::less, typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<I1, I2, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<I1, I2, O> operator()(I1 first1, S1 last1, I2 first2, S2 last2, O out, Comp comp = {},
                                                             Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return __etl::symmetric_loop(std::move(first1), std::move(last1), std::move(first2), std::move(last2), std::move(out),
                                     projected_binary{comp, proj1, proj2}, projected_binary{comp, proj2, proj1});
    }
    template <ranges::input_range R1, ranges::input_range R2, weakly_incrementable O, typename Comp = ranges::less,
              typename Proj1 = identity, typename Proj2 = identity>
        requires mergeable<ranges::iterator_t<R1>, ranges::iterator_t<R2>, O, Comp, Proj1, Proj2>
    constexpr ranges::in_in_out_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>, O>
    operator()(R1 &&r1, R2 &&r2, O out, Comp comp = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(out), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
struct includes_fn {
    template <input_iterator I1, sentinel_for<I1> S1, input_iterator I2, sentinel_for<I2> S2, typename Proj1 = identity,
              typename Proj2 = identity,
              indirect_strict_weak_order<projected<I1, Proj1>, projected<I2, Proj2>> Comp = ranges::less>
    constexpr bool operator()(I1 first1, S1 last1, I2 first2, S2 last2, Comp comp = {}, Proj1 proj1 = {},
                              Proj2 proj2 = {}) const {
        return __etl::includes_loop(std::move(first1), std::move(last1), std::move(first2), std::move(last2),
                                    projected_binary{comp, proj2, proj1}, projected_binary{comp, proj1, proj2});
    }
    template <ranges::input_range R1, ranges::input_range R2, typename Proj1 = identity, typename Proj2 = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R1>, Proj1>, projected<ranges::iterator_t<R2>, Proj2>>
                  Comp = ranges::less>
    constexpr bool operator()(R1 &&r1, R2 &&r2, Comp comp = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r1), ranges::end(r1), ranges::begin(r2), ranges::end(r2), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
struct inplace_merge_fn {
    template <bidirectional_iterator I, sentinel_for<I> S, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<I, Comp, Proj>
    I operator()(I first, I middle, S last, Comp comp = {}, Proj proj = {}) const {
        I end = ranges::next(middle, std::move(last));
        auto order = projected_order(comp, proj);
        __etl::inplace_merge_n<range_ops>(first, middle, end, ranges::distance(first, middle), ranges::distance(middle, end),
                                          order);
        return end;
    }
    template <ranges::bidirectional_range R, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<ranges::iterator_t<R>, Comp, Proj>
    ranges::borrowed_iterator_t<R> operator()(R &&r, ranges::iterator_t<R> middle, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), std::move(middle), ranges::end(r), std::move(comp), std::move(proj));
    }
};
} // namespace __etl

namespace ranges {
template <typename I1, typename I2, typename O> using merge_result = in_in_out_result<I1, I2, O>;
inline constexpr __etl::merge_fn merge{};
inline constexpr __etl::inplace_merge_fn inplace_merge{};
inline constexpr __etl::includes_fn includes{};
template <typename I1, typename I2, typename O> using set_union_result = in_in_out_result<I1, I2, O>;
inline constexpr __etl::set_union_fn set_union{};
template <typename I1, typename I2, typename O> using set_intersection_result = in_in_out_result<I1, I2, O>;
inline constexpr __etl::set_intersection_fn set_intersection{};
template <typename I, typename O> using set_difference_result = in_out_result<I, O>;
inline constexpr __etl::set_difference_fn set_difference{};
template <typename I1, typename I2, typename O> using set_symmetric_difference_result = in_in_out_result<I1, I2, O>;
inline constexpr __etl::set_symmetric_difference_fn set_symmetric_difference{};
} // namespace ranges

} // namespace std
