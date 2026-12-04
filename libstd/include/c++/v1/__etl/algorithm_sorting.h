/// @file __etl/algorithm_sorting.h
/// @brief Sorting and related operations ([alg.sort], [alg.nth.element]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_heap.h"
#include "algorithm_merge.h"

namespace std {

namespace __etl {
// Adjacent swaps, so that proxy and move only elements need nothing else
template <typename Ops, typename I, typename Comp> constexpr void insertion_sort(I first, I last, Comp &comp) {
    if (first == last)
        return;
    I i = first;
    for (++i; i != last; ++i) {
        I hole = i;
        while (hole != first) {
            I previous = hole;
            --previous;
            if (!comp(*hole, *previous))
                break;
            Ops::swap(hole, previous);
            hole = previous;
        }
    }
}

// Quicksort step over at least three elements: returns the final place of a median of three pivot
template <typename Ops, typename I, typename Comp> constexpr I pivot_partition(I first, I last, Comp &comp) {
    I middle = first + (last - first) / 2;
    I back = last - 1;
    // *first becomes the median of the three, and an element not smaller than it is left at back
    if (comp(*middle, *first))
        Ops::swap(middle, first);
    if (comp(*back, *middle)) {
        Ops::swap(back, middle);
        if (comp(*middle, *first))
            Ops::swap(middle, first);
    }
    Ops::swap(first, middle);
    // Both scans stop on elements equivalent to the pivot, which splits runs of equal values evenly
    I low = first;
    I high = last;
    for (;;) {
        do
            ++low;
        while (low != back && comp(*low, *first));
        do
            --high;
        while (high != first && comp(*first, *high));
        if (!(low < high))
            break;
        Ops::swap(low, high);
    }
    if (high != first)
        Ops::swap(first, high);
    return high;
}

template <typename D> constexpr int depth_limit(D n) {
    int depth = 0;
    for (; n > 1; n /= 2)
        depth += 2;
    return depth;
}

// Introsort: O(n log n) comparisons, recursion on the smaller side only
template <typename Ops, typename I, typename Comp> constexpr void intro_sort(I first, I last, int depth, Comp &comp) {
    while (last - first > 12) {
        if (depth-- == 0) {
            __etl::heap_make<Ops>(first, last, comp);
            __etl::heap_sort<Ops>(first, last, comp);
            return;
        }
        I pivot = __etl::pivot_partition<Ops>(first, last, comp);
        if (pivot - first < last - (pivot + 1)) {
            __etl::intro_sort<Ops>(first, pivot, depth, comp);
            first = pivot + 1;
        } else {
            __etl::intro_sort<Ops>(pivot + 1, last, depth, comp);
            last = pivot;
        }
    }
    __etl::insertion_sort<Ops>(first, last, comp);
}
template <typename Ops, typename I, typename Comp> constexpr void sort_range(I first, I last, Comp &comp) {
    __etl::intro_sort<Ops>(first, last, __etl::depth_limit(last - first), comp);
}

// Merge sort over in place merges: no allocation, O(n log^2 n) comparisons
template <typename Ops, typename I, typename Comp> void stable_sort_range(I first, I last, Comp &comp) {
    const auto n = last - first;
    if (n <= 8) {
        __etl::insertion_sort<Ops>(first, last, comp);
        return;
    }
    I middle = first + n / 2;
    __etl::stable_sort_range<Ops>(first, middle, comp);
    __etl::stable_sort_range<Ops>(middle, last, comp);
    __etl::inplace_merge_n<Ops>(first, middle, last, middle - first, last - middle, comp);
}

// The smallest elements of [first, last) in [first, middle), as a heap
template <typename Ops, typename I, typename S, typename Comp> constexpr I heap_select(I first, I middle, S last, Comp &comp) {
    __etl::heap_make<Ops>(first, middle, comp);
    const auto n = middle - first;
    I i = middle;
    for (; i != last; ++i)
        if (n > 0 && comp(*i, *first)) {
            Ops::swap(i, first);
            __etl::sift_down<Ops>(first, n, 0, comp);
        }
    return i;
}
template <typename Ops, typename I, typename S, typename Comp>
constexpr I partial_sort_range(I first, I middle, S last, Comp &comp) {
    I end = __etl::heap_select<Ops>(first, middle, last, comp);
    __etl::heap_sort<Ops>(first, middle, comp);
    return end;
}
template <typename Ops, typename I, typename S, typename R, typename Comp, typename InputComp>
constexpr ranges::in_out_result<I, R> partial_sort_copying(I first, S last, R out, R out_end, Comp &comp,
                                                           InputComp &input_less) {
    R end = out;
    for (; first != last && end != out_end; ++first, static_cast<void>(++end))
        *end = *first;
    __etl::heap_make<Ops>(out, end, comp);
    const auto n = end - out;
    for (; first != last; ++first)
        if (n > 0 && input_less(*first, *out)) {
            *out = *first;
            __etl::sift_down<Ops>(out, n, 0, comp);
        }
    __etl::heap_sort<Ops>(out, end, comp);
    return {std::move(first), std::move(end)};
}

// Introselect: linear on average, a heap selection bounds the worst case
template <typename Ops, typename I, typename Comp> constexpr void select_nth(I first, I nth, I last, Comp &comp) {
    if (nth == last)
        return;
    for (int depth = __etl::depth_limit(last - first); last - first > 3; --depth) {
        if (depth == 0) {
            __etl::heap_select<Ops>(first, nth + 1, last, comp);
            Ops::swap(first, nth);
            return;
        }
        I pivot = __etl::pivot_partition<Ops>(first, last, comp);
        if (pivot == nth)
            return;
        if (nth < pivot)
            last = pivot;
        else
            first = pivot + 1;
    }
    __etl::insertion_sort<Ops>(first, last, comp);
}

template <typename I, typename S, typename Comp> constexpr I sorted_until(I first, S last, Comp comp) {
    if (first == last)
        return first;
    I next = first;
    for (++next; next != last; ++next, static_cast<void>(++first))
        if (comp(*next, *first))
            break;
    return next;
}
} // namespace __etl

template <typename RandomIt, typename Compare> constexpr void sort(RandomIt first, RandomIt last, Compare comp) {
    __etl::sort_range<__etl::classic_ops>(first, last, comp);
}
template <typename RandomIt> constexpr void sort(RandomIt first, RandomIt last) {
    std::sort(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare> void stable_sort(RandomIt first, RandomIt last, Compare comp) {
    __etl::stable_sort_range<__etl::classic_ops>(first, last, comp);
}
template <typename RandomIt> void stable_sort(RandomIt first, RandomIt last) {
    std::stable_sort(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare>
constexpr void partial_sort(RandomIt first, RandomIt middle, RandomIt last, Compare comp) {
    __etl::partial_sort_range<__etl::classic_ops>(first, middle, last, comp);
}
template <typename RandomIt> constexpr void partial_sort(RandomIt first, RandomIt middle, RandomIt last) {
    std::partial_sort(first, middle, last, __etl::less_operator{});
}
template <typename InputIt, typename RandomIt, typename Compare>
constexpr RandomIt partial_sort_copy(InputIt first, InputIt last, RandomIt result_first, RandomIt result_last, Compare comp) {
    return __etl::partial_sort_copying<__etl::classic_ops>(first, last, result_first, result_last, comp, comp).out;
}
template <typename InputIt, typename RandomIt>
constexpr RandomIt partial_sort_copy(InputIt first, InputIt last, RandomIt result_first, RandomIt result_last) {
    return std::partial_sort_copy(first, last, result_first, result_last, __etl::less_operator{});
}
template <typename ForwardIt, typename Compare>
constexpr ForwardIt is_sorted_until(ForwardIt first, ForwardIt last, Compare comp) {
    return __etl::sorted_until(first, last, [&](auto &&a, auto &&b) -> bool { return comp(a, b); });
}
template <typename ForwardIt> constexpr ForwardIt is_sorted_until(ForwardIt first, ForwardIt last) {
    return std::is_sorted_until(first, last, __etl::less_operator{});
}
template <typename ForwardIt, typename Compare> constexpr bool is_sorted(ForwardIt first, ForwardIt last, Compare comp) {
    return std::is_sorted_until(first, last, comp) == last;
}
template <typename ForwardIt> constexpr bool is_sorted(ForwardIt first, ForwardIt last) {
    return std::is_sorted(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare>
constexpr void nth_element(RandomIt first, RandomIt nth, RandomIt last, Compare comp) {
    __etl::select_nth<__etl::classic_ops>(first, nth, last, comp);
}
template <typename RandomIt> constexpr void nth_element(RandomIt first, RandomIt nth, RandomIt last) {
    std::nth_element(first, nth, last, __etl::less_operator{});
}

namespace __etl {
struct sort_kernel {
    template <typename I, typename Comp> static constexpr void apply(I first, I last, Comp &comp) {
        __etl::sort_range<range_ops>(std::move(first), std::move(last), comp);
    }
};
struct stable_sort_fn {
    template <random_access_iterator I, sentinel_for<I> S, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<I, Comp, Proj>
    I operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        I end = ranges::next(first, std::move(last));
        auto order = projected_order(comp, proj);
        __etl::stable_sort_range<range_ops>(std::move(first), end, order);
        return end;
    }
    template <ranges::random_access_range R, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<ranges::iterator_t<R>, Comp, Proj>
    ranges::borrowed_iterator_t<R> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct partial_sort_fn {
    template <random_access_iterator I, sentinel_for<I> S, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<I, Comp, Proj>
    constexpr I operator()(I first, I middle, S last, Comp comp = {}, Proj proj = {}) const {
        auto order = projected_order(comp, proj);
        return __etl::partial_sort_range<range_ops>(std::move(first), std::move(middle), std::move(last), order);
    }
    template <ranges::random_access_range R, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<ranges::iterator_t<R>, Comp, Proj>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, ranges::iterator_t<R> middle, Comp comp = {},
                                                        Proj proj = {}) const {
        return (*this)(ranges::begin(r), std::move(middle), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct partial_sort_copy_fn {
    template <input_iterator I1, sentinel_for<I1> S1, random_access_iterator I2, sentinel_for<I2> S2,
              typename Comp = ranges::less, typename Proj1 = identity, typename Proj2 = identity>
        requires indirectly_copyable<I1, I2> && sortable<I2, Comp, Proj2> &&
                 indirect_strict_weak_order<Comp, projected<I1, Proj1>, projected<I2, Proj2>>
    constexpr ranges::in_out_result<I1, I2> operator()(I1 first, S1 last, I2 result_first, S2 result_last, Comp comp = {},
                                                       Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        auto order = projected_order(comp, proj2);
        projected_binary input_order{comp, proj1, proj2};
        I2 out_end = ranges::next(result_first, std::move(result_last));
        return __etl::partial_sort_copying<range_ops>(std::move(first), std::move(last), std::move(result_first),
                                                      std::move(out_end), order, input_order);
    }
    template <ranges::input_range R1, ranges::random_access_range R2, typename Comp = ranges::less, typename Proj1 = identity,
              typename Proj2 = identity>
        requires indirectly_copyable<ranges::iterator_t<R1>, ranges::iterator_t<R2>> &&
                 sortable<ranges::iterator_t<R2>, Comp, Proj2> &&
                 indirect_strict_weak_order<Comp, projected<ranges::iterator_t<R1>, Proj1>,
                                            projected<ranges::iterator_t<R2>, Proj2>>
    constexpr ranges::in_out_result<ranges::borrowed_iterator_t<R1>, ranges::borrowed_iterator_t<R2>>
    operator()(R1 &&r, R2 &&result, Comp comp = {}, Proj1 proj1 = {}, Proj2 proj2 = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), ranges::begin(result), ranges::end(result), std::move(comp),
                       std::move(proj1), std::move(proj2));
    }
};
struct is_sorted_until_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_strict_weak_order<projected<I, Proj>> Comp = ranges::less>
    constexpr I operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        return __etl::sorted_until(std::move(first), std::move(last), projected_order(comp, proj));
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct is_sorted_fn {
    template <forward_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_strict_weak_order<projected<I, Proj>> Comp = ranges::less>
    constexpr bool operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        return __etl::sorted_until(std::move(first), last, projected_order(comp, proj)) == last;
    }
    template <ranges::forward_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr bool operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct nth_element_fn {
    template <random_access_iterator I, sentinel_for<I> S, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<I, Comp, Proj>
    constexpr I operator()(I first, I nth, S last, Comp comp = {}, Proj proj = {}) const {
        I end = ranges::next(nth, std::move(last));
        auto order = projected_order(comp, proj);
        __etl::select_nth<range_ops>(std::move(first), std::move(nth), end, order);
        return end;
    }
    template <ranges::random_access_range R, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<ranges::iterator_t<R>, Comp, Proj>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, ranges::iterator_t<R> nth, Comp comp = {},
                                                        Proj proj = {}) const {
        return (*this)(ranges::begin(r), std::move(nth), ranges::end(r), std::move(comp), std::move(proj));
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::ranges_heap_fn<__etl::sort_kernel> sort{};
inline constexpr __etl::stable_sort_fn stable_sort{};
inline constexpr __etl::partial_sort_fn partial_sort{};
template <typename I, typename O> using partial_sort_copy_result = in_out_result<I, O>;
inline constexpr __etl::partial_sort_copy_fn partial_sort_copy{};
inline constexpr __etl::is_sorted_fn is_sorted{};
inline constexpr __etl::is_sorted_until_fn is_sorted_until{};
inline constexpr __etl::nth_element_fn nth_element{};
} // namespace ranges

} // namespace std
