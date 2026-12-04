/// @file __etl/algorithm_heap.h
/// @brief Heap operations ([alg.heap.operations]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "algorithm_core.h"

namespace std {

namespace __etl {
// Restores the heap [first, first + n) below the node at index
template <typename Ops, typename I, typename Comp>
constexpr void sift_down(I first, typename Ops::template difference<I> n, typename Ops::template difference<I> index,
                         Comp &comp) {
    for (;;) {
        if (index >= n / 2)
            return; // a leaf
        auto child = 2 * index + 1;
        if (child + 1 < n && comp(first[child], first[child + 1]))
            ++child;
        if (!comp(first[index], first[child]))
            return;
        Ops::swap(first + index, first + child);
        index = child;
    }
}
// Moves the element at index up to its place
template <typename Ops, typename I, typename Comp>
constexpr void sift_up(I first, typename Ops::template difference<I> index, Comp &comp) {
    while (index > 0) {
        const auto parent = (index - 1) / 2;
        if (!comp(first[parent], first[index]))
            return;
        Ops::swap(first + parent, first + index);
        index = parent;
    }
}
template <typename Ops, typename I, typename Comp> constexpr void heap_make(I first, I last, Comp &comp) {
    const auto n = last - first;
    for (auto i = n / 2; i > 0;)
        __etl::sift_down<Ops>(first, n, --i, comp);
}
template <typename Ops, typename I, typename Comp> constexpr void heap_pop(I first, I last, Comp &comp) {
    const auto n = last - first;
    if (n > 1) {
        Ops::swap(first, first + (n - 1));
        __etl::sift_down<Ops>(first, n - 1, 0, comp);
    }
}
template <typename Ops, typename I, typename Comp> constexpr void heap_sort(I first, I last, Comp &comp) {
    for (; last - first > 1; --last)
        __etl::heap_pop<Ops>(first, last, comp);
}
template <typename Ops, typename I, typename Comp> constexpr void heap_push(I first, I last, Comp &comp) {
    if (last - first > 1)
        __etl::sift_up<Ops>(first, (last - first) - 1, comp);
}
} // namespace __etl

template <typename RandomIt, typename Compare> constexpr void push_heap(RandomIt first, RandomIt last, Compare comp) {
    __etl::heap_push<__etl::classic_ops>(first, last, comp);
}
template <typename RandomIt> constexpr void push_heap(RandomIt first, RandomIt last) {
    std::push_heap(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare> constexpr void pop_heap(RandomIt first, RandomIt last, Compare comp) {
    __etl::heap_pop<__etl::classic_ops>(first, last, comp);
}
template <typename RandomIt> constexpr void pop_heap(RandomIt first, RandomIt last) {
    std::pop_heap(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare> constexpr void make_heap(RandomIt first, RandomIt last, Compare comp) {
    __etl::heap_make<__etl::classic_ops>(first, last, comp);
}
template <typename RandomIt> constexpr void make_heap(RandomIt first, RandomIt last) {
    std::make_heap(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare> constexpr void sort_heap(RandomIt first, RandomIt last, Compare comp) {
    __etl::heap_sort<__etl::classic_ops>(first, last, comp);
}
template <typename RandomIt> constexpr void sort_heap(RandomIt first, RandomIt last) {
    std::sort_heap(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare> constexpr RandomIt is_heap_until(RandomIt first, RandomIt last, Compare comp) {
    const auto n = last - first;
    for (auto child = n - n + 1; child < n; ++child)
        if (comp(first[(child - 1) / 2], first[child]))
            return first + child;
    return last;
}
template <typename RandomIt> constexpr RandomIt is_heap_until(RandomIt first, RandomIt last) {
    return std::is_heap_until(first, last, __etl::less_operator{});
}
template <typename RandomIt, typename Compare> constexpr bool is_heap(RandomIt first, RandomIt last, Compare comp) {
    return std::is_heap_until(first, last, comp) == last;
}
template <typename RandomIt> constexpr bool is_heap(RandomIt first, RandomIt last) {
    return std::is_heap(first, last, __etl::less_operator{});
}

namespace __etl {
// push_heap, pop_heap, make_heap and sort_heap differ only by their kernel
template <typename Kernel> struct ranges_heap_fn {
    template <random_access_iterator I, sentinel_for<I> S, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<I, Comp, Proj>
    constexpr I operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        I end = ranges::next(first, std::move(last));
        auto order = projected_order(comp, proj);
        Kernel::apply(std::move(first), end, order);
        return end;
    }
    template <ranges::random_access_range R, typename Comp = ranges::less, typename Proj = identity>
        requires sortable<ranges::iterator_t<R>, Comp, Proj>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct push_heap_kernel {
    template <typename I, typename Comp> static constexpr void apply(I first, I last, Comp &comp) {
        __etl::heap_push<range_ops>(std::move(first), std::move(last), comp);
    }
};
struct pop_heap_kernel {
    template <typename I, typename Comp> static constexpr void apply(I first, I last, Comp &comp) {
        __etl::heap_pop<range_ops>(std::move(first), std::move(last), comp);
    }
};
struct make_heap_kernel {
    template <typename I, typename Comp> static constexpr void apply(I first, I last, Comp &comp) {
        __etl::heap_make<range_ops>(std::move(first), std::move(last), comp);
    }
};
struct sort_heap_kernel {
    template <typename I, typename Comp> static constexpr void apply(I first, I last, Comp &comp) {
        __etl::heap_sort<range_ops>(std::move(first), std::move(last), comp);
    }
};

struct is_heap_until_fn {
    template <random_access_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_strict_weak_order<projected<I, Proj>> Comp = ranges::less>
    constexpr I operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        const auto n = ranges::distance(first, last);
        auto order = projected_order(comp, proj);
        for (iter_difference_t<I> child = 1; child < n; ++child)
            if (order(first[(child - 1) / 2], first[child]))
                return first + child;
        return first + n;
    }
    template <ranges::random_access_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr ranges::borrowed_iterator_t<R> operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
struct is_heap_fn {
    template <random_access_iterator I, sentinel_for<I> S, typename Proj = identity,
              indirect_strict_weak_order<projected<I, Proj>> Comp = ranges::less>
    constexpr bool operator()(I first, S last, Comp comp = {}, Proj proj = {}) const {
        return is_heap_until_fn{}(first, last, std::move(comp), std::move(proj)) == ranges::next(first, last);
    }
    template <ranges::random_access_range R, typename Proj = identity,
              indirect_strict_weak_order<projected<ranges::iterator_t<R>, Proj>> Comp = ranges::less>
    constexpr bool operator()(R &&r, Comp comp = {}, Proj proj = {}) const {
        return (*this)(ranges::begin(r), ranges::end(r), std::move(comp), std::move(proj));
    }
};
} // namespace __etl

namespace ranges {
inline constexpr __etl::ranges_heap_fn<__etl::push_heap_kernel> push_heap{};
inline constexpr __etl::ranges_heap_fn<__etl::pop_heap_kernel> pop_heap{};
inline constexpr __etl::ranges_heap_fn<__etl::make_heap_kernel> make_heap{};
inline constexpr __etl::ranges_heap_fn<__etl::sort_heap_kernel> sort_heap{};
inline constexpr __etl::is_heap_until_fn is_heap_until{};
inline constexpr __etl::is_heap_fn is_heap{};
} // namespace ranges

} // namespace std
