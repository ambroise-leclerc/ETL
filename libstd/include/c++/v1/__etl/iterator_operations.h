#pragma once

// std::advance, distance, next, prev and their ranges counterparts ([iterator.operations], [range.iter.ops])

#include "iterator_concepts.h"
#include "ranges_access.h"

namespace std {

// [iterator.operations]
template <typename InputIterator, typename Distance> constexpr void advance(InputIterator &i, Distance n) {
    using category = typename iterator_traits<InputIterator>::iterator_category;
    typename iterator_traits<InputIterator>::difference_type d = n;
    if constexpr (is_base_of_v<random_access_iterator_tag, category>) {
        i += d;
    } else {
        for (; d > 0; --d)
            ++i;
        if constexpr (is_base_of_v<bidirectional_iterator_tag, category>) {
            for (; d < 0; ++d)
                --i;
        }
    }
}

template <typename InputIterator>
constexpr typename iterator_traits<InputIterator>::difference_type distance(InputIterator first, InputIterator last) {
    if constexpr (is_base_of_v<random_access_iterator_tag, typename iterator_traits<InputIterator>::iterator_category>) {
        return last - first;
    } else {
        typename iterator_traits<InputIterator>::difference_type n = 0;
        for (; first != last; ++first)
            ++n;
        return n;
    }
}

template <typename InputIterator>
[[nodiscard]] constexpr InputIterator next(InputIterator x, typename iterator_traits<InputIterator>::difference_type n = 1) {
    std::advance(x, n);
    return x;
}

template <typename BidirectionalIterator>
[[nodiscard]] constexpr BidirectionalIterator prev(BidirectionalIterator x,
                                                   typename iterator_traits<BidirectionalIterator>::difference_type n = 1) {
    std::advance(x, -n);
    return x;
}

// [range.iter.ops]: function objects, which argument-dependent lookup does not find
namespace __etl {
struct ranges_advance {
    template <input_or_output_iterator I> constexpr void operator()(I &i, iter_difference_t<I> n) const {
        if constexpr (random_access_iterator<I>) {
            i += n;
        } else {
            for (; n > 0; --n)
                ++i;
            if constexpr (bidirectional_iterator<I>) {
                for (; n < 0; ++n)
                    --i;
            }
        }
    }

    template <input_or_output_iterator I, sentinel_for<I> S> constexpr void operator()(I &i, S bound) const {
        if constexpr (assignable_from<I &, S>) {
            i = std::move(bound);
        } else if constexpr (sized_sentinel_for<S, I>) {
            (*this)(i, bound - i);
        } else {
            while (i != bound)
                ++i;
        }
    }

    template <input_or_output_iterator I, sentinel_for<I> S>
    constexpr iter_difference_t<I> operator()(I &i, iter_difference_t<I> n, S bound) const {
        using difference = iter_difference_t<I>;
        if constexpr (sized_sentinel_for<S, I>) {
            const difference remaining = bound - i;
            // n and the remaining distance have the same sign: no absolute value, which could overflow
            const bool reaches = n >= 0 ? (remaining >= 0 ? n >= remaining : n + remaining >= 0)
                                        : (remaining <= 0 ? n <= remaining : n + remaining <= 0);
            if (reaches) {
                (*this)(i, bound);
                return static_cast<difference>(n - remaining);
            }
            (*this)(i, n);
            return 0;
        } else {
            for (; n > 0 && i != bound; --n)
                ++i;
            if constexpr (bidirectional_iterator<I> && same_as<I, S>) {
                for (; n < 0 && i != bound; ++n)
                    --i;
            }
            return n;
        }
    }
};

struct ranges_distance {
    template <input_or_output_iterator I, sentinel_for<I> S>
        requires(!sized_sentinel_for<S, I>)
    [[nodiscard]] constexpr iter_difference_t<I> operator()(I first, S last) const {
        iter_difference_t<I> n = 0;
        for (; first != last; ++first)
            ++n;
        return n;
    }

    // The decayed iterator type lets an array stand for its first element
    template <typename I, sized_sentinel_for<decay_t<I>> S>
    [[nodiscard]] constexpr iter_difference_t<decay_t<I>> operator()(I &&first, S last) const {
        return last - static_cast<const decay_t<I> &>(first);
    }

    template <ranges::range R> [[nodiscard]] constexpr ranges::range_difference_t<R> operator()(R &&r) const {
        if constexpr (ranges::sized_range<R>) {
            return static_cast<ranges::range_difference_t<R>>(ranges::size(r));
        } else {
            return (*this)(ranges::begin(r), ranges::end(r));
        }
    }
};

struct ranges_next {
    template <input_or_output_iterator I> [[nodiscard]] constexpr I operator()(I x) const {
        ++x;
        return x;
    }
    template <input_or_output_iterator I> [[nodiscard]] constexpr I operator()(I x, iter_difference_t<I> n) const {
        ranges_advance{}(x, n);
        return x;
    }
    template <input_or_output_iterator I, sentinel_for<I> S> [[nodiscard]] constexpr I operator()(I x, S bound) const {
        ranges_advance{}(x, bound);
        return x;
    }
    template <input_or_output_iterator I, sentinel_for<I> S>
    [[nodiscard]] constexpr I operator()(I x, iter_difference_t<I> n, S bound) const {
        ranges_advance{}(x, n, bound);
        return x;
    }
};

struct ranges_prev {
    template <bidirectional_iterator I> [[nodiscard]] constexpr I operator()(I x) const {
        --x;
        return x;
    }
    template <bidirectional_iterator I> [[nodiscard]] constexpr I operator()(I x, iter_difference_t<I> n) const {
        ranges_advance{}(x, -n);
        return x;
    }
    template <bidirectional_iterator I> [[nodiscard]] constexpr I operator()(I x, iter_difference_t<I> n, I bound) const {
        ranges_advance{}(x, -n, bound);
        return x;
    }
};
} // namespace __etl

namespace ranges {
inline namespace __cpo {
inline constexpr __etl::ranges_advance advance{};
inline constexpr __etl::ranges_distance distance{};
inline constexpr __etl::ranges_next next{};
inline constexpr __etl::ranges_prev prev{};
} // namespace __cpo
} // namespace ranges

} // namespace std
