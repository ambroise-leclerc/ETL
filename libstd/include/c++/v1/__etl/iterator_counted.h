#pragma once

// default_sentinel, unreachable_sentinel and counted_iterator ([default.sentinel], [iterators.counted], [unreachable.sentinel])

#include "../compare"
#include "harden.h"
#include "iterator_concepts.h"

namespace std {

struct default_sentinel_t {};
inline constexpr default_sentinel_t default_sentinel{};

struct unreachable_sentinel_t {
    template <weakly_incrementable I> friend constexpr bool operator==(unreachable_sentinel_t, const I &) noexcept {
        return false;
    }
};
inline constexpr unreachable_sentinel_t unreachable_sentinel{};

namespace __etl {
template <typename I> struct counted_value {};
template <indirectly_readable I> struct counted_value<I> {
    using value_type = iter_value_t<I>;
};
template <typename I> struct counted_concept {};
template <typename I>
    requires requires { typename I::iterator_concept; }
struct counted_concept<I> {
    using iterator_concept = typename I::iterator_concept;
};
template <typename I> struct counted_category {};
template <typename I>
    requires requires { typename I::iterator_category; }
struct counted_category<I> {
    using iterator_category = typename I::iterator_category;
};
} // namespace __etl

template <input_or_output_iterator I>
class counted_iterator : public __etl::counted_value<I>, public __etl::counted_concept<I>, public __etl::counted_category<I> {
public:
    using iterator_type = I;
    using difference_type = iter_difference_t<I>;

    constexpr counted_iterator()
        requires default_initializable<I>
    = default;
    constexpr counted_iterator(I x, iter_difference_t<I> n) : current((__ETL_HARDEN(n >= 0), std::move(x))), length(n) {}
    template <typename I2>
        requires convertible_to<const I2 &, I>
    constexpr counted_iterator(const counted_iterator<I2> &x) : current(x.base()), length(x.count()) {}
    template <typename I2>
        requires assignable_from<I &, const I2 &>
    constexpr counted_iterator &operator=(const counted_iterator<I2> &x) {
        current = x.base();
        length = x.count();
        return *this;
    }

    constexpr const I &base() const & noexcept { return current; }
    constexpr I base() && { return std::move(current); }
    constexpr iter_difference_t<I> count() const noexcept { return length; }

    constexpr decltype(auto) operator*() {
        __ETL_HARDEN(length > 0);
        return *current;
    }
    constexpr decltype(auto) operator*() const
        requires __etl::dereferenceable<const I>
    {
        __ETL_HARDEN(length > 0);
        return *current;
    }
    constexpr auto operator->() const noexcept
        requires contiguous_iterator<I>
    {
        return std::to_address(current);
    }

    constexpr counted_iterator &operator++() {
        __ETL_HARDEN(length > 0);
        ++current;
        --length;
        return *this;
    }
    constexpr decltype(auto) operator++(int) {
        __ETL_HARDEN(length > 0);
        --length;
#if defined(__cpp_exceptions)
        try {
            return current++;
        } catch (...) {
            ++length;
            throw;
        }
#else
        return current++;
#endif
    }
    constexpr counted_iterator operator++(int)
        requires forward_iterator<I>
    {
        counted_iterator tmp = *this;
        ++*this;
        return tmp;
    }
    constexpr counted_iterator &operator--()
        requires bidirectional_iterator<I>
    {
        --current;
        ++length;
        return *this;
    }
    constexpr counted_iterator operator--(int)
        requires bidirectional_iterator<I>
    {
        counted_iterator tmp = *this;
        --*this;
        return tmp;
    }
    constexpr counted_iterator operator+(iter_difference_t<I> n) const
        requires random_access_iterator<I>
    {
        __ETL_HARDEN(n <= length); // before the base moves: the constructor would check too late
        return counted_iterator(current + n, length - n);
    }
    friend constexpr counted_iterator operator+(iter_difference_t<I> n, const counted_iterator &x)
        requires random_access_iterator<I>
    {
        return x + n;
    }
    constexpr counted_iterator &operator+=(iter_difference_t<I> n)
        requires random_access_iterator<I>
    {
        __ETL_HARDEN(n <= length);
        current += n;
        length -= n;
        return *this;
    }
    constexpr counted_iterator operator-(iter_difference_t<I> n) const
        requires random_access_iterator<I>
    {
        __ETL_HARDEN(n >= -length);
        return counted_iterator(current - n, length + n);
    }
    template <common_with<I> I2>
    friend constexpr iter_difference_t<I2> operator-(const counted_iterator &x, const counted_iterator<I2> &y) {
        return y.count() - x.count();
    }
    friend constexpr iter_difference_t<I> operator-(const counted_iterator &x, default_sentinel_t) { return -x.length; }
    friend constexpr iter_difference_t<I> operator-(default_sentinel_t, const counted_iterator &y) { return y.length; }
    constexpr counted_iterator &operator-=(iter_difference_t<I> n)
        requires random_access_iterator<I>
    {
        __ETL_HARDEN(n >= -length); // -n <= length, without the overflow of -n
        current -= n;
        length += n;
        return *this;
    }
    constexpr decltype(auto) operator[](iter_difference_t<I> n) const
        requires random_access_iterator<I>
    {
        __ETL_HARDEN(n < length);
        return current[n];
    }

    template <common_with<I> I2> friend constexpr bool operator==(const counted_iterator &x, const counted_iterator<I2> &y) {
        return x.count() == y.count();
    }
    friend constexpr bool operator==(const counted_iterator &x, default_sentinel_t) { return x.length == 0; }
    // The closer to the end, the greater: the counts compare the other way round
    template <common_with<I> I2>
    friend constexpr strong_ordering operator<=>(const counted_iterator &x, const counted_iterator<I2> &y) {
        return y.count() <=> x.count();
    }

    friend constexpr decltype(auto) iter_move(const counted_iterator &i) noexcept(noexcept(ranges::iter_move(i.base())))
        requires input_iterator<I>
    {
        __ETL_HARDEN(i.length > 0);
        return ranges::iter_move(i.base());
    }
    template <indirectly_swappable<I> I2>
    friend constexpr void iter_swap(const counted_iterator &x,
                                    const counted_iterator<I2> &y) noexcept(noexcept(ranges::iter_swap(x.base(), y.base()))) {
        __ETL_HARDEN(x.length > 0 && y.count() > 0);
        ranges::iter_swap(x.base(), y.base());
    }

private:
    I current = I();
    iter_difference_t<I> length = 0;
};

template <input_iterator I>
    requires same_as<__etl::iter_traits<I>, iterator_traits<I>>
struct iterator_traits<counted_iterator<I>> : iterator_traits<I> {
    using pointer = conditional_t<contiguous_iterator<I>, add_pointer_t<iter_reference_t<I>>, void>;
};

} // namespace std
