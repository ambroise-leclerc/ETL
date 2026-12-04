#pragma once

// std::reverse_iterator ([reverse.iterators])

#include "../compare"
#include "iterator_concepts.h"

namespace std {

template <typename Iterator> class reverse_iterator {
public:
    using iterator_type = Iterator;
    using iterator_concept =
        conditional_t<random_access_iterator<Iterator>, random_access_iterator_tag, bidirectional_iterator_tag>;
    using iterator_category =
        conditional_t<derived_from<typename iterator_traits<Iterator>::iterator_category, random_access_iterator_tag>,
                      random_access_iterator_tag, typename iterator_traits<Iterator>::iterator_category>;
    using value_type = iter_value_t<Iterator>;
    using difference_type = iter_difference_t<Iterator>;
    using pointer = typename iterator_traits<Iterator>::pointer;
    using reference = iter_reference_t<Iterator>;

    constexpr reverse_iterator() : current() {}
    constexpr explicit reverse_iterator(Iterator x) : current(std::move(x)) {}
    template <typename U>
        requires(!is_same_v<U, Iterator>) && convertible_to<const U &, Iterator>
    constexpr reverse_iterator(const reverse_iterator<U> &u) : current(u.base()) {}

    template <typename U>
        requires(!is_same_v<U, Iterator>) && convertible_to<const U &, Iterator> && assignable_from<Iterator &, const U &>
    constexpr reverse_iterator &operator=(const reverse_iterator<U> &u) {
        current = u.base();
        return *this;
    }

    constexpr Iterator base() const { return current; }

    constexpr reference operator*() const {
        Iterator tmp = current;
        return *--tmp;
    }

    constexpr pointer operator->() const
        requires is_pointer_v<Iterator> || requires(const Iterator i) { i.operator->(); }
    {
        Iterator tmp = current;
        --tmp;
        if constexpr (is_pointer_v<Iterator>) {
            return tmp;
        } else {
            return tmp.operator->();
        }
    }

    constexpr reverse_iterator &operator++() {
        --current;
        return *this;
    }
    constexpr reverse_iterator operator++(int) {
        reverse_iterator tmp = *this;
        --current;
        return tmp;
    }
    constexpr reverse_iterator &operator--() {
        ++current;
        return *this;
    }
    constexpr reverse_iterator operator--(int) {
        reverse_iterator tmp = *this;
        ++current;
        return tmp;
    }

    constexpr reverse_iterator operator+(difference_type n) const { return reverse_iterator(current - n); }
    constexpr reverse_iterator &operator+=(difference_type n) {
        current -= n;
        return *this;
    }
    constexpr reverse_iterator operator-(difference_type n) const { return reverse_iterator(current + n); }
    constexpr reverse_iterator &operator-=(difference_type n) {
        current += n;
        return *this;
    }
    constexpr reference operator[](difference_type n) const { return current[-n - 1]; }

    friend constexpr iter_rvalue_reference_t<Iterator>
    iter_move(const reverse_iterator &i) noexcept(is_nothrow_copy_constructible_v<Iterator> &&
                                                  noexcept(ranges::iter_move(--std::declval<Iterator &>()))) {
        auto tmp = i.base();
        return ranges::iter_move(--tmp);
    }

    template <indirectly_swappable<Iterator> Iterator2>
    friend constexpr void iter_swap(const reverse_iterator &x, const reverse_iterator<Iterator2> &y) noexcept(
        is_nothrow_copy_constructible_v<Iterator> && is_nothrow_copy_constructible_v<Iterator2> &&
        noexcept(ranges::iter_swap(--std::declval<Iterator &>(), --std::declval<Iterator2 &>()))) {
        auto xtmp = x.base();
        auto ytmp = y.base();
        ranges::iter_swap(--xtmp, --ytmp);
    }

protected:
    Iterator current;
};

// Reversed: the order of the base iterators is the opposite one
template <typename I1, typename I2>
constexpr bool operator==(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y)
    requires requires {
        { x.base() == y.base() } -> convertible_to<bool>;
    }
{
    return x.base() == y.base();
}
template <typename I1, typename I2>
constexpr bool operator!=(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y)
    requires requires {
        { x.base() != y.base() } -> convertible_to<bool>;
    }
{
    return x.base() != y.base();
}
template <typename I1, typename I2>
constexpr bool operator<(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y)
    requires requires {
        { x.base() > y.base() } -> convertible_to<bool>;
    }
{
    return x.base() > y.base();
}
template <typename I1, typename I2>
constexpr bool operator>(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y)
    requires requires {
        { x.base() < y.base() } -> convertible_to<bool>;
    }
{
    return x.base() < y.base();
}
template <typename I1, typename I2>
constexpr bool operator<=(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y)
    requires requires {
        { x.base() >= y.base() } -> convertible_to<bool>;
    }
{
    return x.base() >= y.base();
}
template <typename I1, typename I2>
constexpr bool operator>=(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y)
    requires requires {
        { x.base() <= y.base() } -> convertible_to<bool>;
    }
{
    return x.base() <= y.base();
}
template <typename I1, three_way_comparable_with<I1> I2>
constexpr compare_three_way_result_t<I1, I2> operator<=>(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y) {
    return y.base() <=> x.base();
}

template <typename I1, typename I2>
constexpr auto operator-(const reverse_iterator<I1> &x, const reverse_iterator<I2> &y) -> decltype(y.base() - x.base()) {
    return y.base() - x.base();
}
template <typename Iterator>
constexpr reverse_iterator<Iterator> operator+(typename reverse_iterator<Iterator>::difference_type n,
                                               const reverse_iterator<Iterator> &x) {
    return reverse_iterator<Iterator>(x.base() - n);
}

template <typename Iterator> constexpr reverse_iterator<Iterator> make_reverse_iterator(Iterator i) {
    return reverse_iterator<Iterator>(std::move(i));
}

template <typename I1, typename I2>
    requires(!sized_sentinel_for<I1, I2>)
inline constexpr bool disable_sized_sentinel_for<reverse_iterator<I1>, reverse_iterator<I2>> = true;

} // namespace std
