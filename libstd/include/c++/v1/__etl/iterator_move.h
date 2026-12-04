#pragma once

// std::move_iterator and std::move_sentinel ([move.iterators])

#include "../compare"
#include "iterator_concepts.h"

namespace std {

namespace __etl {
// iterator_category only when the base iterator has one
template <typename I> struct move_iterator_category {};
template <typename I>
    requires requires { typename iterator_traits<I>::iterator_category; }
struct move_iterator_category<I> {
    using iterator_category =
        conditional_t<derived_from<typename iterator_traits<I>::iterator_category, random_access_iterator_tag>,
                      random_access_iterator_tag, typename iterator_traits<I>::iterator_category>;
};
template <typename I>
using move_concept = conditional_t<random_access_iterator<I>, random_access_iterator_tag,
                                   conditional_t<bidirectional_iterator<I>, bidirectional_iterator_tag,
                                                 conditional_t<forward_iterator<I>, forward_iterator_tag, input_iterator_tag>>>;
} // namespace __etl

template <semiregular S> class move_sentinel {
public:
    constexpr move_sentinel() : last() {}
    constexpr explicit move_sentinel(S s) : last(std::move(s)) {}
    template <typename S2>
        requires convertible_to<const S2 &, S>
    constexpr move_sentinel(const move_sentinel<S2> &s) : last(s.base()) {}
    template <typename S2>
        requires assignable_from<S &, const S2 &>
    constexpr move_sentinel &operator=(const move_sentinel<S2> &s) {
        last = s.base();
        return *this;
    }
    constexpr S base() const { return last; }

private:
    S last;
};

template <typename Iterator> class move_iterator : public __etl::move_iterator_category<Iterator> {
public:
    using iterator_type = Iterator;
    using iterator_concept = __etl::move_concept<Iterator>;
    using value_type = iter_value_t<Iterator>;
    using difference_type = iter_difference_t<Iterator>;
    using pointer = Iterator;
    using reference = iter_rvalue_reference_t<Iterator>;

    constexpr move_iterator() : current() {}
    constexpr explicit move_iterator(Iterator i) : current(std::move(i)) {}
    template <typename U>
        requires(!is_same_v<U, Iterator>) && convertible_to<const U &, Iterator>
    constexpr move_iterator(const move_iterator<U> &u) : current(u.base()) {}
    template <typename U>
        requires(!is_same_v<U, Iterator>) && convertible_to<const U &, Iterator> && assignable_from<Iterator &, const U &>
    constexpr move_iterator &operator=(const move_iterator<U> &u) {
        current = u.base();
        return *this;
    }

    constexpr const Iterator &base() const & noexcept { return current; }
    constexpr Iterator base() && { return std::move(current); }

    constexpr reference operator*() const { return ranges::iter_move(current); }
    constexpr reference operator[](difference_type n) const { return ranges::iter_move(current + n); }

    constexpr move_iterator &operator++() {
        ++current;
        return *this;
    }
    constexpr auto operator++(int) {
        if constexpr (forward_iterator<Iterator>) {
            move_iterator tmp = *this;
            ++current;
            return tmp;
        } else {
            ++current;
        }
    }
    constexpr move_iterator &operator--() {
        --current;
        return *this;
    }
    constexpr move_iterator operator--(int) {
        move_iterator tmp = *this;
        --current;
        return tmp;
    }
    constexpr move_iterator operator+(difference_type n) const { return move_iterator(current + n); }
    constexpr move_iterator &operator+=(difference_type n) {
        current += n;
        return *this;
    }
    constexpr move_iterator operator-(difference_type n) const { return move_iterator(current - n); }
    constexpr move_iterator &operator-=(difference_type n) {
        current -= n;
        return *this;
    }

    template <sentinel_for<Iterator> S> friend constexpr bool operator==(const move_iterator &x, const move_sentinel<S> &y) {
        return x.base() == y.base();
    }
    template <sized_sentinel_for<Iterator> S>
    friend constexpr iter_difference_t<Iterator> operator-(const move_sentinel<S> &x, const move_iterator &y) {
        return x.base() - y.base();
    }
    template <sized_sentinel_for<Iterator> S>
    friend constexpr iter_difference_t<Iterator> operator-(const move_iterator &x, const move_sentinel<S> &y) {
        return x.base() - y.base();
    }
    friend constexpr iter_rvalue_reference_t<Iterator>
    iter_move(const move_iterator &i) noexcept(noexcept(ranges::iter_move(i.base()))) {
        return ranges::iter_move(i.base());
    }
    template <indirectly_swappable<Iterator> Iterator2>
    friend constexpr void
    iter_swap(const move_iterator &x,
              const move_iterator<Iterator2> &y) noexcept(noexcept(ranges::iter_swap(x.base(), y.base()))) {
        ranges::iter_swap(x.base(), y.base());
    }

private:
    Iterator current;
};

template <typename I1, typename I2>
constexpr bool operator==(const move_iterator<I1> &x, const move_iterator<I2> &y)
    requires requires {
        { x.base() == y.base() } -> convertible_to<bool>;
    }
{
    return x.base() == y.base();
}
template <typename I1, typename I2>
constexpr bool operator<(const move_iterator<I1> &x, const move_iterator<I2> &y)
    requires requires {
        { x.base() < y.base() } -> convertible_to<bool>;
    }
{
    return x.base() < y.base();
}
template <typename I1, typename I2>
constexpr bool operator>(const move_iterator<I1> &x, const move_iterator<I2> &y)
    requires requires {
        { y.base() < x.base() } -> convertible_to<bool>;
    }
{
    return y.base() < x.base();
}
template <typename I1, typename I2>
constexpr bool operator<=(const move_iterator<I1> &x, const move_iterator<I2> &y)
    requires requires {
        { y.base() < x.base() } -> convertible_to<bool>;
    }
{
    return !(y.base() < x.base());
}
template <typename I1, typename I2>
constexpr bool operator>=(const move_iterator<I1> &x, const move_iterator<I2> &y)
    requires requires {
        { x.base() < y.base() } -> convertible_to<bool>;
    }
{
    return !(x.base() < y.base());
}
template <typename I1, three_way_comparable_with<I1> I2>
constexpr compare_three_way_result_t<I1, I2> operator<=>(const move_iterator<I1> &x, const move_iterator<I2> &y) {
    return x.base() <=> y.base();
}

template <typename I1, typename I2>
constexpr auto operator-(const move_iterator<I1> &x, const move_iterator<I2> &y) -> decltype(x.base() - y.base()) {
    return x.base() - y.base();
}
template <typename Iterator>
constexpr move_iterator<Iterator> operator+(iter_difference_t<Iterator> n, const move_iterator<Iterator> &x)
    requires requires {
        { x.base() + n } -> same_as<Iterator>;
    }
{
    return x + n;
}

template <typename Iterator> constexpr move_iterator<Iterator> make_move_iterator(Iterator i) {
    return move_iterator<Iterator>(std::move(i));
}

template <typename I1, typename I2>
    requires(!sized_sentinel_for<I1, I2>)
inline constexpr bool disable_sized_sentinel_for<move_iterator<I1>, move_iterator<I2>> = true;

} // namespace std
