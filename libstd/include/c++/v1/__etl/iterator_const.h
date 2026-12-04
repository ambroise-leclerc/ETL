#pragma once

// Constant iterators and sentinels ([const.iterators])

#include "../compare"
#include "iterator_concepts.h"

namespace std {

template <indirectly_readable I>
using iter_const_reference_t = common_reference_t<const iter_value_t<I> &&, iter_reference_t<I>>;

template <input_iterator Iterator> class basic_const_iterator;

namespace __etl {
template <typename I>
concept constant_iterator = input_iterator<I> && same_as<iter_const_reference_t<I>, iter_reference_t<I>>;
template <typename T> inline constexpr bool is_basic_const_iterator = false;
template <typename I> inline constexpr bool is_basic_const_iterator<basic_const_iterator<I>> = true;
template <typename T>
concept not_a_const_iterator = !is_basic_const_iterator<T>;

template <typename I> struct const_iterator_category {};
template <forward_iterator I> struct const_iterator_category<I> {
    using iterator_category = typename iterator_traits<I>::iterator_category;
};

template <typename I>
using const_concept =
    conditional_t<contiguous_iterator<I>, contiguous_iterator_tag,
                  conditional_t<random_access_iterator<I>, random_access_iterator_tag,
                                conditional_t<bidirectional_iterator<I>, bidirectional_iterator_tag,
                                              conditional_t<forward_iterator<I>, forward_iterator_tag, input_iterator_tag>>>>;
// The constraints of the mixed comparisons are single atomic constraints: ordering the operator templates by
// subsumption of the expanded concepts takes GCC 13 and Clang minutes
template <typename Iterator, typename I>
inline constexpr bool const_ordered_with = random_access_iterator<Iterator> && totally_ordered_with<Iterator, I>;
template <typename Iterator, typename I>
inline constexpr bool const_three_way_with =
    random_access_iterator<Iterator> && totally_ordered_with<Iterator, I> && three_way_comparable_with<Iterator, I>;
// Also for the members: a < b considers the reversed operator<=>, whose constraint would be ordered with the one of
// operator<
template <typename Iterator> inline constexpr bool const_random_access = random_access_iterator<Iterator>;
template <typename Iterator>
inline constexpr bool const_random_access_three_way = random_access_iterator<Iterator> && three_way_comparable<Iterator>;
} // namespace __etl

template <input_iterator I> using const_iterator = conditional_t<__etl::constant_iterator<I>, I, basic_const_iterator<I>>;

namespace __etl {
template <typename S> struct const_sentinel_of {
    using type = S;
};
template <input_iterator S> struct const_sentinel_of<S> {
    using type = std::const_iterator<S>;
};
} // namespace __etl

template <semiregular S> using const_sentinel = typename __etl::const_sentinel_of<S>::type;

template <input_iterator Iterator> class basic_const_iterator : public __etl::const_iterator_category<Iterator> {
    Iterator current = Iterator();
    using reference_type = iter_const_reference_t<Iterator>;
    using rvalue_type = common_reference_t<const iter_value_t<Iterator> &&, iter_rvalue_reference_t<Iterator>>;

    template <input_iterator> friend class basic_const_iterator;

public:
    using iterator_concept = __etl::const_concept<Iterator>;
    using value_type = iter_value_t<Iterator>;
    using difference_type = iter_difference_t<Iterator>;

    basic_const_iterator()
        requires default_initializable<Iterator>
    = default;
    constexpr basic_const_iterator(Iterator x) noexcept(is_nothrow_move_constructible_v<Iterator>) : current(std::move(x)) {}
    template <convertible_to<Iterator> U>
    constexpr basic_const_iterator(basic_const_iterator<U> x) noexcept(is_nothrow_constructible_v<Iterator, U>)
        : current(std::move(x.current)) {}
    template <typename T>
        requires(!same_as<remove_cvref_t<T>, basic_const_iterator>) && convertible_to<T, Iterator>
    constexpr basic_const_iterator(T &&x) noexcept(is_nothrow_constructible_v<Iterator, T>) : current(std::forward<T>(x)) {}

    constexpr const Iterator &base() const & noexcept { return current; }
    constexpr Iterator base() && noexcept(is_nothrow_move_constructible_v<Iterator>) { return std::move(current); }

    constexpr reference_type operator*() const noexcept(noexcept(static_cast<reference_type>(*current))) {
        return static_cast<reference_type>(*current);
    }
    constexpr const auto *operator->() const noexcept(contiguous_iterator<Iterator> || noexcept(*current))
        requires is_lvalue_reference_v<iter_reference_t<Iterator>> &&
                 same_as<remove_cvref_t<iter_reference_t<Iterator>>, value_type>
    {
        if constexpr (contiguous_iterator<Iterator>) {
            return std::to_address(current);
        } else {
            return __builtin_addressof(*current);
        }
    }

    constexpr basic_const_iterator &operator++() noexcept(noexcept(++current)) {
        ++current;
        return *this;
    }
    constexpr void operator++(int) noexcept(noexcept(++current)) { ++current; }
    constexpr basic_const_iterator operator++(int) noexcept(noexcept(++*this) &&
                                                            is_nothrow_copy_constructible_v<basic_const_iterator>)
        requires forward_iterator<Iterator>
    {
        auto tmp = *this;
        ++*this;
        return tmp;
    }
    constexpr basic_const_iterator &operator--() noexcept(noexcept(--current))
        requires bidirectional_iterator<Iterator>
    {
        --current;
        return *this;
    }
    constexpr basic_const_iterator operator--(int) noexcept(noexcept(--*this) &&
                                                            is_nothrow_copy_constructible_v<basic_const_iterator>)
        requires bidirectional_iterator<Iterator>
    {
        auto tmp = *this;
        --*this;
        return tmp;
    }
    constexpr basic_const_iterator &operator+=(difference_type n) noexcept(noexcept(current += n))
        requires random_access_iterator<Iterator>
    {
        current += n;
        return *this;
    }
    constexpr basic_const_iterator &operator-=(difference_type n) noexcept(noexcept(current -= n))
        requires random_access_iterator<Iterator>
    {
        current -= n;
        return *this;
    }
    constexpr reference_type operator[](difference_type n) const noexcept(noexcept(static_cast<reference_type>(current[n])))
        requires random_access_iterator<Iterator>
    {
        return static_cast<reference_type>(current[n]);
    }

    template <sentinel_for<Iterator> S> constexpr bool operator==(const S &s) const noexcept(noexcept(current == s)) {
        return current == s;
    }

    template <__etl::not_a_const_iterator CI>
        requires __etl::constant_iterator<CI> && convertible_to<const Iterator &, CI>
    constexpr operator CI() const & {
        return current;
    }
    template <__etl::not_a_const_iterator CI>
        requires __etl::constant_iterator<CI> && convertible_to<Iterator, CI>
    constexpr operator CI() && {
        return std::move(current);
    }

    constexpr bool operator<(const basic_const_iterator &y) const noexcept(noexcept(current < y.current))
        requires __etl::const_random_access<Iterator>
    {
        return current < y.current;
    }
    constexpr bool operator>(const basic_const_iterator &y) const noexcept(noexcept(current > y.current))
        requires __etl::const_random_access<Iterator>
    {
        return current > y.current;
    }
    constexpr bool operator<=(const basic_const_iterator &y) const noexcept(noexcept(current <= y.current))
        requires __etl::const_random_access<Iterator>
    {
        return current <= y.current;
    }
    constexpr bool operator>=(const basic_const_iterator &y) const noexcept(noexcept(current >= y.current))
        requires __etl::const_random_access<Iterator>
    {
        return current >= y.current;
    }
    constexpr auto operator<=>(const basic_const_iterator &y) const noexcept(noexcept(current <=> y.current))
        requires __etl::const_random_access_three_way<Iterator>
    {
        return current <=> y.current;
    }

    template <typename I>
        requires(!same_as<I, basic_const_iterator>) && __etl::const_ordered_with<Iterator, I>
    constexpr bool operator<(const I &y) const noexcept(noexcept(current < y)) {
        return current < y;
    }
    template <typename I>
        requires(!same_as<I, basic_const_iterator>) && __etl::const_ordered_with<Iterator, I>
    constexpr bool operator>(const I &y) const noexcept(noexcept(current > y)) {
        return current > y;
    }
    template <typename I>
        requires(!same_as<I, basic_const_iterator>) && __etl::const_ordered_with<Iterator, I>
    constexpr bool operator<=(const I &y) const noexcept(noexcept(current <= y)) {
        return current <= y;
    }
    template <typename I>
        requires(!same_as<I, basic_const_iterator>) && __etl::const_ordered_with<Iterator, I>
    constexpr bool operator>=(const I &y) const noexcept(noexcept(current >= y)) {
        return current >= y;
    }
    template <typename I>
        requires(!same_as<I, basic_const_iterator>) && __etl::const_three_way_with<Iterator, I>
    constexpr auto operator<=>(const I &y) const noexcept(noexcept(current <=> y)) {
        return current <=> y;
    }

    // The same_as parameter keeps these friends from being found for other specializations
    template <__etl::not_a_const_iterator I, same_as<Iterator> J>
        requires __etl::const_ordered_with<Iterator, I>
    friend constexpr bool operator<(const I &x, const basic_const_iterator<J> &y) noexcept(noexcept(x < y.base())) {
        return x < y.base();
    }
    template <__etl::not_a_const_iterator I, same_as<Iterator> J>
        requires __etl::const_ordered_with<Iterator, I>
    friend constexpr bool operator>(const I &x, const basic_const_iterator<J> &y) noexcept(noexcept(x > y.base())) {
        return x > y.base();
    }
    template <__etl::not_a_const_iterator I, same_as<Iterator> J>
        requires __etl::const_ordered_with<Iterator, I>
    friend constexpr bool operator<=(const I &x, const basic_const_iterator<J> &y) noexcept(noexcept(x <= y.base())) {
        return x <= y.base();
    }
    template <__etl::not_a_const_iterator I, same_as<Iterator> J>
        requires __etl::const_ordered_with<Iterator, I>
    friend constexpr bool operator>=(const I &x, const basic_const_iterator<J> &y) noexcept(noexcept(x >= y.base())) {
        return x >= y.base();
    }

    friend constexpr basic_const_iterator operator+(const basic_const_iterator &i,
                                                    difference_type n) noexcept(noexcept(basic_const_iterator(i.current + n)))
        requires random_access_iterator<Iterator>
    {
        return basic_const_iterator(i.current + n);
    }
    friend constexpr basic_const_iterator
    operator+(difference_type n, const basic_const_iterator &i) noexcept(noexcept(basic_const_iterator(i.current + n)))
        requires random_access_iterator<Iterator>
    {
        return basic_const_iterator(i.current + n);
    }
    friend constexpr basic_const_iterator operator-(const basic_const_iterator &i,
                                                    difference_type n) noexcept(noexcept(basic_const_iterator(i.current - n)))
        requires random_access_iterator<Iterator>
    {
        return basic_const_iterator(i.current - n);
    }
    template <sized_sentinel_for<Iterator> S>
    constexpr difference_type operator-(const S &y) const noexcept(noexcept(current - y)) {
        return current - y;
    }
    template <__etl::not_a_const_iterator S, same_as<Iterator> J>
        requires sized_sentinel_for<S, Iterator>
    friend constexpr difference_type operator-(const S &x, const basic_const_iterator<J> &y) noexcept(noexcept(x - y.base())) {
        return x - y.base();
    }
    friend constexpr rvalue_type
    iter_move(const basic_const_iterator &i) noexcept(noexcept(static_cast<rvalue_type>(ranges::iter_move(i.current)))) {
        return static_cast<rvalue_type>(ranges::iter_move(i.current));
    }
};

template <typename T, common_with<T> U>
    requires input_iterator<common_type_t<T, U>>
struct common_type<basic_const_iterator<T>, U> {
    using type = basic_const_iterator<common_type_t<T, U>>;
};
template <typename T, common_with<T> U>
    requires input_iterator<common_type_t<T, U>>
struct common_type<U, basic_const_iterator<T>> {
    using type = basic_const_iterator<common_type_t<T, U>>;
};
template <typename T, common_with<T> U>
    requires input_iterator<common_type_t<T, U>>
struct common_type<basic_const_iterator<T>, basic_const_iterator<U>> {
    using type = basic_const_iterator<common_type_t<T, U>>;
};

template <input_iterator I>
constexpr const_iterator<I> make_const_iterator(I it) noexcept(is_nothrow_convertible_v<I, const_iterator<I>>) {
    return it;
}
template <semiregular S>
constexpr const_sentinel<S> make_const_sentinel(S s) noexcept(is_nothrow_convertible_v<S, const_sentinel<S>>) {
    return s;
}

} // namespace std
