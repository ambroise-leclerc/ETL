#pragma once

// Range factories: empty, single, iota and repeat ([range.empty], [range.single], [range.iota], [range.repeat])

#include "../tuple"
#include "ranges_adaptor.h"

namespace std {

namespace ranges {
// [range.empty]
template <typename T>
    requires is_object_v<T>
class empty_view : public view_interface<empty_view<T>> {
public:
    static constexpr T *begin() noexcept { return nullptr; }
    static constexpr T *end() noexcept { return nullptr; }
    static constexpr T *data() noexcept { return nullptr; }
    static constexpr size_t size() noexcept { return 0; }
    static constexpr bool empty() noexcept { return true; }
};
template <typename T> inline constexpr bool enable_borrowed_range<empty_view<T>> = true;

// [range.single]
template <move_constructible T>
    requires is_object_v<T>
class single_view : public view_interface<single_view<T>> {
    __etl::movable_box<T> value;

public:
    single_view()
        requires default_initializable<T>
    = default;
    constexpr explicit single_view(const T &t)
        requires copy_constructible<T>
        : value(t) {}
    constexpr explicit single_view(T &&t) : value(std::move(t)) {}
    template <typename... Args>
        requires constructible_from<T, Args...>
    constexpr explicit single_view(in_place_t, Args &&...args) : value(in_place, std::forward<Args>(args)...) {}

    constexpr T *begin() noexcept { return data(); }
    constexpr const T *begin() const noexcept { return data(); }
    constexpr T *end() noexcept { return data() + 1; }
    constexpr const T *end() const noexcept { return data() + 1; }
    static constexpr size_t size() noexcept { return 1; }
    constexpr T *data() noexcept { return value.operator->(); }
    constexpr const T *data() const noexcept { return value.operator->(); }
};
template <typename T> single_view(T) -> single_view<T>;
} // namespace ranges

// [range.iota]
namespace __etl {
// The difference type of an iota_view: wider than the value, long long at most (there are no integer-class types)
template <typename W> struct iota_difference {
    using type = iter_difference_t<W>;
};
template <integral W>
    requires(sizeof(iter_difference_t<W>) <= sizeof(W))
struct iota_difference<W> {
    using type = conditional_t<(sizeof(int) > sizeof(W)), int, conditional_t<(sizeof(long) > sizeof(W)), long, long long>>;
};
template <typename W> using iota_difference_t = typename iota_difference<W>::type;

template <typename I>
concept decrementable = incrementable<I> && requires(I i) {
    { --i } -> same_as<I &>;
    { i-- } -> same_as<I>;
};
template <typename I>
concept advanceable = decrementable<I> && totally_ordered<I> && requires(I i, const I j, const iota_difference_t<I> n) {
    { i += n } -> same_as<I &>;
    { i -= n } -> same_as<I &>;
    I(j + n);
    I(n + j);
    I(j - n);
    { j - j } -> convertible_to<iota_difference_t<I>>;
};
// Single atomic constraints, so that no ordering by subsumption is needed
template <typename W> inline constexpr bool iota_totally_ordered = totally_ordered<W>;
template <typename W> inline constexpr bool iota_three_way = totally_ordered<W> && three_way_comparable<W>;
template <typename W> inline constexpr bool iota_advanceable = advanceable<W>;

template <typename W> struct iota_category {};
template <incrementable W> struct iota_category<W> {
    using iterator_category = input_iterator_tag;
};
} // namespace __etl

namespace ranges {
template <weakly_incrementable W, semiregular Bound = unreachable_sentinel_t>
    requires __etl::weakly_equality_comparable_with<W, Bound> && copyable<W>
class iota_view : public view_interface<iota_view<W, Bound>> {
    using difference = __etl::iota_difference_t<W>;
    struct sentinel;

    struct iterator : __etl::iota_category<W> {
        using iterator_concept =
            conditional_t<__etl::advanceable<W>, random_access_iterator_tag,
                          conditional_t<__etl::decrementable<W>, bidirectional_iterator_tag,
                                        conditional_t<incrementable<W>, forward_iterator_tag, input_iterator_tag>>>;
        using value_type = W;
        using difference_type = __etl::iota_difference_t<W>;

        W value = W();

        iterator()
            requires default_initializable<W>
        = default;
        constexpr explicit iterator(W v) : value(std::move(v)) {}

        constexpr W operator*() const noexcept(is_nothrow_copy_constructible_v<W>) { return value; }

        constexpr iterator &operator++() {
            ++value;
            return *this;
        }
        constexpr void operator++(int) { ++value; }
        constexpr iterator operator++(int)
            requires incrementable<W>
        {
            auto tmp = *this;
            ++value;
            return tmp;
        }
        constexpr iterator &operator--()
            requires __etl::decrementable<W>
        {
            --value;
            return *this;
        }
        constexpr iterator operator--(int)
            requires __etl::decrementable<W>
        {
            auto tmp = *this;
            --value;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type n)
            requires __etl::advanceable<W>
        {
            if constexpr (__etl::integer_like<W> && !__etl::signed_integer_like<W>) {
                if (n >= difference_type(0))
                    value += static_cast<W>(n);
                else
                    value -= static_cast<W>(-n);
            } else if constexpr (__etl::integer_like<W>) {
                value = static_cast<W>(value + n);
            } else {
                value += n;
            }
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires __etl::advanceable<W>
        {
            if constexpr (__etl::integer_like<W> && !__etl::signed_integer_like<W>) {
                if (n >= difference_type(0))
                    value -= static_cast<W>(n);
                else
                    value += static_cast<W>(-n);
            } else if constexpr (__etl::integer_like<W>) {
                value = static_cast<W>(value - n);
            } else {
                value -= n;
            }
            return *this;
        }
        constexpr W operator[](difference_type n) const
            requires __etl::advanceable<W>
        {
            return W(value + n);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires equality_comparable<W>
        {
            return x.value == y.value;
        }
        friend constexpr bool operator<(const iterator &x, const iterator &y)
            requires __etl::iota_totally_ordered<W>
        {
            return x.value < y.value;
        }
        friend constexpr bool operator>(const iterator &x, const iterator &y)
            requires __etl::iota_totally_ordered<W>
        {
            return y < x;
        }
        friend constexpr bool operator<=(const iterator &x, const iterator &y)
            requires __etl::iota_totally_ordered<W>
        {
            return !(y < x);
        }
        friend constexpr bool operator>=(const iterator &x, const iterator &y)
            requires __etl::iota_totally_ordered<W>
        {
            return !(x < y);
        }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::iota_three_way<W>
        {
            return x.value <=> y.value;
        }
        friend constexpr iterator operator+(iterator i, difference_type n)
            requires __etl::iota_advanceable<W>
        {
            i += n;
            return i;
        }
        friend constexpr iterator operator+(difference_type n, iterator i)
            requires __etl::iota_advanceable<W>
        {
            return i + n;
        }
        friend constexpr iterator operator-(iterator i, difference_type n)
            requires __etl::iota_advanceable<W>
        {
            i -= n;
            return i;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires __etl::iota_advanceable<W>
        {
            using D = difference_type;
            if constexpr (__etl::integer_like<W>) {
                if constexpr (__etl::signed_integer_like<W>) {
                    return D(D(x.value) - D(y.value));
                } else {
                    return y.value > x.value ? D(-D(y.value - x.value)) : D(x.value - y.value);
                }
            } else {
                return x.value - y.value;
            }
        }
    };

    struct sentinel {
        Bound bound = Bound();

        sentinel() = default;
        constexpr explicit sentinel(Bound b) : bound(std::move(b)) {}

        friend constexpr bool operator==(const iterator &x, const sentinel &y) { return x.value == y.bound; }
        friend constexpr iter_difference_t<W> operator-(const iterator &x, const sentinel &y)
            requires sized_sentinel_for<Bound, W>
        {
            return x.value - y.bound;
        }
        friend constexpr iter_difference_t<W> operator-(const sentinel &x, const iterator &y)
            requires sized_sentinel_for<Bound, W>
        {
            return -(y - x);
        }
    };

    using last_type =
        conditional_t<same_as<W, Bound>, iterator, conditional_t<same_as<Bound, unreachable_sentinel_t>, Bound, sentinel>>;

    W value = W();
    Bound bound = Bound();

public:
    iota_view()
        requires default_initializable<W>
    = default;
    constexpr explicit iota_view(W v) : value(std::move(v)) {}
    constexpr explicit iota_view(type_identity_t<W> v, type_identity_t<Bound> b) : value(std::move(v)), bound(std::move(b)) {}
    constexpr explicit iota_view(iterator first, last_type last)
        : value(std::move(first.value)), bound(unwrap(std::move(last))) {}

    constexpr iterator begin() const { return iterator{value}; }
    constexpr auto end() const {
        if constexpr (same_as<Bound, unreachable_sentinel_t>)
            return unreachable_sentinel;
        else if constexpr (same_as<W, Bound>)
            return iterator{bound};
        else
            return sentinel{bound};
    }
    constexpr auto size() const
        requires((same_as<W, Bound> && __etl::advanceable<W>) || (integral<W> && integral<Bound>) ||
                 sized_sentinel_for<Bound, W>)
    {
        if constexpr (__etl::integer_like<W> && __etl::integer_like<Bound>) {
            // One expression: the branches have different types once a narrow type is promoted
            return (value < 0) ? ((bound < 0) ? __etl::to_unsigned_like(-value) - __etl::to_unsigned_like(-bound)
                                              : __etl::to_unsigned_like(bound) + __etl::to_unsigned_like(-value))
                               : __etl::to_unsigned_like(bound) - __etl::to_unsigned_like(value);
        } else {
            return __etl::to_unsigned_like(bound - value);
        }
    }

private:
    static constexpr Bound unwrap(last_type last) {
        if constexpr (same_as<W, Bound>)
            return std::move(last.value);
        else if constexpr (same_as<Bound, unreachable_sentinel_t>)
            return last;
        else
            return std::move(last.bound);
    }
};

template <typename W, typename Bound>
    requires(!__etl::integer_like<W> || !__etl::integer_like<Bound> ||
             (__etl::signed_integer_like<W> == __etl::signed_integer_like<Bound>))
iota_view(W, Bound) -> iota_view<W, Bound>;

template <typename W, typename Bound> inline constexpr bool enable_borrowed_range<iota_view<W, Bound>> = true;
} // namespace ranges

// [range.repeat]
namespace __etl {
template <typename T>
concept repeat_bound = signed_integer_like<T> || (integer_like<T> && weakly_incrementable<T>);
template <typename Bound> struct repeat_index {
    using type = Bound;
    using difference = conditional_t<signed_integer_like<Bound>, Bound, iota_difference_t<Bound>>;
};
template <> struct repeat_index<unreachable_sentinel_t> {
    using type = ptrdiff_t;
    using difference = ptrdiff_t;
};
} // namespace __etl

namespace ranges {
template <move_constructible T, semiregular Bound = unreachable_sentinel_t>
    requires(is_object_v<T> && same_as<T, remove_cv_t<T>> &&
             (__etl::repeat_bound<Bound> || same_as<Bound, unreachable_sentinel_t>))
class repeat_view : public view_interface<repeat_view<T, Bound>> {
    using index_type = typename __etl::repeat_index<Bound>::type;

    class iterator {
        const T *value = nullptr;
        index_type current = index_type();

        friend class repeat_view;
        constexpr explicit iterator(const T *v, index_type b = index_type()) : value(v), current(b) {}

    public:
        using iterator_concept = random_access_iterator_tag;
        using iterator_category = random_access_iterator_tag;
        using value_type = T;
        using difference_type = typename __etl::repeat_index<Bound>::difference;

        iterator() = default;

        constexpr const T &operator*() const noexcept { return *value; }
        constexpr iterator &operator++() {
            ++current;
            return *this;
        }
        constexpr iterator operator++(int) {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--() {
            --current;
            return *this;
        }
        constexpr iterator operator--(int) {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type n) {
            current = static_cast<index_type>(current + n);
            return *this;
        }
        constexpr iterator &operator-=(difference_type n) {
            current = static_cast<index_type>(current - n);
            return *this;
        }
        constexpr const T &operator[](difference_type n) const noexcept { return *(*this + n); }

        friend constexpr bool operator==(const iterator &x, const iterator &y) { return x.current == y.current; }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y) { return x.current <=> y.current; }
        friend constexpr iterator operator+(iterator i, difference_type n) {
            i += n;
            return i;
        }
        friend constexpr iterator operator+(difference_type n, iterator i) {
            i += n;
            return i;
        }
        friend constexpr iterator operator-(iterator i, difference_type n) {
            i -= n;
            return i;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y) {
            return static_cast<difference_type>(x.current) - static_cast<difference_type>(y.current);
        }
    };

    __etl::movable_box<T> value;
    [[no_unique_address]] Bound bound = Bound();

public:
    repeat_view()
        requires default_initializable<T>
    = default;
    constexpr explicit repeat_view(const T &v, Bound b = Bound())
        requires copy_constructible<T>
        : value(v), bound(b) {}
    constexpr explicit repeat_view(T &&v, Bound b = Bound()) : value(std::move(v)), bound(b) {}
    template <typename... Args, typename... BoundArgs>
        requires constructible_from<T, Args...> && constructible_from<Bound, BoundArgs...>
    constexpr explicit repeat_view(piecewise_construct_t, tuple<Args...> value_args, tuple<BoundArgs...> bound_args = tuple<>{})
        : value(std::make_from_tuple<T>(std::move(value_args))), bound(std::make_from_tuple<Bound>(std::move(bound_args))) {}

    constexpr iterator begin() const { return iterator(value.operator->()); }
    constexpr iterator end() const
        requires(!same_as<Bound, unreachable_sentinel_t>)
    {
        return iterator(value.operator->(), bound);
    }
    constexpr unreachable_sentinel_t end() const noexcept { return unreachable_sentinel; }
    constexpr auto size() const
        requires(!same_as<Bound, unreachable_sentinel_t>)
    {
        return __etl::to_unsigned_like(bound);
    }

    // Reserved names for views::take and views::drop
    constexpr const T &__value() const noexcept { return *value; }
    constexpr const Bound &__bound() const noexcept { return bound; }
    constexpr T &&__take_value() noexcept { return std::move(*value); }
};
template <typename T, typename Bound = unreachable_sentinel_t> repeat_view(T, Bound = Bound()) -> repeat_view<T, Bound>;

namespace views {
template <typename T> inline constexpr empty_view<T> empty{};
} // namespace views
} // namespace ranges

namespace __etl {
struct views_single {
    template <typename T>
        requires requires { ranges::single_view<decay_t<T>>(std::declval<T>()); }
    constexpr auto operator()(T &&t) const noexcept(noexcept(ranges::single_view<decay_t<T>>(std::declval<T>()))) {
        return ranges::single_view<decay_t<T>>(std::forward<T>(t));
    }
};
struct views_iota {
    template <typename W>
        requires requires { ranges::iota_view<decay_t<W>>(std::declval<W>()); }
    constexpr auto operator()(W &&value) const {
        return ranges::iota_view<decay_t<W>>(std::forward<W>(value));
    }
    template <typename W, typename Bound>
        requires requires { ranges::iota_view(std::declval<W>(), std::declval<Bound>()); }
    constexpr auto operator()(W &&value, Bound &&bound) const {
        return ranges::iota_view(std::forward<W>(value), std::forward<Bound>(bound));
    }
};
struct views_repeat {
    template <typename T>
        requires requires { ranges::repeat_view<decay_t<T>>(std::declval<T>()); }
    constexpr auto operator()(T &&value) const {
        return ranges::repeat_view<decay_t<T>>(std::forward<T>(value));
    }
    template <typename T, typename Bound>
        requires requires { ranges::repeat_view(std::declval<T>(), std::declval<Bound>()); }
    constexpr auto operator()(T &&value, Bound &&bound) const {
        return ranges::repeat_view(std::forward<T>(value), std::forward<Bound>(bound));
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_single single{};
inline constexpr __etl::views_iota iota{};
inline constexpr __etl::views_repeat repeat{};
} // namespace ranges::views

} // namespace std
