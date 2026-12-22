#pragma once

// cartesian_product ([range.cartesian])

#include "ranges_chunk.h"

namespace std {

namespace __etl {
template <bool Const, typename First, typename... Vs>
concept cartesian_random_access =
    (ranges::random_access_range<maybe_const<Const, First>> && ... &&
     (ranges::random_access_range<maybe_const<Const, Vs>> && ranges::sized_range<maybe_const<Const, Vs>>));
template <typename R>
concept cartesian_common_arg = ranges::common_range<R> || (ranges::sized_range<R> && ranges::random_access_range<R>);
template <bool Const, typename First, typename... Vs>
concept cartesian_bidirectional =
    (ranges::bidirectional_range<maybe_const<Const, First>> && ... &&
     (ranges::bidirectional_range<maybe_const<Const, Vs>> && cartesian_common_arg<maybe_const<Const, Vs>>));
template <typename First, typename...>
concept cartesian_common = cartesian_common_arg<First>;
template <bool Const, typename First, typename... Vs>
concept cartesian_sized_sentinel =
    (sized_sentinel_for<ranges::iterator_t<maybe_const<Const, First>>, ranges::iterator_t<maybe_const<Const, First>>> && ... &&
     (ranges::sized_range<maybe_const<Const, Vs>> &&
      sized_sentinel_for<ranges::iterator_t<maybe_const<Const, Vs>>, ranges::iterator_t<maybe_const<Const, Vs>>>));

// tuple-transform producing a tuple, even of two elements
template <typename F, typename Tuple> constexpr auto tuple_transform_all(F f, Tuple &t) {
    return std::apply([&](auto &...elements) { return tuple<decltype(f(elements))...>(f(elements)...); }, t);
}

template <cartesian_common_arg R> constexpr auto cartesian_end(R &r) {
    if constexpr (ranges::common_range<R>)
        return ranges::end(r);
    else
        return ranges::begin(r) + ranges::distance(r);
}
} // namespace __etl

namespace ranges {
template <input_range First, forward_range... Vs>
    requires(view<First> && ... && view<Vs>)
class cartesian_product_view : public view_interface<cartesian_product_view<First, Vs...>> {
    static constexpr size_t count = sizeof...(Vs) + 1;
    tuple<First, Vs...> bases_;

    template <bool Const> class iterator {
        using Parent = __etl::maybe_const<Const, cartesian_product_view>;
        using current_type = tuple<iterator_t<__etl::maybe_const<Const, First>>, iterator_t<__etl::maybe_const<Const, Vs>>...>;

        Parent *parent = nullptr;
        current_type current;

        template <bool> friend class iterator;
        friend class cartesian_product_view;
        constexpr iterator(Parent &p, current_type c) : parent(__builtin_addressof(p)), current(std::move(c)) {}

        template <size_t N = count - 1> constexpr void next() {
            auto &it = std::get<N>(current);
            ++it;
            if constexpr (N > 0) {
                if (it == ranges::end(std::get<N>(parent->bases_))) {
                    it = ranges::begin(std::get<N>(parent->bases_));
                    next<N - 1>();
                }
            }
        }
        template <size_t N = count - 1> constexpr void prev() {
            auto &it = std::get<N>(current);
            if constexpr (N > 0) {
                if (it == ranges::begin(std::get<N>(parent->bases_))) {
                    it = __etl::cartesian_end(std::get<N>(parent->bases_));
                    prev<N - 1>();
                }
            }
            --it;
        }
        // Constant time: the offset in each range, with the carry to the previous one
        template <size_t N = count - 1> constexpr void advance(long long x) {
            if (x == 0)
                return;
            auto &it = std::get<N>(current);
            using I = remove_reference_t<decltype(it)>;
            if constexpr (N == 0) {
                it += static_cast<iter_difference_t<I>>(x);
            } else {
                auto &range = std::get<N>(parent->bases_);
                const auto size = static_cast<long long>(ranges::distance(range));
                const auto first = ranges::begin(range);
                const long long offset = static_cast<long long>(it - first) + x;
                long long carry = offset / size;
                long long rest = offset % size;
                if (rest < 0) {
                    rest += size;
                    --carry;
                }
                it = first + static_cast<iter_difference_t<I>>(rest);
                advance<N - 1>(carry);
            }
        }
        template <typename Tuple> constexpr auto distance_from(const Tuple &other) const {
            long long result = static_cast<long long>(std::get<0>(current) - std::get<0>(other));
            __etl::with_indices<count - 1>([&](auto... i) {
                ((result = result * static_cast<long long>(ranges::size(std::get<decltype(i)::value + 1>(parent->bases_))) +
                           static_cast<long long>(std::get<decltype(i)::value + 1>(current) -
                                                  std::get<decltype(i)::value + 1>(other))),
                 ...);
            });
            return result;
        }
        constexpr bool at_end() const {
            return __etl::with_indices<count>([&](auto... i) {
                return (
                    bool(std::get<decltype(i)::value>(current) == ranges::end(std::get<decltype(i)::value>(parent->bases_))) ||
                    ...);
            });
        }
        // The position of the end: the end of the first range, the beginning of the others
        constexpr auto end_position() const {
            return __etl::with_indices<count - 1>([&](auto... i) {
                auto &first = std::get<0>(parent->bases_);
                return tuple<decltype(ranges::end(first)),
                             iterator_t<remove_reference_t<decltype(std::get<decltype(i)::value + 1>(parent->bases_))>>...>(
                    ranges::end(first), ranges::begin(std::get<decltype(i)::value + 1>(parent->bases_))...);
            });
        }

    public:
        using iterator_category = input_iterator_tag;
        using iterator_concept =
            conditional_t<__etl::cartesian_random_access<Const, First, Vs...>, random_access_iterator_tag,
                          conditional_t<__etl::cartesian_bidirectional<Const, First, Vs...>, bidirectional_iterator_tag,
                                        conditional_t<forward_range<__etl::maybe_const<Const, First>>, forward_iterator_tag,
                                                      input_iterator_tag>>>;
        using value_type =
            tuple<range_value_t<__etl::maybe_const<Const, First>>, range_value_t<__etl::maybe_const<Const, Vs>>...>;
        using reference =
            tuple<range_reference_t<__etl::maybe_const<Const, First>>, range_reference_t<__etl::maybe_const<Const, Vs>>...>;
        // There is no integer-class type: the widest integer
        using difference_type = long long;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && (convertible_to<iterator_t<First>, iterator_t<const First>> && ... &&
                               convertible_to<iterator_t<Vs>, iterator_t<const Vs>>)
            : parent(i.parent), current(std::move(i.current)) {}

        constexpr auto operator*() const {
            return std::apply([](const auto &...i) { return reference(*i...); }, current);
        }
        constexpr iterator &operator++() {
            next();
            return *this;
        }
        constexpr void operator++(int) { ++*this; }
        constexpr iterator operator++(int)
            requires forward_range<__etl::maybe_const<Const, First>>
        {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires __etl::cartesian_bidirectional<Const, First, Vs...>
        {
            prev();
            return *this;
        }
        constexpr iterator operator--(int)
            requires __etl::cartesian_bidirectional<Const, First, Vs...>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type x)
            requires __etl::cartesian_random_access<Const, First, Vs...>
        {
            advance(x);
            return *this;
        }
        constexpr iterator &operator-=(difference_type x)
            requires __etl::cartesian_random_access<Const, First, Vs...>
        {
            advance(-x);
            return *this;
        }
        constexpr reference operator[](difference_type n) const
            requires __etl::cartesian_random_access<Const, First, Vs...>
        {
            return *(*this + n);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires equality_comparable<iterator_t<__etl::maybe_const<Const, First>>>
        {
            return x.current == y.current;
        }
        friend constexpr bool operator==(const iterator &x, default_sentinel_t) { return x.at_end(); }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::all_random_access<Const, First, Vs...>
        {
            return x.current <=> y.current;
        }
        friend constexpr iterator operator+(const iterator &x, difference_type y)
            requires __etl::cartesian_random_access<Const, First, Vs...>
        {
            auto r = x;
            r += y;
            return r;
        }
        friend constexpr iterator operator+(difference_type x, const iterator &y)
            requires __etl::cartesian_random_access<Const, First, Vs...>
        {
            return y + x;
        }
        friend constexpr iterator operator-(const iterator &x, difference_type y)
            requires __etl::cartesian_random_access<Const, First, Vs...>
        {
            auto r = x;
            r -= y;
            return r;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires __etl::cartesian_sized_sentinel<Const, First, Vs...>
        {
            return x.distance_from(y.current);
        }
        friend constexpr difference_type operator-(const iterator &i, default_sentinel_t)
            requires(sized_sentinel_for<sentinel_t<__etl::maybe_const<Const, First>>,
                                        iterator_t<__etl::maybe_const<Const, First>>> &&
                     ... &&
                     (sized_range<__etl::maybe_const<Const, Vs>> &&
                      sized_sentinel_for<iterator_t<__etl::maybe_const<Const, Vs>>, iterator_t<__etl::maybe_const<Const, Vs>>>))
        {
            return i.distance_from(i.end_position());
        }
        friend constexpr difference_type operator-(default_sentinel_t s, const iterator &i)
            requires(sized_sentinel_for<sentinel_t<__etl::maybe_const<Const, First>>,
                                        iterator_t<__etl::maybe_const<Const, First>>> &&
                     ... &&
                     (sized_range<__etl::maybe_const<Const, Vs>> &&
                      sized_sentinel_for<iterator_t<__etl::maybe_const<Const, Vs>>, iterator_t<__etl::maybe_const<Const, Vs>>>))
        {
            return -(i - s);
        }
        friend constexpr auto iter_move(const iterator &i) noexcept(
            (noexcept(ranges::iter_move(std::declval<const iterator_t<__etl::maybe_const<Const, First>> &>())) && ... &&
             noexcept(ranges::iter_move(std::declval<const iterator_t<__etl::maybe_const<Const, Vs>> &>()))) &&
            (is_nothrow_move_constructible_v<range_rvalue_reference_t<__etl::maybe_const<Const, First>>> && ... &&
             is_nothrow_move_constructible_v<range_rvalue_reference_t<__etl::maybe_const<Const, Vs>>>)) {
            return __etl::tuple_transform_all(ranges::iter_move, i.current);
        }
        friend constexpr void iter_swap(const iterator &x, const iterator &y) noexcept(
            (noexcept(ranges::iter_swap(std::declval<const iterator_t<__etl::maybe_const<Const, First>> &>(),
                                        std::declval<const iterator_t<__etl::maybe_const<Const, First>> &>())) &&
             ... &&
             noexcept(ranges::iter_swap(std::declval<const iterator_t<__etl::maybe_const<Const, Vs>> &>(),
                                        std::declval<const iterator_t<__etl::maybe_const<Const, Vs>> &>()))))
            requires(indirectly_swappable<iterator_t<__etl::maybe_const<Const, First>>> && ... &&
                     indirectly_swappable<iterator_t<__etl::maybe_const<Const, Vs>>>)
        {
            __etl::with_indices<count>([&](auto... k) {
                (ranges::iter_swap(std::get<decltype(k)::value>(x.current), std::get<decltype(k)::value>(y.current)), ...);
            });
        }
    };

    template <typename Self> static constexpr bool empty_tail(Self &self) {
        return __etl::with_indices<count - 1>(
            [&](auto... i) { return (ranges::empty(std::get<decltype(i)::value + 1>(self.bases_)) || ...); });
    }
    // An empty common product ends where it begins. [range.cartesian.view] builds both from the begin() of the first
    // range, whose iterator compares equal to itself (LWG 3777). Over a single pass first range that would call its
    // begin() twice, which such a range need not allow: there both are built from its end() instead, as the first
    // proposed resolution of LWG 3777 had it. Nothing tells the two apart when begin() can be called again.
    template <typename Self> static constexpr auto end_of(Self &self) {
        constexpr bool Const = is_const_v<Self>;
        const bool empty = forward_range<__etl::maybe_const<Const, First>> && empty_tail(self);
        return __etl::with_indices<count - 1>([&](auto... i) {
            auto &first = std::get<0>(self.bases_);
            using current_type = typename iterator<Const>::current_type;
            return iterator<Const>(self, current_type(empty ? ranges::begin(first) : __etl::cartesian_end(first),
                                                      ranges::begin(std::get<decltype(i)::value + 1>(self.bases_))...));
        });
    }
    template <typename Self> static constexpr auto begin_of(Self &self) {
        constexpr bool Const = is_const_v<Self>;
        using Base = __etl::maybe_const<Const, First>;
        if constexpr (!forward_range<Base> && common_range<Base>) {
            if (empty_tail(self))
                return end_of(self);
        }
        return iterator<Const>(self, __etl::tuple_transform_all(ranges::begin, self.bases_));
    }
    template <typename Self> static constexpr auto size_of(Self &self) {
        return std::apply([](auto &...ranges_) { return (static_cast<unsigned long long>(ranges::size(ranges_)) * ...); },
                          self.bases_);
    }

public:
    constexpr cartesian_product_view() = default;
    constexpr explicit cartesian_product_view(First first, Vs... bases) : bases_(std::move(first), std::move(bases)...) {}

    constexpr auto begin()
        requires(!__etl::simple_view<First> || ... || !__etl::simple_view<Vs>)
    {
        return begin_of(*this);
    }
    constexpr auto begin() const
        requires(range<const First> && ... && range<const Vs>)
    {
        return begin_of(*this);
    }
    constexpr auto end()
        requires((!__etl::simple_view<First> || ... || !__etl::simple_view<Vs>) && __etl::cartesian_common<First, Vs...>)
    {
        return end_of(*this);
    }
    static consteval bool end_is_sentinel() {
        if constexpr ((range<const First> && ... && range<const Vs>))
            return !__etl::cartesian_common_arg<const First>;
        else
            return true;
    }
    constexpr auto end() const noexcept(end_is_sentinel()) {
        if constexpr ((range<const First> && ... && range<const Vs>)) {
            if constexpr (__etl::cartesian_common_arg<const First>)
                return end_of(*this);
            else
                return default_sentinel;
        } else {
            return default_sentinel;
        }
    }
    constexpr auto size()
        requires(sized_range<First> && ... && sized_range<Vs>)
    {
        return size_of(*this);
    }
    constexpr auto size() const
        requires(sized_range<const First> && ... && sized_range<const Vs>)
    {
        return size_of(*this);
    }
};
template <typename... Rs> cartesian_product_view(Rs &&...) -> cartesian_product_view<views::all_t<Rs>...>;
} // namespace ranges

namespace __etl {
struct views_cartesian_product {
    constexpr auto operator()() const { return ranges::views::single(tuple<>()); }
    template <ranges::viewable_range... Rs>
        requires(sizeof...(Rs) > 0) && requires { typename ranges::cartesian_product_view<ranges::views::all_t<Rs>...>; }
    constexpr auto operator()(Rs &&...rs) const {
        return ranges::cartesian_product_view<ranges::views::all_t<Rs>...>(ranges::views::all(std::forward<Rs>(rs))...);
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_cartesian_product cartesian_product{};
} // namespace ranges::views

} // namespace std
