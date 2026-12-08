#pragma once

// zip, zip_transform, adjacent and adjacent_transform ([range.zip], [range.zip.transform], [range.adjacent],
// [range.adjacent.transform])

#include "ranges_split.h"

namespace std {

namespace __etl {
// The results keep the value category of what f returns
template <typename F, typename Tuple> constexpr auto tuple_transform(F &&f, Tuple &&t) {
    return std::apply(
        [&]<typename... Ts>(Ts &&...elements) {
            return tuple<invoke_result_t<F &, Ts>...>(std::invoke(f, std::forward<Ts>(elements))...);
        },
        std::forward<Tuple>(t));
}
template <typename F, typename Tuple> constexpr void tuple_for_each(F &&f, Tuple &&t) {
    std::apply([&]<typename... Ts>(Ts &&...elements) { (static_cast<void>(std::invoke(f, std::forward<Ts>(elements))), ...); },
               std::forward<Tuple>(t));
}

template <bool Const, typename... Vs>
concept all_random_access = (ranges::random_access_range<maybe_const<Const, Vs>> && ...);
template <bool Const, typename... Vs>
concept all_bidirectional = (ranges::bidirectional_range<maybe_const<Const, Vs>> && ...);
template <bool Const, typename... Vs>
concept all_forward = (ranges::forward_range<maybe_const<Const, Vs>> && ...);

template <typename... Rs>
concept zip_is_common = (sizeof...(Rs) == 1 && (ranges::common_range<Rs> && ...)) ||
                        (!(ranges::bidirectional_range<Rs> && ...) && (ranges::common_range<Rs> && ...)) ||
                        ((ranges::random_access_range<Rs> && ...) && (ranges::sized_range<Rs> && ...));

// Calls f with the index of each element
template <size_t N, typename F> constexpr auto with_indices(F &&f) {
    return [&]<size_t... I>(index_sequence<I...>) -> decltype(auto) {
        return f(integral_constant<size_t, I>{}...);
    }(make_index_sequence<N>{});
}

template <typename D> constexpr D absolute(D d) { return d < 0 ? static_cast<D>(-d) : d; }

// The distance of smallest magnitude between the elements of two tuples
template <typename D, size_t N, typename X, typename Y> constexpr D closest_distance(const X &x, const Y &y) {
    using std::get;
    D result = static_cast<D>(get<0>(x) - get<0>(y));
    with_indices<N>([&](auto... i) {
        auto keep = [&](D d) {
            if (absolute(d) < absolute(result))
                result = d;
        };
        (keep(static_cast<D>(get<decltype(i)::value>(x) - get<decltype(i)::value>(y))), ...);
    });
    return result;
}
template <size_t N, typename X, typename Y> constexpr bool any_equal(const X &x, const Y &y) {
    using std::get;
    return with_indices<N>([&](auto... i) { return (bool(get<decltype(i)::value>(x) == get<decltype(i)::value>(y)) || ...); });
}

template <bool AllForward> struct input_category {};
template <> struct input_category<true> {
    using iterator_category = input_iterator_tag;
};

template <typename T, size_t> using repeated = T;
} // namespace __etl

namespace ranges {

// [range.zip]
template <input_range... Views>
    requires(view<Views> && ...) && (sizeof...(Views) > 0)
class zip_view : public view_interface<zip_view<Views...>> {
    static constexpr size_t count = sizeof...(Views);
    tuple<Views...> views_;

    template <bool Const> class sentinel;

    template <bool Const> class iterator : public __etl::input_category<__etl::all_forward<Const, Views...>> {
        using current_type = tuple<iterator_t<__etl::maybe_const<Const, Views>>...>;
        current_type current;

        template <bool> friend class iterator;
        friend class zip_view;
        constexpr explicit iterator(current_type c) : current(std::move(c)) {}

    public:
        using iterator_concept = conditional_t<
            __etl::all_random_access<Const, Views...>, random_access_iterator_tag,
            conditional_t<__etl::all_bidirectional<Const, Views...>, bidirectional_iterator_tag,
                          conditional_t<__etl::all_forward<Const, Views...>, forward_iterator_tag, input_iterator_tag>>>;
        using value_type = tuple<range_value_t<__etl::maybe_const<Const, Views>>...>;
        using difference_type = common_type_t<range_difference_t<__etl::maybe_const<Const, Views>>...>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && (convertible_to<iterator_t<Views>, iterator_t<__etl::maybe_const<Const, Views>>> && ...)
            : current(std::move(i.current)) {}

        constexpr auto operator*() const {
            return __etl::tuple_transform([](auto &i) -> decltype(auto) { return *i; }, current);
        }
        constexpr iterator &operator++() {
            __etl::tuple_for_each([](auto &i) { ++i; }, current);
            return *this;
        }
        constexpr void operator++(int) { ++*this; }
        constexpr iterator operator++(int)
            requires __etl::all_forward<Const, Views...>
        {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires __etl::all_bidirectional<Const, Views...>
        {
            __etl::tuple_for_each([](auto &i) { --i; }, current);
            return *this;
        }
        constexpr iterator operator--(int)
            requires __etl::all_bidirectional<Const, Views...>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type n)
            requires __etl::all_random_access<Const, Views...>
        {
            __etl::tuple_for_each([&]<typename I>(I &i) { i += iter_difference_t<I>(n); }, current);
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires __etl::all_random_access<Const, Views...>
        {
            __etl::tuple_for_each([&]<typename I>(I &i) { i -= iter_difference_t<I>(n); }, current);
            return *this;
        }
        constexpr auto operator[](difference_type n) const
            requires __etl::all_random_access<Const, Views...>
        {
            return __etl::tuple_transform([&]<typename I>(I &i) -> decltype(auto) { return i[iter_difference_t<I>(n)]; },
                                          current);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires(equality_comparable<iterator_t<__etl::maybe_const<Const, Views>>> && ...)
        {
            if constexpr (__etl::all_bidirectional<Const, Views...>)
                return x.current == y.current;
            else
                return __etl::any_equal<count>(x.current, y.current);
        }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::all_random_access<Const, Views...>
        {
            return x.current <=> y.current;
        }
        friend constexpr iterator operator+(const iterator &i, difference_type n)
            requires __etl::all_random_access<Const, Views...>
        {
            auto r = i;
            r += n;
            return r;
        }
        friend constexpr iterator operator+(difference_type n, const iterator &i)
            requires __etl::all_random_access<Const, Views...>
        {
            return i + n;
        }
        friend constexpr iterator operator-(const iterator &i, difference_type n)
            requires __etl::all_random_access<Const, Views...>
        {
            auto r = i;
            r -= n;
            return r;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires(sized_sentinel_for<iterator_t<__etl::maybe_const<Const, Views>>,
                                        iterator_t<__etl::maybe_const<Const, Views>>> &&
                     ...)
        {
            return __etl::closest_distance<difference_type, count>(x.current, y.current);
        }
        friend constexpr auto iter_move(const iterator &i) noexcept(
            (noexcept(ranges::iter_move(std::declval<const iterator_t<__etl::maybe_const<Const, Views>> &>())) && ...) &&
            (is_nothrow_move_constructible_v<range_rvalue_reference_t<__etl::maybe_const<Const, Views>>> && ...)) {
            return __etl::tuple_transform(ranges::iter_move, i.current);
        }
        friend constexpr void iter_swap(const iterator &x, const iterator &y) noexcept(
            (noexcept(ranges::iter_swap(std::declval<const iterator_t<__etl::maybe_const<Const, Views>> &>(),
                                        std::declval<const iterator_t<__etl::maybe_const<Const, Views>> &>())) &&
             ...))
            requires(indirectly_swappable<iterator_t<__etl::maybe_const<Const, Views>>> && ...)
        {
            using std::get;
            __etl::with_indices<count>([&](auto... k) {
                (ranges::iter_swap(get<decltype(k)::value>(x.current), get<decltype(k)::value>(y.current)), ...);
            });
        }
        // Reserved name, for the sentinel and for zip_transform_view
        constexpr const current_type &__current() const noexcept { return current; }
    };

    template <bool Const> class sentinel {
        using end_type = tuple<sentinel_t<__etl::maybe_const<Const, Views>>...>;
        end_type end_;

        template <bool> friend class sentinel;
        friend class zip_view;
        constexpr explicit sentinel(end_type e) : end_(std::move(e)) {}

    public:
        sentinel() = default;
        constexpr sentinel(sentinel<!Const> s)
            requires Const && (convertible_to<sentinel_t<Views>, sentinel_t<__etl::maybe_const<Const, Views>>> && ...)
            : end_(std::move(s.end_)) {}

        template <bool Other>
            requires(sentinel_for<sentinel_t<__etl::maybe_const<Const, Views>>, iterator_t<__etl::maybe_const<Other, Views>>> &&
                     ...)
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return __etl::any_equal<count>(x.__current(), y.end_);
        }
        template <bool Other>
            requires(sized_sentinel_for<sentinel_t<__etl::maybe_const<Const, Views>>,
                                        iterator_t<__etl::maybe_const<Other, Views>>> &&
                     ...)
        friend constexpr common_type_t<range_difference_t<__etl::maybe_const<Other, Views>>...>
        operator-(const iterator<Other> &x, const sentinel &y) {
            using D = common_type_t<range_difference_t<__etl::maybe_const<Other, Views>>...>;
            return __etl::closest_distance<D, count>(x.__current(), y.end_);
        }
        template <bool Other>
            requires(sized_sentinel_for<sentinel_t<__etl::maybe_const<Const, Views>>,
                                        iterator_t<__etl::maybe_const<Other, Views>>> &&
                     ...)
        friend constexpr common_type_t<range_difference_t<__etl::maybe_const<Other, Views>>...>
        operator-(const sentinel &y, const iterator<Other> &x) {
            return -(x - y);
        }
    };

    template <typename Self> static constexpr auto size_of(Self &self) {
        return std::apply(
            [](auto... sizes) {
                using CT = make_unsigned_t<common_type_t<decltype(sizes)...>>;
                CT result = static_cast<CT>(-1);
                ((result = __etl::range_min(result, static_cast<CT>(sizes))), ...);
                return result;
            },
            __etl::tuple_transform(ranges::size, self.views_));
    }

public:
    zip_view() = default;
    constexpr explicit zip_view(Views... views) : views_(std::move(views)...) {}

    constexpr auto begin()
        requires(!(__etl::simple_view<Views> && ...))
    {
        return iterator<false>(__etl::tuple_transform(ranges::begin, views_));
    }
    constexpr auto begin() const
        requires(range<const Views> && ...)
    {
        return iterator<true>(__etl::tuple_transform(ranges::begin, views_));
    }
    constexpr auto end()
        requires(!(__etl::simple_view<Views> && ...))
    {
        if constexpr (!__etl::zip_is_common<Views...>)
            return sentinel<false>(__etl::tuple_transform(ranges::end, views_));
        else if constexpr ((random_access_range<Views> && ...))
            return begin() + static_cast<iter_difference_t<iterator<false>>>(size());
        else
            return iterator<false>(__etl::tuple_transform(ranges::end, views_));
    }
    constexpr auto end() const
        requires(range<const Views> && ...)
    {
        if constexpr (!__etl::zip_is_common<const Views...>)
            return sentinel<true>(__etl::tuple_transform(ranges::end, views_));
        else if constexpr ((random_access_range<const Views> && ...))
            return begin() + static_cast<iter_difference_t<iterator<true>>>(size());
        else
            return iterator<true>(__etl::tuple_transform(ranges::end, views_));
    }
    constexpr auto size()
        requires(sized_range<Views> && ...)
    {
        return size_of(*this);
    }
    constexpr auto size() const
        requires(sized_range<const Views> && ...)
    {
        return size_of(*this);
    }
};
template <typename... Rs> zip_view(Rs &&...) -> zip_view<views::all_t<Rs>...>;
template <typename... Views>
inline constexpr bool enable_borrowed_range<zip_view<Views...>> = (enable_borrowed_range<Views> && ...);
} // namespace ranges

// [range.zip.transform], [range.adjacent.transform]: the category of the iterators applying a function
namespace __etl {
template <typename Result, bool AllRandomAccess, bool AllBidirectional, bool AllForward>
using function_category =
    conditional_t<!is_reference_v<Result>, input_iterator_tag,
                  conditional_t<AllRandomAccess, random_access_iterator_tag,
                                conditional_t<AllBidirectional, bidirectional_iterator_tag,
                                              conditional_t<AllForward, forward_iterator_tag, input_iterator_tag>>>>;

template <typename R, typename Highest>
concept category_derives = derived_from<typename iterator_traits<ranges::iterator_t<R>>::iterator_category, Highest>;

template <bool Forward, bool Const, typename F, typename... Views> struct zip_transform_category {};
template <bool Const, typename F, typename... Views> struct zip_transform_category<true, Const, F, Views...> {
    using iterator_category =
        function_category<invoke_result_t<maybe_const<Const, F> &, ranges::range_reference_t<maybe_const<Const, Views>>...>,
                          (category_derives<maybe_const<Const, Views>, random_access_iterator_tag> && ...),
                          (category_derives<maybe_const<Const, Views>, bidirectional_iterator_tag> && ...),
                          (category_derives<maybe_const<Const, Views>, forward_iterator_tag> && ...)>;
};
} // namespace __etl

namespace ranges {
template <move_constructible F, input_range... Views>
    requires(view<Views> && ...) && (sizeof...(Views) > 0) && is_object_v<F> &&
            regular_invocable<F &, range_reference_t<Views>...> &&
            __etl::can_reference<invoke_result_t<F &, range_reference_t<Views>...>>
class zip_transform_view : public view_interface<zip_transform_view<F, Views...>> {
    using InnerView = zip_view<Views...>;

    __etl::movable_box<F> fun_;
    InnerView zip_;

    template <bool Const> using ziperator = iterator_t<__etl::maybe_const<Const, InnerView>>;
    template <bool Const> using zentinel = sentinel_t<__etl::maybe_const<Const, InnerView>>;

    template <bool Const> class sentinel;

    template <bool Const>
    class iterator
        : public __etl::zip_transform_category<forward_range<__etl::maybe_const<Const, InnerView>>, Const, F, Views...> {
        using Parent = __etl::maybe_const<Const, zip_transform_view>;
        using Base = __etl::maybe_const<Const, InnerView>;

        Parent *parent = nullptr;
        ziperator<Const> inner = ziperator<Const>();

        template <bool> friend class iterator;
        template <bool> friend class sentinel;
        friend class zip_transform_view;
        constexpr iterator(Parent &p, ziperator<Const> i) : parent(__builtin_addressof(p)), inner(std::move(i)) {}

        template <typename Get> constexpr decltype(auto) apply_function(Get get_element) const {
            return std::apply(
                [&](const auto &...iterators) -> decltype(auto) {
                    return std::invoke(*parent->fun_, get_element(iterators)...);
                },
                inner.__current());
        }

    public:
        using iterator_concept = typename ziperator<Const>::iterator_concept;
        using value_type = remove_cvref_t<
            invoke_result_t<__etl::maybe_const<Const, F> &, range_reference_t<__etl::maybe_const<Const, Views>>...>>;
        using difference_type = range_difference_t<Base>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<ziperator<false>, ziperator<Const>>
            : parent(i.parent), inner(std::move(i.inner)) {}

        constexpr decltype(auto) operator*() const
            noexcept(noexcept(std::invoke(std::declval<__etl::maybe_const<Const, F> &>(),
                                          *std::declval<const iterator_t<__etl::maybe_const<Const, Views>> &>()...))) {
            return apply_function([](const auto &i) -> decltype(auto) { return *i; });
        }
        constexpr iterator &operator++() {
            ++inner;
            return *this;
        }
        constexpr void operator++(int) { ++*this; }
        constexpr iterator operator++(int)
            requires forward_range<Base>
        {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires bidirectional_range<Base>
        {
            --inner;
            return *this;
        }
        constexpr iterator operator--(int)
            requires bidirectional_range<Base>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type n)
            requires random_access_range<Base>
        {
            inner += n;
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires random_access_range<Base>
        {
            inner -= n;
            return *this;
        }
        constexpr decltype(auto) operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return apply_function(
                [&]<typename I>(const I &i) -> decltype(auto) { return i[static_cast<iter_difference_t<I>>(n)]; });
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires equality_comparable<ziperator<Const>>
        {
            return x.inner == y.inner;
        }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.inner <=> y.inner;
        }
        friend constexpr iterator operator+(const iterator &i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            return iterator(*i.parent, i.inner + n);
        }
        friend constexpr iterator operator+(difference_type n, const iterator &i)
            requires __etl::range_random_access<Base>
        {
            return iterator(*i.parent, i.inner + n);
        }
        friend constexpr iterator operator-(const iterator &i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            return iterator(*i.parent, i.inner - n);
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires sized_sentinel_for<ziperator<Const>, ziperator<Const>>
        {
            return x.inner - y.inner;
        }
    };

    template <bool Const> class sentinel {
        zentinel<Const> inner = zentinel<Const>();

        template <bool> friend class sentinel;
        friend class zip_transform_view;
        constexpr explicit sentinel(zentinel<Const> i) : inner(i) {}
        template <bool Other> static constexpr const ziperator<Other> &inner_of(const iterator<Other> &x) { return x.inner; }

    public:
        sentinel() = default;
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<zentinel<false>, zentinel<Const>>
            : inner(std::move(s.inner)) {}

        template <bool Other>
            requires sentinel_for<zentinel<Const>, ziperator<Other>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return inner_of(x) == y.inner;
        }
        template <bool Other>
            requires sized_sentinel_for<zentinel<Const>, ziperator<Other>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, InnerView>> operator-(const iterator<Other> &x,
                                                                                            const sentinel &y) {
            return inner_of(x) - y.inner;
        }
        template <bool Other>
            requires sized_sentinel_for<zentinel<Const>, ziperator<Other>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, InnerView>> operator-(const sentinel &x,
                                                                                            const iterator<Other> &y) {
            return x.inner - inner_of(y);
        }
    };

public:
    zip_transform_view() = default;
    constexpr explicit zip_transform_view(F fun, Views... views) : fun_(std::move(fun)), zip_(std::move(views)...) {}

    constexpr auto begin() { return iterator<false>(*this, zip_.begin()); }
    constexpr auto begin() const
        requires range<const InnerView> && regular_invocable<const F &, range_reference_t<const Views>...>
    {
        return iterator<true>(*this, zip_.begin());
    }
    constexpr auto end() {
        if constexpr (common_range<InnerView>)
            return iterator<false>(*this, zip_.end());
        else
            return sentinel<false>(zip_.end());
    }
    constexpr auto end() const
        requires range<const InnerView> && regular_invocable<const F &, range_reference_t<const Views>...>
    {
        if constexpr (common_range<const InnerView>)
            return iterator<true>(*this, zip_.end());
        else
            return sentinel<true>(zip_.end());
    }
    constexpr auto size()
        requires sized_range<InnerView>
    {
        return zip_.size();
    }
    constexpr auto size() const
        requires sized_range<const InnerView>
    {
        return zip_.size();
    }
};
template <typename F, typename... Rs> zip_transform_view(F, Rs &&...) -> zip_transform_view<F, views::all_t<Rs>...>;
} // namespace ranges

// [range.adjacent]
namespace __etl {
template <typename I, size_t N> struct iterator_array {
    I element[N];
};
template <typename T, typename Sequence> struct repeated_tuple;
template <typename T, size_t... I> struct repeated_tuple<T, index_sequence<I...>> {
    using type = tuple<repeated<T, I>...>;
};
template <typename T, size_t N> using repeated_tuple_t = typename repeated_tuple<T, make_index_sequence<N>>::type;

// f applied to the N elements of an array, as arguments
// noexcept(invoke(f, *i, ..., *i)), with N iterators of type I
template <typename F, typename I, size_t N> consteval bool nothrow_invoke_dereferenced() {
    return []<size_t... Is>(index_sequence<Is...>) {
        return noexcept(std::invoke(std::declval<F>(), *std::declval<conditional_t<Is == 0, const I &, const I &>>()...));
    }(make_index_sequence<N>{});
}

template <size_t N, typename F, typename Array> constexpr decltype(auto) apply_array(F &&f, Array &a) {
    return with_indices<N>([&](auto... i) -> decltype(auto) { return f(a.element[decltype(i)::value]...); });
}
template <size_t N, typename F, typename Array> constexpr auto transform_array(F f, Array &a) {
    return with_indices<N>(
        [&](auto... i) { return tuple<decltype(f(a.element[decltype(i)::value]))...>(f(a.element[decltype(i)::value])...); });
}

template <typename F, typename T, typename Sequence> struct repeated_invoke;
template <typename F, typename T, size_t... I> struct repeated_invoke<F, T, index_sequence<I...>> {
    static constexpr bool invocable_value = regular_invocable<F, repeated<T, I>...>;
};
template <typename F, typename T, size_t N>
concept regular_invocable_repeated = repeated_invoke<F, T, make_index_sequence<N>>::invocable_value;
template <typename F, typename T, typename Sequence> struct repeated_result;
template <typename F, typename T, size_t... I> struct repeated_result<F, T, index_sequence<I...>> {
    using type = invoke_result_t<F, repeated<T, I>...>;
};
template <typename F, typename T, size_t N>
using repeated_result_t = typename repeated_result<F, T, make_index_sequence<N>>::type;
} // namespace __etl

namespace ranges {
template <forward_range V, size_t N>
    requires view<V> && (N > 0)
class adjacent_view : public view_interface<adjacent_view<V, N>> {
    V base_ = V();

    struct as_sentinel {};
    template <bool Const> class sentinel;

    template <bool Const> class iterator {
        using Base = __etl::maybe_const<Const, V>;
        __etl::iterator_array<iterator_t<Base>, N> current = {};

        template <bool> friend class iterator;
        friend class adjacent_view;

        constexpr iterator(iterator_t<Base> first, sentinel_t<Base> last) {
            current.element[0] = std::move(first);
            for (size_t i = 1; i < N; ++i)
                current.element[i] = ranges::next(current.element[i - 1], 1, last);
        }
        constexpr iterator(as_sentinel, iterator_t<Base> first, iterator_t<Base> last) {
            if constexpr (!bidirectional_range<Base>) {
                static_cast<void>(first);
                for (size_t i = 0; i < N; ++i)
                    current.element[i] = last;
            } else {
                current.element[N - 1] = last;
                for (size_t i = N - 1; i > 0; --i)
                    current.element[i - 1] = ranges::prev(current.element[i], 1, first);
            }
        }

    public:
        using iterator_category = input_iterator_tag;
        using iterator_concept =
            conditional_t<random_access_range<Base>, random_access_iterator_tag,
                          conditional_t<bidirectional_range<Base>, bidirectional_iterator_tag, forward_iterator_tag>>;
        using value_type = __etl::repeated_tuple_t<range_value_t<Base>, N>;
        using difference_type = range_difference_t<Base>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>>
        {
            for (size_t k = 0; k < N; ++k)
                current.element[k] = std::move(i.current.element[k]);
        }

        constexpr auto operator*() const {
            return __etl::transform_array<N>([](auto &i) -> decltype(auto) { return *i; }, current);
        }
        constexpr iterator &operator++() {
            for (auto &i : current.element)
                ++i;
            return *this;
        }
        constexpr iterator operator++(int) {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires bidirectional_range<Base>
        {
            for (auto &i : current.element)
                --i;
            return *this;
        }
        constexpr iterator operator--(int)
            requires bidirectional_range<Base>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type n)
            requires random_access_range<Base>
        {
            for (auto &i : current.element)
                i += n;
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires random_access_range<Base>
        {
            for (auto &i : current.element)
                i -= n;
            return *this;
        }
        constexpr auto operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return __etl::transform_array<N>([&](auto &i) -> decltype(auto) { return i[n]; }, current);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y) {
            return x.current.element[N - 1] == y.current.element[N - 1];
        }
        friend constexpr bool operator<(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.current.element[N - 1] < y.current.element[N - 1];
        }
        friend constexpr bool operator>(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return y < x;
        }
        friend constexpr bool operator<=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return !(y < x);
        }
        friend constexpr bool operator>=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return !(x < y);
        }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::range_three_way<Base>
        {
            return x.current.element[N - 1] <=> y.current.element[N - 1];
        }
        friend constexpr iterator operator+(const iterator &i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            auto r = i;
            r += n;
            return r;
        }
        friend constexpr iterator operator+(difference_type n, const iterator &i)
            requires __etl::range_random_access<Base>
        {
            return i + n;
        }
        friend constexpr iterator operator-(const iterator &i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            auto r = i;
            r -= n;
            return r;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires sized_sentinel_for<iterator_t<Base>, iterator_t<Base>>
        {
            return x.current.element[N - 1] - y.current.element[N - 1];
        }
        friend constexpr auto
        iter_move(const iterator &i) noexcept(noexcept(ranges::iter_move(std::declval<const iterator_t<Base> &>())) &&
                                              is_nothrow_move_constructible_v<range_rvalue_reference_t<Base>>) {
            return __etl::transform_array<N>(ranges::iter_move, i.current);
        }
        friend constexpr void iter_swap(const iterator &x, const iterator &y) noexcept(
            noexcept(ranges::iter_swap(std::declval<iterator_t<Base>>(), std::declval<iterator_t<Base>>())))
            requires indirectly_swappable<iterator_t<Base>>
        {
            for (size_t k = 0; k < N; ++k)
                ranges::iter_swap(x.current.element[k], y.current.element[k]);
        }
        // Reserved names, for the sentinel and for adjacent_transform_view
        constexpr const auto &__elements() const noexcept { return current; }
    };

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        sentinel_t<Base> end_ = sentinel_t<Base>();

        template <bool> friend class sentinel;
        friend class adjacent_view;
        constexpr explicit sentinel(sentinel_t<Base> e) : end_(e) {}

    public:
        sentinel() = default;
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)) {}

        template <bool Other>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return x.__elements().element[N - 1] == y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const iterator<Other> &x,
                                                                                    const sentinel &y) {
            return x.__elements().element[N - 1] - y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const sentinel &y,
                                                                                    const iterator<Other> &x) {
            return y.end_ - x.__elements().element[N - 1];
        }
    };

    template <typename S> static constexpr S window_size(S size) {
        // N - 1 may not fit in a narrow size type
        using Wide = common_type_t<S, size_t>;
        const auto wide = static_cast<Wide>(size);
        return static_cast<S>(wide - __etl::range_min<Wide>(wide, static_cast<Wide>(N - 1)));
    }

public:
    adjacent_view()
        requires default_initializable<V>
    = default;
    constexpr explicit adjacent_view(V base) : base_(std::move(base)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return iterator<false>(ranges::begin(base_), ranges::end(base_));
    }
    constexpr auto begin() const
        requires range<const V>
    {
        return iterator<true>(ranges::begin(base_), ranges::end(base_));
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        if constexpr (common_range<V>)
            return iterator<false>(as_sentinel{}, ranges::begin(base_), ranges::end(base_));
        else
            return sentinel<false>(ranges::end(base_));
    }
    constexpr auto end() const
        requires range<const V>
    {
        if constexpr (common_range<const V>)
            return iterator<true>(as_sentinel{}, ranges::begin(base_), ranges::end(base_));
        else
            return sentinel<true>(ranges::end(base_));
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return window_size(ranges::size(base_));
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return window_size(ranges::size(base_));
    }
};
template <typename V, size_t N> inline constexpr bool enable_borrowed_range<adjacent_view<V, N>> = enable_borrowed_range<V>;
} // namespace ranges

namespace __etl {
template <bool Forward, bool Const, typename V, typename F, size_t N> struct adjacent_transform_category {};
template <bool Const, typename V, typename F, size_t N> struct adjacent_transform_category<true, Const, V, F, N> {
    using base = maybe_const<Const, V>;
    using iterator_category =
        function_category<repeated_result_t<maybe_const<Const, F> &, ranges::range_reference_t<base>, N>,
                          category_derives<base, random_access_iterator_tag>,
                          category_derives<base, bidirectional_iterator_tag>, category_derives<base, forward_iterator_tag>>;
};
} // namespace __etl

namespace ranges {
template <forward_range V, move_constructible F, size_t N>
    requires view<V> && (N > 0) && is_object_v<F> && __etl::regular_invocable_repeated<F &, range_reference_t<V>, N> &&
             __etl::can_reference<__etl::repeated_result_t<F &, range_reference_t<V>, N>>
class adjacent_transform_view : public view_interface<adjacent_transform_view<V, F, N>> {
    __etl::movable_box<F> fun_;
    adjacent_view<V, N> inner_;

    using InnerView = adjacent_view<V, N>;
    template <bool Const> using inner_iterator = iterator_t<__etl::maybe_const<Const, InnerView>>;
    template <bool Const> using inner_sentinel = sentinel_t<__etl::maybe_const<Const, InnerView>>;

    template <bool Const> class sentinel;

    template <bool Const> class iterator : public __etl::adjacent_transform_category<true, Const, V, F, N> {
        using Parent = __etl::maybe_const<Const, adjacent_transform_view>;
        using Base = __etl::maybe_const<Const, V>;

        Parent *parent = nullptr;
        inner_iterator<Const> inner = inner_iterator<Const>();

        template <bool> friend class iterator;
        template <bool> friend class sentinel;
        friend class adjacent_transform_view;
        constexpr iterator(Parent &p, inner_iterator<Const> i) : parent(__builtin_addressof(p)), inner(std::move(i)) {}

    public:
        using iterator_concept = typename inner_iterator<Const>::iterator_concept;
        using value_type = remove_cvref_t<__etl::repeated_result_t<__etl::maybe_const<Const, F> &, range_reference_t<Base>, N>>;
        using difference_type = range_difference_t<Base>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<inner_iterator<false>, inner_iterator<Const>>
            : parent(i.parent), inner(std::move(i.inner)) {}

        constexpr decltype(auto) operator*() const
            noexcept(__etl::nothrow_invoke_dereferenced<__etl::maybe_const<Const, F> &, iterator_t<Base>, N>()) {
            return __etl::apply_array<N>([&](const auto &...i) -> decltype(auto) { return std::invoke(*parent->fun_, *i...); },
                                         inner.__elements());
        }
        constexpr iterator &operator++() {
            ++inner;
            return *this;
        }
        constexpr iterator operator++(int) {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires bidirectional_range<Base>
        {
            --inner;
            return *this;
        }
        constexpr iterator operator--(int)
            requires bidirectional_range<Base>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type n)
            requires random_access_range<Base>
        {
            inner += n;
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires random_access_range<Base>
        {
            inner -= n;
            return *this;
        }
        constexpr decltype(auto) operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return __etl::apply_array<N>(
                [&](const auto &...i) -> decltype(auto) { return std::invoke(*parent->fun_, i[n]...); }, inner.__elements());
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y) { return x.inner == y.inner; }
        friend constexpr bool operator<(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.inner < y.inner;
        }
        friend constexpr bool operator>(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.inner > y.inner;
        }
        friend constexpr bool operator<=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.inner <= y.inner;
        }
        friend constexpr bool operator>=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.inner >= y.inner;
        }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::range_three_way<Base>
        {
            return x.inner <=> y.inner;
        }
        friend constexpr iterator operator+(const iterator &i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            return iterator(*i.parent, i.inner + n);
        }
        friend constexpr iterator operator+(difference_type n, const iterator &i)
            requires __etl::range_random_access<Base>
        {
            return iterator(*i.parent, i.inner + n);
        }
        friend constexpr iterator operator-(const iterator &i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            return iterator(*i.parent, i.inner - n);
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires sized_sentinel_for<inner_iterator<Const>, inner_iterator<Const>>
        {
            return x.inner - y.inner;
        }
    };

    template <bool Const> class sentinel {
        inner_sentinel<Const> inner = inner_sentinel<Const>();

        template <bool> friend class sentinel;
        friend class adjacent_transform_view;
        constexpr explicit sentinel(inner_sentinel<Const> i) : inner(i) {}
        template <bool Other> static constexpr const inner_iterator<Other> &inner_of(const iterator<Other> &x) {
            return x.inner;
        }

    public:
        sentinel() = default;
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<inner_sentinel<false>, inner_sentinel<Const>>
            : inner(std::move(s.inner)) {}

        template <bool Other>
            requires sentinel_for<inner_sentinel<Const>, inner_iterator<Other>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return inner_of(x) == y.inner;
        }
        template <bool Other>
            requires sized_sentinel_for<inner_sentinel<Const>, inner_iterator<Other>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, InnerView>> operator-(const iterator<Other> &x,
                                                                                            const sentinel &y) {
            return inner_of(x) - y.inner;
        }
        template <bool Other>
            requires sized_sentinel_for<inner_sentinel<Const>, inner_iterator<Other>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, InnerView>> operator-(const sentinel &x,
                                                                                            const iterator<Other> &y) {
            return x.inner - inner_of(y);
        }
    };

public:
    adjacent_transform_view() = default;
    constexpr explicit adjacent_transform_view(V base, F fun) : fun_(std::move(fun)), inner_(std::move(base)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return inner_.base();
    }
    constexpr V base() && { return std::move(inner_).base(); }

    constexpr auto begin() { return iterator<false>(*this, inner_.begin()); }
    constexpr auto begin() const
        requires range<const InnerView> && __etl::regular_invocable_repeated<const F &, range_reference_t<const V>, N>
    {
        return iterator<true>(*this, inner_.begin());
    }
    constexpr auto end() {
        if constexpr (common_range<InnerView>)
            return iterator<false>(*this, inner_.end());
        else
            return sentinel<false>(inner_.end());
    }
    constexpr auto end() const
        requires range<const InnerView> && __etl::regular_invocable_repeated<const F &, range_reference_t<const V>, N>
    {
        if constexpr (common_range<const InnerView>)
            return iterator<true>(*this, inner_.end());
        else
            return sentinel<true>(inner_.end());
    }
    constexpr auto size()
        requires sized_range<InnerView>
    {
        return inner_.size();
    }
    constexpr auto size() const
        requires sized_range<const InnerView>
    {
        return inner_.size();
    }
};
} // namespace ranges

namespace __etl {
struct views_zip {
    constexpr auto operator()() const noexcept { return ranges::empty_view<tuple<>>{}; }
    template <ranges::viewable_range... Rs>
        requires(sizeof...(Rs) > 0) && requires { typename ranges::zip_view<ranges::views::all_t<Rs>...>; }
    constexpr auto operator()(Rs &&...rs) const {
        return ranges::zip_view<ranges::views::all_t<Rs>...>(ranges::views::all(std::forward<Rs>(rs))...);
    }
};
struct views_zip_transform {
    template <typename F>
        requires move_constructible<decay_t<F>> && regular_invocable<decay_t<F> &> &&
                 is_object_v<decay_t<invoke_result_t<decay_t<F> &>>>
    constexpr auto operator()(F &&f) const {
        static_cast<void>(f);
        return ranges::empty_view<decay_t<invoke_result_t<decay_t<F> &>>>{};
    }
    template <typename F, typename... Rs>
        requires(sizeof...(Rs) > 0) && requires { ranges::zip_transform_view(std::declval<F>(), std::declval<Rs>()...); }
    constexpr auto operator()(F &&f, Rs &&...rs) const {
        return ranges::zip_transform_view(std::forward<F>(f), std::forward<Rs>(rs)...);
    }
};

template <size_t N> struct views_adjacent : ranges::range_adaptor_closure<views_adjacent<N>> {
    template <ranges::viewable_range R>
        requires ranges::forward_range<R>
    constexpr auto operator()(R &&r) const {
        if constexpr (N == 0) {
            static_cast<void>(r);
            return ranges::empty_view<tuple<>>{};
        } else {
            return ranges::adjacent_view<ranges::views::all_t<R>, N>(ranges::views::all(std::forward<R>(r)));
        }
    }
};

template <size_t N> struct views_adjacent_transform {
    template <ranges::viewable_range R, typename F>
        requires ranges::forward_range<R> &&
                 (N == 0 || requires { typename ranges::adjacent_transform_view<ranges::views::all_t<R>, decay_t<F>, N>; })
    constexpr auto operator()(R &&r, F &&f) const {
        if constexpr (N == 0) {
            static_cast<void>(r);
            return views_zip_transform{}(std::forward<F>(f));
        } else {
            return ranges::adjacent_transform_view<ranges::views::all_t<R>, decay_t<F>, N>(
                ranges::views::all(std::forward<R>(r)), std::forward<F>(f));
        }
    }
    template <typename F>
        requires pipe::bindable<F>
    constexpr auto operator()(F &&f) const {
        return pipe::bind_adaptor(*this, std::forward<F>(f));
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_zip zip{};
inline constexpr __etl::views_zip_transform zip_transform{};
template <size_t N> inline constexpr __etl::views_adjacent<N> adjacent{};
template <size_t N> inline constexpr __etl::views_adjacent_transform<N> adjacent_transform{};
inline constexpr auto pairwise = adjacent<2>;
inline constexpr auto pairwise_transform = adjacent_transform<2>;
} // namespace ranges::views

} // namespace std
