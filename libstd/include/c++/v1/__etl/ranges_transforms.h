#pragma once

// filter, transform, as_rvalue, as_const, enumerate and elements ([range.filter], [range.transform], [range.as.rvalue],
// [range.as.const], [range.enumerate], [range.elements])

#include "ranges_all.h"
#include "ranges_factories.h"

namespace std {

namespace __etl {
// iterator_category of the adaptors that keep the one of their base, at most bidirectional or random access
template <typename C, typename Highest> using capped_category = conditional_t<derived_from<C, Highest>, Highest, C>;

template <typename V, bool = ranges::forward_range<V>> struct filter_category {};
template <typename V> struct filter_category<V, true> {
    using category = typename iterator_traits<ranges::iterator_t<V>>::iterator_category;
    using iterator_category =
        conditional_t<derived_from<category, bidirectional_iterator_tag>, bidirectional_iterator_tag,
                      conditional_t<derived_from<category, forward_iterator_tag>, forward_iterator_tag, category>>;
};

template <typename Base>
using base_concept =
    conditional_t<ranges::random_access_range<Base>, random_access_iterator_tag,
                  conditional_t<ranges::bidirectional_range<Base>, bidirectional_iterator_tag,
                                conditional_t<ranges::forward_range<Base>, forward_iterator_tag, input_iterator_tag>>>;

template <typename Base, typename F, bool = ranges::forward_range<Base>> struct transform_category {};
template <typename Base, typename F> struct transform_category<Base, F, true> {
    static consteval auto select() {
        if constexpr (is_reference_v<invoke_result_t<F &, ranges::range_reference_t<Base>>>) {
            using category = typename iterator_traits<ranges::iterator_t<Base>>::iterator_category;
            if constexpr (derived_from<category, contiguous_iterator_tag>)
                return random_access_iterator_tag{};
            else
                return category{};
        } else {
            return input_iterator_tag{};
        }
    }
    using iterator_category = decltype(select());
};

template <typename R>
concept range_with_movable_references = ranges::input_range<R> && move_constructible<ranges::range_reference_t<R>> &&
                                        move_constructible<ranges::range_rvalue_reference_t<R>>;

template <typename T, size_t N>
concept has_tuple_element = tuple_like<T> && N < tuple_size<remove_cvref_t<T>>::value;
template <typename T, size_t N>
concept returnable_element = is_reference_v<T> || move_constructible<tuple_element_t<N, T>>;

template <typename Base, size_t N, bool = ranges::forward_range<Base>> struct elements_category {};
template <typename Base, size_t N> struct elements_category<Base, N, true> {
    static consteval auto select() {
        if constexpr (!is_lvalue_reference_v<decltype(std::get<N>(*std::declval<ranges::iterator_t<Base> &>()))>) {
            return input_iterator_tag{};
        } else {
            using category = typename iterator_traits<ranges::iterator_t<Base>>::iterator_category;
            if constexpr (derived_from<category, random_access_iterator_tag>)
                return random_access_iterator_tag{};
            else
                return category{};
        }
    }
    using iterator_category = decltype(select());
};
} // namespace __etl

namespace ranges {

// [range.filter]
template <input_range V, indirect_unary_predicate<iterator_t<V>> Pred>
    requires view<V> && is_object_v<Pred>
class filter_view : public view_interface<filter_view<V, Pred>> {
    V base_ = V();
    __etl::movable_box<Pred> pred_;
    [[no_unique_address]] __etl::view_cache<iterator_t<V>> begin_;

    class sentinel;
    class iterator : public __etl::filter_category<V> {
        friend class filter_view;
        iterator_t<V> current = iterator_t<V>();
        filter_view *parent = nullptr;

    public:
        using iterator_concept = conditional_t<bidirectional_range<V>, bidirectional_iterator_tag,
                                               conditional_t<forward_range<V>, forward_iterator_tag, input_iterator_tag>>;
        using value_type = range_value_t<V>;
        using difference_type = range_difference_t<V>;

        iterator()
            requires default_initializable<iterator_t<V>>
        = default;
        constexpr iterator(filter_view &p, iterator_t<V> c) : current(std::move(c)), parent(__builtin_addressof(p)) {}

        constexpr const iterator_t<V> &base() const & noexcept { return current; }
        constexpr iterator_t<V> base() && { return std::move(current); }
        constexpr range_reference_t<V> operator*() const { return *current; }
        constexpr iterator_t<V> operator->() const
            requires __etl::has_arrow<iterator_t<V>> && copyable<iterator_t<V>>
        {
            return current;
        }

        constexpr iterator &operator++() {
            auto last = ranges::end(parent->base_);
            ++current;
            current = __etl::find_first(std::move(current), last, *parent->pred_);
            return *this;
        }
        constexpr void operator++(int) { ++*this; }
        constexpr iterator operator++(int)
            requires forward_range<V>
        {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires bidirectional_range<V>
        {
            do
                --current;
            while (!std::invoke(*parent->pred_, *current));
            return *this;
        }
        constexpr iterator operator--(int)
            requires bidirectional_range<V>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires equality_comparable<iterator_t<V>>
        {
            return x.current == y.current;
        }
        friend constexpr range_rvalue_reference_t<V>
        iter_move(const iterator &i) noexcept(noexcept(ranges::iter_move(i.current))) {
            return ranges::iter_move(i.current);
        }
        friend constexpr void iter_swap(const iterator &x,
                                        const iterator &y) noexcept(noexcept(ranges::iter_swap(x.current, y.current)))
            requires indirectly_swappable<iterator_t<V>>
        {
            ranges::iter_swap(x.current, y.current);
        }
    };

    class sentinel {
        sentinel_t<V> end_ = sentinel_t<V>();

    public:
        sentinel() = default;
        constexpr explicit sentinel(filter_view &p) : end_(ranges::end(p.base_)) {}
        constexpr sentinel_t<V> base() const { return end_; }
        friend constexpr bool operator==(const iterator &x, const sentinel &y) { return x.base() == y.end_; }
    };

public:
    filter_view()
        requires default_initializable<V> && default_initializable<Pred>
    = default;
    constexpr explicit filter_view(V base, Pred pred) : base_(std::move(base)), pred_(std::move(pred)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }
    constexpr const Pred &pred() const { return *pred_; }

    constexpr iterator begin() {
        if constexpr (forward_range<V>) {
            if (!begin_)
                begin_.emplace_from([this] { return __etl::find_first(ranges::begin(base_), ranges::end(base_), *pred_); });
            return {*this, *begin_};
        } else {
            return {*this, __etl::find_first(ranges::begin(base_), ranges::end(base_), *pred_)};
        }
    }
    constexpr auto end() {
        if constexpr (common_range<V>)
            return iterator{*this, ranges::end(base_)};
        else
            return sentinel{*this};
    }
};
template <typename R, typename Pred> filter_view(R &&, Pred) -> filter_view<views::all_t<R>, Pred>;

// [range.transform]
template <input_range V, move_constructible F>
    requires view<V> && is_object_v<F> && regular_invocable<F &, range_reference_t<V>> &&
             __etl::can_reference<invoke_result_t<F &, range_reference_t<V>>>
class transform_view : public view_interface<transform_view<V, F>> {
    V base_ = V();
    __etl::movable_box<F> fun_;

    template <bool Const> class sentinel;

    template <bool Const>
    class iterator : public __etl::transform_category<__etl::maybe_const<Const, V>, __etl::maybe_const<Const, F>> {
        using Parent = __etl::maybe_const<Const, transform_view>;
        using Base = __etl::maybe_const<Const, V>;
        using Fun = __etl::maybe_const<Const, F>;

        iterator_t<Base> current = iterator_t<Base>();
        Parent *parent = nullptr;

        template <bool> friend class iterator;

    public:
        using iterator_concept = __etl::base_concept<Base>;
        using value_type = remove_cvref_t<invoke_result_t<Fun &, range_reference_t<Base>>>;
        using difference_type = range_difference_t<Base>;

        iterator()
            requires default_initializable<iterator_t<Base>>
        = default;
        constexpr iterator(Parent &p, iterator_t<Base> c) : current(std::move(c)), parent(__builtin_addressof(p)) {}
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>>
            : current(std::move(i.current)), parent(i.parent) {}

        constexpr const iterator_t<Base> &base() const & noexcept { return current; }
        constexpr iterator_t<Base> base() && { return std::move(current); }

        constexpr decltype(auto) operator*() const noexcept(noexcept(std::invoke(*parent->fun_, *current))) {
            return std::invoke(*parent->fun_, *current);
        }
        constexpr iterator &operator++() {
            ++current;
            return *this;
        }
        constexpr void operator++(int) { ++current; }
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
            --current;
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
            current += n;
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires random_access_range<Base>
        {
            current -= n;
            return *this;
        }
        constexpr decltype(auto) operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return std::invoke(*parent->fun_, current[n]);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires equality_comparable<iterator_t<Base>>
        {
            return x.current == y.current;
        }
        friend constexpr bool operator<(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.current < y.current;
        }
        friend constexpr bool operator>(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return y.current < x.current;
        }
        friend constexpr bool operator<=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return !(y.current < x.current);
        }
        friend constexpr bool operator>=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return !(x.current < y.current);
        }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::range_three_way<Base>
        {
            return x.current <=> y.current;
        }
        friend constexpr iterator operator+(iterator i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            i.current += n;
            return i;
        }
        friend constexpr iterator operator+(difference_type n, iterator i)
            requires __etl::range_random_access<Base>
        {
            i.current += n;
            return i;
        }
        friend constexpr iterator operator-(iterator i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            i.current -= n;
            return i;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires sized_sentinel_for<iterator_t<Base>, iterator_t<Base>>
        {
            return x.current - y.current;
        }
        friend constexpr decltype(auto) iter_move(const iterator &i) noexcept(noexcept(*i)) {
            if constexpr (is_lvalue_reference_v<decltype(*i)>)
                return std::move(*i);
            else
                return *i;
        }
    };

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        sentinel_t<Base> end_ = sentinel_t<Base>();

        template <bool> friend class sentinel;

    public:
        sentinel() = default;
        constexpr explicit sentinel(sentinel_t<Base> e) : end_(e) {}
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)) {}
        constexpr sentinel_t<Base> base() const { return end_; }

        template <bool Other>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return x.base() == y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const iterator<Other> &x,
                                                                                    const sentinel &y) {
            return x.base() - y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const sentinel &y,
                                                                                    const iterator<Other> &x) {
            return y.end_ - x.base();
        }
    };

public:
    transform_view()
        requires default_initializable<V> && default_initializable<F>
    = default;
    constexpr explicit transform_view(V base, F fun) : base_(std::move(base)), fun_(std::move(fun)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr iterator<false> begin() { return iterator<false>{*this, ranges::begin(base_)}; }
    constexpr iterator<true> begin() const
        requires range<const V> && regular_invocable<const F &, range_reference_t<const V>>
    {
        return iterator<true>{*this, ranges::begin(base_)};
    }
    constexpr auto end() {
        if constexpr (common_range<V>)
            return iterator<false>{*this, ranges::end(base_)};
        else
            return sentinel<false>{ranges::end(base_)};
    }
    constexpr auto end() const
        requires range<const V> && regular_invocable<const F &, range_reference_t<const V>>
    {
        if constexpr (common_range<const V>)
            return iterator<true>{*this, ranges::end(base_)};
        else
            return sentinel<true>{ranges::end(base_)};
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return ranges::size(base_);
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return ranges::size(base_);
    }
};
template <typename R, typename F> transform_view(R &&, F) -> transform_view<views::all_t<R>, F>;

// [range.as.rvalue]
template <view V>
    requires input_range<V>
class as_rvalue_view : public view_interface<as_rvalue_view<V>> {
    V base_ = V();

public:
    as_rvalue_view()
        requires default_initializable<V>
    = default;
    constexpr explicit as_rvalue_view(V base) : base_(std::move(base)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return move_iterator(ranges::begin(base_));
    }
    constexpr auto begin() const
        requires range<const V>
    {
        return move_iterator(ranges::begin(base_));
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        if constexpr (common_range<V>)
            return move_iterator(ranges::end(base_));
        else
            return move_sentinel(ranges::end(base_));
    }
    constexpr auto end() const
        requires range<const V>
    {
        if constexpr (common_range<const V>)
            return move_iterator(ranges::end(base_));
        else
            return move_sentinel(ranges::end(base_));
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return ranges::size(base_);
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return ranges::size(base_);
    }
};
template <typename R> as_rvalue_view(R &&) -> as_rvalue_view<views::all_t<R>>;
template <typename T> inline constexpr bool enable_borrowed_range<as_rvalue_view<T>> = enable_borrowed_range<T>;

// [range.as.const]
template <view V>
    requires input_range<V>
class as_const_view : public view_interface<as_const_view<V>> {
    V base_ = V();

public:
    as_const_view()
        requires default_initializable<V>
    = default;
    constexpr explicit as_const_view(V base) : base_(std::move(base)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return ranges::cbegin(base_);
    }
    constexpr auto begin() const
        requires range<const V>
    {
        return ranges::cbegin(base_);
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        return ranges::cend(base_);
    }
    constexpr auto end() const
        requires range<const V>
    {
        return ranges::cend(base_);
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return ranges::size(base_);
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return ranges::size(base_);
    }
};
template <typename R> as_const_view(R &&) -> as_const_view<views::all_t<R>>;
template <typename T> inline constexpr bool enable_borrowed_range<as_const_view<T>> = enable_borrowed_range<T>;

// [range.enumerate]
template <view V>
    requires __etl::range_with_movable_references<V>
class enumerate_view : public view_interface<enumerate_view<V>> {
    V base_ = V();

    template <bool Const> class sentinel;

    template <bool Const> class iterator {
        using Base = __etl::maybe_const<Const, V>;

    public:
        using iterator_category = input_iterator_tag;
        using iterator_concept = __etl::base_concept<Base>;
        using difference_type = range_difference_t<Base>;
        using value_type = tuple<difference_type, range_value_t<Base>>;

    private:
        using reference_type = tuple<difference_type, range_reference_t<Base>>;
        iterator_t<Base> current = iterator_t<Base>();
        difference_type pos = 0;

        template <bool> friend class iterator;
        friend class enumerate_view;
        constexpr iterator(iterator_t<Base> c, difference_type p) : current(std::move(c)), pos(p) {}

    public:
        iterator()
            requires default_initializable<iterator_t<Base>>
        = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>>
            : current(std::move(i.current)), pos(i.pos) {}

        constexpr const iterator_t<Base> &base() const & noexcept { return current; }
        constexpr iterator_t<Base> base() && { return std::move(current); }
        constexpr difference_type index() const noexcept { return pos; }

        constexpr auto operator*() const { return reference_type(pos, *current); }
        constexpr iterator &operator++() {
            ++current;
            ++pos;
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
            --current;
            --pos;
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
            current += n;
            pos += n;
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires random_access_range<Base>
        {
            current -= n;
            pos -= n;
            return *this;
        }
        constexpr auto operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return reference_type(pos + n, current[n]);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y) noexcept { return x.pos == y.pos; }
        friend constexpr strong_ordering operator<=>(const iterator &x, const iterator &y) noexcept { return x.pos <=> y.pos; }
        friend constexpr iterator operator+(iterator i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            i += n;
            return i;
        }
        friend constexpr iterator operator+(difference_type n, iterator i)
            requires __etl::range_random_access<Base>
        {
            i += n;
            return i;
        }
        friend constexpr iterator operator-(iterator i, difference_type n)
            requires __etl::range_random_access<Base>
        {
            i -= n;
            return i;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y) noexcept { return x.pos - y.pos; }
        friend constexpr auto
        iter_move(const iterator &i) noexcept(noexcept(ranges::iter_move(i.current)) &&
                                              is_nothrow_move_constructible_v<range_rvalue_reference_t<Base>>) {
            return tuple<difference_type, range_rvalue_reference_t<Base>>(i.pos, ranges::iter_move(i.current));
        }
    };

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        sentinel_t<Base> end_ = sentinel_t<Base>();

        template <bool> friend class sentinel;
        friend class enumerate_view;
        constexpr explicit sentinel(sentinel_t<Base> e) : end_(std::move(e)) {}

    public:
        sentinel() = default;
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)) {}
        constexpr sentinel_t<Base> base() const { return end_; }

        template <bool Other>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return x.base() == y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const iterator<Other> &x,
                                                                                    const sentinel &y) {
            return x.base() - y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const sentinel &x,
                                                                                    const iterator<Other> &y) {
            return x.end_ - y.base();
        }
    };

public:
    constexpr enumerate_view()
        requires default_initializable<V>
    = default;
    constexpr explicit enumerate_view(V base) : base_(std::move(base)) {}

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return iterator<false>(ranges::begin(base_), 0);
    }
    constexpr auto begin() const
        requires __etl::range_with_movable_references<const V>
    {
        return iterator<true>(ranges::begin(base_), 0);
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        if constexpr (common_range<V> && sized_range<V>)
            return iterator<false>(ranges::end(base_), ranges::distance(base_));
        else
            return sentinel<false>(ranges::end(base_));
    }
    constexpr auto end() const
        requires __etl::range_with_movable_references<const V>
    {
        if constexpr (common_range<const V> && sized_range<const V>)
            return iterator<true>(ranges::end(base_), ranges::distance(base_));
        else
            return sentinel<true>(ranges::end(base_));
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return ranges::size(base_);
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return ranges::size(base_);
    }
    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }
};
template <typename R> enumerate_view(R &&) -> enumerate_view<views::all_t<R>>;
template <typename V> inline constexpr bool enable_borrowed_range<enumerate_view<V>> = enable_borrowed_range<V>;

// [range.elements]
template <input_range V, size_t N>
    requires view<V> && __etl::has_tuple_element<range_value_t<V>, N> &&
             __etl::has_tuple_element<remove_reference_t<range_reference_t<V>>, N> &&
             __etl::returnable_element<range_reference_t<V>, N>
class elements_view : public view_interface<elements_view<V, N>> {
    V base_ = V();

    template <bool Const> class sentinel;

    template <bool Const> class iterator : public __etl::elements_category<__etl::maybe_const<Const, V>, N> {
        using Base = __etl::maybe_const<Const, V>;
        iterator_t<Base> current = iterator_t<Base>();

        static constexpr decltype(auto) element(const iterator_t<Base> &i) {
            if constexpr (is_reference_v<range_reference_t<Base>>) {
                return std::get<N>(*i);
            } else {
                using E = remove_cv_t<tuple_element_t<N, range_reference_t<Base>>>;
                return static_cast<E>(std::get<N>(*i));
            }
        }

        template <bool> friend class iterator;

    public:
        using iterator_concept = __etl::base_concept<Base>;
        using value_type = remove_cvref_t<tuple_element_t<N, range_value_t<Base>>>;
        using difference_type = range_difference_t<Base>;

        iterator()
            requires default_initializable<iterator_t<Base>>
        = default;
        constexpr explicit iterator(iterator_t<Base> c) : current(std::move(c)) {}
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>>
            : current(std::move(i.current)) {}

        constexpr const iterator_t<Base> &base() const & noexcept { return current; }
        constexpr iterator_t<Base> base() && { return std::move(current); }
        constexpr decltype(auto) operator*() const { return element(current); }
        constexpr iterator &operator++() {
            ++current;
            return *this;
        }
        constexpr void operator++(int) { ++current; }
        constexpr iterator operator++(int)
            requires forward_range<Base>
        {
            auto tmp = *this;
            ++current;
            return tmp;
        }
        constexpr iterator &operator--()
            requires bidirectional_range<Base>
        {
            --current;
            return *this;
        }
        constexpr iterator operator--(int)
            requires bidirectional_range<Base>
        {
            auto tmp = *this;
            --current;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type n)
            requires random_access_range<Base>
        {
            current += n;
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires random_access_range<Base>
        {
            current -= n;
            return *this;
        }
        constexpr decltype(auto) operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return element(current + n);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires equality_comparable<iterator_t<Base>>
        {
            return x.current == y.current;
        }
        friend constexpr bool operator<(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.current < y.current;
        }
        friend constexpr bool operator>(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return y.current < x.current;
        }
        friend constexpr bool operator<=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return !(y.current < x.current);
        }
        friend constexpr bool operator>=(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return !(x.current < y.current);
        }
        friend constexpr auto operator<=>(const iterator &x, const iterator &y)
            requires __etl::range_three_way<Base>
        {
            return x.current <=> y.current;
        }
        friend constexpr iterator operator+(const iterator &x, difference_type n)
            requires __etl::range_random_access<Base>
        {
            auto tmp = x;
            tmp += n;
            return tmp;
        }
        friend constexpr iterator operator+(difference_type n, const iterator &x)
            requires __etl::range_random_access<Base>
        {
            return x + n;
        }
        friend constexpr iterator operator-(const iterator &x, difference_type n)
            requires __etl::range_random_access<Base>
        {
            auto tmp = x;
            tmp -= n;
            return tmp;
        }
        friend constexpr difference_type operator-(const iterator &x, const iterator &y)
            requires sized_sentinel_for<iterator_t<Base>, iterator_t<Base>>
        {
            return x.current - y.current;
        }
    };

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        sentinel_t<Base> end_ = sentinel_t<Base>();

        template <bool> friend class sentinel;

    public:
        sentinel() = default;
        constexpr explicit sentinel(sentinel_t<Base> e) : end_(e) {}
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)) {}
        constexpr sentinel_t<Base> base() const { return end_; }

        template <bool Other>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return x.base() == y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const iterator<Other> &x,
                                                                                    const sentinel &y) {
            return x.base() - y.end_;
        }
        template <bool Other>
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr range_difference_t<__etl::maybe_const<Other, V>> operator-(const sentinel &x,
                                                                                    const iterator<Other> &y) {
            return x.end_ - y.base();
        }
    };

public:
    elements_view()
        requires default_initializable<V>
    = default;
    constexpr explicit elements_view(V base) : base_(std::move(base)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return iterator<false>(ranges::begin(base_));
    }
    constexpr auto begin() const
        requires range<const V>
    {
        return iterator<true>(ranges::begin(base_));
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        if constexpr (common_range<V>)
            return iterator<false>{ranges::end(base_)};
        else
            return sentinel<false>{ranges::end(base_)};
    }
    constexpr auto end() const
        requires range<const V>
    {
        if constexpr (common_range<const V>)
            return iterator<true>{ranges::end(base_)};
        else
            return sentinel<true>{ranges::end(base_)};
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return ranges::size(base_);
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return ranges::size(base_);
    }
};
template <typename T, size_t N> inline constexpr bool enable_borrowed_range<elements_view<T, N>> = enable_borrowed_range<T>;
template <typename R> using keys_view = elements_view<R, 0>;
template <typename R> using values_view = elements_view<R, 1>;
} // namespace ranges

// [range.adaptor.objects] of these views
namespace __etl {
struct views_filter {
    template <typename R, typename Pred>
        requires requires { ranges::filter_view(std::declval<R>(), std::declval<Pred>()); }
    constexpr auto operator()(R &&r, Pred &&pred) const {
        return ranges::filter_view(std::forward<R>(r), std::forward<Pred>(pred));
    }
    template <typename Pred>
        requires pipe::bindable<Pred>
    constexpr auto operator()(Pred &&pred) const {
        return pipe::bind_adaptor(*this, std::forward<Pred>(pred));
    }
};
struct views_transform {
    template <typename R, typename F>
        requires requires { ranges::transform_view(std::declval<R>(), std::declval<F>()); }
    constexpr auto operator()(R &&r, F &&f) const {
        return ranges::transform_view(std::forward<R>(r), std::forward<F>(f));
    }
    template <typename F>
        requires pipe::bindable<F>
    constexpr auto operator()(F &&f) const {
        return pipe::bind_adaptor(*this, std::forward<F>(f));
    }
};

struct views_as_rvalue : ranges::range_adaptor_closure<views_as_rvalue> {
    template <ranges::viewable_range R>
        requires ranges::input_range<R>
    constexpr auto operator()(R &&r) const {
        if constexpr (same_as<ranges::range_rvalue_reference_t<R>, ranges::range_reference_t<R>>)
            return ranges::views::all(std::forward<R>(r));
        else
            return ranges::as_rvalue_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)));
    }
};

template <typename T> inline constexpr bool is_empty_view = false;
template <typename T> inline constexpr bool is_empty_view<ranges::empty_view<T>> = true;
template <typename T> inline constexpr bool is_ref_view = false;
template <typename T> inline constexpr bool is_ref_view<ranges::ref_view<T>> = true;
template <typename T> struct view_element;
template <template <typename> class View, typename T> struct view_element<View<T>> {
    using type = T;
};
// The referred range of a ref_view, itself constant when const
template <typename T> inline constexpr bool constant_ref_view = false;
template <typename T> inline constexpr bool constant_ref_view<ranges::ref_view<T>> = ranges::constant_range<const T>;

struct views_as_const : ranges::range_adaptor_closure<views_as_const> {
    template <ranges::viewable_range R>
        requires ranges::input_range<R>
    constexpr auto operator()(R &&r) const {
        using U = ranges::views::all_t<R>;
        using T = remove_cvref_t<R>;
        if constexpr (ranges::constant_range<U>) {
            return ranges::views::all(std::forward<R>(r));
        } else if constexpr (is_empty_view<T>) {
            return ranges::empty_view<const typename view_element<T>::type>{};
        } else if constexpr (is_span_v<T>) {
            return std::span<const typename T::element_type, T::extent>(std::forward<R>(r));
        } else if constexpr (constant_ref_view<U>) {
            using X = typename view_element<U>::type;
            return ranges::ref_view(static_cast<const X &>(ranges::views::all(std::forward<R>(r)).base()));
        } else if constexpr (constant_lvalue<R>()) {
            return ranges::ref_view(static_cast<const T &>(r));
        } else {
            return ranges::as_const_view<U>(ranges::views::all(std::forward<R>(r)));
        }
    }

private:
    template <typename R> static consteval bool constant_lvalue() {
        using T = remove_cvref_t<R>;
        if constexpr (is_lvalue_reference_v<R> && !ranges::view<T>)
            return ranges::constant_range<const T>;
        else
            return false;
    }
};

struct views_enumerate : ranges::range_adaptor_closure<views_enumerate> {
    template <ranges::viewable_range R>
        requires requires { ranges::enumerate_view<ranges::views::all_t<R>>(std::declval<R>()); }
    constexpr auto operator()(R &&r) const {
        return ranges::enumerate_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)));
    }
};

template <size_t N> struct views_elements : ranges::range_adaptor_closure<views_elements<N>> {
    template <ranges::viewable_range R>
        requires requires { typename ranges::elements_view<ranges::views::all_t<R>, N>; }
    constexpr auto operator()(R &&r) const {
        return ranges::elements_view<ranges::views::all_t<R>, N>(ranges::views::all(std::forward<R>(r)));
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_filter filter{};
inline constexpr __etl::views_transform transform{};
inline constexpr __etl::views_as_rvalue as_rvalue{};
inline constexpr __etl::views_as_const as_const{};
inline constexpr __etl::views_enumerate enumerate{};
template <size_t N> inline constexpr __etl::views_elements<N> elements{};
inline constexpr auto keys = elements<0>;
inline constexpr auto values = elements<1>;
} // namespace ranges::views

} // namespace std
