#pragma once

// take, take_while, drop, drop_while, common, reverse and stride ([range.take], [range.take.while], [range.drop],
// [range.drop.while], [range.common], [range.reverse], [range.stride])

#include "iterator_common.h"
#include "ranges_transforms.h"

namespace std {

template <typename CharT, typename Traits> class basic_string_view;

namespace __etl {
template <typename T> inline constexpr bool is_string_view = false;
template <typename C, typename Tr> inline constexpr bool is_string_view<basic_string_view<C, Tr>> = true;
template <typename T> inline constexpr bool is_iota_view = false;
template <typename W, typename B> inline constexpr bool is_iota_view<ranges::iota_view<W, B>> = true;
template <typename T> inline constexpr bool is_repeat_view = false;
template <typename T, typename B> inline constexpr bool is_repeat_view<ranges::repeat_view<T, B>> = true;
// The views which take and drop rebuild instead of wrapping
template <typename T>
concept rebuildable = ranges::random_access_range<T> && ranges::sized_range<T> &&
                      (is_span_v<T> || is_string_view<T> || is_subrange<T> || is_iota_view<T>);
template <typename T> struct subrange_stores_size : false_type {};
template <typename I, typename S>
struct subrange_stores_size<ranges::subrange<I, S, ranges::subrange_kind::sized>> : bool_constant<!sized_sentinel_for<S, I>> {};
} // namespace __etl

namespace ranges {

// [range.take]
template <view V> class take_view : public view_interface<take_view<V>> {
    V base_ = V();
    range_difference_t<V> count_ = 0;

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        template <bool Other> using counted = counted_iterator<iterator_t<__etl::maybe_const<Other, V>>>;
        sentinel_t<Base> end_ = sentinel_t<Base>();

        template <bool> friend class sentinel;

    public:
        sentinel() = default;
        constexpr explicit sentinel(sentinel_t<Base> e) : end_(e) {}
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)) {}
        constexpr sentinel_t<Base> base() const { return end_; }

        friend constexpr bool operator==(const counted<Const> &y, const sentinel &x) {
            return y.count() == 0 || y.base() == x.end_;
        }
        template <bool Other = !Const>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const counted<Other> &y, const sentinel &x) {
            return y.count() == 0 || y.base() == x.end_;
        }
    };

    template <typename Self> static constexpr auto begin_of(Self &self) {
        using Base = remove_reference_t<decltype((self.base_))>;
        if constexpr (sized_range<Base>) {
            if constexpr (random_access_range<Base>) {
                return ranges::begin(self.base_);
            } else {
                auto n = static_cast<range_difference_t<Base>>(self.size());
                return counted_iterator(ranges::begin(self.base_), n);
            }
        } else if constexpr (sized_sentinel_for<sentinel_t<Base>, iterator_t<Base>>) {
            auto it = ranges::begin(self.base_);
            auto n = __etl::range_min<range_difference_t<Base>>(self.count_, ranges::end(self.base_) - it);
            return counted_iterator(std::move(it), n);
        } else {
            return counted_iterator(ranges::begin(self.base_), self.count_);
        }
    }

public:
    take_view()
        requires default_initializable<V>
    = default;
    constexpr explicit take_view(V base, range_difference_t<V> count) : base_(std::move(base)), count_(count) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return begin_of(*this);
    }
    constexpr auto begin() const
        requires range<const V>
    {
        return begin_of(*this);
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        if constexpr (sized_range<V>) {
            if constexpr (random_access_range<V>)
                return ranges::begin(base_) + static_cast<range_difference_t<V>>(size());
            else
                return default_sentinel;
        } else if constexpr (sized_sentinel_for<sentinel_t<V>, iterator_t<V>>) {
            return default_sentinel;
        } else {
            return sentinel<false>{ranges::end(base_)};
        }
    }
    constexpr auto end() const
        requires range<const V>
    {
        if constexpr (sized_range<const V>) {
            if constexpr (random_access_range<const V>)
                return ranges::begin(base_) + static_cast<range_difference_t<const V>>(size());
            else
                return default_sentinel;
        } else if constexpr (sized_sentinel_for<sentinel_t<const V>, iterator_t<const V>>) {
            return default_sentinel;
        } else {
            return sentinel<true>{ranges::end(base_)};
        }
    }
    constexpr auto size()
        requires sized_range<V>
    {
        auto n = ranges::size(base_);
        return __etl::range_min(n, static_cast<decltype(n)>(count_));
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        auto n = ranges::size(base_);
        return __etl::range_min(n, static_cast<decltype(n)>(count_));
    }
};
template <typename R> take_view(R &&, range_difference_t<R>) -> take_view<views::all_t<R>>;
template <typename T> inline constexpr bool enable_borrowed_range<take_view<T>> = enable_borrowed_range<T>;

// [range.take.while]
template <view V, typename Pred>
    requires input_range<V> && is_object_v<Pred> && indirect_unary_predicate<const Pred, iterator_t<V>>
class take_while_view : public view_interface<take_while_view<V, Pred>> {
    V base_ = V();
    __etl::movable_box<Pred> pred_;

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        sentinel_t<Base> end_ = sentinel_t<Base>();
        const Pred *pred_ = nullptr;

        template <bool> friend class sentinel;

    public:
        sentinel() = default;
        constexpr explicit sentinel(sentinel_t<Base> e, const Pred *p) : end_(e), pred_(p) {}
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)), pred_(s.pred_) {}
        constexpr sentinel_t<Base> base() const { return end_; }

        friend constexpr bool operator==(const iterator_t<Base> &x, const sentinel &y) {
            return y.end_ == x || !std::invoke(*y.pred_, *x);
        }
        template <bool Other = !Const>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const iterator_t<__etl::maybe_const<Other, V>> &x, const sentinel &y) {
            return y.end_ == x || !std::invoke(*y.pred_, *x);
        }
    };

public:
    take_while_view()
        requires default_initializable<V> && default_initializable<Pred>
    = default;
    constexpr explicit take_while_view(V base, Pred pred) : base_(std::move(base)), pred_(std::move(pred)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }
    constexpr const Pred &pred() const { return *pred_; }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return ranges::begin(base_);
    }
    constexpr auto begin() const
        requires range<const V> && indirect_unary_predicate<const Pred, iterator_t<const V>>
    {
        return ranges::begin(base_);
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        return sentinel<false>(ranges::end(base_), pred_.operator->());
    }
    constexpr auto end() const
        requires range<const V> && indirect_unary_predicate<const Pred, iterator_t<const V>>
    {
        return sentinel<true>(ranges::end(base_), pred_.operator->());
    }
};
template <typename R, typename Pred> take_while_view(R &&, Pred) -> take_while_view<views::all_t<R>, Pred>;

// [range.drop]
template <view V> class drop_view : public view_interface<drop_view<V>> {
    V base_ = V();
    range_difference_t<V> count_ = 0;
    [[no_unique_address]] __etl::view_cache<iterator_t<V>> begin_;

public:
    drop_view()
        requires default_initializable<V>
    = default;
    constexpr explicit drop_view(V base, range_difference_t<V> count) : base_(std::move(base)), count_(count) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!(__etl::simple_view<V> && random_access_range<const V> && sized_range<const V>))
    {
        if constexpr (random_access_range<V> && sized_range<V>) {
            return ranges::begin(base_) + __etl::range_min(ranges::distance(base_), count_);
        } else if constexpr (forward_range<V>) {
            if (!begin_)
                begin_.emplace_from([this] { return ranges::next(ranges::begin(base_), count_, ranges::end(base_)); });
            return iterator_t<V>(*begin_);
        } else {
            return ranges::next(ranges::begin(base_), count_, ranges::end(base_));
        }
    }
    constexpr auto begin() const
        requires random_access_range<const V> && sized_range<const V>
    {
        return ranges::next(ranges::begin(base_), count_, ranges::end(base_));
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        return ranges::end(base_);
    }
    constexpr auto end() const
        requires range<const V>
    {
        return ranges::end(base_);
    }
    constexpr auto size()
        requires sized_range<V>
    {
        const auto s = ranges::size(base_);
        const auto c = static_cast<decltype(s)>(count_);
        return s < c ? decltype(s)(0) : static_cast<decltype(s)>(s - c);
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        const auto s = ranges::size(base_);
        const auto c = static_cast<decltype(s)>(count_);
        return s < c ? decltype(s)(0) : static_cast<decltype(s)>(s - c);
    }
};
template <typename R> drop_view(R &&, range_difference_t<R>) -> drop_view<views::all_t<R>>;
template <typename T> inline constexpr bool enable_borrowed_range<drop_view<T>> = enable_borrowed_range<T>;

// [range.drop.while]
template <view V, typename Pred>
    requires input_range<V> && is_object_v<Pred> && indirect_unary_predicate<const Pred, iterator_t<V>>
class drop_while_view : public view_interface<drop_while_view<V, Pred>> {
    V base_ = V();
    __etl::movable_box<Pred> pred_;
    [[no_unique_address]] __etl::view_cache<iterator_t<V>> begin_;

    constexpr iterator_t<V> first_kept() {
        auto first = ranges::begin(base_);
        auto last = ranges::end(base_);
        for (; first != last; ++first)
            if (!std::invoke(std::as_const(*pred_), *first))
                break;
        return first;
    }

public:
    drop_while_view()
        requires default_initializable<V> && default_initializable<Pred>
    = default;
    constexpr explicit drop_while_view(V base, Pred pred) : base_(std::move(base)), pred_(std::move(pred)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }
    constexpr const Pred &pred() const { return *pred_; }

    constexpr auto begin() {
        if constexpr (forward_range<V>) {
            if (!begin_)
                begin_.emplace_from([this] { return first_kept(); });
            return iterator_t<V>(*begin_);
        } else {
            return first_kept();
        }
    }
    constexpr auto end() { return ranges::end(base_); }
};
template <typename R, typename Pred> drop_while_view(R &&, Pred) -> drop_while_view<views::all_t<R>, Pred>;
template <typename T, typename Pred>
inline constexpr bool enable_borrowed_range<drop_while_view<T, Pred>> = enable_borrowed_range<T>;

// [range.common]
template <view V>
    requires(!common_range<V> && copyable<iterator_t<V>>)
class common_view : public view_interface<common_view<V>> {
    V base_ = V();

    template <typename Self> static constexpr auto begin_of(Self &self) {
        using Base = remove_reference_t<decltype((self.base_))>;
        if constexpr (random_access_range<Base> && sized_range<Base>)
            return ranges::begin(self.base_);
        else
            return common_iterator<iterator_t<Base>, sentinel_t<Base>>(ranges::begin(self.base_));
    }
    template <typename Self> static constexpr auto end_of(Self &self) {
        using Base = remove_reference_t<decltype((self.base_))>;
        if constexpr (random_access_range<Base> && sized_range<Base>)
            return ranges::begin(self.base_) + ranges::distance(self.base_);
        else
            return common_iterator<iterator_t<Base>, sentinel_t<Base>>(ranges::end(self.base_));
    }

public:
    common_view()
        requires default_initializable<V>
    = default;
    constexpr explicit common_view(V r) : base_(std::move(r)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin() { return begin_of(*this); }
    constexpr auto begin() const
        requires range<const V>
    {
        return begin_of(*this);
    }
    constexpr auto end() { return end_of(*this); }
    constexpr auto end() const
        requires range<const V>
    {
        return end_of(*this);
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
template <typename R> common_view(R &&) -> common_view<views::all_t<R>>;
template <typename T> inline constexpr bool enable_borrowed_range<common_view<T>> = enable_borrowed_range<T>;

// [range.reverse]
template <view V>
    requires bidirectional_range<V>
class reverse_view : public view_interface<reverse_view<V>> {
    V base_ = V();
    [[no_unique_address]] __etl::view_cache<reverse_iterator<iterator_t<V>>> begin_;

public:
    reverse_view()
        requires default_initializable<V>
    = default;
    constexpr explicit reverse_view(V r) : base_(std::move(r)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr reverse_iterator<iterator_t<V>> begin() {
        if constexpr (common_range<V>) {
            return std::make_reverse_iterator(ranges::end(base_));
        } else {
            if (!begin_)
                begin_.emplace_from(
                    [this] { return std::make_reverse_iterator(ranges::next(ranges::begin(base_), ranges::end(base_))); });
            return *begin_;
        }
    }
    constexpr auto begin() const
        requires common_range<const V>
    {
        return std::make_reverse_iterator(ranges::end(base_));
    }
    constexpr reverse_iterator<iterator_t<V>> end() { return std::make_reverse_iterator(ranges::begin(base_)); }
    constexpr auto end() const
        requires common_range<const V>
    {
        return std::make_reverse_iterator(ranges::begin(base_));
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
template <typename R> reverse_view(R &&) -> reverse_view<views::all_t<R>>;
template <typename T> inline constexpr bool enable_borrowed_range<reverse_view<T>> = enable_borrowed_range<T>;

// [range.stride]
template <input_range V>
    requires view<V>
class stride_view : public view_interface<stride_view<V>> {
    V base_;
    range_difference_t<V> stride_;

    template <typename Base, bool = forward_range<Base>> struct category {};
    template <typename Base> struct category<Base, true> {
        using iterator_category =
            __etl::capped_category<typename iterator_traits<iterator_t<Base>>::iterator_category, random_access_iterator_tag>;
    };

    template <bool Const> class iterator : public category<__etl::maybe_const<Const, V>> {
        using Parent = __etl::maybe_const<Const, stride_view>;
        using Base = __etl::maybe_const<Const, V>;

        iterator_t<Base> current = iterator_t<Base>();
        sentinel_t<Base> end_ = sentinel_t<Base>();
        range_difference_t<Base> stride_ = 0;
        range_difference_t<Base> missing_ = 0;

        template <bool> friend class iterator;
        friend class stride_view;
        constexpr iterator(Parent *p, iterator_t<Base> c, range_difference_t<Base> missing = 0)
            : current(std::move(c)), end_(ranges::end(p->base_)), stride_(p->stride_), missing_(missing) {}

    public:
        using difference_type = range_difference_t<Base>;
        using value_type = range_value_t<Base>;
        using iterator_concept = __etl::base_concept<Base>;

        iterator()
            requires default_initializable<iterator_t<Base>>
        = default;
        constexpr iterator(iterator<!Const> other)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>> && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : current(std::move(other.current)), end_(std::move(other.end_)), stride_(other.stride_), missing_(other.missing_) {
        }

        constexpr const iterator_t<Base> &base() const & noexcept { return current; }
        constexpr iterator_t<Base> base() && { return std::move(current); }
        constexpr decltype(auto) operator*() const { return *current; }

        constexpr iterator &operator++() {
            missing_ = ranges::advance(current, stride_, end_);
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
            ranges::advance(current, missing_ - stride_);
            missing_ = 0;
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
            if (n > 0) {
                ranges::advance(current, stride_ * (n - 1));
                missing_ = ranges::advance(current, stride_, end_);
            } else if (n < 0) {
                ranges::advance(current, stride_ * n + missing_);
                missing_ = 0;
            }
            return *this;
        }
        constexpr iterator &operator-=(difference_type n)
            requires random_access_range<Base>
        {
            return *this += -n;
        }
        constexpr decltype(auto) operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return *(*this + n);
        }

        friend constexpr bool operator==(const iterator &x, default_sentinel_t) { return x.current == x.end_; }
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
            const auto n = x.current - y.current;
            if constexpr (forward_range<Base>)
                return (n + x.missing_ - y.missing_) / x.stride_;
            else if (n < 0)
                return -__etl::div_ceil(static_cast<difference_type>(-n), x.stride_);
            else
                return __etl::div_ceil(static_cast<difference_type>(n), x.stride_);
        }
        friend constexpr difference_type operator-(default_sentinel_t, const iterator &x)
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<Base>>
        {
            return __etl::div_ceil(static_cast<difference_type>(x.end_ - x.current), x.stride_);
        }
        friend constexpr difference_type operator-(const iterator &x, default_sentinel_t y)
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<Base>>
        {
            return -(y - x);
        }
        friend constexpr range_rvalue_reference_t<Base>
        iter_move(const iterator &i) noexcept(noexcept(ranges::iter_move(i.current))) {
            return ranges::iter_move(i.current);
        }
        friend constexpr void iter_swap(const iterator &x,
                                        const iterator &y) noexcept(noexcept(ranges::iter_swap(x.current, y.current)))
            requires indirectly_swappable<iterator_t<Base>>
        {
            ranges::iter_swap(x.current, y.current);
        }
    };

    template <typename Self> static constexpr auto end_of(Self &self) {
        using Base = remove_reference_t<decltype((self.base_))>;
        constexpr bool Const = is_const_v<Base>;
        if constexpr (common_range<Base> && sized_range<Base> && forward_range<Base>) {
            const range_difference_t<Base> n = ranges::distance(self.base_);
            const range_difference_t<Base> missing = (self.stride_ - n % self.stride_) % self.stride_;
            return iterator<Const>(__builtin_addressof(self), ranges::end(self.base_), missing);
        } else if constexpr (common_range<Base> && !bidirectional_range<Base>) {
            return iterator<Const>(__builtin_addressof(self), ranges::end(self.base_));
        } else {
            return default_sentinel;
        }
    }

public:
    constexpr explicit stride_view(V base, range_difference_t<V> stride) : base_(std::move(base)), stride_(stride) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }
    constexpr range_difference_t<V> stride() const noexcept { return stride_; }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return iterator<false>(this, ranges::begin(base_));
    }
    constexpr auto begin() const
        requires range<const V>
    {
        return iterator<true>(this, ranges::begin(base_));
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        return end_of(*this);
    }
    constexpr auto end() const
        requires range<const V>
    {
        return end_of(*this);
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return __etl::to_unsigned_like(__etl::div_ceil(static_cast<range_difference_t<V>>(ranges::distance(base_)), stride_));
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return __etl::to_unsigned_like(__etl::div_ceil(static_cast<range_difference_t<V>>(ranges::distance(base_)), stride_));
    }
};
template <typename R> stride_view(R &&, range_difference_t<R>) -> stride_view<views::all_t<R>>;
template <typename V> inline constexpr bool enable_borrowed_range<stride_view<V>> = enable_borrowed_range<V>;
} // namespace ranges

namespace __etl {
struct views_take {
    template <ranges::viewable_range R, typename N>
        requires convertible_to<N, ranges::range_difference_t<R>>
    constexpr auto operator()(R &&r, N &&count) const {
        using T = remove_cvref_t<R>;
        using D = ranges::range_difference_t<R>;
        if constexpr (is_empty_view<T>) {
            static_cast<void>(count);
            return __etl::decay_copy(std::forward<R>(r));
        } else if constexpr (rebuildable<T>) {
            const D n = range_min<D>(ranges::distance(r), static_cast<D>(std::forward<N>(count)));
            auto first = ranges::begin(r);
            if constexpr (is_span_v<T>)
                return std::span<typename T::element_type>(first, first + n);
            else if constexpr (is_string_view<T>)
                return T(first, static_cast<typename T::size_type>(n));
            else if constexpr (is_subrange<T>)
                return ranges::subrange<ranges::iterator_t<T>>(first, first + n);
            else
                return ranges::iota_view(*first, *(first + n));
        } else if constexpr (is_repeat_view<T>) {
            const D n = static_cast<D>(std::forward<N>(count));
            auto value = [&]() -> decltype(auto) {
                if constexpr (is_lvalue_reference_v<R>)
                    return r.__value();
                else
                    return r.__take_value();
            };
            if constexpr (ranges::sized_range<T>)
                return ranges::views::repeat(value(), range_min<D>(ranges::distance(r), n));
            else
                return ranges::views::repeat(value(), n);
        } else {
            return ranges::take_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)),
                                                              static_cast<D>(std::forward<N>(count)));
        }
    }
    template <typename N>
        requires pipe::bindable<N>
    constexpr auto operator()(N &&count) const {
        return pipe::bind_adaptor(*this, std::forward<N>(count));
    }
};

struct views_drop {
    template <ranges::viewable_range R, typename N>
        requires convertible_to<N, ranges::range_difference_t<R>>
    constexpr auto operator()(R &&r, N &&count) const {
        using T = remove_cvref_t<R>;
        using D = ranges::range_difference_t<R>;
        if constexpr (is_empty_view<T>) {
            static_cast<void>(count);
            return __etl::decay_copy(std::forward<R>(r));
        } else if constexpr (rebuildable<T>) {
            const D size = static_cast<D>(ranges::distance(r));
            const D n = range_min<D>(size, static_cast<D>(std::forward<N>(count)));
            if constexpr (is_span_v<T>)
                return std::span<typename T::element_type>(ranges::begin(r) + n, ranges::end(r));
            else if constexpr (is_string_view<T>)
                return T(ranges::begin(r) + n, static_cast<typename T::size_type>(size - n));
            else if constexpr (is_subrange<T>) {
                if constexpr (subrange_stores_size<T>::value)
                    return T(ranges::begin(r) + n, ranges::end(r), to_unsigned_like(static_cast<D>(size - n)));
                else
                    return T(ranges::begin(r) + n, ranges::end(r));
            } else {
                return T(ranges::begin(r) + n, ranges::end(r));
            }
        } else if constexpr (is_repeat_view<T>) {
            const D n = static_cast<D>(std::forward<N>(count));
            if constexpr (ranges::sized_range<T>) {
                const D size = static_cast<D>(ranges::distance(r));
                const D left = size - range_min<D>(size, n);
                if constexpr (is_lvalue_reference_v<R>)
                    return ranges::views::repeat(r.__value(), left);
                else
                    return ranges::views::repeat(r.__take_value(), left);
            } else {
                static_cast<void>(n);
                return __etl::decay_copy(std::forward<R>(r));
            }
        } else {
            return ranges::drop_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)),
                                                              static_cast<D>(std::forward<N>(count)));
        }
    }
    template <typename N>
        requires pipe::bindable<N>
    constexpr auto operator()(N &&count) const {
        return pipe::bind_adaptor(*this, std::forward<N>(count));
    }
};

struct views_take_while {
    template <typename R, typename Pred>
        requires requires { ranges::take_while_view(std::declval<R>(), std::declval<Pred>()); }
    constexpr auto operator()(R &&r, Pred &&pred) const {
        return ranges::take_while_view(std::forward<R>(r), std::forward<Pred>(pred));
    }
    template <typename Pred>
        requires pipe::bindable<Pred>
    constexpr auto operator()(Pred &&pred) const {
        return pipe::bind_adaptor(*this, std::forward<Pred>(pred));
    }
};
struct views_drop_while {
    template <typename R, typename Pred>
        requires requires { ranges::drop_while_view(std::declval<R>(), std::declval<Pred>()); }
    constexpr auto operator()(R &&r, Pred &&pred) const {
        return ranges::drop_while_view(std::forward<R>(r), std::forward<Pred>(pred));
    }
    template <typename Pred>
        requires pipe::bindable<Pred>
    constexpr auto operator()(Pred &&pred) const {
        return pipe::bind_adaptor(*this, std::forward<Pred>(pred));
    }
};

struct views_common : ranges::range_adaptor_closure<views_common> {
    template <ranges::viewable_range R>
        requires ranges::common_range<R> || copyable<ranges::iterator_t<R>>
    constexpr auto operator()(R &&r) const {
        if constexpr (ranges::common_range<R>)
            return ranges::views::all(std::forward<R>(r));
        else
            return ranges::common_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)));
    }
};

template <typename T> inline constexpr bool is_reverse_view = false;
template <typename V> inline constexpr bool is_reverse_view<ranges::reverse_view<V>> = true;
template <typename T> struct reversed_subrange {
    static constexpr bool value = false;
};
template <typename I, ranges::subrange_kind K>
struct reversed_subrange<ranges::subrange<reverse_iterator<I>, reverse_iterator<I>, K>> {
    static constexpr bool value = true;
    using type = ranges::subrange<I, I, K>;
    static constexpr ranges::subrange_kind kind = K;
};

struct views_reverse : ranges::range_adaptor_closure<views_reverse> {
    template <ranges::viewable_range R>
        requires is_reverse_view<remove_cvref_t<R>> || reversed_subrange<remove_cvref_t<R>>::value ||
                 ranges::bidirectional_range<R>
    constexpr auto operator()(R &&r) const {
        using T = remove_cvref_t<R>;
        if constexpr (is_reverse_view<T>) {
            return std::forward<R>(r).base();
        } else if constexpr (reversed_subrange<T>::value) {
            using U = typename reversed_subrange<T>::type;
            if constexpr (reversed_subrange<T>::kind == ranges::subrange_kind::sized)
                return U(r.end().base(), r.begin().base(), r.size());
            else
                return U(r.end().base(), r.begin().base());
        } else {
            return ranges::reverse_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)));
        }
    }
};

struct views_stride {
    template <ranges::viewable_range R, typename N>
        requires requires {
            ranges::stride_view<ranges::views::all_t<R>>(std::declval<ranges::views::all_t<R>>(), std::declval<N>());
        }
    constexpr auto operator()(R &&r, N &&n) const {
        return ranges::stride_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)), std::forward<N>(n));
    }
    template <typename N>
        requires pipe::bindable<N>
    constexpr auto operator()(N &&n) const {
        return pipe::bind_adaptor(*this, std::forward<N>(n));
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_take take{};
inline constexpr __etl::views_take_while take_while{};
inline constexpr __etl::views_drop drop{};
inline constexpr __etl::views_drop_while drop_while{};
inline constexpr __etl::views_common common{};
inline constexpr __etl::views_reverse reverse{};
inline constexpr __etl::views_stride stride{};
} // namespace ranges::views

} // namespace std
