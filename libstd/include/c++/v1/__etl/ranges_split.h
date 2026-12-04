#pragma once

// lazy_split and split ([range.lazy.split], [range.split])

#include "ranges_join.h"

namespace std {

namespace __etl {
template <auto> struct require_constant {};
template <typename R>
concept tiny_range = ranges::sized_range<R> && requires { typename require_constant<remove_reference_t<R>::size()>; } &&
                     (remove_reference_t<R>::size() <= 1);

// Hidden kernel: the first occurrence of [pattern, pattern_end) in [first, last), or the empty range at the end
template <typename I, typename S, typename P, typename PS>
constexpr ranges::subrange<I> search_pattern(I first, S last, P pattern, PS pattern_end) {
    if (pattern == pattern_end)
        return {first, first};
    for (;; ++first) {
        auto it = first;
        for (auto p = pattern;; ++it, ++p) {
            if (p == pattern_end)
                return {first, it};
            if (it == last)
                return {it, it};
            if (!(*it == *p))
                break;
        }
    }
}

// iterator_category only over a forward base
template <typename Base, bool = ranges::forward_range<Base>> struct lazy_split_outer_category {};
template <typename Base> struct lazy_split_outer_category<Base, true> {
    using iterator_category = input_iterator_tag;
};
template <typename Base, bool = ranges::forward_range<Base>> struct lazy_split_inner_category {};
template <typename Base> struct lazy_split_inner_category<Base, true> {
    using iterator_category =
        capped_category<typename iterator_traits<ranges::iterator_t<Base>>::iterator_category, forward_iterator_tag>;
};
} // namespace __etl

namespace ranges {

// [range.lazy.split]
template <input_range V, forward_range Pattern>
    requires view<V> && view<Pattern> && indirectly_comparable<iterator_t<V>, iterator_t<Pattern>, equal_to> &&
             (forward_range<V> || __etl::tiny_range<Pattern>)
class lazy_split_view : public view_interface<lazy_split_view<V, Pattern>> {
    V base_ = V();
    Pattern pattern_ = Pattern();
    [[no_unique_address]] typename __etl::join_outer_cache<V>::type current_;

    template <bool Const> class inner_iterator;

    template <bool Const>
    class outer_iterator : public __etl::lazy_split_outer_category<__etl::maybe_const<Const, V>>,
                           private __etl::join_outer<__etl::maybe_const<Const, V>> {
        using Parent = __etl::maybe_const<Const, lazy_split_view>;
        using Base = __etl::maybe_const<Const, V>;

        Parent *parent = nullptr;
        bool trailing_empty = false;

        template <bool> friend class outer_iterator;
        template <bool> friend class inner_iterator;
        friend class lazy_split_view;

        constexpr iterator_t<Base> &current() noexcept {
            if constexpr (forward_range<V>)
                return this->outer;
            else
                return *parent->current_;
        }
        constexpr const iterator_t<Base> &current() const noexcept {
            if constexpr (forward_range<V>)
                return this->outer;
            else
                return *parent->current_;
        }

        constexpr explicit outer_iterator(Parent &p)
            requires(!forward_range<Base>)
            : parent(__builtin_addressof(p)) {}
        constexpr outer_iterator(Parent &p, iterator_t<Base> c)
            requires forward_range<Base>
            : parent(__builtin_addressof(p)) {
            this->outer = std::move(c);
        }

    public:
        using iterator_concept = conditional_t<forward_range<Base>, forward_iterator_tag, input_iterator_tag>;
        using difference_type = range_difference_t<Base>;

        struct value_type : view_interface<value_type> {
        private:
            outer_iterator i;
            friend class outer_iterator;
            constexpr explicit value_type(outer_iterator o) : i(std::move(o)) {}

        public:
            constexpr inner_iterator<Const> begin() const { return inner_iterator<Const>{i}; }
            constexpr default_sentinel_t end() const noexcept { return default_sentinel; }
        };

        outer_iterator() = default;
        constexpr outer_iterator(outer_iterator<!Const> other)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>>
            : parent(other.parent), trailing_empty(other.trailing_empty) {
            if constexpr (forward_range<V>)
                this->outer = std::move(other.outer);
        }

        constexpr value_type operator*() const { return value_type{*this}; }

        constexpr outer_iterator &operator++() {
            const auto last = ranges::end(parent->base_);
            auto &it = current();
            if (it == last) {
                trailing_empty = false;
                return *this;
            }
            auto pattern = ranges::begin(parent->pattern_);
            const auto pattern_end = ranges::end(parent->pattern_);
            if (pattern == pattern_end) {
                ++it;
            } else if constexpr (__etl::tiny_range<Pattern>) {
                for (; it != last; ++it)
                    if (std::invoke(equal_to{}, *it, *pattern))
                        break;
                if (it != last) {
                    ++it;
                    if (it == last)
                        trailing_empty = true;
                }
            } else {
                do {
                    auto probe = it;
                    auto p = pattern;
                    while (probe != last && p != pattern_end && std::invoke(equal_to{}, *probe, *p)) {
                        ++probe;
                        ++p;
                    }
                    if (p == pattern_end) {
                        it = probe;
                        if (it == last)
                            trailing_empty = true;
                        break;
                    }
                } while (++it != last);
            }
            return *this;
        }
        constexpr auto operator++(int) {
            if constexpr (forward_range<Base>) {
                auto tmp = *this;
                ++*this;
                return tmp;
            } else {
                ++*this;
            }
        }

        friend constexpr bool operator==(const outer_iterator &x, const outer_iterator &y)
            requires forward_range<Base>
        {
            return x.outer == y.outer && x.trailing_empty == y.trailing_empty;
        }
        friend constexpr bool operator==(const outer_iterator &x, default_sentinel_t) {
            return x.current() == ranges::end(x.parent->base_) && !x.trailing_empty;
        }
    };

    template <bool Const> class inner_iterator : public __etl::lazy_split_inner_category<__etl::maybe_const<Const, V>> {
        using Base = __etl::maybe_const<Const, V>;

        outer_iterator<Const> i = outer_iterator<Const>();
        bool incremented = false;

        constexpr bool at_delimiter() const {
            auto pattern = ranges::begin(i.parent->pattern_);
            const auto pattern_end = ranges::end(i.parent->pattern_);
            const auto last = ranges::end(i.parent->base_);
            if constexpr (__etl::tiny_range<Pattern>) {
                const auto &cur = i.current();
                if (cur == last)
                    return true;
                if (pattern == pattern_end)
                    return incremented;
                return std::invoke(equal_to{}, *cur, *pattern);
            } else {
                auto cur = i.current();
                if (cur == last)
                    return true;
                if (pattern == pattern_end)
                    return incremented;
                do {
                    if (!std::invoke(equal_to{}, *cur, *pattern))
                        return false;
                    if (++pattern == pattern_end)
                        return true;
                } while (++cur != last);
                return false;
            }
        }

    public:
        using iterator_concept = typename outer_iterator<Const>::iterator_concept;
        using value_type = range_value_t<Base>;
        using difference_type = range_difference_t<Base>;

        inner_iterator() = default;
        constexpr explicit inner_iterator(outer_iterator<Const> o) : i(std::move(o)) {}

        constexpr const iterator_t<Base> &base() const & noexcept { return i.current(); }
        constexpr iterator_t<Base> base() &&
            requires forward_range<V>
        {
            return std::move(i.current());
        }
        constexpr decltype(auto) operator*() const { return *i.current(); }
        constexpr inner_iterator &operator++() {
            incremented = true;
            if constexpr (!forward_range<Base>) {
                if constexpr (remove_reference_t<Pattern>::size() == 0)
                    return *this;
            }
            ++i.current();
            return *this;
        }
        constexpr auto operator++(int) {
            if constexpr (forward_range<Base>) {
                auto tmp = *this;
                ++*this;
                return tmp;
            } else {
                ++*this;
            }
        }

        friend constexpr bool operator==(const inner_iterator &x, const inner_iterator &y)
            requires forward_range<Base>
        {
            return x.i.current() == y.i.current();
        }
        friend constexpr bool operator==(const inner_iterator &x, default_sentinel_t) { return x.at_delimiter(); }
        friend constexpr decltype(auto)
        iter_move(const inner_iterator &x) noexcept(noexcept(ranges::iter_move(x.i.current()))) {
            return ranges::iter_move(x.i.current());
        }
        friend constexpr void
        iter_swap(const inner_iterator &x,
                  const inner_iterator &y) noexcept(noexcept(ranges::iter_swap(x.i.current(), y.i.current())))
            requires indirectly_swappable<iterator_t<Base>>
        {
            ranges::iter_swap(x.i.current(), y.i.current());
        }
    };

public:
    lazy_split_view()
        requires default_initializable<V> && default_initializable<Pattern>
    = default;
    constexpr explicit lazy_split_view(V base, Pattern pattern) : base_(std::move(base)), pattern_(std::move(pattern)) {}
    template <input_range R>
        requires constructible_from<V, views::all_t<R>> && constructible_from<Pattern, single_view<range_value_t<R>>>
    constexpr explicit lazy_split_view(R &&r, range_value_t<R> e)
        : base_(views::all(std::forward<R>(r))), pattern_(views::single(std::move(e))) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin() {
        if constexpr (forward_range<V>) {
            return outer_iterator<__etl::simple_view<V> && __etl::simple_view<Pattern>>{*this, ranges::begin(base_)};
        } else {
            current_.emplace_from([this] { return ranges::begin(base_); });
            return outer_iterator<false>{*this};
        }
    }
    constexpr auto begin() const
        requires forward_range<V> && forward_range<const V>
    {
        return outer_iterator<true>{*this, ranges::begin(base_)};
    }
    constexpr auto end()
        requires forward_range<V> && common_range<V>
    {
        return outer_iterator<__etl::simple_view<V> && __etl::simple_view<Pattern>>{*this, ranges::end(base_)};
    }
    constexpr auto end() const {
        if constexpr (forward_range<V> && forward_range<const V> && common_range<const V>)
            return outer_iterator<true>{*this, ranges::end(base_)};
        else
            return default_sentinel;
    }
};
template <typename R, typename P> lazy_split_view(R &&, P &&) -> lazy_split_view<views::all_t<R>, views::all_t<P>>;
template <input_range R>
lazy_split_view(R &&, range_value_t<R>) -> lazy_split_view<views::all_t<R>, single_view<range_value_t<R>>>;

// [range.split]
template <forward_range V, forward_range Pattern>
    requires view<V> && view<Pattern> && indirectly_comparable<iterator_t<V>, iterator_t<Pattern>, equal_to>
class split_view : public view_interface<split_view<V, Pattern>> {
    V base_ = V();
    Pattern pattern_ = Pattern();
    __etl::view_cache<subrange<iterator_t<V>>> next_;

    constexpr subrange<iterator_t<V>> find_next(iterator_t<V> it) {
        auto found = __etl::search_pattern(std::move(it), ranges::end(base_), ranges::begin(pattern_), ranges::end(pattern_));
        auto first = found.begin();
        auto last = found.end();
        if (first != ranges::end(base_) && ranges::empty(pattern_)) {
            ++first;
            ++last;
        }
        return {std::move(first), std::move(last)};
    }

    class sentinel;
    class iterator {
        split_view *parent = nullptr;
        iterator_t<V> cur = iterator_t<V>();
        __etl::iter_optional<subrange<iterator_t<V>>> next;
        bool trailing_empty = false;

    public:
        using iterator_concept = forward_iterator_tag;
        using iterator_category = input_iterator_tag;
        using value_type = subrange<iterator_t<V>>;
        using difference_type = range_difference_t<V>;

        iterator() = default;
        constexpr iterator(split_view &p, iterator_t<V> current, subrange<iterator_t<V>> following)
            : parent(__builtin_addressof(p)), cur(std::move(current)) {
            next.emplace(std::move(following));
        }

        constexpr iterator_t<V> base() const { return cur; }
        constexpr value_type operator*() const { return {cur, (*next).begin()}; }

        constexpr iterator &operator++() {
            cur = (*next).begin();
            if (cur != ranges::end(parent->base_)) {
                cur = (*next).end();
                if (cur == ranges::end(parent->base_)) {
                    trailing_empty = true;
                    next.emplace(cur, cur);
                } else {
                    next.emplace(parent->find_next(cur));
                }
            } else {
                trailing_empty = false;
            }
            return *this;
        }
        constexpr iterator operator++(int) {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        friend constexpr bool operator==(const iterator &x, const iterator &y) {
            return x.cur == y.cur && x.trailing_empty == y.trailing_empty;
        }
        constexpr bool __at(const sentinel_t<V> &end) const { return cur == end && !trailing_empty; }
    };

    class sentinel {
        sentinel_t<V> end_ = sentinel_t<V>();

    public:
        sentinel() = default;
        constexpr explicit sentinel(split_view &p) : end_(ranges::end(p.base_)) {}
        friend constexpr bool operator==(const iterator &x, const sentinel &y) { return x.__at(y.end_); }
    };

public:
    split_view()
        requires default_initializable<V> && default_initializable<Pattern>
    = default;
    constexpr explicit split_view(V base, Pattern pattern) : base_(std::move(base)), pattern_(std::move(pattern)) {}
    template <forward_range R>
        requires constructible_from<V, views::all_t<R>> && constructible_from<Pattern, single_view<range_value_t<R>>>
    constexpr explicit split_view(R &&r, range_value_t<R> e)
        : base_(views::all(std::forward<R>(r))), pattern_(views::single(std::move(e))) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr iterator begin() {
        if (!next_)
            next_.emplace_from([this] { return find_next(ranges::begin(base_)); });
        return {*this, ranges::begin(base_), *next_};
    }
    constexpr auto end() {
        if constexpr (common_range<V>)
            return iterator{*this, ranges::end(base_), {}};
        else
            return sentinel{*this};
    }
};
template <typename R, typename P> split_view(R &&, P &&) -> split_view<views::all_t<R>, views::all_t<P>>;
template <forward_range R> split_view(R &&, range_value_t<R>) -> split_view<views::all_t<R>, single_view<range_value_t<R>>>;
} // namespace ranges

namespace __etl {
struct views_lazy_split {
    template <typename R, typename P>
        requires requires { ranges::lazy_split_view(std::declval<R>(), std::declval<P>()); }
    constexpr auto operator()(R &&r, P &&pattern) const {
        return ranges::lazy_split_view(std::forward<R>(r), std::forward<P>(pattern));
    }
    template <typename P>
        requires pipe::bindable<P>
    constexpr auto operator()(P &&pattern) const {
        return pipe::bind_adaptor(*this, std::forward<P>(pattern));
    }
};
struct views_split {
    template <typename R, typename P>
        requires requires { ranges::split_view(std::declval<R>(), std::declval<P>()); }
    constexpr auto operator()(R &&r, P &&pattern) const {
        return ranges::split_view(std::forward<R>(r), std::forward<P>(pattern));
    }
    template <typename P>
        requires pipe::bindable<P>
    constexpr auto operator()(P &&pattern) const {
        return pipe::bind_adaptor(*this, std::forward<P>(pattern));
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_lazy_split lazy_split{};
inline constexpr __etl::views_split split{};
} // namespace ranges::views

} // namespace std
