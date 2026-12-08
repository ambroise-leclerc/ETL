#pragma once

// join and join_with ([range.join], [range.join.with])

#include "ranges_subsequences.h"

namespace std {

namespace __etl {
template <typename T> constexpr T &as_lvalue(T &&t) noexcept { return static_cast<T &>(t); }

template <typename R>
concept bidirectional_common = ranges::bidirectional_range<R> && ranges::common_range<R>;

template <bool RefIsGlvalue, typename Base>
using join_concept = conditional_t<
    RefIsGlvalue && ranges::bidirectional_range<Base> && bidirectional_common<ranges::range_reference_t<Base>>,
    bidirectional_iterator_tag,
    conditional_t<RefIsGlvalue && ranges::forward_range<Base> && ranges::forward_range<ranges::range_reference_t<Base>>,
                  forward_iterator_tag, input_iterator_tag>>;

// iterator_category only for a forward range of references to forward ranges
template <typename Base, bool = is_reference_v<ranges::range_reference_t<Base>> && ranges::forward_range<Base> &&
                                ranges::forward_range<ranges::range_reference_t<Base>>>
struct join_category {};
template <typename Base> struct join_category<Base, true> {
    using outer_tag = typename iterator_traits<ranges::iterator_t<Base>>::iterator_category;
    using inner_tag = typename iterator_traits<ranges::iterator_t<ranges::range_reference_t<Base>>>::iterator_category;
    using iterator_category = conditional_t<
        derived_from<outer_tag, bidirectional_iterator_tag> && derived_from<inner_tag, bidirectional_iterator_tag> &&
            ranges::common_range<ranges::range_reference_t<Base>>,
        bidirectional_iterator_tag,
        conditional_t<derived_from<outer_tag, forward_iterator_tag> && derived_from<inner_tag, forward_iterator_tag>,
                      forward_iterator_tag, input_iterator_tag>>;
};

template <typename R, typename P>
concept compatible_joinable_ranges =
    common_with<ranges::range_value_t<R>, ranges::range_value_t<P>> &&
    common_reference_with<ranges::range_reference_t<R>, ranges::range_reference_t<P>> &&
    common_reference_with<ranges::range_rvalue_reference_t<R>, ranges::range_rvalue_reference_t<P>>;

template <typename Base, typename PatternBase,
          bool = is_reference_v<ranges::range_reference_t<Base>> && ranges::forward_range<Base> &&
                 ranges::forward_range<ranges::range_reference_t<Base>>>
struct join_with_category {};
template <typename Base, typename PatternBase> struct join_with_category<Base, PatternBase, true> {
    static consteval auto select() {
        using inner_range = ranges::range_reference_t<Base>;
        using inner_it = ranges::iterator_t<inner_range>;
        using pattern_it = ranges::iterator_t<PatternBase>;
        if constexpr (!is_reference_v<common_reference_t<iter_reference_t<inner_it>, iter_reference_t<pattern_it>>>) {
            return input_iterator_tag{};
        } else {
            using outer_tag = typename iterator_traits<ranges::iterator_t<Base>>::iterator_category;
            using inner_tag = typename iterator_traits<inner_it>::iterator_category;
            using pattern_tag = typename iterator_traits<pattern_it>::iterator_category;
            if constexpr (derived_from<outer_tag, bidirectional_iterator_tag> &&
                          derived_from<inner_tag, bidirectional_iterator_tag> &&
                          derived_from<pattern_tag, bidirectional_iterator_tag> && ranges::common_range<inner_range> &&
                          ranges::common_range<PatternBase>)
                return bidirectional_iterator_tag{};
            else if constexpr (derived_from<outer_tag, forward_iterator_tag> && derived_from<inner_tag, forward_iterator_tag> &&
                               derived_from<pattern_tag, forward_iterator_tag>)
                return forward_iterator_tag{};
            else
                return input_iterator_tag{};
        }
    }
    using iterator_category = decltype(select());
};

template <typename V, bool = ranges::forward_range<V>> struct join_outer_cache {
    struct type {};
};
template <typename V> struct join_outer_cache<V, false> {
    using type = view_cache<ranges::iterator_t<V>>;
};
template <typename R, bool = is_reference_v<R>> struct join_inner_cache {
    struct type {};
};
template <typename R> struct join_inner_cache<R, false> {
    using type = view_cache<remove_cv_t<R>>;
};

// The outer iterator is kept by the iterators of a forward range, by the view otherwise
template <typename Base, bool = ranges::forward_range<Base>> struct join_outer {
    ranges::iterator_t<Base> outer = ranges::iterator_t<Base>();
};
template <typename Base> struct join_outer<Base, false> {};
} // namespace __etl

namespace ranges {

// [range.join]
template <input_range V>
    requires view<V> && input_range<range_reference_t<V>>
class join_view : public view_interface<join_view<V>> {
    using InnerRng = range_reference_t<V>;

    V base_ = V();
    [[no_unique_address]] typename __etl::join_outer_cache<V>::type outer_;
    [[no_unique_address]] typename __etl::join_inner_cache<InnerRng>::type inner_;

    template <bool Const> class sentinel;

    template <bool Const>
    class iterator : public __etl::join_category<__etl::maybe_const<Const, V>>,
                     private __etl::join_outer<__etl::maybe_const<Const, V>> {
        using Parent = __etl::maybe_const<Const, join_view>;
        using Base = __etl::maybe_const<Const, V>;
        using OuterIter = iterator_t<Base>;
        using InnerIter = iterator_t<range_reference_t<Base>>;
        static constexpr bool ref_is_glvalue = is_reference_v<range_reference_t<Base>>;

        __etl::iter_optional<InnerIter> inner;
        Parent *parent = nullptr;

        template <bool> friend class iterator;
        template <bool> friend class sentinel;
        friend class join_view;

        constexpr OuterIter &outer_it() {
            if constexpr (forward_range<Base>)
                return this->outer;
            else
                return *parent->outer_;
        }
        constexpr const OuterIter &outer_it() const {
            if constexpr (forward_range<Base>)
                return this->outer;
            else
                return *parent->outer_;
        }

        constexpr void satisfy() {
            for (; outer_it() != ranges::end(parent->base_); ++outer_it()) {
                if constexpr (ref_is_glvalue) {
                    auto &&range = __etl::as_lvalue(*outer_it());
                    inner.emplace(ranges::begin(range));
                    if (*inner != ranges::end(range))
                        return;
                } else {
                    auto &range = parent->inner_.emplace_from([this]() -> decltype(auto) { return *outer_it(); });
                    inner.emplace(ranges::begin(range));
                    if (*inner != ranges::end(range))
                        return;
                }
            }
            if constexpr (ref_is_glvalue)
                inner.reset();
        }

        constexpr iterator(Parent &p, OuterIter o)
            requires forward_range<Base>
            : parent(__builtin_addressof(p)) {
            this->outer = std::move(o);
            satisfy();
        }
        constexpr explicit iterator(Parent &p)
            requires(!forward_range<Base>)
            : parent(__builtin_addressof(p)) {
            satisfy();
        }

    public:
        using iterator_concept = __etl::join_concept<ref_is_glvalue, Base>;
        using value_type = range_value_t<range_reference_t<Base>>;
        using difference_type = common_type_t<range_difference_t<Base>, range_difference_t<range_reference_t<Base>>>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, OuterIter> && convertible_to<iterator_t<InnerRng>, InnerIter>
            : parent(i.parent) {
            if constexpr (forward_range<Base>)
                this->outer = std::move(i.outer);
            if (i.inner)
                inner.emplace(std::move(*i.inner));
        }

        constexpr decltype(auto) operator*() const { return **inner; }
        constexpr InnerIter operator->() const
            requires __etl::has_arrow<InnerIter> && copyable<InnerIter>
        {
            return *inner;
        }
        constexpr iterator &operator++() {
            auto at_end = [this] {
                if constexpr (ref_is_glvalue)
                    return ++*inner == ranges::end(__etl::as_lvalue(*outer_it()));
                else
                    return ++*inner == ranges::end(*parent->inner_);
            };
            if (at_end()) {
                ++outer_it();
                satisfy();
            }
            return *this;
        }
        constexpr void operator++(int) { ++*this; }
        constexpr iterator operator++(int)
            requires ref_is_glvalue && forward_range<Base> && forward_range<range_reference_t<Base>>
        {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires ref_is_glvalue && bidirectional_range<Base> && __etl::bidirectional_common<range_reference_t<Base>>
        {
            if (this->outer == ranges::end(parent->base_))
                inner.emplace(ranges::end(__etl::as_lvalue(*--this->outer)));
            while (*inner == ranges::begin(__etl::as_lvalue(*this->outer)))
                *inner = ranges::end(__etl::as_lvalue(*--this->outer));
            --*inner;
            return *this;
        }
        constexpr iterator operator--(int)
            requires ref_is_glvalue && bidirectional_range<Base> && __etl::bidirectional_common<range_reference_t<Base>>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires ref_is_glvalue && forward_range<Base> && equality_comparable<InnerIter>
        {
            if (!(x.outer == y.outer))
                return false;
            if (x.inner && y.inner)
                return *x.inner == *y.inner;
            return static_cast<bool>(x.inner) == static_cast<bool>(y.inner);
        }
        friend constexpr decltype(auto) iter_move(const iterator &i) noexcept(noexcept(ranges::iter_move(*i.inner))) {
            return ranges::iter_move(*i.inner);
        }
        friend constexpr void iter_swap(const iterator &x,
                                        const iterator &y) noexcept(noexcept(ranges::iter_swap(*x.inner, *y.inner)))
            requires indirectly_swappable<InnerIter>
        {
            ranges::iter_swap(*x.inner, *y.inner);
        }
    };

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        sentinel_t<Base> end_ = sentinel_t<Base>();

        template <bool> friend class sentinel;
        template <bool Other>
        static constexpr const iterator_t<__etl::maybe_const<Other, V>> &outer_of(const iterator<Other> &x) {
            return x.outer_it();
        }

    public:
        sentinel() = default;
        constexpr explicit sentinel(__etl::maybe_const<Const, join_view> &p) : end_(ranges::end(p.base_)) {}
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)) {}

        template <bool Other>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return outer_of(x) == y.end_;
        }
    };

public:
    join_view()
        requires default_initializable<V>
    = default;
    constexpr explicit join_view(V base) : base_(std::move(base)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin() {
        if constexpr (forward_range<V>) {
            constexpr bool use_const = __etl::simple_view<V> && is_reference_v<InnerRng>;
            return iterator<use_const>{*this, ranges::begin(base_)};
        } else {
            outer_.emplace_from([this] { return ranges::begin(base_); });
            return iterator<false>{*this};
        }
    }
    constexpr auto begin() const
        requires forward_range<const V> && is_reference_v<range_reference_t<const V>> && input_range<range_reference_t<const V>>
    {
        return iterator<true>{*this, ranges::begin(base_)};
    }
    constexpr auto end() {
        if constexpr (forward_range<V> && is_reference_v<InnerRng> && forward_range<InnerRng> && common_range<V> &&
                      common_range<InnerRng>)
            return iterator<__etl::simple_view<V>>{*this, ranges::end(base_)};
        else
            return sentinel<__etl::simple_view<V>>{*this};
    }
    constexpr auto end() const
        requires forward_range<const V> && is_reference_v<range_reference_t<const V>> && input_range<range_reference_t<const V>>
    {
        if constexpr (forward_range<range_reference_t<const V>> && common_range<const V> &&
                      common_range<range_reference_t<const V>>)
            return iterator<true>{*this, ranges::end(base_)};
        else
            return sentinel<true>{*this};
    }
};
template <typename R> explicit join_view(R &&) -> join_view<views::all_t<R>>;

// [range.join.with]
template <input_range V, forward_range Pattern>
    requires view<V> && input_range<range_reference_t<V>> && view<Pattern> &&
             __etl::compatible_joinable_ranges<range_reference_t<V>, Pattern>
class join_with_view : public view_interface<join_with_view<V, Pattern>> {
    using InnerRng = range_reference_t<V>;

    V base_ = V();
    [[no_unique_address]] typename __etl::join_outer_cache<V>::type outer_;
    [[no_unique_address]] typename __etl::join_inner_cache<InnerRng>::type inner_;
    Pattern pattern_ = Pattern();

    template <bool Const> class sentinel;

    template <bool Const>
    class iterator : public __etl::join_with_category<__etl::maybe_const<Const, V>, __etl::maybe_const<Const, Pattern>>,
                     private __etl::join_outer<__etl::maybe_const<Const, V>> {
        using Parent = __etl::maybe_const<Const, join_with_view>;
        using Base = __etl::maybe_const<Const, V>;
        using InnerBase = range_reference_t<Base>;
        using PatternBase = __etl::maybe_const<Const, Pattern>;
        using OuterIter = iterator_t<Base>;
        using InnerIter = iterator_t<InnerBase>;
        using PatternIter = iterator_t<PatternBase>;
        static constexpr bool ref_is_glvalue = is_reference_v<InnerBase>;

        // The variant of the standard: at most one of the two is engaged
        __etl::iter_optional<PatternIter> pattern_it;
        __etl::iter_optional<InnerIter> inner_it;
        Parent *parent = nullptr;

        template <bool> friend class iterator;
        template <bool> friend class sentinel;
        friend class join_with_view;

        constexpr OuterIter &outer_it() {
            if constexpr (forward_range<Base>)
                return this->outer;
            else
                return *parent->outer_;
        }
        constexpr const OuterIter &outer_it() const {
            if constexpr (forward_range<Base>)
                return this->outer;
            else
                return *parent->outer_;
        }
        constexpr auto &update_inner() {
            if constexpr (ref_is_glvalue)
                return __etl::as_lvalue(*outer_it());
            else
                return parent->inner_.emplace_from([this]() -> decltype(auto) { return *outer_it(); });
        }
        constexpr auto &inner_range() {
            if constexpr (ref_is_glvalue)
                return __etl::as_lvalue(*outer_it());
            else
                return *parent->inner_;
        }
        constexpr void to_pattern(PatternIter i) {
            inner_it.reset();
            pattern_it.emplace(std::move(i));
        }
        constexpr void to_inner(InnerIter i) {
            pattern_it.reset();
            inner_it.emplace(std::move(i));
        }

        constexpr void satisfy() {
            while (true) {
                if (pattern_it) {
                    if (*pattern_it != ranges::end(parent->pattern_))
                        break;
                    auto &range = update_inner();
                    to_inner(ranges::begin(range));
                } else {
                    auto &range = inner_range();
                    if (*inner_it != ranges::end(range))
                        break;
                    if (++outer_it() == ranges::end(parent->base_)) {
                        if constexpr (ref_is_glvalue)
                            to_pattern(PatternIter());
                        break;
                    }
                    to_pattern(ranges::begin(parent->pattern_));
                }
            }
        }
        constexpr void start() {
            if (outer_it() != ranges::end(parent->base_)) {
                auto &range = update_inner();
                to_inner(ranges::begin(range));
                satisfy();
            } else {
                to_pattern(PatternIter());
            }
        }

        constexpr iterator(Parent &p, OuterIter o)
            requires forward_range<Base>
            : parent(__builtin_addressof(p)) {
            this->outer = std::move(o);
            start();
        }
        constexpr explicit iterator(Parent &p)
            requires(!forward_range<Base>)
            : parent(__builtin_addressof(p)) {
            start();
        }

    public:
        using iterator_concept =
            conditional_t<ref_is_glvalue && bidirectional_range<Base> && __etl::bidirectional_common<InnerBase> &&
                              __etl::bidirectional_common<PatternBase>,
                          bidirectional_iterator_tag,
                          conditional_t<ref_is_glvalue && forward_range<Base> && forward_range<InnerBase>, forward_iterator_tag,
                                        input_iterator_tag>>;
        using value_type = common_type_t<iter_value_t<InnerIter>, iter_value_t<PatternIter>>;
        using difference_type =
            common_type_t<iter_difference_t<OuterIter>, iter_difference_t<InnerIter>, iter_difference_t<PatternIter>>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, OuterIter> && convertible_to<iterator_t<InnerRng>, InnerIter> &&
                     convertible_to<iterator_t<Pattern>, PatternIter>
            : parent(i.parent) {
            if constexpr (forward_range<Base>)
                this->outer = std::move(i.outer);
            if (i.pattern_it)
                pattern_it.emplace(std::move(*i.pattern_it));
            if (i.inner_it)
                inner_it.emplace(std::move(*i.inner_it));
        }

        constexpr common_reference_t<iter_reference_t<InnerIter>, iter_reference_t<PatternIter>> operator*() const {
            using reference = common_reference_t<iter_reference_t<InnerIter>, iter_reference_t<PatternIter>>;
            if (pattern_it)
                return static_cast<reference>(**pattern_it);
            return static_cast<reference>(**inner_it);
        }
        constexpr iterator &operator++() {
            if (pattern_it)
                ++*pattern_it;
            else
                ++*inner_it;
            satisfy();
            return *this;
        }
        constexpr void operator++(int) { ++*this; }
        constexpr iterator operator++(int)
            requires ref_is_glvalue && forward_iterator<OuterIter> && forward_iterator<InnerIter>
        {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires ref_is_glvalue && bidirectional_range<Base> && __etl::bidirectional_common<InnerBase> &&
                     __etl::bidirectional_common<PatternBase>
        {
            if (this->outer == ranges::end(parent->base_))
                to_inner(ranges::end(__etl::as_lvalue(*--this->outer)));
            while (true) {
                if (pattern_it) {
                    if (*pattern_it != ranges::begin(parent->pattern_))
                        break;
                    to_inner(ranges::end(__etl::as_lvalue(*--this->outer)));
                } else {
                    if (*inner_it != ranges::begin(__etl::as_lvalue(*this->outer)))
                        break;
                    to_pattern(ranges::end(parent->pattern_));
                }
            }
            if (pattern_it)
                --*pattern_it;
            else
                --*inner_it;
            return *this;
        }
        constexpr iterator operator--(int)
            requires ref_is_glvalue && bidirectional_range<Base> && __etl::bidirectional_common<InnerBase> &&
                     __etl::bidirectional_common<PatternBase>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y)
            requires ref_is_glvalue && forward_range<Base> && equality_comparable<InnerIter>
        {
            if (!(x.outer == y.outer))
                return false;
            if (x.pattern_it && y.pattern_it)
                return *x.pattern_it == *y.pattern_it;
            if (x.inner_it && y.inner_it)
                return *x.inner_it == *y.inner_it;
            // Two iterators without a position, as value initialized ones
            return !x.pattern_it && !y.pattern_it && !x.inner_it && !y.inner_it;
        }
        friend constexpr common_reference_t<iter_rvalue_reference_t<InnerIter>, iter_rvalue_reference_t<PatternIter>>
        iter_move(const iterator &x) {
            using reference = common_reference_t<iter_rvalue_reference_t<InnerIter>, iter_rvalue_reference_t<PatternIter>>;
            if (x.pattern_it)
                return static_cast<reference>(ranges::iter_move(*x.pattern_it));
            return static_cast<reference>(ranges::iter_move(*x.inner_it));
        }
        friend constexpr void iter_swap(const iterator &x, const iterator &y)
            requires indirectly_swappable<InnerIter, PatternIter>
        {
            if (x.pattern_it) {
                if (y.pattern_it)
                    ranges::iter_swap(*x.pattern_it, *y.pattern_it);
                else
                    ranges::iter_swap(*x.pattern_it, *y.inner_it);
            } else {
                if (y.pattern_it)
                    ranges::iter_swap(*x.inner_it, *y.pattern_it);
                else
                    ranges::iter_swap(*x.inner_it, *y.inner_it);
            }
        }
    };

    template <bool Const> class sentinel {
        using Base = __etl::maybe_const<Const, V>;
        sentinel_t<Base> end_ = sentinel_t<Base>();

        template <bool> friend class sentinel;
        template <bool Other>
        static constexpr const iterator_t<__etl::maybe_const<Other, V>> &outer_of(const iterator<Other> &x) {
            return x.outer_it();
        }

    public:
        sentinel() = default;
        constexpr explicit sentinel(__etl::maybe_const<Const, join_with_view> &p) : end_(ranges::end(p.base_)) {}
        constexpr sentinel(sentinel<!Const> s)
            requires Const && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : end_(std::move(s.end_)) {}

        template <bool Other>
            requires sentinel_for<sentinel_t<Base>, iterator_t<__etl::maybe_const<Other, V>>>
        friend constexpr bool operator==(const iterator<Other> &x, const sentinel &y) {
            return outer_of(x) == y.end_;
        }
    };

public:
    join_with_view()
        requires default_initializable<V> && default_initializable<Pattern>
    = default;
    constexpr explicit join_with_view(V base, Pattern pattern) : base_(std::move(base)), pattern_(std::move(pattern)) {}
    template <input_range R>
        requires constructible_from<V, views::all_t<R>> && constructible_from<Pattern, single_view<range_value_t<InnerRng>>>
    constexpr explicit join_with_view(R &&r, range_value_t<InnerRng> e)
        : base_(views::all(std::forward<R>(r))), pattern_(views::single(std::move(e))) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin() {
        if constexpr (forward_range<V>) {
            constexpr bool use_const = __etl::simple_view<V> && is_reference_v<InnerRng> && __etl::simple_view<Pattern>;
            return iterator<use_const>{*this, ranges::begin(base_)};
        } else {
            outer_.emplace_from([this] { return ranges::begin(base_); });
            return iterator<false>{*this};
        }
    }
    constexpr auto begin() const
        requires forward_range<const V> && forward_range<const Pattern> && is_reference_v<range_reference_t<const V>> &&
                 input_range<range_reference_t<const V>>
    {
        return iterator<true>{*this, ranges::begin(base_)};
    }
    constexpr auto end() {
        constexpr bool use_const = __etl::simple_view<V> && __etl::simple_view<Pattern>;
        if constexpr (forward_range<V> && is_reference_v<InnerRng> && forward_range<InnerRng> && common_range<V> &&
                      common_range<InnerRng>)
            return iterator<use_const>{*this, ranges::end(base_)};
        else
            return sentinel<use_const>{*this};
    }
    constexpr auto end() const
        requires forward_range<const V> && forward_range<const Pattern> && is_reference_v<range_reference_t<const V>> &&
                 input_range<range_reference_t<const V>>
    {
        if constexpr (forward_range<range_reference_t<const V>> && common_range<const V> &&
                      common_range<range_reference_t<const V>>)
            return iterator<true>{*this, ranges::end(base_)};
        else
            return sentinel<true>{*this};
    }
};
template <typename R, typename P> join_with_view(R &&, P &&) -> join_with_view<views::all_t<R>, views::all_t<P>>;
template <input_range R>
join_with_view(R &&, range_value_t<range_reference_t<R>>)
    -> join_with_view<views::all_t<R>, single_view<range_value_t<range_reference_t<R>>>>;
} // namespace ranges

namespace __etl {
struct views_join : ranges::range_adaptor_closure<views_join> {
    template <ranges::viewable_range R>
        requires requires { typename ranges::join_view<ranges::views::all_t<R>>; }
    constexpr auto operator()(R &&r) const {
        return ranges::join_view<ranges::views::all_t<R>>{ranges::views::all(std::forward<R>(r))};
    }
};
struct views_join_with {
    template <typename R, typename P>
        requires requires { ranges::join_with_view(std::declval<R>(), std::declval<P>()); }
    constexpr auto operator()(R &&r, P &&pattern) const {
        return ranges::join_with_view(std::forward<R>(r), std::forward<P>(pattern));
    }
    template <typename P>
        requires pipe::bindable<P>
    constexpr auto operator()(P &&pattern) const {
        return pipe::bind_adaptor(*this, std::forward<P>(pattern));
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_join join{};
inline constexpr __etl::views_join_with join_with{};
} // namespace ranges::views

} // namespace std
