#pragma once

// chunk, slide and chunk_by ([range.chunk], [range.slide], [range.chunk.by])

#include "ranges_zip.h"

namespace std {

// The specialization for forward ranges must subsume the constraint of the primary template. Both are atomic
// constraints: ordering them by the expanded concepts takes GCC 13 and Clang minutes.
namespace __etl {
template <typename V> inline constexpr bool chunkable = ranges::view<V> && ranges::input_range<V>;
template <typename V> inline constexpr bool chunkable_forward = ranges::forward_range<V>;
template <typename V>
concept chunk_input = chunkable<V>;
template <typename V>
concept chunk_forward = chunk_input<V> && chunkable_forward<V>;
} // namespace __etl

namespace ranges {

// [range.chunk.view.input]
template <typename V>
    requires __etl::chunk_input<V>
class chunk_view : public view_interface<chunk_view<V>> {
    V base_;
    range_difference_t<V> n_;
    range_difference_t<V> remainder_ = 0;
    __etl::view_cache<iterator_t<V>> current_;

    class inner_iterator;
    class outer_iterator {
        chunk_view *parent;

        friend class chunk_view;
        constexpr explicit outer_iterator(chunk_view &p) : parent(__builtin_addressof(p)) {}

    public:
        using iterator_concept = input_iterator_tag;
        using difference_type = range_difference_t<V>;

        struct value_type : view_interface<value_type> {
        private:
            chunk_view *parent;

            friend class outer_iterator;
            constexpr explicit value_type(chunk_view &p) : parent(__builtin_addressof(p)) {}

        public:
            constexpr inner_iterator begin() const noexcept { return inner_iterator{*parent}; }
            constexpr default_sentinel_t end() const noexcept { return default_sentinel; }
            constexpr auto size() const
                requires sized_sentinel_for<sentinel_t<V>, iterator_t<V>>
            {
                return __etl::to_unsigned_like(
                    __etl::range_min<difference_type>(parent->remainder_, ranges::end(parent->base_) - *parent->current_));
            }
        };

        outer_iterator(outer_iterator &&) = default;
        outer_iterator &operator=(outer_iterator &&) = default;

        constexpr value_type operator*() const { return value_type{*parent}; }
        constexpr outer_iterator &operator++() {
            ranges::advance(*parent->current_, parent->remainder_, ranges::end(parent->base_));
            parent->remainder_ = parent->n_;
            return *this;
        }
        constexpr void operator++(int) { ++*this; }

        friend constexpr bool operator==(const outer_iterator &x, default_sentinel_t) { return x.done(); }
        friend constexpr difference_type operator-(default_sentinel_t, const outer_iterator &x)
            requires sized_sentinel_for<sentinel_t<V>, iterator_t<V>>
        {
            return x.left();
        }
        friend constexpr difference_type operator-(const outer_iterator &x, default_sentinel_t)
            requires sized_sentinel_for<sentinel_t<V>, iterator_t<V>>
        {
            return -x.left();
        }

    private:
        constexpr bool done() const { return *parent->current_ == ranges::end(parent->base_) && parent->remainder_ != 0; }
        constexpr difference_type left() const {
            const difference_type distance = ranges::end(parent->base_) - *parent->current_;
            if (distance < parent->remainder_)
                return distance == 0 ? 0 : 1;
            return __etl::div_ceil(static_cast<difference_type>(distance - parent->remainder_), parent->n_) + 1;
        }
    };

    class inner_iterator {
        chunk_view *parent;

        friend class outer_iterator;
        constexpr explicit inner_iterator(chunk_view &p) noexcept : parent(__builtin_addressof(p)) {}

    public:
        using iterator_concept = input_iterator_tag;
        using difference_type = range_difference_t<V>;
        using value_type = range_value_t<V>;

        inner_iterator(inner_iterator &&) = default;
        inner_iterator &operator=(inner_iterator &&) = default;

        constexpr const iterator_t<V> &base() const & { return *parent->current_; }
        constexpr range_reference_t<V> operator*() const { return **parent->current_; }
        constexpr inner_iterator &operator++() {
            ++*parent->current_;
            if (*parent->current_ == ranges::end(parent->base_))
                parent->remainder_ = 0;
            else
                --parent->remainder_;
            return *this;
        }
        constexpr void operator++(int) { ++*this; }

        friend constexpr bool operator==(const inner_iterator &x, default_sentinel_t) { return x.parent->remainder_ == 0; }
        friend constexpr difference_type operator-(default_sentinel_t, const inner_iterator &x)
            requires sized_sentinel_for<sentinel_t<V>, iterator_t<V>>
        {
            return x.left();
        }
        friend constexpr difference_type operator-(const inner_iterator &x, default_sentinel_t)
            requires sized_sentinel_for<sentinel_t<V>, iterator_t<V>>
        {
            return -x.left();
        }
        friend constexpr range_rvalue_reference_t<V>
        iter_move(const inner_iterator &i) noexcept(noexcept(ranges::iter_move(*i.parent->current_))) {
            return ranges::iter_move(*i.parent->current_);
        }
        friend constexpr void
        iter_swap(const inner_iterator &x,
                  const inner_iterator &y) noexcept(noexcept(ranges::iter_swap(*x.parent->current_, *y.parent->current_)))
            requires indirectly_swappable<iterator_t<V>>
        {
            ranges::iter_swap(*x.parent->current_, *y.parent->current_);
        }

    private:
        constexpr difference_type left() const {
            return __etl::range_min<difference_type>(parent->remainder_, ranges::end(parent->base_) - *parent->current_);
        }
    };

public:
    constexpr explicit chunk_view(V base, range_difference_t<V> n) : base_(std::move(base)), n_(n) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr outer_iterator begin() {
        current_.emplace_from([this] { return ranges::begin(base_); });
        remainder_ = n_;
        return outer_iterator{*this};
    }
    constexpr default_sentinel_t end() const noexcept { return default_sentinel; }
    constexpr auto size()
        requires sized_range<V>
    {
        return __etl::to_unsigned_like(__etl::div_ceil(static_cast<range_difference_t<V>>(ranges::distance(base_)), n_));
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return __etl::to_unsigned_like(__etl::div_ceil(static_cast<range_difference_t<V>>(ranges::distance(base_)), n_));
    }
};

// [range.chunk.view.fwd]
template <typename V>
    requires __etl::chunk_forward<V>
class chunk_view<V> : public view_interface<chunk_view<V>> {
    V base_;
    range_difference_t<V> n_;

    template <bool Const> class iterator {
        using Parent = __etl::maybe_const<Const, chunk_view>;
        using Base = __etl::maybe_const<Const, V>;

        iterator_t<Base> current = iterator_t<Base>();
        sentinel_t<Base> end_ = sentinel_t<Base>();
        range_difference_t<Base> n_ = 0;
        range_difference_t<Base> missing_ = 0;

        template <bool> friend class iterator;
        friend class chunk_view;
        constexpr iterator(Parent *p, iterator_t<Base> c, range_difference_t<Base> missing = 0)
            : current(std::move(c)), end_(ranges::end(p->base_)), n_(p->n_), missing_(missing) {}

    public:
        using iterator_category = input_iterator_tag;
        using iterator_concept = __etl::base_concept<Base>;
        using value_type = decltype(views::take(subrange(std::declval<iterator_t<Base>>(), std::declval<sentinel_t<Base>>()),
                                                std::declval<range_difference_t<Base>>()));
        using difference_type = range_difference_t<Base>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>> && convertible_to<sentinel_t<V>, sentinel_t<Base>>
            : current(std::move(i.current)), end_(std::move(i.end_)), n_(i.n_), missing_(i.missing_) {}

        constexpr iterator_t<Base> base() const { return current; }
        constexpr value_type operator*() const { return views::take(subrange(current, end_), n_); }
        constexpr iterator &operator++() {
            missing_ = ranges::advance(current, n_, end_);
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
            ranges::advance(current, missing_ - n_);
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
        constexpr iterator &operator+=(difference_type x)
            requires random_access_range<Base>
        {
            if (x > 0) {
                ranges::advance(current, n_ * (x - 1));
                missing_ = ranges::advance(current, n_, end_);
            } else if (x < 0) {
                ranges::advance(current, n_ * x + missing_);
                missing_ = 0;
            }
            return *this;
        }
        constexpr iterator &operator-=(difference_type x)
            requires random_access_range<Base>
        {
            return *this += -x;
        }
        constexpr value_type operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return *(*this + n);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y) { return x.current == y.current; }
        friend constexpr bool operator==(const iterator &x, default_sentinel_t) { return x.current == x.end_; }
        friend constexpr bool operator<(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.current < y.current;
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
            return (x.current - y.current + x.missing_ - y.missing_) / x.n_;
        }
        friend constexpr difference_type operator-(default_sentinel_t, const iterator &x)
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<Base>>
        {
            return __etl::div_ceil(static_cast<difference_type>(x.end_ - x.current), x.n_);
        }
        friend constexpr difference_type operator-(const iterator &x, default_sentinel_t y)
            requires sized_sentinel_for<sentinel_t<Base>, iterator_t<Base>>
        {
            return -(y - x);
        }
    };

    template <typename Self> static constexpr auto end_of(Self &self) {
        using Base = remove_reference_t<decltype((self.base_))>;
        constexpr bool Const = is_const_v<Base>;
        if constexpr (common_range<Base> && sized_range<Base>) {
            const range_difference_t<Base> size = ranges::distance(self.base_);
            const range_difference_t<Base> missing = (self.n_ - size % self.n_) % self.n_;
            return iterator<Const>(__builtin_addressof(self), ranges::end(self.base_), missing);
        } else if constexpr (common_range<Base> && !bidirectional_range<Base>) {
            return iterator<Const>(__builtin_addressof(self), ranges::end(self.base_));
        } else {
            return default_sentinel;
        }
    }

public:
    constexpr explicit chunk_view(V base, range_difference_t<V> n) : base_(std::move(base)), n_(n) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!__etl::simple_view<V>)
    {
        return iterator<false>(this, ranges::begin(base_));
    }
    constexpr auto begin() const
        requires forward_range<const V>
    {
        return iterator<true>(this, ranges::begin(base_));
    }
    constexpr auto end()
        requires(!__etl::simple_view<V>)
    {
        return end_of(*this);
    }
    constexpr auto end() const
        requires forward_range<const V>
    {
        return end_of(*this);
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return __etl::to_unsigned_like(__etl::div_ceil(static_cast<range_difference_t<V>>(ranges::distance(base_)), n_));
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return __etl::to_unsigned_like(__etl::div_ceil(static_cast<range_difference_t<V>>(ranges::distance(base_)), n_));
    }
};
template <typename R> chunk_view(R &&, range_difference_t<R>) -> chunk_view<views::all_t<R>>;
template <typename V> inline constexpr bool enable_borrowed_range<chunk_view<V>> = enable_borrowed_range<V> && forward_range<V>;
} // namespace ranges

// [range.slide]
namespace __etl {
template <typename V>
concept slide_caches_nothing = ranges::random_access_range<V> && ranges::sized_range<V>;
template <typename V>
concept slide_caches_last = !slide_caches_nothing<V> && ranges::bidirectional_range<V> && ranges::common_range<V>;
template <typename V>
concept slide_caches_first = !slide_caches_nothing<V> && !slide_caches_last<V>;

template <typename I, bool> struct slide_last_element {
    I last_element = I();
};
template <typename I> struct slide_last_element<I, false> {};
template <typename I, bool> struct optional_cache {
    struct type {};
};
template <typename I> struct optional_cache<I, true> {
    using type = view_cache<I>;
};
} // namespace __etl

namespace ranges {
template <forward_range V>
    requires view<V>
class slide_view : public view_interface<slide_view<V>> {
    V base_;
    range_difference_t<V> n_;
    [[no_unique_address]] typename __etl::optional_cache<iterator_t<V>, __etl::slide_caches_first<V>>::type begin_;
    [[no_unique_address]] typename __etl::optional_cache<iterator_t<V>, __etl::slide_caches_last<V>>::type end_;

    class sentinel;

    template <bool Const>
    class iterator : private __etl::slide_last_element<iterator_t<__etl::maybe_const<Const, V>>,
                                                       __etl::slide_caches_first<__etl::maybe_const<Const, V>>> {
        using Base = __etl::maybe_const<Const, V>;
        static constexpr bool caches_first = __etl::slide_caches_first<Base>;

        iterator_t<Base> current = iterator_t<Base>();
        range_difference_t<Base> n_ = 0;

        template <bool> friend class iterator;
        friend class slide_view;
        constexpr iterator(iterator_t<Base> c, range_difference_t<Base> n)
            requires(!caches_first)
            : current(std::move(c)), n_(n) {}
        constexpr iterator(iterator_t<Base> c, iterator_t<Base> last, range_difference_t<Base> n)
            requires caches_first
            : current(std::move(c)), n_(n) {
            this->last_element = std::move(last);
        }
        // The iterator whose position decides comparisons and distances
        constexpr const iterator_t<Base> &key() const {
            if constexpr (caches_first)
                return this->last_element;
            else
                return current;
        }

    public:
        using iterator_category = input_iterator_tag;
        using iterator_concept = __etl::base_concept<Base>;
        using value_type = decltype(views::counted(std::declval<iterator_t<Base>>(), std::declval<range_difference_t<Base>>()));
        using difference_type = range_difference_t<Base>;

        iterator() = default;
        constexpr iterator(iterator<!Const> i)
            requires Const && convertible_to<iterator_t<V>, iterator_t<Base>>
            : current(std::move(i.current)), n_(i.n_) {}

        constexpr auto operator*() const { return views::counted(current, n_); }
        constexpr iterator &operator++() {
            current = ranges::next(current);
            if constexpr (caches_first)
                this->last_element = ranges::next(this->last_element);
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
            current = ranges::prev(current);
            if constexpr (caches_first)
                this->last_element = ranges::prev(this->last_element);
            return *this;
        }
        constexpr iterator operator--(int)
            requires bidirectional_range<Base>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        constexpr iterator &operator+=(difference_type x)
            requires random_access_range<Base>
        {
            current += x;
            if constexpr (caches_first)
                this->last_element += x;
            return *this;
        }
        constexpr iterator &operator-=(difference_type x)
            requires random_access_range<Base>
        {
            current -= x;
            if constexpr (caches_first)
                this->last_element -= x;
            return *this;
        }
        constexpr auto operator[](difference_type n) const
            requires random_access_range<Base>
        {
            return views::counted(current + n, n_);
        }

        friend constexpr bool operator==(const iterator &x, const iterator &y) { return x.key() == y.key(); }
        friend constexpr bool operator<(const iterator &x, const iterator &y)
            requires __etl::range_random_access<Base>
        {
            return x.current < y.current;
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
            return x.key() - y.key();
        }
        // Reserved name, for the sentinel
        constexpr const iterator_t<Base> &__key() const { return key(); }
    };

    class sentinel {
        sentinel_t<V> end_ = sentinel_t<V>();

        friend class slide_view;
        constexpr explicit sentinel(sentinel_t<V> e) : end_(e) {}

    public:
        sentinel() = default;
        friend constexpr bool operator==(const iterator<false> &x, const sentinel &y) { return x.__key() == y.end_; }
        friend constexpr range_difference_t<V> operator-(const iterator<false> &x, const sentinel &y)
            requires sized_sentinel_for<sentinel_t<V>, iterator_t<V>>
        {
            return x.__key() - y.end_;
        }
        friend constexpr range_difference_t<V> operator-(const sentinel &y, const iterator<false> &x)
            requires sized_sentinel_for<sentinel_t<V>, iterator_t<V>>
        {
            return y.end_ - x.__key();
        }
    };

    template <typename Self> static constexpr auto size_of(Self &self) {
        auto size = ranges::distance(self.base_) - self.n_ + 1;
        if (size < 0)
            size = 0;
        return __etl::to_unsigned_like(size);
    }

public:
    constexpr explicit slide_view(V base, range_difference_t<V> n) : base_(std::move(base)), n_(n) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }

    constexpr auto begin()
        requires(!(__etl::simple_view<V> && __etl::slide_caches_nothing<const V>))
    {
        if constexpr (__etl::slide_caches_first<V>) {
            if (!begin_)
                begin_.emplace_from([this] { return ranges::next(ranges::begin(base_), n_ - 1, ranges::end(base_)); });
            return iterator<false>(ranges::begin(base_), *begin_, n_);
        } else {
            return iterator<false>(ranges::begin(base_), n_);
        }
    }
    constexpr auto begin() const
        requires __etl::slide_caches_nothing<const V>
    {
        return iterator<true>(ranges::begin(base_), n_);
    }
    constexpr auto end()
        requires(!(__etl::simple_view<V> && __etl::slide_caches_nothing<const V>))
    {
        if constexpr (__etl::slide_caches_nothing<V>) {
            return iterator<false>(ranges::begin(base_) + static_cast<range_difference_t<V>>(size()), n_);
        } else if constexpr (__etl::slide_caches_last<V>) {
            if (!end_)
                end_.emplace_from([this] { return ranges::prev(ranges::end(base_), n_ - 1, ranges::begin(base_)); });
            return iterator<false>(*end_, n_);
        } else if constexpr (common_range<V>) {
            return iterator<false>(ranges::end(base_), ranges::end(base_), n_);
        } else {
            return sentinel(ranges::end(base_));
        }
    }
    constexpr auto end() const
        requires __etl::slide_caches_nothing<const V>
    {
        return begin() + static_cast<range_difference_t<const V>>(size());
    }
    constexpr auto size()
        requires sized_range<V>
    {
        return size_of(*this);
    }
    constexpr auto size() const
        requires sized_range<const V>
    {
        return size_of(*this);
    }
};
template <typename R> slide_view(R &&, range_difference_t<R>) -> slide_view<views::all_t<R>>;
template <typename V> inline constexpr bool enable_borrowed_range<slide_view<V>> = enable_borrowed_range<V>;

// [range.chunk.by]
template <forward_range V, indirect_binary_predicate<iterator_t<V>, iterator_t<V>> Pred>
    requires view<V> && is_object_v<Pred>
class chunk_by_view : public view_interface<chunk_by_view<V, Pred>> {
    V base_ = V();
    __etl::movable_box<Pred> pred_;
    __etl::view_cache<iterator_t<V>> begin_;

    // The first element which does not belong to the chunk starting at current
    constexpr iterator_t<V> find_next(iterator_t<V> current) {
        auto last = ranges::end(base_);
        if (current == last)
            return current;
        auto next = current;
        ++next;
        for (; next != last; ++current, static_cast<void>(++next))
            if (!bool(std::invoke(*pred_, *current, *next)))
                break;
        return next;
    }
    // The first element of the chunk ending before next
    constexpr iterator_t<V> find_prev(iterator_t<V> next)
        requires bidirectional_range<V>
    {
        auto first = ranges::begin(base_);
        --next;
        while (next != first) {
            auto previous = next;
            --previous;
            if (!bool(std::invoke(*pred_, *previous, *next)))
                break;
            next = previous;
        }
        return next;
    }

    class iterator {
        chunk_by_view *parent = nullptr;
        iterator_t<V> current = iterator_t<V>();
        iterator_t<V> next = iterator_t<V>();

        friend class chunk_by_view;
        constexpr iterator(chunk_by_view &p, iterator_t<V> c, iterator_t<V> n)
            : parent(__builtin_addressof(p)), current(std::move(c)), next(std::move(n)) {}

    public:
        using value_type = subrange<iterator_t<V>>;
        using difference_type = range_difference_t<V>;
        using iterator_category = input_iterator_tag;
        using iterator_concept = conditional_t<bidirectional_range<V>, bidirectional_iterator_tag, forward_iterator_tag>;

        iterator() = default;

        constexpr value_type operator*() const { return subrange(current, next); }
        constexpr iterator &operator++() {
            current = next;
            next = parent->find_next(current);
            return *this;
        }
        constexpr iterator operator++(int) {
            auto tmp = *this;
            ++*this;
            return tmp;
        }
        constexpr iterator &operator--()
            requires bidirectional_range<V>
        {
            next = current;
            current = parent->find_prev(next);
            return *this;
        }
        constexpr iterator operator--(int)
            requires bidirectional_range<V>
        {
            auto tmp = *this;
            --*this;
            return tmp;
        }
        friend constexpr bool operator==(const iterator &x, const iterator &y) { return x.current == y.current; }
        friend constexpr bool operator==(const iterator &x, default_sentinel_t) { return x.current == x.next; }
    };

public:
    chunk_by_view()
        requires default_initializable<V> && default_initializable<Pred>
    = default;
    constexpr explicit chunk_by_view(V base, Pred pred) : base_(std::move(base)), pred_(std::move(pred)) {}

    constexpr V base() const &
        requires copy_constructible<V>
    {
        return base_;
    }
    constexpr V base() && { return std::move(base_); }
    constexpr const Pred &pred() const { return *pred_; }

    constexpr iterator begin() {
        if (!begin_)
            begin_.emplace_from([this] { return find_next(ranges::begin(base_)); });
        return iterator(*this, ranges::begin(base_), *begin_);
    }
    constexpr auto end() {
        if constexpr (common_range<V>)
            return iterator(*this, ranges::end(base_), ranges::end(base_));
        else
            return default_sentinel;
    }
};
template <typename R, typename Pred> chunk_by_view(R &&, Pred) -> chunk_by_view<views::all_t<R>, Pred>;
} // namespace ranges

namespace __etl {
struct make_chunk {
    template <typename R, typename N>
        requires chunkable<ranges::views::all_t<R>>
    static constexpr auto make(R &&r, N &&n)
        -> decltype(ranges::chunk_view<ranges::views::all_t<R>>(std::declval<ranges::views::all_t<R>>(), std::declval<N>())) {
        return ranges::chunk_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)), std::forward<N>(n));
    }
};
struct make_slide {
    template <typename R, typename N>
        requires ranges::forward_range<R>
    static constexpr auto make(R &&r, N &&n)
        -> decltype(ranges::slide_view<ranges::views::all_t<R>>(std::declval<ranges::views::all_t<R>>(), std::declval<N>())) {
        return ranges::slide_view<ranges::views::all_t<R>>(ranges::views::all(std::forward<R>(r)), std::forward<N>(n));
    }
};
// The adaptors taking a view and a count
template <typename Make> struct views_counted_adaptor {
    template <ranges::viewable_range R, typename N>
        requires requires { Make::make(std::declval<R>(), std::declval<N>()); }
    constexpr auto operator()(R &&r, N &&n) const {
        return Make::make(std::forward<R>(r), std::forward<N>(n));
    }
    template <typename N>
        requires pipe::bindable<N>
    constexpr auto operator()(N &&n) const {
        return pipe::bind_adaptor(*this, std::forward<N>(n));
    }
};
struct views_chunk_by {
    template <typename R, typename Pred>
        requires requires { ranges::chunk_by_view(std::declval<R>(), std::declval<Pred>()); }
    constexpr auto operator()(R &&r, Pred &&pred) const {
        return ranges::chunk_by_view(std::forward<R>(r), std::forward<Pred>(pred));
    }
    template <typename Pred>
        requires pipe::bindable<Pred>
    constexpr auto operator()(Pred &&pred) const {
        return pipe::bind_adaptor(*this, std::forward<Pred>(pred));
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_counted_adaptor<__etl::make_chunk> chunk{};
inline constexpr __etl::views_counted_adaptor<__etl::make_slide> slide{};
inline constexpr __etl::views_chunk_by chunk_by{};
} // namespace ranges::views

} // namespace std
