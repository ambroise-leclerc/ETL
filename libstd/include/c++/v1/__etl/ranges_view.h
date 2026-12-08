#pragma once

// Views: view concepts, view_interface, subrange and dangling ([range.view], [view.interface], [range.subrange],
// [range.dangling])

#include "../utility"
#include "harden.h"
#include "iterator_counted.h"
#include "iterator_operations.h"
#include "pointer.h"
#include "ranges_access.h"

namespace std {

namespace ranges {
struct view_base {};

template <typename D>
    requires is_class_v<D> && same_as<D, remove_cv_t<D>>
class view_interface;
} // namespace ranges

namespace __etl {
// Deduction succeeds only with exactly one view_interface base
template <typename D> void view_interface_base(const ranges::view_interface<D> *);
template <typename T>
concept derived_from_view_interface = requires(T *p) { __etl::view_interface_base(p); };
template <typename T> inline constexpr bool is_initializer_list = false;
template <typename E> inline constexpr bool is_initializer_list<initializer_list<E>> = true;
} // namespace __etl

namespace ranges {
template <typename T> inline constexpr bool enable_view = derived_from<T, view_base> || __etl::derived_from_view_interface<T>;

template <typename T>
concept view = range<T> && movable<T> && enable_view<T>;

template <typename T>
concept viewable_range =
    range<T> && ((view<remove_cvref_t<T>> && constructible_from<remove_cvref_t<T>, T>) ||
                 (!view<remove_cvref_t<T>> && (is_lvalue_reference_v<T> || (movable<remove_reference_t<T>> &&
                                                                            !__etl::is_initializer_list<remove_cvref_t<T>>))));

// [view.interface]
template <typename D>
    requires is_class_v<D> && same_as<D, remove_cv_t<D>>
class view_interface {
    constexpr D &derived() noexcept { return static_cast<D &>(*this); }
    constexpr const D &derived() const noexcept { return static_cast<const D &>(*this); }

public:
    constexpr bool empty()
        requires sized_range<D> || forward_range<D>
    {
        if constexpr (sized_range<D>) {
            return ranges::size(derived()) == 0;
        } else {
            return ranges::begin(derived()) == ranges::end(derived());
        }
    }
    constexpr bool empty() const
        requires sized_range<const D> || forward_range<const D>
    {
        if constexpr (sized_range<const D>) {
            return ranges::size(derived()) == 0;
        } else {
            return ranges::begin(derived()) == ranges::end(derived());
        }
    }

    constexpr auto cbegin()
        requires input_range<D>
    {
        return ranges::cbegin(derived());
    }
    constexpr auto cbegin() const
        requires input_range<const D>
    {
        return ranges::cbegin(derived());
    }
    constexpr auto cend()
        requires input_range<D>
    {
        return ranges::cend(derived());
    }
    constexpr auto cend() const
        requires input_range<const D>
    {
        return ranges::cend(derived());
    }

    constexpr explicit operator bool()
        requires requires(D &d) { ranges::empty(d); }
    {
        return !ranges::empty(derived());
    }
    constexpr explicit operator bool() const
        requires requires(const D &d) { ranges::empty(d); }
    {
        return !ranges::empty(derived());
    }

    constexpr auto data()
        requires contiguous_iterator<iterator_t<D>>
    {
        return std::to_address(ranges::begin(derived()));
    }
    constexpr auto data() const
        requires range<const D> && contiguous_iterator<iterator_t<const D>>
    {
        return std::to_address(ranges::begin(derived()));
    }

    constexpr auto size()
        requires forward_range<D> && sized_sentinel_for<sentinel_t<D>, iterator_t<D>>
    {
        const auto n = ranges::end(derived()) - ranges::begin(derived());
        return static_cast<make_unsigned_t<remove_const_t<decltype(n)>>>(n);
    }
    constexpr auto size() const
        requires forward_range<const D> && sized_sentinel_for<sentinel_t<const D>, iterator_t<const D>>
    {
        const auto n = ranges::end(derived()) - ranges::begin(derived());
        return static_cast<make_unsigned_t<remove_const_t<decltype(n)>>>(n);
    }

    constexpr decltype(auto) front()
        requires forward_range<D>
    {
        __ETL_HARDEN(!derived().empty());
        return *ranges::begin(derived());
    }
    constexpr decltype(auto) front() const
        requires forward_range<const D>
    {
        __ETL_HARDEN(!derived().empty());
        return *ranges::begin(derived());
    }
    constexpr decltype(auto) back()
        requires bidirectional_range<D> && common_range<D>
    {
        __ETL_HARDEN(!derived().empty());
        return *ranges::prev(ranges::end(derived()));
    }
    constexpr decltype(auto) back() const
        requires bidirectional_range<const D> && common_range<const D>
    {
        __ETL_HARDEN(!derived().empty());
        return *ranges::prev(ranges::end(derived()));
    }

    template <random_access_range R = D> constexpr decltype(auto) operator[](range_difference_t<R> n) {
        return ranges::begin(derived())[n];
    }
    template <random_access_range R = const D> constexpr decltype(auto) operator[](range_difference_t<R> n) const {
        return ranges::begin(derived())[n];
    }
};

// [range.subrange]
enum class subrange_kind : bool { unsized, sized };
} // namespace ranges

namespace __etl {
template <typename From, typename To>
concept uses_nonqualification_pointer_conversion =
    is_pointer_v<From> && is_pointer_v<To> && !convertible_to<remove_pointer_t<From> (*)[], remove_pointer_t<To> (*)[]>;
template <typename From, typename To>
concept convertible_to_non_slicing =
    convertible_to<From, To> && !uses_nonqualification_pointer_conversion<decay_t<From>, decay_t<To>>;

template <typename T, typename U, typename V>
concept pair_like_convertible_from =
    !ranges::range<T> && !is_reference_v<T> && pair_like<T> && constructible_from<T, U, V> &&
    convertible_to_non_slicing<U, tuple_element_t<0, T>> && convertible_to<V, tuple_element_t<1, T>>;

template <typename T, typename U>
concept different_from = !same_as<remove_cvref_t<T>, remove_cvref_t<U>>;
} // namespace __etl

namespace ranges {
template <input_or_output_iterator I, sentinel_for<I> S = I,
          subrange_kind K = sized_sentinel_for<S, I> ? subrange_kind::sized : subrange_kind::unsized>
    requires(K == subrange_kind::sized || !sized_sentinel_for<S, I>)
class subrange : public view_interface<subrange<I, S, K>> {
    static constexpr bool store_size = K == subrange_kind::sized && !sized_sentinel_for<S, I>;
    using size_type = make_unsigned_t<iter_difference_t<I>>;
    struct no_size {};
    struct bounds_tag {};
    using stored_size = conditional_t<store_size, size_type, no_size>;

    I first = I();
    S last = S();
    [[no_unique_address]] stored_size count{};

    // A single pass range may only know its size before begin(): the size is read first
    template <typename R> static constexpr stored_size size_of([[maybe_unused]] R &r) {
        if constexpr (store_size)
            return static_cast<size_type>(ranges::size(r));
        else
            return {};
    }
    template <typename R>
    constexpr subrange(bounds_tag, R &r, stored_size n) : first(ranges::begin(r)), last(ranges::end(r)), count(n) {}

public:
    subrange()
        requires default_initializable<I>
    = default;

    constexpr subrange(__etl::convertible_to_non_slicing<I> auto i, S s)
        requires(!store_size)
        : first(std::move(i)), last(std::move(s)) {}

    constexpr subrange(__etl::convertible_to_non_slicing<I> auto i, S s, size_type n)
        requires(K == subrange_kind::sized)
        : first(std::move(i)), last(std::move(s)) {
        if constexpr (store_size)
            count = n;
        else
            static_cast<void>(n);
    }

    template <__etl::different_from<subrange> R>
        requires borrowed_range<R> && __etl::convertible_to_non_slicing<iterator_t<R>, I> && convertible_to<sentinel_t<R>, S> &&
                 (!store_size || sized_range<R>)
    constexpr subrange(R &&r) : subrange(bounds_tag{}, r, size_of(r)) {}

    template <borrowed_range R>
        requires __etl::convertible_to_non_slicing<iterator_t<R>, I> && convertible_to<sentinel_t<R>, S> &&
                 (K == subrange_kind::sized)
    constexpr subrange(R &&r, size_type n) : subrange(ranges::begin(r), ranges::end(r), n) {}

    template <__etl::different_from<subrange> PairLike>
        requires __etl::pair_like_convertible_from<PairLike, const I &, const S &>
    constexpr operator PairLike() const {
        return PairLike(first, last);
    }

    constexpr I begin() const
        requires copyable<I>
    {
        return first;
    }
    [[nodiscard]] constexpr I begin()
        requires(!copyable<I>)
    {
        return std::move(first);
    }
    constexpr S end() const { return last; }

    constexpr bool empty() const { return first == last; }

    constexpr size_type size() const
        requires(K == subrange_kind::sized)
    {
        if constexpr (store_size) {
            return count;
        } else {
            return static_cast<size_type>(last - first);
        }
    }

    [[nodiscard]] constexpr subrange next(iter_difference_t<I> n = 1) const &
        requires forward_iterator<I>
    {
        auto tmp = *this;
        tmp.advance(n);
        return tmp;
    }
    [[nodiscard]] constexpr subrange next(iter_difference_t<I> n = 1) && {
        advance(n);
        return std::move(*this);
    }
    [[nodiscard]] constexpr subrange prev(iter_difference_t<I> n = 1) const
        requires bidirectional_iterator<I>
    {
        auto tmp = *this;
        tmp.advance(-n);
        return tmp;
    }
    constexpr subrange &advance(iter_difference_t<I> n) {
        if constexpr (bidirectional_iterator<I>) {
            if (n < 0) {
                ranges::advance(first, n);
                if constexpr (store_size)
                    count += static_cast<size_type>(-n);
                return *this;
            }
        }
        const auto remaining = n - ranges::advance(first, n, last);
        if constexpr (store_size)
            count -= static_cast<size_type>(remaining);
        else
            static_cast<void>(remaining);
        return *this;
    }
};

template <input_or_output_iterator I, sentinel_for<I> S> subrange(I, S) -> subrange<I, S>;
template <input_or_output_iterator I, sentinel_for<I> S>
subrange(I, S, make_unsigned_t<iter_difference_t<I>>) -> subrange<I, S, subrange_kind::sized>;
template <borrowed_range R>
subrange(R &&) -> subrange<iterator_t<R>, sentinel_t<R>,
                           (sized_range<R> || sized_sentinel_for<sentinel_t<R>, iterator_t<R>>) ? subrange_kind::sized
                                                                                                : subrange_kind::unsized>;
template <borrowed_range R>
subrange(R &&, make_unsigned_t<range_difference_t<R>>) -> subrange<iterator_t<R>, sentinel_t<R>, subrange_kind::sized>;

template <typename I, typename S, subrange_kind K> inline constexpr bool enable_borrowed_range<subrange<I, S, K>> = true;

template <size_t N, typename I, typename S, subrange_kind K>
    requires((N == 0 && copyable<I>) || N == 1)
constexpr auto get(const subrange<I, S, K> &r) {
    if constexpr (N == 0)
        return r.begin();
    else
        return r.end();
}
template <size_t N, typename I, typename S, subrange_kind K>
    requires(N < 2)
constexpr auto get(subrange<I, S, K> &&r) {
    if constexpr (N == 0)
        return r.begin();
    else
        return r.end();
}

// [range.dangling]
struct dangling {
    constexpr dangling() noexcept = default;
    constexpr dangling(auto &&...) noexcept {}
};
template <range R> using borrowed_iterator_t = conditional_t<borrowed_range<R>, iterator_t<R>, dangling>;
template <range R> using borrowed_subrange_t = conditional_t<borrowed_range<R>, subrange<iterator_t<R>>, dangling>;
} // namespace ranges

using ranges::get;

template <typename I, typename S, ranges::subrange_kind K>
struct tuple_size<ranges::subrange<I, S, K>> : integral_constant<size_t, 2> {};
template <typename I, typename S, ranges::subrange_kind K> struct tuple_element<0, ranges::subrange<I, S, K>> {
    using type = I;
};
template <typename I, typename S, ranges::subrange_kind K> struct tuple_element<1, ranges::subrange<I, S, K>> {
    using type = S;
};
template <typename I, typename S, ranges::subrange_kind K> struct tuple_element<0, const ranges::subrange<I, S, K>> {
    using type = I;
};
template <typename I, typename S, ranges::subrange_kind K> struct tuple_element<1, const ranges::subrange<I, S, K>> {
    using type = S;
};

namespace __etl {
template <typename I, typename S, ranges::subrange_kind K>
inline constexpr bool tuple_like_template<ranges::subrange<I, S, K>> = true;
template <typename I, typename S, ranges::subrange_kind K> inline constexpr bool is_subrange<ranges::subrange<I, S, K>> = true;
} // namespace __etl

} // namespace std
