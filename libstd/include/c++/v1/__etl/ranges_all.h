#pragma once

// views::all, ref_view, owning_view and views::counted ([range.all], [range.ref.view], [range.owning.view], [range.counted])

#include "ranges_adaptor.h"

namespace std {

namespace __etl {
template <typename R> void ref_view_source(R &);
template <typename R> void ref_view_source(R &&) = delete;
} // namespace __etl

namespace ranges {
template <range R>
    requires is_object_v<R>
class ref_view : public view_interface<ref_view<R>> {
    R *r;

public:
    template <__etl::different_from<ref_view> T>
        requires convertible_to<T, R &> && requires { __etl::ref_view_source<R>(std::declval<T>()); }
    constexpr ref_view(T &&t) : r(__builtin_addressof(static_cast<R &>(std::forward<T>(t)))) {}

    constexpr R &base() const { return *r; }
    constexpr iterator_t<R> begin() const { return ranges::begin(*r); }
    constexpr sentinel_t<R> end() const { return ranges::end(*r); }
    constexpr bool empty() const
        requires requires { ranges::empty(std::declval<R &>()); }
    {
        return ranges::empty(*r);
    }
    constexpr auto size() const
        requires sized_range<R>
    {
        return ranges::size(*r);
    }
    constexpr auto data() const
        requires contiguous_range<R>
    {
        return ranges::data(*r);
    }
};
template <typename R> ref_view(R &) -> ref_view<R>;
template <typename T> inline constexpr bool enable_borrowed_range<ref_view<T>> = true;

template <range R>
    requires movable<R> && (!__etl::is_initializer_list<remove_cvref_t<R>>)
class owning_view : public view_interface<owning_view<R>> {
    R r = R();

public:
    owning_view()
        requires default_initializable<R>
    = default;
    constexpr owning_view(R &&t) : r(std::move(t)) {}
    owning_view(owning_view &&) = default;
    owning_view &operator=(owning_view &&) = default;

    constexpr R &base() & noexcept { return r; }
    constexpr const R &base() const & noexcept { return r; }
    constexpr R &&base() && noexcept { return std::move(r); }
    constexpr const R &&base() const && noexcept { return std::move(r); }

    constexpr iterator_t<R> begin() { return ranges::begin(r); }
    constexpr sentinel_t<R> end() { return ranges::end(r); }
    constexpr auto begin() const
        requires range<const R>
    {
        return ranges::begin(r);
    }
    constexpr auto end() const
        requires range<const R>
    {
        return ranges::end(r);
    }
    constexpr bool empty()
        requires requires { ranges::empty(std::declval<R &>()); }
    {
        return ranges::empty(r);
    }
    constexpr bool empty() const
        requires requires { ranges::empty(std::declval<const R &>()); }
    {
        return ranges::empty(r);
    }
    constexpr auto size()
        requires sized_range<R>
    {
        return ranges::size(r);
    }
    constexpr auto size() const
        requires sized_range<const R>
    {
        return ranges::size(r);
    }
    constexpr auto data()
        requires contiguous_range<R>
    {
        return ranges::data(r);
    }
    constexpr auto data() const
        requires contiguous_range<const R>
    {
        return ranges::data(r);
    }
};
template <typename T> inline constexpr bool enable_borrowed_range<owning_view<T>> = enable_borrowed_range<T>;
} // namespace ranges

namespace __etl {
struct views_all : ranges::range_adaptor_closure<views_all> {
    template <ranges::viewable_range R> [[nodiscard]] constexpr auto operator()(R &&r) const noexcept(nothrow<R>()) {
        if constexpr (ranges::view<decay_t<R>>) {
            return __etl::decay_copy(std::forward<R>(r));
        } else if constexpr (requires { ranges::ref_view{std::declval<R>()}; }) {
            return ranges::ref_view{std::forward<R>(r)};
        } else {
            return ranges::owning_view{std::forward<R>(r)};
        }
    }

private:
    template <typename R> static consteval bool nothrow() {
        if constexpr (ranges::view<decay_t<R>>) {
            return noexcept(__etl::decay_copy(std::declval<R>()));
        } else if constexpr (requires { ranges::ref_view{std::declval<R>()}; }) {
            return true;
        } else {
            return noexcept(ranges::owning_view{std::declval<R>()});
        }
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_all all{};
template <viewable_range R> using all_t = decltype(all(std::declval<R>()));
} // namespace ranges::views

namespace __etl {
struct views_counted {
    template <typename I, typename T = decay_t<I>>
        requires input_or_output_iterator<T> && constructible_from<T, I>
    [[nodiscard]] constexpr auto operator()(I &&i, type_identity_t<iter_difference_t<T>> n) const {
        if constexpr (contiguous_iterator<T>) {
            // N4950 gives a span here, which libstd does not provide: a subrange of pointers over the same elements
            auto *const first = std::to_address(i);
            return ranges::subrange(first, first + n);
        } else if constexpr (random_access_iterator<T>) {
            T first(std::forward<I>(i));
            T last = first + n;
            return ranges::subrange(std::move(first), std::move(last));
        } else {
            return ranges::subrange(counted_iterator<T>(std::forward<I>(i), n), default_sentinel);
        }
    }
};
} // namespace __etl

namespace ranges::views {
inline constexpr __etl::views_counted counted{};
} // namespace ranges::views

} // namespace std
