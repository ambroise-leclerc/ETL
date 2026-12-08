#pragma once

// Range adaptor closures and the exposition-only helpers of the views ([range.adaptor.object], [range.move.wrap],
// [range.nonprop.cache])

#include "../concepts"
#include "../functional"
#include "../utility"
#include "algorithm_core.h"
#include "construct.h"
#include "ranges_view.h"

namespace std {

namespace __etl::pipe {
struct tag {};
} // namespace __etl::pipe

namespace ranges {
template <typename D>
    requires is_class_v<D> && same_as<D, remove_cv_t<D>>
class range_adaptor_closure : public __etl::pipe::tag {};
} // namespace ranges

namespace __etl::pipe {
template <typename D> D closure_base(const ranges::range_adaptor_closure<D> *);

// Derived from range_adaptor_closure<T> and from no other specialization, and not a range itself
template <typename T>
concept closure = requires(T *p) {
    { pipe::closure_base(p) } -> same_as<T>;
} && !ranges::range<T>;

template <typename C, typename D> struct composition : ranges::range_adaptor_closure<composition<C, D>> {
    [[no_unique_address]] C first;
    [[no_unique_address]] D second;

    template <typename C2, typename D2>
    constexpr composition(C2 &&c, D2 &&d) : first(std::forward<C2>(c)), second(std::forward<D2>(d)) {}

    template <typename R>
        requires invocable<C &, R> && invocable<D &, invoke_result_t<C &, R>>
    constexpr decltype(auto) operator()(R &&r) & {
        return std::invoke(second, std::invoke(first, std::forward<R>(r)));
    }
    template <typename R>
        requires invocable<const C &, R> && invocable<const D &, invoke_result_t<const C &, R>>
    constexpr decltype(auto) operator()(R &&r) const & {
        return std::invoke(second, std::invoke(first, std::forward<R>(r)));
    }
    template <typename R>
        requires invocable<C, R> && invocable<D, invoke_result_t<C, R>>
    constexpr decltype(auto) operator()(R &&r) && {
        return std::invoke(std::move(second), std::invoke(std::move(first), std::forward<R>(r)));
    }
    template <typename R>
        requires invocable<const C, R> && invocable<const D, invoke_result_t<const C, R>>
    constexpr decltype(auto) operator()(R &&r) const && {
        return std::invoke(std::move(second), std::invoke(std::move(first), std::forward<R>(r)));
    }
};

template <typename R, typename C>
    requires closure<remove_cvref_t<C>> && ranges::range<R> && invocable<C, R>
constexpr decltype(auto) operator|(R &&r, C &&c) {
    return std::invoke(std::forward<C>(c), std::forward<R>(r));
}

template <typename C, typename D>
    requires closure<remove_cvref_t<C>> && closure<remove_cvref_t<D>> && constructible_from<remove_cvref_t<C>, C> &&
             constructible_from<remove_cvref_t<D>, D>
constexpr auto operator|(C &&c, D &&d) {
    return composition<remove_cvref_t<C>, remove_cvref_t<D>>(std::forward<C>(c), std::forward<D>(d));
}

// The closure of an adaptor with its trailing arguments bound
template <typename F> struct partial : ranges::range_adaptor_closure<partial<F>> {
    [[no_unique_address]] F bound;

    constexpr explicit partial(F f) : bound(std::move(f)) {}

    template <typename R>
        requires invocable<F &, R>
    constexpr decltype(auto) operator()(R &&r) & {
        return std::invoke(bound, std::forward<R>(r));
    }
    template <typename R>
        requires invocable<const F &, R>
    constexpr decltype(auto) operator()(R &&r) const & {
        return std::invoke(bound, std::forward<R>(r));
    }
    template <typename R>
        requires invocable<F, R>
    constexpr decltype(auto) operator()(R &&r) && {
        return std::invoke(std::move(bound), std::forward<R>(r));
    }
    template <typename R>
        requires invocable<const F, R>
    constexpr decltype(auto) operator()(R &&r) const && {
        return std::invoke(std::move(bound), std::forward<R>(r));
    }
};

template <typename Adaptor, typename... Args> constexpr auto bind_adaptor(Adaptor adaptor, Args &&...args) {
    auto f = std::bind_back(std::move(adaptor), std::forward<Args>(args)...);
    return partial<decltype(f)>(std::move(f));
}

template <typename... Args>
concept bindable = (constructible_from<decay_t<Args>, Args> && ...);
} // namespace __etl::pipe

// Helpers shared by the views
namespace __etl {
template <bool Const, typename T> using maybe_const = conditional_t<Const, const T, T>;

template <typename R>
concept simple_view =
    ranges::view<R> && ranges::range<const R> && same_as<ranges::iterator_t<R>, ranges::iterator_t<const R>> &&
    same_as<ranges::sentinel_t<R>, ranges::sentinel_t<const R>>;

template <typename I>
concept has_arrow = input_iterator<I> && (is_pointer_v<I> || requires(I i) { i.operator->(); });

template <typename T> constexpr auto to_unsigned_like(T value) noexcept { return static_cast<make_unsigned_t<T>>(value); }

template <typename T> constexpr T range_min(T a, T b) { return b < a ? b : a; }

template <typename T> constexpr T div_ceil(T num, T denom) {
    T r = num / denom;
    if (num % denom)
        ++r;
    return r;
}

/// movable-box: a function or value held by a view, made assignable
template <typename T, bool = copy_constructible<T> ? copyable<T> : movable<T>> class movable_box {
    [[no_unique_address]] T value = T();

public:
    constexpr movable_box()
        requires default_initializable<T>
    = default;
    constexpr explicit movable_box(const T &t) : value(t) {}
    constexpr explicit movable_box(T &&t) : value(std::move(t)) {}
    template <typename... Args>
    constexpr explicit movable_box(in_place_t, Args &&...args) : value(std::forward<Args>(args)...) {}

    constexpr T &operator*() noexcept { return value; }
    constexpr const T &operator*() const noexcept { return value; }
    constexpr T *operator->() noexcept { return __builtin_addressof(value); }
    constexpr const T *operator->() const noexcept { return __builtin_addressof(value); }
    constexpr bool has_value() const noexcept { return true; }
};

// Without the assignment operators of T: they are replaced by a destruction and a construction
template <typename T> class movable_box<T, false> {
    union {
        char none;
        T value;
    };
    bool engaged = false;

    template <typename... Args> constexpr void emplace(Args &&...args) {
        std::construct_at(__builtin_addressof(value), std::forward<Args>(args)...);
        engaged = true;
    }
    constexpr void reset() noexcept {
        if (engaged) {
            std::destroy_at(__builtin_addressof(value));
            engaged = false;
        }
    }

public:
    constexpr movable_box() noexcept(is_nothrow_default_constructible_v<T>)
        requires default_initializable<T>
        : none() {
        emplace();
    }
    constexpr explicit movable_box(const T &t) : none() { emplace(t); }
    constexpr explicit movable_box(T &&t) : none() { emplace(std::move(t)); }
    template <typename... Args> constexpr explicit movable_box(in_place_t, Args &&...args) : none() {
        emplace(std::forward<Args>(args)...);
    }
    constexpr movable_box(const movable_box &other)
        requires copy_constructible<T>
        : none() {
        if (other.engaged)
            emplace(other.value);
    }
    constexpr movable_box(movable_box &&other) noexcept(is_nothrow_move_constructible_v<T>) : none() {
        if (other.engaged)
            emplace(std::move(other.value));
    }
    constexpr movable_box &operator=(const movable_box &other)
        requires copy_constructible<T>
    {
        if (this != __builtin_addressof(other)) {
            reset();
            if (other.engaged)
                emplace(other.value);
        }
        return *this;
    }
    constexpr movable_box &operator=(movable_box &&other) noexcept(is_nothrow_move_constructible_v<T>) {
        if (this != __builtin_addressof(other)) {
            reset();
            if (other.engaged)
                emplace(std::move(other.value));
        }
        return *this;
    }
    constexpr ~movable_box() { reset(); }

    constexpr T &operator*() noexcept { return value; }
    constexpr const T &operator*() const noexcept { return value; }
    constexpr T *operator->() noexcept { return __builtin_addressof(value); }
    constexpr const T *operator->() const noexcept { return __builtin_addressof(value); }
    constexpr bool has_value() const noexcept { return engaged; }
};

/// non-propagating-cache: copying or moving the view does not copy the cached value
template <typename T> class view_cache {
    // The wrapper direct-initializes the value from a prvalue, so that immovable values can be cached
    struct holder {
        T value;
        template <typename F> constexpr holder(int, F &&make) : value(make()) {}
    };
    union {
        char none;
        holder stored;
    };
    bool engaged = false;

public:
    constexpr view_cache() noexcept : none() {}
    constexpr view_cache(const view_cache &) noexcept : none() {}
    constexpr view_cache(view_cache &&other) noexcept : none() { other.reset(); }
    constexpr view_cache &operator=(const view_cache &other) noexcept {
        if (this != __builtin_addressof(other))
            reset();
        return *this;
    }
    constexpr view_cache &operator=(view_cache &&other) noexcept {
        reset();
        other.reset();
        return *this;
    }
    constexpr ~view_cache() { reset(); }

    constexpr explicit operator bool() const noexcept { return engaged; }
    constexpr T &operator*() noexcept { return stored.value; }
    constexpr const T &operator*() const noexcept { return stored.value; }

    constexpr void reset() noexcept {
        if (engaged) {
            std::destroy_at(__builtin_addressof(stored));
            engaged = false;
        }
    }
    /// Initializes the value with the result of make()
    template <typename F> constexpr T &emplace_from(F &&make) {
        reset();
        std::construct_at(__builtin_addressof(stored), 0, make);
        engaged = true;
        return stored.value;
    }
};

// The constraints of the comparisons are single atomic constraints: a rewritten <=> next to operator< would otherwise
// be ordered by subsumption of the expanded concepts, which takes GCC 13 and Clang minutes
template <typename R> inline constexpr bool range_random_access = ranges::random_access_range<R>;
template <typename R>
inline constexpr bool range_three_way = ranges::random_access_range<R> && three_way_comparable<ranges::iterator_t<R>>;

// An optional that propagates, for the iterators holding an iterator that may be absent
template <typename T> class iter_optional {
    union {
        char none;
        T value;
    };
    bool engaged = false;

public:
    constexpr iter_optional() noexcept : none() {}
    constexpr iter_optional(const iter_optional &other)
        requires copy_constructible<T>
        : none() {
        if (other.engaged)
            emplace(other.value);
    }
    constexpr iter_optional(iter_optional &&other) : none() {
        if (other.engaged)
            emplace(std::move(other.value));
    }
    constexpr iter_optional &operator=(const iter_optional &other)
        requires copy_constructible<T>
    {
        if (this != __builtin_addressof(other)) {
            reset();
            if (other.engaged)
                emplace(other.value);
        }
        return *this;
    }
    constexpr iter_optional &operator=(iter_optional &&other) {
        if (this != __builtin_addressof(other)) {
            reset();
            if (other.engaged)
                emplace(std::move(other.value));
        }
        return *this;
    }
    constexpr ~iter_optional() { reset(); }

    template <typename... Args> constexpr void emplace(Args &&...args) {
        reset();
        std::construct_at(__builtin_addressof(value), std::forward<Args>(args)...);
        engaged = true;
    }
    constexpr void reset() noexcept {
        if (engaged) {
            std::destroy_at(__builtin_addressof(value));
            engaged = false;
        }
    }
    constexpr explicit operator bool() const noexcept { return engaged; }
    constexpr T &operator*() noexcept { return value; }
    constexpr const T &operator*() const noexcept { return value; }
};
} // namespace __etl

} // namespace std
