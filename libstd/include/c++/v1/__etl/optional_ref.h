/// @file __etl/optional_ref.h
/// @brief optional<T&> ([optional.optional.ref]) and nullopt, for the facilities of C++26 which return one.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
//
// This is not <optional>: the primary template is declared and never defined. Of optional<T&>, transform() (it needs
// the primary template) and the comparisons other than with nullopt are not provided, and value() is deleted, as a
// freestanding implementation may do.
#pragma once

#if __cplusplus > 202302L

#include "../compare"
#include "../type_traits"
#include "../utility"

#include "harden.h"
#include "invoke.h"
#include "ranges_view.h"
#include "wrap_iterator.h"

namespace std {

struct nullopt_t {
    // Neither default constructible nor an aggregate ([optional.nullopt])
    struct tag {};
    constexpr explicit nullopt_t(tag) noexcept {}
    friend constexpr bool operator==(nullopt_t, nullopt_t) noexcept { return true; }
    friend constexpr strong_ordering operator<=>(nullopt_t, nullopt_t) noexcept { return strong_ordering::equal; }
};
inline constexpr nullopt_t nullopt{nullopt_t::tag{}};

template <typename T> class optional;
template <typename T> class optional<T &>;

namespace __etl {
template <typename T> inline constexpr bool is_optional_v = false;
template <typename T> inline constexpr bool is_optional_v<optional<T>> = true;
} // namespace __etl

template <typename T> class optional<T &> {
public:
    using value_type = T;
    using iterator = __etl::wrap_iterator<T, optional>;

    constexpr optional() noexcept = default;
    constexpr optional(nullopt_t) noexcept : optional() {}
    constexpr optional(const optional &) noexcept = default;

    template <typename Arg>
        requires is_constructible_v<T &, Arg> && (!reference_constructs_from_temporary_v<T &, Arg>)
    constexpr explicit optional(in_place_t, Arg &&arg) {
        bind(std::forward<Arg>(arg));
    }
    template <typename U>
        requires(!is_same_v<remove_cvref_t<U>, optional>) && (!is_same_v<remove_cvref_t<U>, in_place_t>) &&
                is_constructible_v<T &, U> && (!reference_constructs_from_temporary_v<T &, U>)
    constexpr explicit(!is_convertible_v<U, T &>) optional(U &&u) noexcept(is_nothrow_constructible_v<T &, U>) {
        bind(std::forward<U>(u));
    }
    // It would refer to a temporary
    template <typename U>
        requires(!is_same_v<remove_cvref_t<U>, optional>) && (!is_same_v<remove_cvref_t<U>, in_place_t>) &&
                    is_constructible_v<T &, U> && reference_constructs_from_temporary_v<T &, U>
    constexpr explicit(!is_convertible_v<U, T &>) optional(U &&u) = delete;
    // From another optional reference: its value category does not matter, the only optionals are references
    template <typename U>
        requires(!is_same_v<T &, U &>) && is_constructible_v<T &, U &> && (!reference_constructs_from_temporary_v<T &, U &>)
    constexpr explicit(!is_convertible_v<U &, T &>)
        optional(const optional<U &> &rhs) noexcept(is_nothrow_constructible_v<T &, U &>) {
        if (rhs.has_value())
            bind(*rhs);
    }
    template <typename U>
        requires(!is_same_v<T &, U &>) && is_constructible_v<T &, U &> && reference_constructs_from_temporary_v<T &, U &>
    constexpr explicit(!is_convertible_v<U &, T &>) optional(const optional<U &> &rhs) = delete;

    constexpr ~optional() = default;

    constexpr optional &operator=(nullopt_t) noexcept {
        val_ = nullptr;
        return *this;
    }
    constexpr optional &operator=(const optional &) noexcept = default;

    template <typename U>
        requires is_constructible_v<T &, U> && (!reference_constructs_from_temporary_v<T &, U>)
    constexpr T &emplace(U &&u) noexcept(is_nothrow_constructible_v<T &, U>) {
        bind(std::forward<U>(u));
        return *val_;
    }

    constexpr void swap(optional &rhs) noexcept { std::swap(val_, rhs.val_); }

    constexpr iterator begin() const noexcept { return iterator(val_); }
    constexpr iterator end() const noexcept { return begin() + static_cast<ptrdiff_t>(has_value()); }

    constexpr T *operator->() const noexcept {
        __ETL_HARDEN(has_value());
        return val_;
    }
    constexpr T &operator*() const noexcept {
        __ETL_HARDEN(has_value());
        return *val_;
    }
    constexpr explicit operator bool() const noexcept { return val_ != nullptr; }
    constexpr bool has_value() const noexcept { return val_ != nullptr; }
    constexpr T &value() const = delete;
    template <typename U = remove_cv_t<T>> constexpr remove_cv_t<T> value_or(U &&u) const {
        using X = remove_cv_t<T>;
        static_assert(is_constructible_v<X, T &> && is_convertible_v<U, X>, "value_or: the types do not convert");
        if (has_value())
            return *val_;
        return static_cast<X>(std::forward<U>(u));
    }

    template <typename F> constexpr auto and_then(F &&f) const {
        using U = invoke_result_t<F, T &>;
        static_assert(__etl::is_optional_v<remove_cvref_t<U>>, "and_then: the function must return an optional");
        if (has_value())
            return __etl::invoke(std::forward<F>(f), *val_);
        return remove_cvref_t<U>();
    }
    template <typename F>
        requires invocable<F>
    constexpr optional or_else(F &&f) const {
        static_assert(is_same_v<remove_cvref_t<invoke_result_t<F>>, optional>,
                      "or_else: the function must return the optional");
        if (has_value())
            return *val_;
        return std::forward<F>(f)();
    }

    constexpr void reset() noexcept { val_ = nullptr; }

private:
    template <typename U> constexpr void bind(U &&u) noexcept(is_nothrow_constructible_v<T &, U>) {
        T &r(std::forward<U>(u));
        val_ = __builtin_addressof(r);
    }

    T *val_ = nullptr;
};

template <typename T> constexpr bool operator==(const optional<T> &x, nullopt_t) noexcept { return !x.has_value(); }
template <typename T> constexpr strong_ordering operator<=>(const optional<T> &x, nullopt_t) noexcept {
    return x.has_value() <=> false;
}

namespace ranges {
template <typename T> inline constexpr bool enable_view<optional<T>> = true;
template <typename T> inline constexpr bool enable_borrowed_range<optional<T &>> = true;
} // namespace ranges

} // namespace std

#endif
