/// @file __etl/unique_ptr.h
/// @brief unique_ptr ([unique.ptr]).
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../compare"
#include "../cstddef"
#include "../new"
#include "../type_traits"
#include "../utility"
#include "default_delete.h"
#include "functional_operators.h"
#include "hash.h"

namespace std {

template <typename T, typename D = default_delete<T>> class unique_ptr;

namespace __etl {
template <typename T, typename D> struct deleter_pointer {
    using type = T *;
};
template <typename T, typename D>
    requires requires { typename remove_reference_t<D>::pointer; }
struct deleter_pointer<T, D> {
    using type = typename remove_reference_t<D>::pointer;
};

template <typename D>
concept default_deleter = !is_pointer_v<D> && is_default_constructible_v<D>;

// A deleter of type E converts to one of type D
template <typename D, typename E>
inline constexpr bool deleter_converts = is_reference_v<D> ? is_same_v<D, E> : is_convertible_v<E, D>;
} // namespace __etl

template <typename T, typename D> class unique_ptr {
public:
    using pointer = typename __etl::deleter_pointer<T, D>::type;
    using element_type = T;
    using deleter_type = D;

    constexpr unique_ptr() noexcept
        requires __etl::default_deleter<D>
        : pointer_(), deleter_() {}
    constexpr unique_ptr(nullptr_t) noexcept
        requires __etl::default_deleter<D>
        : pointer_(), deleter_() {}
    constexpr explicit unique_ptr(type_identity_t<pointer> p) noexcept
        requires __etl::default_deleter<D>
        : pointer_(p), deleter_() {}
    constexpr unique_ptr(type_identity_t<pointer> p, const D &d) noexcept
        requires is_constructible_v<D, const D &>
        : pointer_(p), deleter_(d) {}
    constexpr unique_ptr(type_identity_t<pointer> p, remove_reference_t<D> &&d) noexcept
        requires(!is_reference_v<D> && is_constructible_v<D, D &&>)
        : pointer_(p), deleter_(std::move(d)) {}
    unique_ptr(type_identity_t<pointer>, remove_reference_t<D> &&)
        requires is_reference_v<D>
    = delete;

    constexpr unique_ptr(unique_ptr &&u) noexcept
        requires is_move_constructible_v<D>
        : pointer_(u.release()), deleter_(std::forward<D>(u.get_deleter())) {}

    template <typename U, typename E>
        requires(is_convertible_v<typename unique_ptr<U, E>::pointer, pointer> && !is_array_v<U> &&
                 __etl::deleter_converts<D, E>)
    constexpr unique_ptr(unique_ptr<U, E> &&u) noexcept : pointer_(u.release()), deleter_(std::forward<E>(u.get_deleter())) {}

    unique_ptr(const unique_ptr &) = delete;
    unique_ptr &operator=(const unique_ptr &) = delete;

    constexpr ~unique_ptr() {
        static_assert(is_invocable_v<deleter_type &, pointer>, "the deleter must be callable with the pointer");
        if (pointer_ != nullptr)
            deleter_(std::move(pointer_));
    }

    constexpr unique_ptr &operator=(unique_ptr &&u) noexcept
        requires is_move_assignable_v<D>
    {
        reset(u.release());
        deleter_ = std::forward<D>(u.get_deleter());
        return *this;
    }
    template <typename U, typename E>
        requires(is_convertible_v<typename unique_ptr<U, E>::pointer, pointer> && !is_array_v<U> && is_assignable_v<D &, E &&>)
    constexpr unique_ptr &operator=(unique_ptr<U, E> &&u) noexcept {
        reset(u.release());
        deleter_ = std::forward<E>(u.get_deleter());
        return *this;
    }
    constexpr unique_ptr &operator=(nullptr_t) noexcept {
        reset();
        return *this;
    }

    constexpr add_lvalue_reference_t<T> operator*() const noexcept(noexcept(*std::declval<pointer>())) {
#if __has_builtin(__reference_converts_from_temporary)
        static_assert(!__reference_converts_from_temporary(add_lvalue_reference_t<T>, decltype(*std::declval<pointer>())),
                      "operator* would return a reference to a temporary");
#endif
        return *pointer_;
    }
    constexpr pointer operator->() const noexcept { return pointer_; }
    constexpr pointer get() const noexcept { return pointer_; }
    constexpr deleter_type &get_deleter() noexcept { return deleter_; }
    constexpr const deleter_type &get_deleter() const noexcept { return deleter_; }
    constexpr explicit operator bool() const noexcept { return pointer_ != nullptr; }

    constexpr pointer release() noexcept {
        pointer released = pointer_;
        pointer_ = pointer();
        return released;
    }
    constexpr void reset(pointer p = pointer()) noexcept {
        pointer old = pointer_;
        pointer_ = p;
        if (old != nullptr)
            deleter_(std::move(old));
    }
    constexpr void swap(unique_ptr &other) noexcept {
        using std::swap;
        swap(pointer_, other.pointer_);
        swap(deleter_, other.deleter_);
    }

private:
    pointer pointer_;
    [[no_unique_address]] D deleter_;
};

namespace __etl {
// The pointers an array form accepts: its own pointer type, or elements converting without slicing
template <typename U, typename Pointer, typename Element> inline constexpr bool array_pointer = is_same_v<U, Pointer>;
template <typename V, typename Element>
inline constexpr bool array_pointer<V *, Element *, Element> = is_convertible_v<V (*)[], Element (*)[]>;

template <typename Source, typename U, typename E, typename Pointer, typename Element>
inline constexpr bool array_source =
    is_array_v<U> && is_same_v<Pointer, Element *> && is_same_v<typename Source::pointer, typename Source::element_type *> &&
    is_convertible_v<typename Source::element_type (*)[], Element (*)[]>;
} // namespace __etl

template <typename T, typename D> class unique_ptr<T[], D> {
public:
    using pointer = typename __etl::deleter_pointer<T, D>::type;
    using element_type = T;
    using deleter_type = D;

private:
    template <typename U> static constexpr bool accepted = __etl::array_pointer<U, pointer, element_type>;

public:
    constexpr unique_ptr() noexcept
        requires __etl::default_deleter<D>
        : pointer_(), deleter_() {}
    constexpr unique_ptr(nullptr_t) noexcept
        requires __etl::default_deleter<D>
        : pointer_(), deleter_() {}
    template <typename U, typename Deleter = D>
        requires(__etl::default_deleter<Deleter> && (accepted<U> || is_same_v<U, nullptr_t>))
    constexpr explicit unique_ptr(U p) noexcept : pointer_(p), deleter_() {}
    template <typename U, typename Deleter = D>
        requires((accepted<U> || is_same_v<U, nullptr_t>) && is_constructible_v<Deleter, const Deleter &>)
    constexpr unique_ptr(U p, const type_identity_t<D> &d) noexcept : pointer_(p), deleter_(d) {}
    template <typename U, typename Deleter = D>
        requires((accepted<U> || is_same_v<U, nullptr_t>) && !is_reference_v<Deleter> &&
                 is_constructible_v<Deleter, Deleter &&>)
    constexpr unique_ptr(U p, remove_reference_t<type_identity_t<D>> &&d) noexcept : pointer_(p), deleter_(std::move(d)) {}
    template <typename U, typename Deleter = D>
        requires((accepted<U> || is_same_v<U, nullptr_t>) && is_reference_v<Deleter>)
    unique_ptr(U, remove_reference_t<type_identity_t<D>> &&) = delete;

    constexpr unique_ptr(unique_ptr &&u) noexcept
        requires is_move_constructible_v<D>
        : pointer_(u.release()), deleter_(std::forward<D>(u.get_deleter())) {}
    template <typename U, typename E>
        requires(__etl::array_source<unique_ptr<U, E>, U, E, pointer, element_type> && __etl::deleter_converts<D, E>)
    constexpr unique_ptr(unique_ptr<U, E> &&u) noexcept : pointer_(u.release()), deleter_(std::forward<E>(u.get_deleter())) {}

    unique_ptr(const unique_ptr &) = delete;
    unique_ptr &operator=(const unique_ptr &) = delete;

    constexpr ~unique_ptr() {
        if (pointer_ != nullptr)
            deleter_(pointer_);
    }

    constexpr unique_ptr &operator=(unique_ptr &&u) noexcept
        requires is_move_assignable_v<D>
    {
        reset(u.release());
        deleter_ = std::forward<D>(u.get_deleter());
        return *this;
    }
    template <typename U, typename E>
        requires(__etl::array_source<unique_ptr<U, E>, U, E, pointer, element_type> && is_assignable_v<D &, E &&>)
    constexpr unique_ptr &operator=(unique_ptr<U, E> &&u) noexcept {
        reset(u.release());
        deleter_ = std::forward<E>(u.get_deleter());
        return *this;
    }
    constexpr unique_ptr &operator=(nullptr_t) noexcept {
        reset();
        return *this;
    }

    constexpr T &operator[](size_t index) const { return pointer_[index]; }
    constexpr pointer get() const noexcept { return pointer_; }
    constexpr deleter_type &get_deleter() noexcept { return deleter_; }
    constexpr const deleter_type &get_deleter() const noexcept { return deleter_; }
    constexpr explicit operator bool() const noexcept { return pointer_ != nullptr; }

    constexpr pointer release() noexcept {
        pointer released = pointer_;
        pointer_ = pointer();
        return released;
    }
    template <typename U>
        requires accepted<U>
    constexpr void reset(U p) noexcept {
        pointer old = pointer_;
        pointer_ = p;
        if (old != nullptr)
            deleter_(old);
    }
    constexpr void reset(nullptr_t = nullptr) noexcept {
        pointer old = pointer_;
        pointer_ = pointer();
        if (old != nullptr)
            deleter_(old);
    }
    constexpr void swap(unique_ptr &other) noexcept {
        using std::swap;
        swap(pointer_, other.pointer_);
        swap(deleter_, other.deleter_);
    }

private:
    pointer pointer_;
    [[no_unique_address]] D deleter_;
};

// Creation ([unique.ptr.create]), a hosted facility
namespace __etl {
template <typename T> struct unique_if {
    using non_array = std::unique_ptr<T>;
};
template <typename T> struct unique_if<T[]> {
    using unbounded_array = std::unique_ptr<T[]>;
};
template <typename T, size_t N> struct unique_if<T[N]> {};
} // namespace __etl

template <typename T, typename... Args> constexpr typename __etl::unique_if<T>::non_array make_unique(Args &&...args) {
    return unique_ptr<T>(new T(std::forward<Args>(args)...));
}
template <typename T> constexpr typename __etl::unique_if<T>::unbounded_array make_unique(size_t size) {
    return unique_ptr<T>(new remove_extent_t<T>[size]());
}
template <typename T, typename... Args>
    requires is_bounded_array_v<T>
void make_unique(Args &&...) = delete;
// Default-initialization: trivial objects are left with indeterminate values
template <typename T> constexpr typename __etl::unique_if<T>::non_array make_unique_for_overwrite() {
    return unique_ptr<T>(new T);
}
template <typename T> constexpr typename __etl::unique_if<T>::unbounded_array make_unique_for_overwrite(size_t n) {
    return unique_ptr<T>(new remove_extent_t<T>[n]);
}
template <typename T, typename... Args>
    requires is_bounded_array_v<T>
void make_unique_for_overwrite(Args &&...) = delete;

// Specialized algorithms and comparisons ([unique.ptr.special])
template <typename T, typename D>
    requires is_swappable_v<D>
constexpr void swap(unique_ptr<T, D> &x, unique_ptr<T, D> &y) noexcept {
    x.swap(y);
}

template <typename T1, typename D1, typename T2, typename D2>
constexpr bool operator==(const unique_ptr<T1, D1> &x, const unique_ptr<T2, D2> &y) {
    return x.get() == y.get();
}
template <typename T1, typename D1, typename T2, typename D2>
constexpr bool operator<(const unique_ptr<T1, D1> &x, const unique_ptr<T2, D2> &y) {
    using common = common_type_t<typename unique_ptr<T1, D1>::pointer, typename unique_ptr<T2, D2>::pointer>;
    return less<common>()(x.get(), y.get());
}
template <typename T1, typename D1, typename T2, typename D2>
constexpr bool operator>(const unique_ptr<T1, D1> &x, const unique_ptr<T2, D2> &y) {
    return y < x;
}
template <typename T1, typename D1, typename T2, typename D2>
constexpr bool operator<=(const unique_ptr<T1, D1> &x, const unique_ptr<T2, D2> &y) {
    return !(y < x);
}
template <typename T1, typename D1, typename T2, typename D2>
constexpr bool operator>=(const unique_ptr<T1, D1> &x, const unique_ptr<T2, D2> &y) {
    return !(x < y);
}
template <typename T1, typename D1, typename T2, typename D2>
    requires three_way_comparable_with<typename unique_ptr<T1, D1>::pointer, typename unique_ptr<T2, D2>::pointer>
constexpr compare_three_way_result_t<typename unique_ptr<T1, D1>::pointer, typename unique_ptr<T2, D2>::pointer>
operator<=>(const unique_ptr<T1, D1> &x, const unique_ptr<T2, D2> &y) {
    return compare_three_way()(x.get(), y.get());
}

template <typename T, typename D> constexpr bool operator==(const unique_ptr<T, D> &x, nullptr_t) noexcept { return !x; }
template <typename T, typename D> constexpr bool operator<(const unique_ptr<T, D> &x, nullptr_t) {
    return less<typename unique_ptr<T, D>::pointer>()(x.get(), nullptr);
}
template <typename T, typename D> constexpr bool operator<(nullptr_t, const unique_ptr<T, D> &x) {
    return less<typename unique_ptr<T, D>::pointer>()(nullptr, x.get());
}
template <typename T, typename D> constexpr bool operator>(const unique_ptr<T, D> &x, nullptr_t) { return nullptr < x; }
template <typename T, typename D> constexpr bool operator>(nullptr_t, const unique_ptr<T, D> &x) { return x < nullptr; }
template <typename T, typename D> constexpr bool operator<=(const unique_ptr<T, D> &x, nullptr_t) { return !(nullptr < x); }
template <typename T, typename D> constexpr bool operator<=(nullptr_t, const unique_ptr<T, D> &x) { return !(x < nullptr); }
template <typename T, typename D> constexpr bool operator>=(const unique_ptr<T, D> &x, nullptr_t) { return !(x < nullptr); }
template <typename T, typename D> constexpr bool operator>=(nullptr_t, const unique_ptr<T, D> &x) { return !(nullptr < x); }
template <typename T, typename D>
    requires three_way_comparable<typename unique_ptr<T, D>::pointer>
constexpr compare_three_way_result_t<typename unique_ptr<T, D>::pointer> operator<=>(const unique_ptr<T, D> &x, nullptr_t) {
    return compare_three_way()(x.get(), static_cast<typename unique_ptr<T, D>::pointer>(nullptr));
}

// hash, enabled when the hash of the pointer is
namespace __etl {
template <typename Unique> struct unique_ptr_hash : disabled_hash {};
template <typename Unique>
    requires requires { std::hash<typename Unique::pointer>()(std::declval<typename Unique::pointer>()); }
struct unique_ptr_hash<Unique> {
    size_t operator()(const Unique &u) const noexcept(noexcept(std::hash<typename Unique::pointer>()(u.get()))) {
        return std::hash<typename Unique::pointer>()(u.get());
    }
};
} // namespace __etl

template <typename T, typename D> struct hash<unique_ptr<T, D>> : __etl::unique_ptr_hash<unique_ptr<T, D>> {};

} // namespace std
