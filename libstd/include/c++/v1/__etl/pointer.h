/// @file __etl/pointer.h
/// @brief pointer_traits, addressing, alignment and explicit lifetimes.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../cstddef"
#include "../cstdint"
#include "../new"
#include "../type_traits"

namespace std {

template <typename T> [[nodiscard]] constexpr T *addressof(T &object) noexcept { return __builtin_addressof(object); }
template <typename T> const T *addressof(const T &&) = delete;

namespace __etl {
// element_type, from the member or from the first argument of the template
template <typename Ptr> struct pointer_element {};
template <template <typename, typename...> class Pointer, typename T, typename... Args>
    requires(!requires { typename Pointer<T, Args...>::element_type; })
struct pointer_element<Pointer<T, Args...>> {
    using type = T;
};
template <typename Ptr>
    requires requires { typename Ptr::element_type; }
struct pointer_element<Ptr> {
    using type = typename Ptr::element_type;
};

template <typename Ptr, typename U> struct pointer_rebind {};
template <template <typename, typename...> class Pointer, typename T, typename... Args, typename U>
    requires(!requires { typename Pointer<T, Args...>::template rebind<U>; })
struct pointer_rebind<Pointer<T, Args...>, U> {
    using type = Pointer<U, Args...>;
};
template <typename Ptr, typename U>
    requires requires { typename Ptr::template rebind<U>; }
struct pointer_rebind<Ptr, U> {
    using type = typename Ptr::template rebind<U>;
};

template <typename Ptr> struct pointer_difference {
    using type = ptrdiff_t;
};
template <typename Ptr>
    requires requires { typename Ptr::difference_type; }
struct pointer_difference<Ptr> {
    using type = typename Ptr::difference_type;
};

struct no_element {};

// No member when there is no element type
template <typename Ptr> struct pointer_traits_base {};
template <typename Ptr>
    requires requires { typename pointer_element<Ptr>::type; }
struct pointer_traits_base<Ptr> {
    using pointer = Ptr;
    using element_type = typename pointer_element<Ptr>::type;
    using difference_type = typename pointer_difference<Ptr>::type;
    template <typename U> using rebind = typename pointer_rebind<Ptr, U>::type;

    static constexpr pointer pointer_to(conditional_t<is_void_v<element_type>, no_element, element_type> &r) {
        return Ptr::pointer_to(r);
    }
};
} // namespace __etl

template <typename Ptr> struct pointer_traits : __etl::pointer_traits_base<Ptr> {};

template <typename T> struct pointer_traits<T *> {
    using pointer = T *;
    using element_type = T;
    using difference_type = ptrdiff_t;
    template <typename U> using rebind = U *;

    static constexpr pointer pointer_to(conditional_t<is_void_v<T>, __etl::no_element, T> &r) noexcept {
        return __builtin_addressof(r);
    }
};

template <typename T> [[nodiscard]] constexpr T *to_address(T *p) noexcept {
    static_assert(!is_function_v<T>, "to_address of a function pointer");
    return p;
}
template <typename Ptr> [[nodiscard]] constexpr auto to_address(const Ptr &p) noexcept {
    if constexpr (requires { pointer_traits<Ptr>::to_address(p); }) {
        return pointer_traits<Ptr>::to_address(p);
    } else {
        return std::to_address(p.operator->());
    }
}

inline void *align(size_t alignment, size_t size, void *&ptr, size_t &space) noexcept {
    const size_t offset = static_cast<size_t>(reinterpret_cast<uintptr_t>(ptr) & (alignment - 1));
    const size_t padding = offset == 0 ? 0 : alignment - offset;
    if (padding > space || size > space - padding)
        return nullptr;
    ptr = static_cast<char *>(ptr) + padding;
    space -= padding;
    return ptr;
}

template <size_t N, typename T> [[nodiscard]] constexpr T *assume_aligned(T *ptr) noexcept {
    static_assert(N != 0 && (N & (N - 1)) == 0, "the alignment must be a power of two");
    if consteval {
        return ptr;
    } else {
        return static_cast<T *>(const_cast<void *>(static_cast<const volatile void *>(
            __builtin_assume_aligned(const_cast<const void *>(static_cast<const volatile void *>(ptr)), N))));
    }
}

namespace __etl {
template <typename T> consteval bool implicit_lifetime() {
#if __has_builtin(__builtin_is_implicit_lifetime)
    return __builtin_is_implicit_lifetime(T);
#else
    return is_scalar_v<T> || is_array_v<T> || is_aggregate_v<T> ||
           (is_trivially_destructible_v<T> && (is_trivially_default_constructible_v<T> ||
                                               is_trivially_copy_constructible_v<T> || is_trivially_move_constructible_v<T>));
#endif
}
// No byte is written: the compiler must assume that the storage may hold an object of any type
inline void *launder_storage(const volatile void *p) noexcept {
    void *storage = const_cast<void *>(p);
    __asm__ __volatile__("" : "+r"(storage) : : "memory");
    return storage;
}
} // namespace __etl

#define ETL_START_LIFETIME(CV)                                                                                                 \
    template <typename T> CV T *start_lifetime_as(CV void *p) noexcept {                                                       \
        static_assert(__etl::implicit_lifetime<T>(), "the type is not an implicit-lifetime type");                             \
        return __builtin_launder(static_cast<T *>(__etl::launder_storage(p)));                                                 \
    }                                                                                                                          \
    template <typename T> CV T *start_lifetime_as_array(CV void *p, size_t n) noexcept {                                       \
        static_assert(sizeof(T) != 0, "the type must be complete");                                                            \
        T *first = static_cast<T *>(__etl::launder_storage(p));                                                                \
        return n == 0 ? first : __builtin_launder(first);                                                                      \
    }
ETL_START_LIFETIME()
ETL_START_LIFETIME(const)
ETL_START_LIFETIME(volatile)
ETL_START_LIFETIME(const volatile)
#undef ETL_START_LIFETIME

} // namespace std
