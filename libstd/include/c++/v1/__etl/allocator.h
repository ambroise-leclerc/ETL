/// @file __etl/allocator.h
/// @brief allocator_traits and the default allocator.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../new"
#include "../type_traits"
#include "../utility"
#include "construct.h"
#include "pointer.h"

#if !defined(__cpp_exceptions)
#include "../exception"
#endif

namespace std {

template <typename Pointer, typename SizeType = size_t> struct allocation_result {
    Pointer ptr;
    SizeType count;
};

namespace __etl {
// Alloc::Member when it exists, otherwise Fallback::type, which is only formed in that case
template <typename Pointer, typename U> struct rebound_pointer {
    using type = typename pointer_traits<Pointer>::template rebind<U>;
};
template <typename Pointer> struct pointer_distance {
    using type = typename pointer_traits<Pointer>::difference_type;
};
#define ETL_ALLOCATOR_MEMBER(MEMBER)                                                                                           \
    template <typename Alloc, typename Fallback> struct member_##MEMBER : Fallback {};                                         \
    template <typename Alloc, typename Fallback>                                                                               \
        requires requires { typename Alloc::MEMBER; }                                                                          \
    struct member_##MEMBER<Alloc, Fallback> {                                                                                  \
        using type = typename Alloc::MEMBER;                                                                                   \
    };
ETL_ALLOCATOR_MEMBER(pointer)
ETL_ALLOCATOR_MEMBER(const_pointer)
ETL_ALLOCATOR_MEMBER(void_pointer)
ETL_ALLOCATOR_MEMBER(const_void_pointer)
ETL_ALLOCATOR_MEMBER(difference_type)
ETL_ALLOCATOR_MEMBER(size_type)
ETL_ALLOCATOR_MEMBER(propagate_on_container_copy_assignment)
ETL_ALLOCATOR_MEMBER(propagate_on_container_move_assignment)
ETL_ALLOCATOR_MEMBER(propagate_on_container_swap)
ETL_ALLOCATOR_MEMBER(is_always_equal)
#undef ETL_ALLOCATOR_MEMBER

// size_type defaults to the unsigned difference_type only when it is not provided
template <typename Alloc, typename Difference> struct allocator_size {
    using type = make_unsigned_t<Difference>;
};
template <typename Alloc, typename Difference>
    requires requires { typename Alloc::size_type; }
struct allocator_size<Alloc, Difference> {
    using type = typename Alloc::size_type;
};

// Alloc::rebind<U>::other when it exists; the first template argument is replaced only otherwise
template <typename Alloc, typename U> struct rebind_allocator {};
template <template <typename, typename...> class Alloc, typename T, typename... Args, typename U>
    requires(!requires { typename Alloc<T, Args...>::template rebind<U>::other; })
struct rebind_allocator<Alloc<T, Args...>, U> {
    using type = Alloc<U, Args...>;
};
template <typename Alloc, typename U>
    requires requires { typename Alloc::template rebind<U>::other; }
struct rebind_allocator<Alloc, U> {
    using type = typename Alloc::template rebind<U>::other;
};
} // namespace __etl

template <typename Alloc> struct allocator_traits {
    using allocator_type = Alloc;
    using value_type = typename Alloc::value_type;
    using pointer = typename __etl::member_pointer<Alloc, type_identity<value_type *>>::type;
    using const_pointer = typename __etl::member_const_pointer<Alloc, __etl::rebound_pointer<pointer, const value_type>>::type;
    using void_pointer = typename __etl::member_void_pointer<Alloc, __etl::rebound_pointer<pointer, void>>::type;
    using const_void_pointer =
        typename __etl::member_const_void_pointer<Alloc, __etl::rebound_pointer<pointer, const void>>::type;
    using difference_type = typename __etl::member_difference_type<Alloc, __etl::pointer_distance<pointer>>::type;
    using size_type = typename __etl::allocator_size<Alloc, difference_type>::type;
    using propagate_on_container_copy_assignment =
        typename __etl::member_propagate_on_container_copy_assignment<Alloc, type_identity<false_type>>::type;
    using propagate_on_container_move_assignment =
        typename __etl::member_propagate_on_container_move_assignment<Alloc, type_identity<false_type>>::type;
    using propagate_on_container_swap =
        typename __etl::member_propagate_on_container_swap<Alloc, type_identity<false_type>>::type;
    using is_always_equal = typename __etl::member_is_always_equal<Alloc, type_identity<typename is_empty<Alloc>::type>>::type;

    template <typename T> using rebind_alloc = typename __etl::rebind_allocator<Alloc, T>::type;
    template <typename T> using rebind_traits = allocator_traits<rebind_alloc<T>>;

    [[nodiscard]] static constexpr pointer allocate(Alloc &a, size_type n) { return a.allocate(n); }
    [[nodiscard]] static constexpr pointer allocate(Alloc &a, size_type n, const_void_pointer hint) {
        if constexpr (requires { a.allocate(n, hint); }) {
            return a.allocate(n, hint);
        } else {
            return a.allocate(n);
        }
    }
    [[nodiscard]] static constexpr allocation_result<pointer, size_type> allocate_at_least(Alloc &a, size_type n) {
        if constexpr (requires { a.allocate_at_least(n); }) {
            return a.allocate_at_least(n);
        } else {
            return {a.allocate(n), n};
        }
    }
    static constexpr void deallocate(Alloc &a, pointer p, size_type n) { a.deallocate(p, n); }

    template <typename T, typename... Args> static constexpr void construct(Alloc &a, T *p, Args &&...args) {
        if constexpr (requires { a.construct(p, std::forward<Args>(args)...); }) {
            a.construct(p, std::forward<Args>(args)...);
        } else {
            std::construct_at(p, std::forward<Args>(args)...);
        }
    }
    template <typename T> static constexpr void destroy(Alloc &a, T *p) {
        if constexpr (requires { a.destroy(p); }) {
            a.destroy(p);
        } else {
            std::destroy_at(p);
        }
    }
    static constexpr size_type max_size(const Alloc &a) noexcept {
        if constexpr (requires { a.max_size(); }) {
            return a.max_size();
        } else {
            return static_cast<size_type>(-1) / sizeof(value_type);
        }
    }
    static constexpr Alloc select_on_container_copy_construction(const Alloc &a) {
        if constexpr (requires { a.select_on_container_copy_construction(); }) {
            return a.select_on_container_copy_construction();
        } else {
            return a;
        }
    }
};

// The default allocator, a hosted facility that ETL provides over operator new
template <typename T> class allocator {
public:
    using value_type = T;
    using size_type = size_t;
    using difference_type = ptrdiff_t;
    using propagate_on_container_move_assignment = true_type;
    using is_always_equal = true_type;

    constexpr allocator() noexcept = default;
    constexpr allocator(const allocator &) noexcept = default;
    template <typename U> constexpr allocator(const allocator<U> &) noexcept {}
    constexpr allocator &operator=(const allocator &) noexcept = default;
    constexpr ~allocator() = default;

    [[nodiscard]] constexpr T *allocate(size_t n) {
        static_assert(sizeof(T) != 0, "allocation of an incomplete type");
        if (n > static_cast<size_t>(-1) / sizeof(T)) {
#if defined(__cpp_exceptions)
            throw bad_array_new_length();
#else
            std::terminate();
#endif
        }
        if constexpr (alignof(T) > __STDCPP_DEFAULT_NEW_ALIGNMENT__) {
            return static_cast<T *>(::operator new(n * sizeof(T), static_cast<align_val_t>(alignof(T))));
        } else {
            return static_cast<T *>(::operator new(n * sizeof(T)));
        }
    }
    [[nodiscard]] constexpr allocation_result<T *> allocate_at_least(size_t n) { return {allocate(n), n}; }
    constexpr void deallocate(T *p, size_t) {
        if constexpr (alignof(T) > __STDCPP_DEFAULT_NEW_ALIGNMENT__) {
            ::operator delete(p, static_cast<align_val_t>(alignof(T)));
        } else {
            ::operator delete(p);
        }
    }
};

template <typename T, typename U> constexpr bool operator==(const allocator<T> &, const allocator<U> &) noexcept {
    return true;
}

} // namespace std
