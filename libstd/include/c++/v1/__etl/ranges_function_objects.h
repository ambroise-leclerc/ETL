#pragma once

// std::identity and the constrained comparisons ([func.identity], [range.cmp])

#include "../concepts"
#include "../cstdint"
#include "../type_traits"
#include "move.h"

namespace std {

struct identity {
    using is_transparent = void;
    template <typename T> [[nodiscard]] constexpr T &&operator()(T &&t) const noexcept { return std::forward<T>(t); }
};

namespace __etl {
// A comparison with the built-in < of two pointers, which ranges::less replaces with the total order of the addresses
template <typename T, typename U>
concept builtin_pointer_less = requires(T &&t, U &&u) { std::forward<T>(t) < std::forward<U>(u); } &&
                               is_convertible_v<T, const volatile void *> && is_convertible_v<U, const volatile void *> &&
                               !requires(T &&t, U &&u) { operator<(std::forward<T>(t), std::forward<U>(u)); } &&
                               !requires(T &&t, U &&u) { std::forward<T>(t).operator<(std::forward<U>(u)); } &&
                               // nor a < rewritten from a <=> of either operand order
                               !requires(T &&t, U &&u) { operator<=>(std::forward<T>(t), std::forward<U>(u)); } &&
                               !requires(T &&t, U &&u) { operator<=>(std::forward<U>(u), std::forward<T>(t)); } &&
                               !requires(T &&t, U &&u) { std::forward<T>(t).operator<=>(std::forward<U>(u)); } &&
                               !requires(T &&t, U &&u) { std::forward<U>(u).operator<=>(std::forward<T>(t)); };
} // namespace __etl

namespace ranges {
struct equal_to {
    using is_transparent = void;
    template <typename T, typename U>
        requires equality_comparable_with<T, U>
    constexpr bool operator()(T &&t, U &&u) const noexcept(noexcept(bool(std::forward<T>(t) == std::forward<U>(u)))) {
        return std::forward<T>(t) == std::forward<U>(u);
    }
};
struct not_equal_to {
    using is_transparent = void;
    template <typename T, typename U>
        requires equality_comparable_with<T, U>
    constexpr bool operator()(T &&t, U &&u) const noexcept(noexcept(equal_to{}(std::forward<T>(t), std::forward<U>(u)))) {
        return !equal_to{}(std::forward<T>(t), std::forward<U>(u));
    }
};
struct less {
    using is_transparent = void;
    template <typename T, typename U>
        requires totally_ordered_with<T, U>
    constexpr bool operator()(T &&t, U &&u) const noexcept(noexcept(bool(std::forward<T>(t) < std::forward<U>(u)))) {
        if constexpr (std::__etl::builtin_pointer_less<T, U>) {
            if !consteval {
                return reinterpret_cast<uintptr_t>(static_cast<const volatile void *>(std::forward<T>(t))) <
                       reinterpret_cast<uintptr_t>(static_cast<const volatile void *>(std::forward<U>(u)));
            }
        }
        return std::forward<T>(t) < std::forward<U>(u);
    }
};
struct greater {
    using is_transparent = void;
    template <typename T, typename U>
        requires totally_ordered_with<T, U>
    constexpr bool operator()(T &&t, U &&u) const noexcept(noexcept(less{}(std::forward<U>(u), std::forward<T>(t)))) {
        return less{}(std::forward<U>(u), std::forward<T>(t));
    }
};
struct greater_equal {
    using is_transparent = void;
    template <typename T, typename U>
        requires totally_ordered_with<T, U>
    constexpr bool operator()(T &&t, U &&u) const noexcept(noexcept(less{}(std::forward<T>(t), std::forward<U>(u)))) {
        return !less{}(std::forward<T>(t), std::forward<U>(u));
    }
};
struct less_equal {
    using is_transparent = void;
    template <typename T, typename U>
        requires totally_ordered_with<T, U>
    constexpr bool operator()(T &&t, U &&u) const noexcept(noexcept(less{}(std::forward<U>(u), std::forward<T>(t)))) {
        return !less{}(std::forward<U>(u), std::forward<T>(t));
    }
};
} // namespace ranges

} // namespace std
