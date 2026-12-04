/// @file __etl/hash.h
/// @brief The enabled specializations of std::hash ([unord.hash]).
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../cstddef"
#include "../type_traits"

namespace std {

template <typename T> struct hash;

namespace __etl {
// Folds the bytes of the object representation into size_t, which is 16 bits wide on AVR
inline size_t hash_bytes(const unsigned char *bytes, size_t count) noexcept {
    size_t result = 0;
    for (size_t i = 0; i < count; ++i)
        result = static_cast<size_t>(result * 31U + bytes[i]);
    return result;
}

template <typename T> struct hash_value {
    size_t operator()(T value) const noexcept {
        if constexpr (is_floating_point_v<T>) {
            if (value == T(0))
                return 0; // 0.0 and -0.0 are equal
#if __LDBL_MANT_DIG__ == 64
            // The x87 format has padding after its ten bytes of value
            const size_t count = is_same_v<T, long double> ? 10 : sizeof(T);
#else
            const size_t count = sizeof(T);
#endif
            return hash_bytes(reinterpret_cast<const unsigned char *>(&value), count);
        } else if constexpr (is_null_pointer_v<T>) {
            return 0;
        } else if constexpr (sizeof(T) <= sizeof(size_t)) {
            if constexpr (is_pointer_v<T>)
                return reinterpret_cast<__UINTPTR_TYPE__>(value);
            else
                return static_cast<size_t>(value);
        } else {
            return hash_bytes(reinterpret_cast<const unsigned char *>(&value), sizeof(T));
        }
    }
};

// A disabled specialization is neither constructible nor assignable
struct disabled_hash {
    disabled_hash() = delete;
    disabled_hash(const disabled_hash &) = delete;
    disabled_hash &operator=(const disabled_hash &) = delete;
};

template <typename T>
inline constexpr bool hashable_scalar =
    is_same_v<T, remove_cv_t<T>> && (is_arithmetic_v<T> || is_enum_v<T> || is_pointer_v<T> || is_null_pointer_v<T>);
} // namespace __etl

template <typename T> struct hash : conditional_t<__etl::hashable_scalar<T>, __etl::hash_value<T>, __etl::disabled_hash> {};

} // namespace std
