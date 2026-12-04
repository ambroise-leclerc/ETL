/// @file atomic_core.h
/// @brief Target dependent primitives of <atomic>.
///
/// AVR has no read-modify-write instruction usable here and no libatomic: single byte loads and stores are plain
/// instructions between compiler barriers, every other operation saves SREG, disables interrupts, operates and
/// restores SREG. No object is lock-free there. The other targets use the compiler __atomic_* builtins.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include "../cstddef"
#include "../cstdint"
#include "../type_traits"

namespace std {

enum class memory_order : int { relaxed, consume, acquire, release, acq_rel, seq_cst };

inline constexpr memory_order memory_order_relaxed = memory_order::relaxed;
inline constexpr memory_order memory_order_consume = memory_order::consume;
inline constexpr memory_order memory_order_acquire = memory_order::acquire;
inline constexpr memory_order memory_order_release = memory_order::release;
inline constexpr memory_order memory_order_acq_rel = memory_order::acq_rel;
inline constexpr memory_order memory_order_seq_cst = memory_order::seq_cst;

namespace __etl {

/// Order of a failed compare-exchange given a single order
constexpr memory_order atomic_failure_order(memory_order order) noexcept {
    if (order == memory_order::acq_rel) {
        return memory_order::acquire;
    }
    return order == memory_order::release ? memory_order::relaxed : order;
}

/// Success order given to the compiler, which wants it at least as strong as the failure order. C++ does not: the
/// success order is strengthened, the failure order is never weakened.
constexpr memory_order atomic_success_order(memory_order success, memory_order failure) noexcept {
    if (failure == memory_order::seq_cst) {
        return failure;
    }
    if (failure == memory_order::relaxed) {
        return success;
    }
    if (success == memory_order::release) {
        return memory_order::acq_rel;
    }
    return success < failure ? failure : success;
}

/// Bytes spanned by a number of elements, modulo the size of an address: no signed overflow
template <typename E> constexpr uintptr_t atomic_byte_offset(ptrdiff_t offset) noexcept {
    return static_cast<uintptr_t>(static_cast<uintptr_t>(offset) * sizeof(E));
}
/// Pointer arithmetic on the address: the result may lie outside of the array, which is not undefined behaviour here
template <typename E> E *atomic_move_pointer(E *pointer, uintptr_t bytes) noexcept {
    return reinterpret_cast<E *>(reinterpret_cast<uintptr_t>(pointer) + bytes);
}

#if defined(__AVR__)
template <typename T> inline constexpr size_t atomic_alignment = alignof(T);
template <typename T> inline constexpr bool atomic_always_lock_free = false;
#else
/// Objects of a power of two size up to 16 bytes are aligned on their size, as lock-free instructions require
template <typename T>
inline constexpr size_t atomic_alignment =
    (sizeof(T) <= 16 && (sizeof(T) & (sizeof(T) - 1)) == 0 && sizeof(T) > alignof(T)) ? sizeof(T) : alignof(T);
template <typename T> inline constexpr bool atomic_always_lock_free = __atomic_always_lock_free(sizeof(T), nullptr);
#endif

template <typename T> bool atomic_is_lock_free([[maybe_unused]] const volatile T *object) noexcept {
#if defined(__AVR__)
    return false;
#else
    if constexpr (atomic_always_lock_free<T>) {
        return true;
    } else {
        return __atomic_is_lock_free(sizeof(T), const_cast<const T *>(object));
    }
#endif
}

/// Uninitialized storage for a value which needs not be default constructible
template <typename T> union atomic_buffer {
    char none;
    T value;
    atomic_buffer() noexcept : none() {}
};

/// Zeroes the padding bits, which take no part in the comparisons of compare-exchange and wait. Without
/// __builtin_clear_padding (Clang), only the padding of the x87 long double is known.
template <typename T>
inline constexpr bool atomic_may_have_padding =
    !has_unique_object_representations_v<T> && !is_same_v<T, float> && !is_same_v<T, double>;

template <typename T> void atomic_clear_padding([[maybe_unused]] T *value) noexcept {
    if constexpr (atomic_may_have_padding<T>) {
#if defined(__has_builtin) && __has_builtin(__builtin_clear_padding)
        __builtin_clear_padding(value);
#elif __LDBL_MANT_DIG__ == 64
        if constexpr (is_same_v<T, long double>) {
            __builtin_memset(reinterpret_cast<unsigned char *>(value) + 10, 0, sizeof(T) - 10);
        }
#endif
    }
}

template <typename T> bool atomic_same_representation(const T *left, const T *right) noexcept {
    return __builtin_memcmp(static_cast<const void *>(left), static_cast<const void *>(right), sizeof(T)) == 0;
}

template <typename T> void atomic_copy(T *to, const T *from) noexcept {
    __builtin_memcpy(static_cast<void *>(to), static_cast<const void *>(from), sizeof(T));
}

#if defined(__AVR__)

inline void atomic_barrier() noexcept { __asm__ __volatile__("" ::: "memory"); }

/// Saves SREG and masks the interrupts. The "memory" clobbers keep the accesses inside the section.
inline uint8_t atomic_lock() noexcept {
    uint8_t status;
    __asm__ __volatile__("in %0, __SREG__\n\tcli" : "=r"(status)::"memory");
    return status;
}
/// Restores SREG: sections nest, and interrupts stay masked if they already were
inline void atomic_unlock(uint8_t status) noexcept { __asm__ __volatile__("out __SREG__, %0" ::"r"(status) : "memory"); }

template <typename T> T atomic_load(const volatile T *object, memory_order) noexcept {
    atomic_buffer<T> result;
    if constexpr (sizeof(T) == 1) {
        atomic_barrier();
        const uint8_t byte = *reinterpret_cast<const volatile uint8_t *>(object);
        atomic_barrier();
        __builtin_memcpy(static_cast<void *>(__builtin_addressof(result.value)), &byte, 1);
    } else {
        const uint8_t status = atomic_lock();
        atomic_copy(__builtin_addressof(result.value), const_cast<const T *>(object));
        atomic_unlock(status);
    }
    return result.value;
}

template <typename T> void atomic_store(volatile T *object, T value, memory_order) noexcept {
    atomic_clear_padding(__builtin_addressof(value));
    if constexpr (sizeof(T) == 1) {
        uint8_t byte;
        __builtin_memcpy(&byte, static_cast<const void *>(__builtin_addressof(value)), 1);
        atomic_barrier();
        *reinterpret_cast<volatile uint8_t *>(object) = byte;
        atomic_barrier();
    } else {
        const uint8_t status = atomic_lock();
        atomic_copy(const_cast<T *>(object), __builtin_addressof(value));
        atomic_unlock(status);
    }
}

template <typename T> T atomic_exchange(volatile T *object, T value, memory_order) noexcept {
    atomic_clear_padding(__builtin_addressof(value));
    atomic_buffer<T> previous;
    const uint8_t status = atomic_lock();
    atomic_copy(__builtin_addressof(previous.value), const_cast<const T *>(object));
    atomic_copy(const_cast<T *>(object), __builtin_addressof(value));
    atomic_unlock(status);
    return previous.value;
}

template <typename T>
bool atomic_compare_exchange(volatile T *object, T *expected, T desired, bool, memory_order, memory_order) noexcept {
    atomic_clear_padding(__builtin_addressof(desired));
    atomic_buffer<T> wanted;
    atomic_copy(__builtin_addressof(wanted.value), expected);
    atomic_clear_padding(__builtin_addressof(wanted.value));

    atomic_buffer<T> current;
    const uint8_t status = atomic_lock();
    atomic_copy(__builtin_addressof(current.value), const_cast<const T *>(object));
    atomic_clear_padding(__builtin_addressof(current.value));
    const bool equal = atomic_same_representation(__builtin_addressof(current.value), __builtin_addressof(wanted.value));
    if (equal) {
        atomic_copy(const_cast<T *>(object), __builtin_addressof(desired));
    } else {
        atomic_copy(expected, const_cast<const T *>(object));
    }
    atomic_unlock(status);
    return equal;
}

/// Replaces *object by operation(*object) in one critical section and returns the previous value
template <typename T, typename Operation> T atomic_update(volatile T *object, Operation operation, memory_order) noexcept {
    const uint8_t status = atomic_lock();
    T *target = const_cast<T *>(object);
    const T previous = *target;
    *target = operation(previous);
    atomic_unlock(status);
    return previous;
}

template <typename T> T atomic_fetch_add(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(
        object, [value](T old) { return static_cast<T>(static_cast<uintmax_t>(old) + static_cast<uintmax_t>(value)); }, order);
}
template <typename T> T atomic_fetch_sub(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(
        object, [value](T old) { return static_cast<T>(static_cast<uintmax_t>(old) - static_cast<uintmax_t>(value)); }, order);
}
template <typename T> T atomic_fetch_and(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(object, [value](T old) { return static_cast<T>(old & value); }, order);
}
template <typename T> T atomic_fetch_or(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(object, [value](T old) { return static_cast<T>(old | value); }, order);
}
template <typename T> T atomic_fetch_xor(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(object, [value](T old) { return static_cast<T>(old ^ value); }, order);
}
/// bytes is a displacement modulo the size of an address
template <typename E> E *atomic_fetch_advance(E *volatile *object, uintptr_t bytes, memory_order order) noexcept {
    return atomic_update(object, [bytes](E *old) { return atomic_move_pointer(old, bytes); }, order);
}
template <typename T> T atomic_fetch_add_floating(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(object, [value](T old) { return old + value; }, order);
}
template <typename T> T atomic_fetch_sub_floating(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(object, [value](T old) { return old - value; }, order);
}

inline bool atomic_test_and_set(volatile uint8_t *flag, memory_order order) noexcept {
    return atomic_update(flag, [](uint8_t) { return uint8_t{1}; }, order) != 0;
}
inline void atomic_clear(volatile uint8_t *flag, memory_order order) noexcept { atomic_store(flag, uint8_t{0}, order); }

inline void atomic_pause() noexcept {}

#else // !defined(__AVR__)

/// The builtins get a type with padding as bytes: Clang would otherwise copy a long double without them
template <typename T> struct __attribute__((__may_alias__)) alignas(atomic_alignment<T>) atomic_bytes {
    unsigned char data[sizeof(T)];
};
template <typename T> struct atomic_representation_of {
    using type = conditional_t<atomic_may_have_padding<T>, atomic_bytes<T>, T>;
    // sizeof completes atomic_bytes<T>: Clang 18 takes an incomplete type for one which is not trivially copyable
    static_assert(sizeof(type) == sizeof(T));
};
template <typename T> using atomic_representation = typename atomic_representation_of<T>::type;

template <typename T> volatile atomic_representation<T> *atomic_as_representation(volatile T *object) noexcept {
    return reinterpret_cast<volatile atomic_representation<T> *>(object);
}
template <typename T> const volatile atomic_representation<T> *atomic_as_representation(const volatile T *object) noexcept {
    return reinterpret_cast<const volatile atomic_representation<T> *>(object);
}
template <typename T> atomic_representation<T> *atomic_as_representation(T *value) noexcept {
    return reinterpret_cast<atomic_representation<T> *>(value);
}

template <typename T> T atomic_load(const volatile T *object, memory_order order) noexcept {
    atomic_buffer<T> result;
    __atomic_load(atomic_as_representation(object), atomic_as_representation(__builtin_addressof(result.value)),
                  static_cast<int>(order));
    return result.value;
}

template <typename T> void atomic_store(volatile T *object, T value, memory_order order) noexcept {
    atomic_clear_padding(__builtin_addressof(value));
    __atomic_store(atomic_as_representation(object), atomic_as_representation(__builtin_addressof(value)),
                   static_cast<int>(order));
}

template <typename T> T atomic_exchange(volatile T *object, T value, memory_order order) noexcept {
    atomic_clear_padding(__builtin_addressof(value));
    atomic_buffer<T> previous;
    __atomic_exchange(atomic_as_representation(object), atomic_as_representation(__builtin_addressof(value)),
                      atomic_as_representation(__builtin_addressof(previous.value)), static_cast<int>(order));
    return previous.value;
}

template <typename T>
bool atomic_compare_exchange(volatile T *object, T *expected, T desired, bool weak, memory_order success,
                             memory_order failure) noexcept {
    atomic_clear_padding(__builtin_addressof(desired));
    atomic_buffer<T> wanted;
    atomic_copy(__builtin_addressof(wanted.value), expected);
    atomic_clear_padding(__builtin_addressof(wanted.value));

    atomic_buffer<T> probe;
    atomic_copy(__builtin_addressof(probe.value), __builtin_addressof(wanted.value));
    const int succeeded = static_cast<int>(atomic_success_order(success, failure));
    while (true) {
        atomic_buffer<T> found;
        atomic_copy(__builtin_addressof(found.value), __builtin_addressof(probe.value));
        if (__atomic_compare_exchange(
                atomic_as_representation(object), atomic_as_representation(__builtin_addressof(found.value)),
                atomic_as_representation(__builtin_addressof(desired)), weak, succeeded, static_cast<int>(failure))) {
            return true;
        }
        if constexpr (atomic_may_have_padding<T>) {
            atomic_buffer<T> value;
            atomic_copy(__builtin_addressof(value.value), __builtin_addressof(found.value));
            atomic_clear_padding(__builtin_addressof(value.value));
            if (atomic_same_representation(__builtin_addressof(value.value), __builtin_addressof(wanted.value))) {
                // Only the padding of the object differs (atomic_ref of an object written without it)
                atomic_copy(__builtin_addressof(probe.value), __builtin_addressof(found.value));
                continue;
            }
        }
        atomic_copy(expected, __builtin_addressof(found.value));
        return false;
    }
}

template <typename T> T atomic_fetch_add(volatile T *object, T value, memory_order order) noexcept {
    return __atomic_fetch_add(object, value, static_cast<int>(order));
}
template <typename T> T atomic_fetch_sub(volatile T *object, T value, memory_order order) noexcept {
    return __atomic_fetch_sub(object, value, static_cast<int>(order));
}
template <typename T> T atomic_fetch_and(volatile T *object, T value, memory_order order) noexcept {
    return __atomic_fetch_and(object, value, static_cast<int>(order));
}
template <typename T> T atomic_fetch_or(volatile T *object, T value, memory_order order) noexcept {
    return __atomic_fetch_or(object, value, static_cast<int>(order));
}
template <typename T> T atomic_fetch_xor(volatile T *object, T value, memory_order order) noexcept {
    return __atomic_fetch_xor(object, value, static_cast<int>(order));
}
/// bytes is a displacement modulo the size of an address, as the builtin counts it
template <typename E> E *atomic_fetch_advance(E *volatile *object, uintptr_t bytes, memory_order order) noexcept {
    return __atomic_fetch_add(object, static_cast<ptrdiff_t>(bytes), static_cast<int>(order));
}

template <typename T, typename Operation>
T atomic_update(volatile T *object, Operation operation, memory_order order) noexcept {
    T previous = atomic_load(object, memory_order::relaxed);
    while (
        !atomic_compare_exchange(object, &previous, static_cast<T>(operation(previous)), true, order, memory_order::relaxed)) {}
    return previous;
}
template <typename T> T atomic_fetch_add_floating(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(object, [value](T old) { return old + value; }, order);
}
template <typename T> T atomic_fetch_sub_floating(volatile T *object, T value, memory_order order) noexcept {
    return atomic_update(object, [value](T old) { return old - value; }, order);
}

inline bool atomic_test_and_set(volatile uint8_t *flag, memory_order order) noexcept {
    return __atomic_test_and_set(flag, static_cast<int>(order));
}
inline void atomic_clear(volatile uint8_t *flag, memory_order order) noexcept { __atomic_clear(flag, static_cast<int>(order)); }

inline void atomic_pause() noexcept {
#if defined(__i386__) || defined(__x86_64__)
    __builtin_ia32_pause();
#endif
}

#endif // defined(__AVR__)

/// Waiting is polling: there is no scheduler to block on, so notifications have nothing to do.
template <typename T> void atomic_wait(const volatile T *object, T old, memory_order order) noexcept {
    atomic_clear_padding(__builtin_addressof(old));
    while (true) {
        T value = atomic_load(object, order);
        atomic_clear_padding(__builtin_addressof(value));
        if (!atomic_same_representation(__builtin_addressof(value), __builtin_addressof(old))) {
            return;
        }
        atomic_pause();
    }
}

} // namespace __etl
} // namespace std
