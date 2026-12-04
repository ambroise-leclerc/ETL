// <atomic>: the synopsis, memory orders, lock-free properties, aliases and the primary template
#include "../libstd_harness/harness.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory> // declares the primary template too
#include <type_traits>

using namespace std;

static_assert(static_cast<int>(memory_order::relaxed) == __ATOMIC_RELAXED);
static_assert(memory_order_consume == memory_order::consume && memory_order_acquire == memory_order::acquire);
static_assert(memory_order_release == memory_order::release && memory_order_acq_rel == memory_order::acq_rel);
static_assert(memory_order_relaxed == memory_order::relaxed && memory_order_seq_cst == memory_order::seq_cst);

// The macros and is_always_lock_free agree
template <typename T> constexpr bool agrees(int macro) {
    return (macro == 2) == atomic<T>::is_always_lock_free &&
           atomic<T>::is_always_lock_free == atomic_ref<T>::is_always_lock_free;
}
static_assert(agrees<bool>(ATOMIC_BOOL_LOCK_FREE) && agrees<char>(ATOMIC_CHAR_LOCK_FREE));
static_assert(agrees<char8_t>(ATOMIC_CHAR8_T_LOCK_FREE) && agrees<char16_t>(ATOMIC_CHAR16_T_LOCK_FREE));
static_assert(agrees<char32_t>(ATOMIC_CHAR32_T_LOCK_FREE) && agrees<wchar_t>(ATOMIC_WCHAR_T_LOCK_FREE));
static_assert(agrees<short>(ATOMIC_SHORT_LOCK_FREE) && agrees<int>(ATOMIC_INT_LOCK_FREE));
static_assert(agrees<long>(ATOMIC_LONG_LOCK_FREE) && agrees<long long>(ATOMIC_LLONG_LOCK_FREE));
static_assert(agrees<int *>(ATOMIC_POINTER_LOCK_FREE));
#if defined(__AVR__)
static_assert(ATOMIC_BOOL_LOCK_FREE == 0 && ATOMIC_CHAR_LOCK_FREE == 0 && ATOMIC_INT_LOCK_FREE == 0);
static_assert(!atomic<char>::is_always_lock_free && atomic_ref<long>::required_alignment == 1);
static_assert(sizeof(atomic<long long>) == sizeof(long long) && sizeof(atomic_flag) == 1);
#endif

// NOLINTBEGIN(bugprone-macro-parentheses): the arguments are types and identifiers
#define SAME_ALIAS(name, type) static_assert(is_same_v<name, atomic<type>>)
SAME_ALIAS(atomic_bool, bool);
SAME_ALIAS(atomic_char, char);
SAME_ALIAS(atomic_schar, signed char);
SAME_ALIAS(atomic_uchar, unsigned char);
SAME_ALIAS(atomic_short, short);
SAME_ALIAS(atomic_ushort, unsigned short);
SAME_ALIAS(atomic_int, int);
SAME_ALIAS(atomic_uint, unsigned);
SAME_ALIAS(atomic_long, long);
SAME_ALIAS(atomic_ulong, unsigned long);
SAME_ALIAS(atomic_llong, long long);
SAME_ALIAS(atomic_ullong, unsigned long long);
SAME_ALIAS(atomic_char8_t, char8_t);
SAME_ALIAS(atomic_char16_t, char16_t);
SAME_ALIAS(atomic_char32_t, char32_t);
SAME_ALIAS(atomic_wchar_t, wchar_t);
SAME_ALIAS(atomic_size_t, size_t);
SAME_ALIAS(atomic_ptrdiff_t, ptrdiff_t);
SAME_ALIAS(atomic_intmax_t, intmax_t);
SAME_ALIAS(atomic_uintmax_t, uintmax_t);
SAME_ALIAS(atomic_intptr_t, intptr_t);
SAME_ALIAS(atomic_uintptr_t, uintptr_t);
#define SAME_WIDTH(width)                                                                                                      \
    SAME_ALIAS(atomic_int##width##_t, int##width##_t);                                                                         \
    SAME_ALIAS(atomic_int_least##width##_t, int_least##width##_t);                                                             \
    SAME_ALIAS(atomic_int_fast##width##_t, int_fast##width##_t);                                                               \
    SAME_ALIAS(atomic_uint##width##_t, uint##width##_t);                                                                       \
    SAME_ALIAS(atomic_uint_least##width##_t, uint_least##width##_t);                                                           \
    SAME_ALIAS(atomic_uint_fast##width##_t, uint_fast##width##_t)
SAME_WIDTH(8);
SAME_WIDTH(16);
SAME_WIDTH(32);
SAME_WIDTH(64);
// NOLINTEND(bugprone-macro-parentheses)

struct triple {
    char a, b, c;
};
struct no_default {
    explicit constexpr no_default(int v) : value(v) {}
    int value;
};
struct padded {
    char tag;
    long value;
};

static_assert(!is_copy_constructible_v<atomic<int>> && !is_copy_assignable_v<atomic<int>>);
static_assert(!is_copy_constructible_v<atomic<triple>> && !is_move_constructible_v<atomic<int *>>);
static_assert(is_nothrow_default_constructible_v<atomic<triple>> && !is_default_constructible_v<atomic<no_default>>);
static_assert(is_same_v<atomic<triple>::value_type, triple> && is_same_v<atomic<bool>::value_type, bool>);
static_assert(is_nothrow_constructible_v<atomic<no_default>, no_default> && is_convertible_v<int, atomic<int>>);

constinit atomic<int> static_atomic{42};
constinit atomic<padded> static_padded{padded{1, 2}};

TEST_CASE("static and value initialization") {
    CHECK_EQ(static_atomic.load(), 42);
    CHECK_EQ(static_padded.load().value, 2);
    atomic<int> zero;
    CHECK_EQ(zero.load(), 0);
}

TEST_CASE("class types: load, store, exchange and compare-exchange, volatile too") {
    atomic<triple> a(triple{1, 2, 3});
    CHECK_EQ(a.load().b, 2);
    a = triple{4, 5, 6};
    CHECK_EQ(static_cast<triple>(a).c, 6);
    CHECK_EQ(a.exchange(triple{7, 8, 9}, memory_order_acq_rel).a, 4);
    triple expected{0, 0, 0};
    CHECK(!a.compare_exchange_strong(expected, triple{1, 1, 1}));
    CHECK_EQ(expected.c, 9);
    CHECK(a.compare_exchange_strong(expected, triple{1, 1, 1}, memory_order_release, memory_order_relaxed));
    CHECK_EQ(a.load(memory_order_relaxed).a, 1);

    volatile atomic<no_default> v(no_default{5});
    v.store(no_default{6}, memory_order_release);
    CHECK_EQ(v.load(memory_order_acquire).value, 6);
    no_default e{6};
    while (!v.compare_exchange_weak(e, no_default{7}, memory_order_acq_rel)) {}
    CHECK_EQ(v.load().value, 7);
    v.wait(no_default{6});
    v.notify_one();
    v.notify_all();
    CHECK_EQ(atomic_is_lock_free(&v), v.is_lock_free());
}

TEST_CASE("atomic<bool>") {
    atomic<bool> b(false);
    CHECK(!b.exchange(true));
    CHECK(b.load());
    bool expected = false;
    CHECK(!b.compare_exchange_strong(expected, false));
    CHECK(expected);
    b = false;
    CHECK(!static_cast<bool>(b));
}

#if defined(__has_builtin) && __has_builtin(__builtin_clear_padding)
TEST_CASE("padding bits take no part in compare-exchange and wait") {
    alignas(atomic_ref<padded>::required_alignment) padded object;
    __builtin_memset(&object, 0xff, sizeof(object));
    object.tag = 1;
    object.value = 2;
    padded expected;
    __builtin_memset(&expected, 0, sizeof(expected));
    expected.tag = 1;
    expected.value = 2;
    atomic_ref<padded> reference(object);
    CHECK(reference.compare_exchange_strong(expected, padded{3, 4}));
    CHECK_EQ(reference.load().value, 4);

    atomic<padded> a(padded{1, 2});
    __builtin_memset(&expected, 0x55, sizeof(expected));
    expected.tag = 1;
    expected.value = 2;
    CHECK(a.compare_exchange_strong(expected, padded{5, 6}));
    __builtin_memset(&expected, 0x55, sizeof(expected));
    expected.tag = 0;
    expected.value = 0;
    a.wait(expected); // the values differ
    CHECK(!a.compare_exchange_strong(expected, padded{0, 0}));
    CHECK_EQ(expected.value, 6);
}
#endif

TEST_CASE("fences and kill_dependency") {
    for (memory_order order : {memory_order_relaxed, memory_order_consume, memory_order_acquire, memory_order_release,
                               memory_order_acq_rel, memory_order_seq_cst}) {
        atomic_thread_fence(order);
        atomic_signal_fence(order);
    }
    CHECK_EQ(kill_dependency(3), 3);
}
