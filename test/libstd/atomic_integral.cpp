// <atomic>: the integral, pointer and floating-point specializations and the non-member functions
#include "../libstd_harness/harness.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

using namespace std;

namespace {

template <typename Atomic, typename T>
concept has_fetch_add = requires(Atomic &a, T v) { a.fetch_add(v); };
template <typename T>
concept has_free_and = requires(atomic<T> *a, typename atomic<T>::value_type v) { atomic_fetch_and(a, v); };
template <typename T>
concept has_increment = requires(atomic<T> &a) { ++a; };

// The value of an assignment, which is not to be written inside a condition
template <typename T> void expect(T actual, type_identity_t<T> wanted) { CHECK(actual == wanted); }

static_assert(!has_increment<bool> && !has_increment<double> && has_increment<int> && has_increment<int *>);
static_assert(has_free_and<int> && !has_free_and<int *> && !has_free_and<float>);
static_assert(has_fetch_add<atomic<float>, float>);

// Every member operator, on the volatile and non-volatile object
template <typename T, typename Atomic> void integral_operations() {
    static_assert(is_same_v<typename atomic<T>::value_type, T> && is_same_v<typename atomic<T>::difference_type, T>);
    Atomic a(T{12});
    CHECK(a.fetch_add(T{3}) == T{12});
    CHECK(a.fetch_sub(T{5}, memory_order_relaxed) == T{15});
    CHECK(a.fetch_and(T{6}, memory_order_acquire) == T{10});
    CHECK(a.fetch_or(T{9}, memory_order_release) == T{2});
    CHECK(a.fetch_xor(T{1}, memory_order_acq_rel) == T{11});
    CHECK(a.load() == T{10});
    CHECK(a++ == T{10});
    CHECK(++a == T{12});
    CHECK(a-- == T{12});
    CHECK(--a == T{10});
    expect(a += T{5}, T{15});
    expect(a -= T{3}, T{12});
    expect(a &= T{10}, T{8});
    expect(a |= T{3}, T{11});
    expect(a ^= T{2}, T{9});
    a = numeric_limits<T>::max(); // wraps without undefined behaviour
    CHECK(++a == numeric_limits<T>::min());
    expect(a -= T{1}, numeric_limits<T>::max());
    CHECK(a.exchange(T{1}) == numeric_limits<T>::max());
    T expected{2};
    CHECK(!a.compare_exchange_strong(expected, T{3}));
    CHECK(expected == T{1});
    CHECK(a.compare_exchange_strong(expected, T{3}));
    a.wait(T{1});
    a.notify_one();
    a.notify_all();
}

template <typename T> void integral_free_functions() {
    atomic<T> a(T{12});
    volatile atomic<T> v(T{12});
    const auto run = [](auto *object) {
        atomic_store(object, T{12});
        atomic_store_explicit(object, T{12}, memory_order_release);
        CHECK(atomic_load(object) == T{12});
        CHECK(atomic_load_explicit(object, memory_order_acquire) == T{12});
        CHECK(atomic_exchange(object, T{13}) == T{12});
        CHECK(atomic_exchange_explicit(object, T{12}, memory_order_seq_cst) == T{13});
        T expected{12};
        CHECK(atomic_compare_exchange_strong(object, &expected, T{14}));
        CHECK(!atomic_compare_exchange_strong_explicit(object, &expected, T{15}, memory_order_seq_cst, memory_order_relaxed));
        CHECK(expected == T{14});
        while (!atomic_compare_exchange_weak(object, &expected, T{15})) {}
        expected = T{15};
        while (!atomic_compare_exchange_weak_explicit(object, &expected, T{12}, memory_order_acq_rel, memory_order_acquire)) {}
        CHECK(atomic_fetch_add(object, T{1}) == T{12});
        CHECK(atomic_fetch_add_explicit(object, T{1}, memory_order_relaxed) == T{13});
        CHECK(atomic_fetch_sub(object, T{1}) == T{14});
        CHECK(atomic_fetch_sub_explicit(object, T{1}, memory_order_relaxed) == T{13});
        CHECK(atomic_fetch_and(object, T{10}) == T{12});
        CHECK(atomic_fetch_and_explicit(object, T{10}, memory_order_relaxed) == T{8});
        CHECK(atomic_fetch_or(object, T{1}) == T{8});
        CHECK(atomic_fetch_or_explicit(object, T{2}, memory_order_relaxed) == T{9});
        CHECK(atomic_fetch_xor(object, T{1}) == T{11});
        CHECK(atomic_fetch_xor_explicit(object, T{1}, memory_order_relaxed) == T{10});
        atomic_wait(object, T{0});
        atomic_wait_explicit(object, T{0}, memory_order_acquire);
        atomic_notify_one(object);
        atomic_notify_all(object);
        CHECK_EQ(atomic_is_lock_free(object), object->is_lock_free());
    };
    run(&a);
    run(&v);
    const atomic<T> &constant = a;
    CHECK(atomic_load(&constant) == T{11});
}

template <typename T> void integral() {
    integral_operations<T, atomic<T>>();
    integral_operations<T, volatile atomic<T>>();
    integral_free_functions<T>();
}

template <typename Atomic> void pointer_operations() {
    int values[8] = {};
    Atomic a(values);
    CHECK(a.fetch_add(3) == values);
    CHECK(a.fetch_sub(1, memory_order_relaxed) == values + 3);
    CHECK(a++ == values + 2);
    CHECK(++a == values + 4);
    CHECK(a-- == values + 4);
    CHECK(--a == values + 2);
    expect(a += 5, values + 7);
    expect(a -= 7, values);
    CHECK(a.exchange(values + 1) == values);
    int *expected = values + 1;
    CHECK(a.compare_exchange_strong(expected, values + 2));
    CHECK(atomic_fetch_add(&a, 2) == values + 2);
    CHECK(atomic_fetch_sub_explicit(&a, 1, memory_order_seq_cst) == values + 4);
    a = values;
    CHECK(static_cast<int *>(a) == values);
    a.wait(values + 1);
}

template <typename T, typename Atomic> void floating_operations() {
    static_assert(is_same_v<typename atomic<T>::difference_type, T>);
    Atomic a(T(1.5));
    CHECK(a.fetch_add(T(2)) == T(1.5));
    CHECK(a.fetch_sub(T(0.5), memory_order_relaxed) == T(3.5));
    expect(a += T(1), T(4));
    expect(a -= T(2), T(2));
    CHECK(atomic_fetch_add(&a, T(1)) == T(2));
    CHECK(atomic_fetch_sub_explicit(&a, T(1), memory_order_seq_cst) == T(3));
    a = T(7);
    T expected = T(7);
    CHECK(a.compare_exchange_strong(expected, T(8)));
    CHECK(a.exchange(T(9)) == T(8));
    CHECK(static_cast<T>(a) == T(9));
    // The comparisons are on the representation: a NaN equals itself, zeros differ
    a = numeric_limits<T>::quiet_NaN();
    expected = a.load();
    CHECK(a.compare_exchange_strong(expected, T(0)));
    expected = -T(0);
    CHECK(!a.compare_exchange_strong(expected, T(1)));
}

} // namespace

static_assert(is_standard_layout_v<atomic<int>> && is_standard_layout_v<atomic<int *>> && is_standard_layout_v<atomic<float>>);
static_assert(is_trivially_destructible_v<atomic<long>> && sizeof(atomic<long>) == sizeof(long));

TEST_CASE("character specializations") {
    integral<char>();
    integral<signed char>();
    integral<unsigned char>();
    integral<char8_t>();
    integral<char16_t>();
    integral<char32_t>();
    integral<wchar_t>();
}

TEST_CASE("integer specializations") {
    integral<short>();
    integral<unsigned short>();
    integral<int>();
    integral<unsigned>();
    integral<long>();
    integral<unsigned long>();
    integral<long long>();
    integral<unsigned long long>();
}

TEST_CASE("pointer specialization") {
    static_assert(is_same_v<atomic<int *>::difference_type, ptrdiff_t> && is_same_v<atomic<int *>::value_type, int *>);
    pointer_operations<atomic<int *>>();
    pointer_operations<volatile atomic<int *>>();
    atomic<void (*)()> function(nullptr); // not an object pointer: no arithmetic
    CHECK(function.load() == nullptr);
}

TEST_CASE("floating-point specializations") {
    floating_operations<float, atomic<float>>();
    floating_operations<float, volatile atomic<float>>();
    floating_operations<double, atomic<double>>();
    floating_operations<long double, atomic<long double>>();
}
