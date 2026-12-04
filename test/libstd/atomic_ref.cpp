// <atomic>: atomic_ref and its specializations
#include "../libstd_harness/harness.h"

#include <atomic>
#include <cstddef>
#include <type_traits>

using namespace std;

struct triple {
    char a, b, c;
};

// The value of an assignment, which is not to be written inside a condition
template <typename T> void expect(T actual, type_identity_t<T> wanted) { CHECK(actual == wanted); }

static_assert(is_nothrow_copy_constructible_v<atomic_ref<int>>);
static_assert(!is_copy_assignable_v<atomic_ref<int>> && !is_default_constructible_v<atomic_ref<int>>);
static_assert(!is_convertible_v<int &, atomic_ref<int>> && is_constructible_v<atomic_ref<int>, int &>);
static_assert(!is_constructible_v<atomic_ref<int>, int>);
static_assert(is_same_v<atomic_ref<triple>::value_type, triple>);
static_assert(is_same_v<atomic_ref<int>::difference_type, int> && is_same_v<atomic_ref<float>::difference_type, float>);
static_assert(is_same_v<atomic_ref<int *>::difference_type, ptrdiff_t> && is_same_v<atomic_ref<int *>::value_type, int *>);
static_assert(atomic_ref<long>::required_alignment >= alignof(long));

TEST_CASE("atomic_ref of a class type") {
    alignas(atomic_ref<triple>::required_alignment) triple object{1, 2, 3};
    const atomic_ref<triple> a(object);
    const atomic_ref<triple> copy(a);
    CHECK_EQ(copy.load().b, 2);
    a.store(triple{4, 5, 6}, memory_order_release);
    CHECK_EQ(object.c, 6);
    CHECK_EQ(static_cast<triple>(a).a, 4);
    expect((a = triple{7, 8, 9}).a, 7);
    CHECK_EQ(a.exchange(triple{1, 1, 1}).b, 8);
    triple expected{0, 0, 0};
    CHECK(!a.compare_exchange_strong(expected, triple{2, 2, 2}));
    CHECK(a.compare_exchange_strong(expected, triple{2, 2, 2}, memory_order_seq_cst, memory_order_relaxed));
    while (!a.compare_exchange_weak(expected, triple{3, 3, 3}, memory_order_acq_rel)) {}
    CHECK_EQ(object.a, 3);
    a.wait(triple{0, 0, 0});
    a.notify_one();
    a.notify_all();
    (void)a.is_lock_free();
}

TEST_CASE("atomic_ref of integers") {
    alignas(atomic_ref<long>::required_alignment) long object = 12;
    const atomic_ref<long> a(object);
    CHECK_EQ(a.fetch_add(3), 12);
    CHECK_EQ(a.fetch_sub(5), 15);
    CHECK_EQ(a.fetch_and(6), 10);
    CHECK_EQ(a.fetch_or(9), 2);
    CHECK_EQ(a.fetch_xor(1), 11);
    CHECK_EQ(a++, 10);
    CHECK_EQ(++a, 12);
    CHECK_EQ(a--, 12);
    CHECK_EQ(--a, 10);
    expect(a += 5, 15);
    expect(a -= 3, 12);
    expect(a &= 10, 8);
    expect(a |= 3, 11);
    expect(a ^= 2, 9);
    expect(a = 4, 4);
    CHECK_EQ(object, 4);
    unsigned char byte = 255;
    atomic_ref<unsigned char> small(byte);
    CHECK_EQ(++small, 0);
}

TEST_CASE("atomic_ref of pointers and floating-point values") {
    int values[8] = {};
    alignas(atomic_ref<int *>::required_alignment) int *pointer = values;
    const atomic_ref<int *> p(pointer);
    CHECK(p.fetch_add(3) == values);
    CHECK(p.fetch_sub(1) == values + 3);
    CHECK(p++ == values + 2);
    CHECK(++p == values + 4);
    CHECK(p-- == values + 4);
    CHECK(--p == values + 2);
    expect(p += 2, values + 4);
    expect(p -= 4, values);
    expect(p = values + 1, values + 1);
    CHECK(pointer == values + 1);

    alignas(atomic_ref<double>::required_alignment) double object = 1.5;
    const atomic_ref<double> a(object);
    CHECK(a.fetch_add(2) == 1.5);
    CHECK(a.fetch_sub(0.5) == 3.5);
    expect(a += 1, 4);
    expect(a -= 2, 2);
    expect(a = 6, 6);
    CHECK(object == 6);
    bool flag = false;
    atomic_ref<bool> b(flag);
    CHECK(!b.exchange(true));
    CHECK(flag);
}

// Trivially copyable but not assignable
struct constant {
    const int n;
};
// Its address is only given by __builtin_addressof
struct no_address {
    int n;
    void operator&() const = delete;
};

TEST_CASE("atomic_ref of a type which cannot be assigned") {
    alignas(atomic_ref<constant>::required_alignment) constant object{3};
    const atomic_ref<constant> a(object);
    CHECK_EQ(a.load().n, 3);
    a.store(constant{4});
    CHECK_EQ(a.exchange(constant{5}).n, 4);
    constant expected{5};
    CHECK(a.compare_exchange_strong(expected, constant{6}));
    CHECK_EQ(object.n, 6);
}

TEST_CASE("atomics of a type which deletes operator&") {
    atomic<no_address> a(no_address{1});
    CHECK_EQ(a.load().n, 1);
    a.store(no_address{2});
    CHECK_EQ(a.exchange(no_address{3}).n, 2);
    no_address expected{0};
    CHECK(!a.compare_exchange_strong(expected, no_address{4}));
    CHECK(a.compare_exchange_strong(expected, no_address{4}));
    a.wait(no_address{0});
    alignas(atomic_ref<no_address>::required_alignment) no_address object{7};
    CHECK_EQ(atomic_ref<no_address>(object).load().n, 7);
}

// No overflow of a signed type in the byte offset, even for addresses which are meaningless
TEST_CASE("atomic pointer arithmetic does not overflow") {
    short values[4] = {};
    atomic<short *> a(values);
    const ptrdiff_t largest = __PTRDIFF_MAX__;
    const ptrdiff_t smallest = -__PTRDIFF_MAX__ - 1;
    a.fetch_add(largest);
    a.fetch_sub(largest);
    CHECK(a.load() == values);
    a.fetch_sub(smallest);
    a.fetch_sub(smallest);
    a += largest;
    a -= largest;
    CHECK(a.load() == values);
    alignas(atomic_ref<short *>::required_alignment) short *pointer = values;
    const atomic_ref<short *> r(pointer);
    r.fetch_sub(smallest);
    r.fetch_sub(smallest);
    r += largest;
    r -= largest;
    CHECK(++r == values + 1);
    CHECK(r.fetch_sub(1) == values + 1);
    CHECK(pointer == values);
}

#if !defined(__AVR__)
// The success order is strengthened for the builtin, the failure order is kept
using std::__etl::atomic_success_order;
static_assert(atomic_success_order(memory_order::relaxed, memory_order::acquire) == memory_order::acquire);
static_assert(atomic_success_order(memory_order::release, memory_order::acquire) == memory_order::acq_rel);
static_assert(atomic_success_order(memory_order::consume, memory_order::acquire) == memory_order::acquire);
static_assert(atomic_success_order(memory_order::acq_rel, memory_order::seq_cst) == memory_order::seq_cst);
static_assert(atomic_success_order(memory_order::release, memory_order::relaxed) == memory_order::release);
static_assert(atomic_success_order(memory_order::seq_cst, memory_order::acquire) == memory_order::seq_cst);
#endif

#if __LDBL_MANT_DIG__ == 64
TEST_CASE("atomic_ref of an x87 long double ignores its padding") {
    alignas(atomic_ref<long double>::required_alignment) long double object = 1;
    __builtin_memset(reinterpret_cast<unsigned char *>(&object) + 10, 0xff, sizeof(object) - 10);
    long double expected = 1;
    CHECK(atomic_ref<long double>(object).compare_exchange_strong(expected, 2));
    CHECK(object == 2);
}
#endif
