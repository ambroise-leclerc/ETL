// The ranges algorithms on uninitialized storage and ranges::destroy ([specialized.algorithms])
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <memory>
#include <ranges>
#include <type_traits>

using namespace std;
namespace r = std::ranges;
using fixtures::end_at;
using fixtures::input;

namespace {

int alive = 0;
int constructions = 0;
int throw_at = 0; // the construction that throws, none when 0

void count_construction() {
#if defined(__cpp_exceptions)
    if (++constructions == throw_at)
        throw 1;
#else
    ++constructions;
#endif
    ++alive;
}

struct tracked {
    int value;
    tracked() : value(7) { count_construction(); }
    tracked(int v) : value(v) { count_construction(); }
    tracked(const tracked &o) : value(o.value) { count_construction(); }
    // NOLINTNEXTLINE(performance-noexcept-move-constructor,bugprone-exception-escape): the rollback under test
    tracked(tracked &&o) : value(o.value) {
        count_construction();
        o.value = -1;
    }
    ~tracked() { --alive; }
};

struct buffer {
    alignas(tracked) unsigned char bytes[4 * sizeof(tracked)];
    tracked *data() { return reinterpret_cast<tracked *>(bytes); }
    r::subrange<tracked *> three() { return {data(), data() + 3}; }
};

constexpr bool destroys() {
    struct counted {
        int *n;
        constexpr ~counted() {
            if (n)
                ++*n;
        }
    };
    int n = 0;
    allocator<counted> a;
    counted *p = a.allocate(3);
    for (int i = 0; i < 3; ++i)
        std::construct_at(p + i, &n);
    bool ok = r::destroy(p, p + 1) == p + 1 && r::destroy_n(p + 1, 1) == p + 2;
    ok = ok && r::destroy(r::subrange(p + 2, p + 3)) == p + 3;
    a.deallocate(p, 3);
    return ok && n == 3;
}
static_assert(destroys());

static_assert(is_same_v<r::uninitialized_copy_result<int *, long *>, r::in_out_result<int *, long *>>);
static_assert(is_same_v<r::uninitialized_copy_n_result<int *, long *>, r::in_out_result<int *, long *>>);
static_assert(is_same_v<r::uninitialized_move_result<int *, long *>, r::in_out_result<int *, long *>>);
static_assert(is_same_v<r::uninitialized_move_n_result<int *, long *>, r::in_out_result<int *, long *>>);

// A proxy reference cannot be the destination
template <typename I>
concept constructible_range = requires(I i) { r::uninitialized_default_construct(i, i); };
static_assert(constructible_range<tracked *>);
static_assert(!constructible_range<fixtures::proxy>);

int source_values[3] = {1, 2, 3};

// Each algorithm over three elements of raw storage; run checks its own result
template <typename Check> void each_algorithm(Check check) {
    check([](buffer &b) { CHECK(r::uninitialized_default_construct(b.data(), b.data() + 3) == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_default_construct(b.three()) == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_default_construct_n(b.data(), 3) == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_value_construct(b.data(), b.data() + 3) == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_value_construct(b.three()) == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_value_construct_n(b.data(), 3) == b.data() + 3); });
    check([](buffer &b) {
        auto c = r::uninitialized_copy(input{source_values}, end_at{source_values + 3}, b.data(), b.data() + 4);
        CHECK(c.in.p == source_values + 3 && c.out == b.data() + 3);
    });
    check([](buffer &b) {
        // The output bounds the copy
        auto c = r::uninitialized_copy(source_values, b.three());
        CHECK(c.in == source_values + 3 && c.out == b.data() + 3);
    });
    check([](buffer &b) {
        auto c = r::uninitialized_copy_n(source_values, 3, b.data(), b.data() + 4);
        CHECK(c.in == source_values + 3 && c.out == b.data() + 3);
    });
    check([](buffer &b) {
        auto c = r::uninitialized_move(source_values, source_values + 3, b.data(), b.data() + 3);
        CHECK(c.in == source_values + 3 && c.out == b.data() + 3);
    });
    check([](buffer &b) { CHECK(r::uninitialized_move(source_values, b.three()).out == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_move_n(source_values, 3, b.data(), b.data() + 4).out == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_fill(b.data(), b.data() + 3, 5) == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_fill(b.three(), 5) == b.data() + 3); });
    check([](buffer &b) { CHECK(r::uninitialized_fill_n(b.data(), 3, 5) == b.data() + 3); });
}

} // namespace

TEST_CASE("ranges uninitialized algorithms construct the whole range, ranges::destroy ends it") {
    each_algorithm([](auto run) {
        buffer b;
        constructions = 0;
        run(b);
        CHECK_EQ(constructions, 3);
        CHECK_EQ(alive, 3);
        CHECK(r::destroy(b.three()) == b.data() + 3);
        CHECK_EQ(alive, 0);
    });
}

TEST_CASE("the shorter of the two ranges ends a copy") {
    buffer b;
    auto c = r::uninitialized_copy(source_values, source_values + 3, b.data(), b.data() + 2);
    CHECK(c.in == source_values + 2 && c.out == b.data() + 2);
    CHECK_EQ(alive, 2);
    r::destroy_n(b.data(), 2);
    auto n = r::uninitialized_copy_n(source_values, 3, b.data(), b.data() + 1);
    CHECK(n.in == source_values + 1 && n.out == b.data() + 1);
    r::destroy_at(b.data());
    CHECK(r::uninitialized_fill_n(b.data(), 0, 1) == b.data());
    CHECK_EQ(alive, 0);
}

#if defined(__cpp_exceptions)
TEST_CASE("a throwing construction of a ranges algorithm destroys the elements already built") {
    each_algorithm([](auto run) {
        for (int failing = 1; failing <= 3; ++failing) {
            constructions = 0;
            throw_at = failing;
            buffer b;
            bool thrown = false;
            try {
                run(b);
            } catch (int) { thrown = true; }
            throw_at = 0;
            CHECK(thrown);
            CHECK_EQ(alive, 0);
        }
    });
}
#endif

TEST_CASE("ranges::uninitialized_fill builds const elements") {
    alignas(int) unsigned char bytes[2 * sizeof(int)];
    const int *p = reinterpret_cast<const int *>(bytes);
    CHECK(r::uninitialized_fill(p, p + 2, 4) == p + 2);
    CHECK_EQ(p[0] + p[1], 8);
    CHECK(r::uninitialized_value_construct_n(p, 2) == p + 2);
    CHECK_EQ(p[1], 0);
}

// [algorithms.results]: ranges::in_out_result, the target of the result aliases
namespace {
constexpr bool results() {
    int a[2] = {};
    const r::in_out_result<int *, int> source{a, 3};
    r::in_out_result<const int *, long> copied = source;
    r::in_out_result<const int *, long> moved = r::in_out_result<int *, int>{a + 1, 4};
    auto [in, out] = moved;
    return copied.in == a && copied.out == 3 && in == a + 1 && out == 4;
}
static_assert(results());
struct nothing {};
static_assert(sizeof(r::in_out_result<int *, nothing>) == sizeof(int *));
static_assert(!is_convertible_v<r::in_out_result<int, int>, r::in_out_result<int *, int>>);
} // namespace
