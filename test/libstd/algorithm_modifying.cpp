// Mutating sequence operations and partitions, std and ranges
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <algorithm>
#include <ranges>

using namespace std;
namespace r = std::ranges;
using fixtures::bidirectional;
using fixtures::end_at;
using fixtures::input;
using fixtures::multipass;
using fixtures::proxy;

namespace {

constexpr bool is_even(int v) { return v % 2 == 0; }

template <size_t N, size_t M> constexpr bool same(const int (&a)[N], const int (&b)[M], size_t n = M) {
    for (size_t i = 0; i < n; ++i)
        if (a[i] != b[i])
            return false;
    return true;
}

struct move_only {
    int value = 0;
    constexpr move_only() = default;
    constexpr move_only(int v) : value(v) {}
    constexpr move_only(move_only &&o) noexcept : value(o.value) { o.value = -1; }
    constexpr move_only &operator=(move_only &&o) noexcept {
        value = o.value;
        o.value = -1;
        return *this;
    }
};

constexpr bool copies() {
    int a[4] = {1, 2, 3, 4};
    int b[6] = {};
    bool ok = copy(a, a + 4, b) == b + 4 && same(b, a) && copy_n(a, 2, b + 4) == b + 6 && b[5] == 2;
    ok = ok && copy_n(a, 0, b) == b && copy_if(a, a + 4, b, is_even) == b + 2 && b[0] == 2 && b[1] == 4;
    ok = ok && copy_backward(a, a + 4, b + 6) == b + 2 && b[2] == 1 && b[5] == 4;
    auto c = r::copy(input{a}, end_at{a + 4}, b);
    ok = ok && c.in.p == a + 4 && c.out == b + 4 && r::copy_n(a, 3, b).out == b + 3 && r::copy_n(a, -1, b).out == b;
    ok = ok && r::copy_if(a, b, is_even).out == b + 2 && r::copy_backward(a, b + 4).out == b && same(b, a);
    // Overlapping: copy_backward to the right, copy to the left
    int o[5] = {1, 2, 3, 4, 0};
    copy_backward(o, o + 4, o + 5);
    ok = ok && o[1] == 1 && o[4] == 4;
    copy(o + 1, o + 5, o);
    ok = ok && same(o, a);
    move_only m[3] = {1, 2, 3};
    move_only n[3];
    // The moved-from state is what is checked
    ok = ok && std::move(m, m + 3, n) == n + 3 && n[2].value == 3 && m[2].value == -1; // NOLINT(bugprone-use-after-move)
    ok = ok && std::move_backward(n, n + 3, m + 3) == m && m[0].value == 1;
    ok = ok && r::move(m, n).out == n + 3 && n[1].value == 2 && r::move_backward(n, m + 3).out == m && m[2].value == 3;
    int moves = 0;
    ok = ok && r::move(proxy{a, &moves}, proxy{a + 4, &moves}, b).out == b + 4 && moves == 4;
    // A proxy iterator whose reference is a value
    ok = ok && std::move(r::iterator_t<r::iota_view<int, int>>{}, r::iterator_t<r::iota_view<int, int>>{}, b) == b;
    return ok;
}
static_assert(copies());

constexpr bool transforms() {
    int a[4] = {1, 2, 3, 4};
    int b[4] = {};
    int e[4] = {2, 4, 6, 8};
    bool ok = transform(a, a + 4, b, [](int v) { return 2 * v; }) == b + 4 && same(b, e);
    ok = ok && transform(a, a + 4, a, b, [](int x, int y) { return x + y; }) == b + 4 && same(b, e);
    ok = ok && r::transform(a, b, [](int v) { return v + v; }).out == b + 4 && same(b, e);
    auto t = r::transform(a, r::subrange(a, a + 2), b, [](int x, int y) { return x * y; });
    ok = ok && t.in1 == a + 2 && t.in2 == a + 2 && t.out == b + 2 && b[1] == 4;
    replace(b, b + 4, 4, 0);
    replace_if(b, b + 4, [](int v) { return v == 1; }, 5);
    int e2[4] = {5, 0, 6, 8};
    ok = ok && same(b, e2) && r::replace(b, 0, 1) == b + 4 && r::replace_if(b, is_even, 7) == b + 4;
    int e3[4] = {5, 1, 7, 7};
    ok = ok && same(b, e3);
    int c[4] = {};
    ok = ok && replace_copy(b, b + 4, c, 7, 2) == c + 4 && c[3] == 2 && c[0] == 5;
    ok = ok && replace_copy_if(b, b + 4, c, is_even, 0) == c + 4 && same(c, e3);
    ok = ok && r::replace_copy(b, c, 5, 9).out == c + 4 && c[0] == 9 && r::replace_copy_if(b, c, is_even, 0).out == c + 4;
    fill(c, c + 4, 3);
    ok = ok && c[3] == 3 && fill_n(c, 2, 1) == c + 2 && c[2] == 3 && r::fill(c, 4) == c + 4 && r::fill_n(c, 1, 0) == c + 1;
    int n = 0;
    auto gen = [&n] { return ++n; };
    generate(c, c + 4, gen);
    ok = ok && same(c, a) && generate_n(c, 2, gen) == c + 2 && c[1] == 6;
    ok = ok && r::generate(c, gen) == c + 4 && c[3] == 10 && r::generate_n(c, 1, gen) == c + 1 && c[0] == 11;
    int x[2] = {1, 2}, y[2] = {3, 4};
    ok = ok && swap_ranges(x, x + 2, y) == y + 2 && x[0] == 3 && r::swap_ranges(x, y).in1 == x + 2 && x[0] == 1;
    std::iter_swap(x, y + 1);
    return ok && x[0] == 4 && y[1] == 1;
}
static_assert(transforms());

constexpr bool removals() {
    int a[7] = {1, 2, 2, 3, 2, 4, 4};
    int b[7] = {};
    int removed[4] = {1, 3, 4, 4};
    int uniq[5] = {1, 2, 3, 2, 4};
    bool ok = remove_copy(a, a + 7, b, 2) == b + 4 && same(b, removed);
    ok = ok && remove_copy_if(a, a + 7, b, is_even) == b + 2 && r::remove_copy(a, b, 2).out == b + 4;
    ok = ok && r::remove_copy_if(a, b, is_even).out == b + 2;
    ok = ok && unique_copy(a, a + 7, b) == b + 5 && same(b, uniq) && r::unique_copy(a, b).out == b + 5;
    // Single pass input, with a plain output and with a re-readable one
    ok = ok && r::unique_copy(input{a}, end_at{a + 7}, b).out == b + 5 && same(b, uniq);
    ok = ok && unique_copy(fixtures::legacy_input{a}, fixtures::legacy_input{a + 7}, b) == b + 5 && same(b, uniq);
    copy(a, a + 7, b);
    ok = ok && unique(b, b + 7) == b + 5 && same(b, uniq) && unique(b, b) == b;
    copy(a, a + 7, b);
    auto u = r::unique(b);
    ok = ok && u.begin() == b + 5 && u.end() == b + 7;
    copy(a, a + 7, b);
    ok = ok && remove(b, b + 7, 2) == b + 4 && same(b, removed);
    copy(a, a + 7, b);
    ok = ok && remove_if(b, b + 7, is_even) == b + 2 && b[1] == 3;
    copy(a, a + 7, b);
    ok = ok && r::remove(b, 2).begin() == b + 4 && same(b, removed);
    copy(a, a + 7, b);
    ok = ok && r::remove_if(multipass{b}, multipass{b + 7}, is_even).begin().p == b + 2;
    move_only m[4] = {1, 2, 1, 1};
    auto odd = r::remove_if(m, [](const move_only &v) { return v.value == 2; });
    return ok && odd.begin() == m + 3 && m[1].value == 1;
}
static_assert(removals());

// Every middle of every length, through forward, bidirectional and random access iterators
constexpr bool rotations() {
    for (int n = 0; n <= 7; ++n)
        for (int m = 0; m <= n; ++m) {
            int a[8] = {}, b[8] = {}, c[8] = {}, d[8] = {};
            for (int i = 0; i < n; ++i)
                a[i] = b[i] = c[i] = i;
            if (rotate(a, a + m, a + n) != a + (n - m))
                return false;
            auto f = r::rotate(multipass{b}, multipass{b + m}, multipass{b + n});
            if (f.begin().p != b + (n - m) || f.end().p != b + n)
                return false;
            if (rotate_copy(c, c + m, c + n, d) != d + n || r::rotate_copy(c, c + m, c + n, d).out != d + n)
                return false;
            for (int i = 0; i < n; ++i)
                if (a[i] != (i + m) % n || b[i] != a[i] || d[i] != a[i])
                    return false;
            reverse(bidirectional{c}, bidirectional{c + n});
            for (int i = 0; i < n; ++i)
                if (c[i] != n - 1 - i)
                    return false;
            r::reverse(c, c + n);
            reverse_copy(c, c + n, d);
            if (r::reverse_copy(c, c + n, d).in != c + n)
                return false;
            for (int i = 0; i < n; ++i)
                if (c[i] != i || d[i] != n - 1 - i)
                    return false;
        }
    return true;
}
static_assert(rotations());

template <typename Iterator> constexpr bool shifts() {
    for (int n = 0; n <= 9; ++n)
        for (int s = 0; s <= 10; ++s) {
            int a[9] = {}, b[9] = {};
            for (int i = 0; i < n; ++i)
                a[i] = b[i] = i + 1;
            const int kept = s < n ? n - s : 0;
            const auto left = shift_left(Iterator{a}, Iterator{a + n}, s);
            if (left.p != a + (s == 0 ? n : kept))
                return false;
            for (int i = 0; i < kept; ++i)
                if (a[i] != i + 1 + s)
                    return false;
            const auto right = r::shift_right(Iterator{b}, Iterator{b + n}, s);
            if (right.begin().p != b + (s < n ? s : (s == 0 ? 0 : n)) || right.end().p != b + n)
                return false;
            for (int i = s; i < n; ++i)
                if (b[i] != i - s + 1)
                    return false;
        }
    int a[4] = {1, 2, 3, 4};
    return r::shift_left(a, 1).end() == a + 3 && a[0] == 2 && shift_right(a, a + 4, 1) == a + 1;
}
static_assert(shifts<multipass>());
static_assert(shifts<bidirectional>());

template <typename Iterator> constexpr bool partitions() {
    for (int bits = 0; bits < 128; ++bits) {
        int a[7] = {}, b[7] = {};
        int evens = 0;
        for (int i = 0; i < 7; ++i) {
            a[i] = b[i] = 2 * i + ((bits >> i) & 1);
            evens += is_even(a[i]) ? 1 : 0;
        }
        if (is_partitioned(a, a + 7, is_even) != r::is_partitioned(a, is_even))
            return false;
        if (partition(Iterator{a}, Iterator{a + 7}, is_even).p != a + evens || !r::is_partitioned(a, is_even))
            return false;
        auto p = r::partition(Iterator{b}, Iterator{b + 7}, is_even);
        if (p.begin().p != b + evens || p.end().p != b + 7 || partition_point(b, b + 7, is_even) != b + evens ||
            r::partition_point(b, is_even) != b + evens)
            return false;
        int sum = 0;
        for (int i = 0; i < 7; ++i)
            sum += a[i] + b[i] - 2 * (2 * i + ((bits >> i) & 1));
        if (sum != 0)
            return false;
    }
    return true;
}
static_assert(partitions<multipass>());
static_assert(partitions<bidirectional>());

constexpr bool partition_copies() {
    int a[5] = {1, 2, 3, 4, 5};
    int yes[5] = {}, no[5] = {};
    auto p = partition_copy(a, a + 5, yes, no, is_even);
    auto q = r::partition_copy(a, yes, no, is_even);
    return p.first == yes + 2 && p.second == no + 3 && q.in == a + 5 && q.out1 == yes + 2 && q.out2 == no + 3 && yes[1] == 4 &&
           no[2] == 5;
}
static_assert(partition_copies());

struct counting_generator {
    using result_type = unsigned char;
    unsigned state = 7;
    static constexpr result_type min() { return 3; }
    static constexpr result_type max() { return 12; } // a range which is not a power of two
    result_type operator()() {
        state = state * 25173u + 13849u;
        return static_cast<result_type>(3 + (state >> 8) % 10);
    }
};

} // namespace

TEST_CASE("stable_partition keeps the relative order and applies the predicate once per element") {
    for (int bits = 0; bits < 512; ++bits) {
        int a[9] = {}, b[9] = {};
        for (int i = 0; i < 9; ++i)
            a[i] = b[i] = 2 * i + ((bits >> i) & 1);
        int calls = 0;
        auto counted = [&calls](int v) {
            ++calls;
            return is_even(v);
        };
        int *point = std::stable_partition(a, a + 9, counted);
        CHECK_EQ(calls, 9);
        auto result = r::stable_partition(bidirectional{b}, bidirectional{b + 9}, is_even);
        CHECK(result.begin().p - b == point - a);
        CHECK(result.end().p == b + 9);
        CHECK(r::is_partitioned(a, is_even));
        for (int i = 1; i < 9; ++i)
            if (a + i != point)
                CHECK(a[i - 1] < a[i]);
        for (int i = 0; i < 9; ++i)
            CHECK_EQ(a[i], b[i]);
    }
    int none[1] = {};
    CHECK(std::stable_partition(none, none, is_even) == none);
}

TEST_CASE("shuffle permutes and sample selects, with an unbiased use of the generator") {
    counting_generator g;
    unsigned positions[5][5] = {};
    for (int round = 0; round < 5000; ++round) {
        int a[5] = {0, 1, 2, 3, 4};
        if (round % 2)
            std::shuffle(a, a + 5, g);
        else
            CHECK(r::shuffle(a, g) == a + 5);
        unsigned seen = 0;
        for (int i = 0; i < 5; ++i) {
            seen |= 1u << a[i];
            ++positions[i][a[i]];
        }
        CHECK_EQ(seen, 31u);
    }
    for (auto &row : positions)
        for (unsigned n : row)
            CHECK(n > 700 && n < 1300);

    const int population[6] = {0, 1, 2, 3, 4, 5};
    unsigned chosen[6] = {};
    for (int round = 0; round < 3000; ++round) {
        int out[3] = {};
        CHECK(std::sample(population, population + 6, out, 3, g) == out + 3);
        CHECK(out[0] < out[1] && out[1] < out[2]); // stable over a forward population
        for (int v : out)
            ++chosen[v];
        // Reservoir sampling of a single pass population
        int copy[6] = {0, 1, 2, 3, 4, 5};
        CHECK(r::sample(input{copy}, end_at{copy + 6}, out, 3, g) == out + 3);
        CHECK(out[0] != out[1] && out[1] != out[2] && out[0] != out[2]);
        for (int v : out)
            ++chosen[v];
    }
    for (unsigned n : chosen)
        CHECK(n > 2600 && n < 3400);
    int out[8] = {};
    CHECK(r::sample(population, out, 8, g) == out + 6);
    CHECK(std::sample(population, population, out, 3, g) == out);
    CHECK(r::sample(input{nullptr}, end_at{nullptr}, out, 3, g) == out);
}

namespace {
// std is an associated namespace of this iterator: ranges::iter_swap must not be ambiguous with std::iter_swap
template <typename T> struct element_pointer {
    using value_type = T;
    using difference_type = ptrdiff_t;
    T *p;
    constexpr T &operator*() const { return *p; }
    constexpr element_pointer &operator++() {
        ++p;
        return *this;
    }
    constexpr element_pointer operator++(int) { return {p++}; }
};
constexpr bool iter_swaps() {
    pair<int, int> a[2] = {{1, 2}, {3, 4}};
    r::iter_swap(element_pointer<pair<int, int>>{a}, element_pointer<pair<int, int>>{a + 1});
    std::iter_swap(a, a + 1);
    return a[0].first == 1 && a[1].first == 3;
}
static_assert(iter_swaps());
} // namespace

namespace {
// A single pass population longer than its difference type can count
struct short_input {
    using value_type = int;
    using difference_type = signed char;
    int *p = nullptr;
    constexpr int &operator*() const { return *p; }
    constexpr short_input &operator++() {
        ++p;
        return *this;
    }
    constexpr void operator++(int) { ++p; }
    friend constexpr bool operator==(const short_input &i, const int *end) { return i.p == end; }
};
// Always 128: zero for the narrower bounds, the index 128 (once converted to -128) among 129 elements
struct high_bit_generator {
    using result_type = unsigned char;
    static constexpr result_type min() { return 0; }
    static constexpr result_type max() { return 255; }
    constexpr result_type operator()() { return 128; }
};
} // namespace

TEST_CASE("sample counts a population longer than the difference type") {
    int population[300] = {};
    for (int i = 0; i < 300; ++i)
        population[i] = i;
    int buffer[200];
    for (int &v : buffer)
        v = -1;
    int *const out = buffer + 150;
    high_bit_generator g;
    CHECK(r::sample(short_input{population}, static_cast<const int *>(population + 129), out, 1, g) == out + 1);
    CHECK(out[0] >= 0 && out[0] < 129);
    int written = 0;
    for (int v : buffer)
        written += v != -1;
    CHECK_EQ(written, 1);
    // std::sample: the type of the requested size may be narrower than the length of the population
    counting_generator uniform;
    CHECK(std::sample(population, population + 300, out, static_cast<signed char>(2), uniform) == out + 2);
    CHECK(out[0] < out[1] && out[1] < 300);
}
