// Sorting, binary searches, merges, set operations, heaps, minima, lexicographical orders and permutations
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <algorithm>
#include <functional>
#include <ranges>

using namespace std;
namespace r = std::ranges;
using fixtures::bidirectional;
using fixtures::end_at;
using fixtures::input;
using fixtures::multipass;

namespace {

struct item {
    int key = 0;
    int order = 0;
};

struct move_only {
    int value = 0;
    constexpr move_only() = default;
    constexpr move_only(int v) : value(v) {}
    move_only(move_only &&) = default;
    move_only &operator=(move_only &&) = default;
};

unsigned seed = 3;
int next_value(unsigned bound) {
    seed = seed * 25173u + 13849u;
    return static_cast<int>((seed >> 3) % bound);
}

template <typename T> constexpr bool sorted_keys(const T *a, int n) {
    for (int i = 1; i < n; ++i)
        if (a[i] < a[i - 1])
            return false;
    return true;
}

constexpr bool sorts() {
    int a[40] = {};
    for (int i = 0; i < 40; ++i)
        a[i] = (i * 29) % 40;
    sort(a, a + 40);
    bool ok = sorted_keys(a, 40) && is_sorted(a, a + 40) && r::is_sorted(a) && is_sorted_until(a, a + 40) == a + 40;
    ok = ok && r::sort(a, r::greater{}) == a + 40 && a[0] == 39 && r::is_sorted_until(a) == a + 1;
    ok = ok && r::sort(a, {}, [](int v) { return -v; }) == a + 40 && a[39] == 0;
    partial_sort(a, a + 5, a + 40);
    ok = ok && a[0] == 0 && a[4] == 4 && r::partial_sort(a, a + 3, greater<>{}) == a + 40 && a[2] == 37;
    nth_element(a, a + 20, a + 40);
    ok = ok && a[20] == 20 && r::nth_element(a, a + 7, greater<>{}) == a + 40 && a[7] == 32;
    int out[3] = {};
    ok = ok && partial_sort_copy(a, a + 40, out, out + 3) == out + 3 && out[2] == 2;
    auto pc = r::partial_sort_copy(a, out);
    ok = ok && pc.in == a + 40 && pc.out == out + 3 && out[0] == 0;
    ok = ok && r::partial_sort_copy(r::subrange(a, a), out).out == out;
    return ok;
}
static_assert(sorts());

constexpr bool searches() {
    const int a[7] = {1, 2, 2, 2, 5, 5, 8};
    bool ok = lower_bound(a, a + 7, 2) == a + 1 && upper_bound(a, a + 7, 2) == a + 4 && binary_search(a, a + 7, 5);
    ok = ok && !binary_search(a, a + 7, 3) && !binary_search(a, a, 3) && !binary_search(a, a + 7, 9);
    auto er = equal_range(multipass{const_cast<int *>(a)}, multipass{const_cast<int *>(a) + 7}, 5);
    ok = ok && er.first.p == a + 4 && er.second.p == a + 6;
    ok = ok && r::lower_bound(a, 3) == a + 4 && r::upper_bound(a, 8) == a + 7 && r::binary_search(a, 8);
    ok = ok && r::equal_range(a, 2).size() == 3 && r::equal_range(a, 0).empty() && !r::binary_search(a, 0);
    const item items[3] = {{1, 0}, {3, 0}, {5, 0}};
    return ok && r::lower_bound(items, 3, {}, &item::key) == items + 1 && r::equal_range(items, 5, {}, &item::key).size() == 1;
}
static_assert(searches());

// A single-pass input which counts how far it has been advanced
struct counting_input {
    using iterator_category = std::input_iterator_tag;
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    using pointer = const int *;
    using reference = const int &;
    const int *p;
    int *steps;
    constexpr const int &operator*() const { return *p; }
    constexpr counting_input &operator++() {
        ++p;
        ++*steps;
        return *this;
    }
    constexpr counting_input operator++(int) {
        counting_input old = *this;
        ++*this;
        return old;
    }
    friend constexpr bool operator==(const counting_input &a, const counting_input &b) { return a.p == b.p; }
};
constexpr bool intersection_stops_at_the_first_end() {
    const int a[2] = {1, 5}; // the range ends before the 5
    const int b[4] = {1, 2, 3, 4};
    int o[1] = {};
    int steps1 = 0;
    int steps2 = 0;
    std::set_intersection(counting_input{a, &steps1}, counting_input{a + 1, &steps1}, counting_input{b, &steps2},
                          counting_input{b + 4, &steps2}, o);
    return o[0] == 1 && steps1 == 1 && steps2 == 1;
}
static_assert(intersection_stops_at_the_first_end());

constexpr bool merges() {
    const int a[4] = {1, 2, 2, 5};
    const int b[4] = {2, 3, 5, 7};
    int o[8] = {};
    auto check = [&o](int *end, auto... expected) {
        const int e[] = {expected...};
        return end - o == static_cast<ptrdiff_t>(sizeof...(expected)) && equal(o, end, e);
    };
    bool ok = check(merge(a, a + 4, b, b + 4, o), 1, 2, 2, 2, 3, 5, 5, 7);
    ok = ok && check(r::merge(a, b, o).out, 1, 2, 2, 2, 3, 5, 5, 7);
    ok = ok && check(set_union(a, a + 4, b, b + 4, o), 1, 2, 2, 3, 5, 7) && check(r::set_union(a, b, o).out, 1, 2, 2, 3, 5, 7);
    ok = ok && check(set_intersection(a, a + 4, b, b + 4, o), 2, 5);
    auto si = r::set_intersection(a, b, o);
    ok = ok && check(si.out, 2, 5) && si.in1 == a + 4 && si.in2 == b + 4;
    ok = ok && check(set_difference(a, a + 4, b, b + 4, o), 1, 2);
    auto sd = r::set_difference(a, b, o);
    ok = ok && check(sd.out, 1, 2) && sd.in == a + 4;
    ok = ok && check(set_symmetric_difference(a, a + 4, b, b + 4, o), 1, 2, 3, 7);
    ok = ok && check(r::set_symmetric_difference(a, b, o).out, 1, 2, 3, 7);
    ok = ok && includes(a, a + 4, a + 1, a + 3) && !includes(a, a + 4, b, b + 4) && includes(a, a, b, b);
    return ok && r::includes(a, r::subrange(a + 1, a + 4)) && !r::includes(r::subrange(a, a + 2), a);
}
static_assert(merges());

constexpr bool heaps() {
    int a[9] = {3, 1, 4, 1, 5, 9, 2, 6, 5};
    make_heap(a, a + 9);
    bool ok = is_heap(a, a + 9) && a[0] == 9 && r::is_heap(a) && is_heap_until(a, a + 9) == a + 9;
    pop_heap(a, a + 9);
    ok = ok && a[8] == 9 && is_heap(a, a + 8) && r::is_heap_until(a) == a + 8;
    push_heap(a, a + 9);
    ok = ok && is_heap(a, a + 9);
    sort_heap(a, a + 9);
    ok = ok && sorted_keys(a, 9) && r::make_heap(a, r::greater{}) == a + 9 && a[0] == 1;
    ok = ok && r::pop_heap(a, r::greater{}) == a + 9 && r::push_heap(a, r::greater{}) == a + 9;
    ok = ok && r::is_heap(a, r::greater{}) && r::sort_heap(a, r::greater{}) == a + 9 && a[0] == 9 && a[8] == 1;
    make_heap(a, a);
    pop_heap(a, a);
    push_heap(a, a + 1);
    return ok && is_heap(a, a);
}
static_assert(heaps());

constexpr bool extrema() {
    int a[6] = {3, 1, 4, 1, 5, 5};
    bool ok = min_element(a, a + 6) == a + 1 && max_element(a, a + 6) == a + 4 && minmax_element(a, a + 6).first == a + 1;
    ok = ok && minmax_element(a, a + 6).second == a + 5 && min_element(a, a) == a;
    ok = ok && r::min_element(a) == a + 1 && r::max_element(a) == a + 4 && r::minmax_element(a).max == a + 5;
    const int x = 2, y = 2;
    ok = ok && &std::min(x, y) == &x && &std::max(x, y) == &x && &minmax(x, y).first == &x && &minmax(x, y).second == &y;
    ok = ok && &r::min(x, y) == &x && &r::max(x, y) == &x && &r::minmax(x, y).min == &x && &r::minmax(x, y).max == &y;
    ok = ok && std::min(3, 2) == 2 && std::max(3, 2, greater<>{}) == 2 && std::min({4, 2, 8}) == 2 && std::max({4, 2, 8}) == 8;
    ok = ok && minmax({4, 2, 8}).first == 2 && minmax({4, 2, 8}).second == 8;
    ok = ok && r::min({4, 2, 8}) == 2 && r::max({4, 2, 8}) == 8 && r::minmax({4, 2, 8}).max == 8;
    ok = ok && r::min(a) == 1 && r::max(a) == 5 && r::minmax(a).min == 1 && r::minmax(a).max == 5;
    int s[4] = {2, 9, 1, 9};
    r::subrange single(input{s}, end_at{s + 4});
    ok = ok && r::max(r::subrange(input{s}, end_at{s + 4})) == 9 && r::minmax(r::subrange(input{s}, end_at{s + 4})).min == 1;
    ok = ok && std::clamp(5, 1, 3) == 3 && std::clamp(0, 1, 3) == 1 && std::clamp(2, 1, 3) == 2;
    ok = ok && r::clamp(5, 1, 3) == 3 && r::clamp(0, 1, 3) == 1 && r::clamp(item{2}, item{1}, item{3}, {}, &item::key).key == 2;
    // Of equivalent elements: the first minimum, the last maximum of minmax
    const item ties[5] = {{1, 0}, {2, 1}, {1, 2}, {2, 3}, {1, 4}};
    auto mm = r::minmax_element(ties, {}, &item::key);
    ok = ok && mm.min == ties && mm.max == ties + 3;
    ok = ok && r::minmax(ties, {}, &item::key).min.order == 0 && r::minmax(ties, {}, &item::key).max.order == 3;
    return ok && r::max(ties, {}, &item::key).order == 1 && r::min(ties, {}, &item::key).order == 0;
}
static_assert(extrema());

constexpr bool lexicographical() {
    const int a[3] = {1, 2, 3}, b[3] = {1, 2, 4};
    bool ok = lexicographical_compare(a, a + 3, b, b + 3) && !lexicographical_compare(b, b + 3, a, a + 3);
    ok = ok && lexicographical_compare(a, a + 2, a, a + 3) && !lexicographical_compare(a, a + 3, a, a + 3);
    ok = ok && r::lexicographical_compare(a, b) && r::lexicographical_compare(b, a, r::greater{});
    ok = ok && lexicographical_compare_three_way(a, a + 3, b, b + 3) < 0;
    ok = ok && lexicographical_compare_three_way(a, a + 3, a, a + 2) > 0;
    ok = ok && lexicographical_compare_three_way(a, a + 2, a, a + 3) < 0;
    return ok && lexicographical_compare_three_way(a, a + 3, a, a + 3) == 0;
}
static_assert(lexicographical());

constexpr bool permutations() {
    int a[4] = {1, 2, 3, 4};
    int count = 1;
    while (next_permutation(a, a + 4))
        ++count;
    bool ok = count == 24 && a[0] == 1 && a[3] == 4;
    ok = ok && !prev_permutation(a, a + 4) && a[0] == 4 && a[3] == 1;
    auto p = r::next_permutation(a);
    ok = ok && !p.found && p.in == a + 4 && a[0] == 1;
    ok = ok && r::next_permutation(bidirectional{a}, bidirectional{a + 4}).found && a[3] == 3;
    ok = ok && r::prev_permutation(a).found && a[3] == 4;
    int repeated[3] = {1, 1, 2};
    count = 1;
    while (r::next_permutation(repeated).found)
        ++count;
    return ok && count == 3 && !next_permutation(a, a) && !next_permutation(a, a + 1);
}
static_assert(permutations());

} // namespace

TEST_CASE("the sorts order pseudo-random inputs, within n log n comparisons") {
    static int a[600], b[600];
    for (int round = 0; round < 200; ++round) {
        const int n = next_value(round < 150 ? 70 : 600);
        const unsigned values = round % 3 == 0 ? 4 : 10000;
        long sum = 0;
        for (int i = 0; i < n; ++i)
            sum += a[i] = b[i] = next_value(values);
        long comparisons = 0;
        auto less = [&comparisons](int x, int y) {
            ++comparisons;
            return x < y;
        };
        std::sort(a, a + n, less);
        CHECK(sorted_keys(a, n));
        CHECK(comparisons <= 30L * n + 100);
        for (int i = 0; i < n; ++i)
            sum -= a[i];
        CHECK_EQ(sum, 0L);
        const int k = n ? next_value(static_cast<unsigned>(n)) : 0;
        int c[600];
        copy(b, b + n, c);
        r::nth_element(c, c + k, c + n);
        if (n)
            CHECK_EQ(c[k], a[k]);
        for (int i = 0; i < n; ++i)
            CHECK(i < k ? c[i] <= c[k] : c[i] >= c[k]);
        copy(b, b + n, c);
        std::partial_sort(c, c + k, c + n);
        CHECK(equal(c, c + k, a));
        copy(b, b + n, c);
        std::make_heap(c, c + n);
        std::sort_heap(c, c + n);
        CHECK(equal(c, c + n, a));
    }
    // Inputs which defeat a naive quicksort
    for (int pattern = 0; pattern < 4; ++pattern) {
        for (int i = 0; i < 600; ++i)
            a[i] = pattern == 0 ? i : pattern == 1 ? 600 - i : pattern == 2 ? 1 : (i < 300 ? i : 600 - i);
        long comparisons = 0;
        r::sort(a, [&comparisons](int x, int y) {
            ++comparisons;
            return x < y;
        });
        CHECK(sorted_keys(a, 600));
        CHECK(comparisons < 30000);
    }
}

TEST_CASE("stable_sort and inplace_merge keep the order of equivalent elements, without allocating") {
    for (int round = 0; round < 200; ++round) {
        item a[120];
        const int n = next_value(121);
        for (int i = 0; i < n; ++i)
            a[i] = {next_value(7), i};
        auto stable = [](const item *first, int size) {
            for (int i = 1; i < size; ++i)
                if (first[i].key < first[i - 1].key ||
                    (first[i].key == first[i - 1].key && first[i].order < first[i - 1].order))
                    return false;
            return true;
        };
        item b[120];
        copy(a, a + n, b);
        r::stable_sort(b, b + n, {}, &item::key);
        CHECK(stable(b, n));
        std::stable_sort(a, a + n, [](const item &x, const item &y) { return x.key < y.key; });
        CHECK(stable(a, n));
        const int middle = n ? next_value(static_cast<unsigned>(n + 1)) : 0;
        for (int i = 0; i < n; ++i)
            a[i] = {next_value(7), i};
        auto by_key = [](const item &x, const item &y) { return x.key < y.key; };
        std::stable_sort(a, a + middle, by_key);
        std::stable_sort(a + middle, a + n, by_key);
        copy(a, a + n, b);
        std::inplace_merge(a, a + middle, a + n, by_key);
        CHECK(stable(a, n));
        CHECK(r::inplace_merge(b, b + middle, b + n, {}, &item::key) == b + n);
        CHECK(stable(b, n));
    }
    int values[6] = {2, 4, 6, 1, 3, 5};
    std::inplace_merge(bidirectional{values}, bidirectional{values + 3}, bidirectional{values + 6});
    CHECK(sorted_keys(values, 6));
}

TEST_CASE("move only elements are sorted by swaps") {
    move_only a[30];
    for (int i = 0; i < 30; ++i)
        a[i].value = (i * 17) % 30;
    r::sort(a, {}, &move_only::value);
    for (int i = 0; i < 30; ++i)
        CHECK_EQ(a[i].value, i);
    r::stable_sort(a, r::greater{}, &move_only::value);
    CHECK_EQ(a[0].value, 29);
    r::nth_element(a, a + 3, {}, &move_only::value);
    CHECK_EQ(a[3].value, 3);
}

TEST_CASE("a zip view of proxy references sorts by its first component") {
    int keys[20], values[20];
    for (int i = 0; i < 20; ++i) {
        keys[i] = (i * 7) % 20;
        values[i] = 100 + keys[i];
    }
    auto zipped = std::views::zip(keys, values);
    r::sort(zipped, {}, [](const auto &t) { return get<0>(t); });
    for (int i = 0; i < 20; ++i) {
        CHECK_EQ(keys[i], i);
        CHECK_EQ(values[i], 100 + i);
    }
}

namespace {
// M. D. McIlroy, "A killer adversary for quicksort": values are decided as late as the comparisons allow
struct adversary {
    int value[512];
    int solid = 0;
    int candidate = 0;
    long comparisons = 0;
    static constexpr int gas = 512;
    adversary() {
        for (int &v : value)
            v = gas;
    }
    bool less(int x, int y) {
        ++comparisons;
        if (value[x] == gas && value[y] == gas)
            value[x == candidate ? x : y] = solid++;
        if (value[x] == gas)
            candidate = x;
        else if (value[y] == gas)
            candidate = y;
        return value[x] < value[y];
    }
};
} // namespace

TEST_CASE("an adversarial comparison leaves sort and nth_element within their bounds") {
    for (int select = 0; select < 2; ++select) {
        adversary a;
        int index[512];
        for (int i = 0; i < 512; ++i)
            index[i] = i;
        auto less = [&a](int x, int y) { return a.less(x, y); };
        if (select)
            std::nth_element(index, index + 256, index + 512, less);
        else
            std::sort(index, index + 512, less);
        // A plain quicksort needs more than 60000 comparisons
        CHECK(a.comparisons < 30000);
        if (select) {
            for (int i = 0; i < 512; ++i)
                CHECK(i < 256 ? a.value[index[i]] <= a.value[index[256]] : a.value[index[i]] >= a.value[index[256]]);
        } else {
            for (int i = 1; i < 512; ++i)
                CHECK(a.value[index[i - 1]] <= a.value[index[i]]);
        }
    }
}

namespace {
// A projection which takes a non-const reference: the merge must not add const to the pivot
bool merges_with_mutable_projection() {
    auto self = [](int &v) { return v; };
    int a[3] = {2, 1, 3};
    r::inplace_merge(a, a + 1, {}, self);
    bool ok = a[0] == 1 && a[1] == 2 && a[2] == 3;
    int b[7] = {1, 4, 6, 7, 2, 3, 5}; // both cuts: the longer part first, then the longer part second
    r::inplace_merge(b, b + 4, {}, self);
    int c[7] = {2, 5, 6, 1, 3, 4, 7};
    r::inplace_merge(c, c + 3, {}, self);
    for (int i = 0; i < 7; ++i)
        ok = ok && b[i] == i + 1 && c[i] == i + 1;
    int d[40] = {};
    for (int i = 0; i < 40; ++i)
        d[i] = (i * 29) % 40;
    r::stable_sort(d, {}, self);
    return ok && sorted_keys(d, 40);
}
} // namespace

TEST_CASE("inplace_merge and stable_sort keep the reference type given to the projection") {
    CHECK(merges_with_mutable_projection());
}
