// Non-modifying sequence operations, std and ranges, against a direct computation of each result
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <algorithm>
#include <ranges>

using namespace std;
namespace r = std::ranges;
using fixtures::end_at;
using fixtures::input;
using fixtures::multipass;

namespace {

constexpr bool is_even(int v) { return v % 2 == 0; }
struct pt {
    int x, y;
};

constexpr bool finds() {
    int a[6] = {1, 3, 4, 3, 5, 3};
    const multipass first{a}, last{a + 6};
    bool ok = find(a, a + 6, 4) == a + 2 && find(a, a + 6, 9) == a + 6 && find_if(first, last, is_even).p == a + 2;
    ok = ok && find_if_not(a, a + 6, is_even) == a && find(a, a, 1) == a;
    ok = ok && r::find(a, 3) == a + 1 && r::find_if(r::subrange(first, last), is_even).p == a + 2;
    ok = ok && r::find_if_not(a, a + 6, is_even) == a;
    ok = ok && r::find(input{a}, end_at{a + 6}, 5).p == a + 4;
    ok = ok && r::find_last(a, 3).begin() == a + 5 && r::find_last(first, last, 4).begin().p == a + 2;
    ok = ok && r::find_last(a, 9).empty() && r::find_last_if(a, is_even).begin() == a + 2;
    ok = ok && r::find_last_if_not(first, last, is_even).begin().p == a + 5;
    ok = ok && count(a, a + 6, 3) == 3 && count_if(first, last, is_even) == 1 && r::count(a, 3) == 3;
    ok = ok && r::count_if(a, is_even) == 1 && r::contains(a, 5) && !r::contains(a, a + 4, 5);
    ok = ok && all_of(a, a + 6, [](int v) { return v > 0; }) && any_of(a, a + 6, is_even) && !none_of(a, a + 6, is_even);
    ok = ok && all_of(a, a, is_even) && !any_of(a, a, is_even) && none_of(a, a, is_even);
    ok = ok && !r::all_of(a, is_even) && r::any_of(a, is_even) && !r::none_of(a, is_even);
    const pt points[3] = {{1, 2}, {3, 4}, {5, 6}};
    ok = ok && r::find(points, 4, &pt::y) == points + 1 && r::count_if(points, is_even, &pt::y) == 3;
    return ok;
}
static_assert(finds());

constexpr bool sequences() {
    int a[8] = {1, 2, 1, 2, 3, 1, 2, 3};
    int p[3] = {1, 2, 3};
    int twos[2] = {2, 2};
    bool ok = search(a, a + 8, p, p + 3) == a + 2 && find_end(a, a + 8, p, p + 3) == a + 5;
    ok = ok && search(a, a + 8, twos, twos + 2) == a + 8 && find_end(a, a + 8, twos, twos + 2) == a + 8;
    ok = ok && search(a, a + 8, p, p) == a && find_end(a, a + 8, p, p) == a + 8 && search(a, a, p, p + 1) == a;
    ok = ok && r::search(a, p).begin() == a + 2 && r::search(a, p).end() == a + 5 && r::find_end(a, p).begin() == a + 5;
    ok = ok && r::find_end(a, twos).begin() == a + 8 && r::contains_subrange(a, p) && !r::contains_subrange(a, twos);
    ok = ok && r::contains_subrange(a, r::subrange(p, p));
    ok = ok && search(a, a + 8, p, p + 3, [](int x, int y) { return x == y; }) == a + 2;
    int run[6] = {5, 7, 7, 5, 7, 7};
    ok = ok && search_n(run, run + 6, 2, 7) == run + 1 && search_n(run, run + 6, 3, 7) == run + 6;
    ok = ok && search_n(run, run + 6, 0, 7) == run && search_n(run, run + 6, 1, 7) == run + 1;
    // A match after a failed candidate, with a predicate
    ok = ok && search_n(run + 1, run + 6, 2, 7, [](int x, int y) { return x == y; }) == run + 1;
    ok = ok && search_n(run + 2, run + 6, 2, 7, [](int x, int y) { return x == y; }) == run + 4;
    ok = ok && r::search_n(run, 2, 7).begin() == run + 1 && r::search_n(run, 3, 7).empty();
    ok = ok && find_first_of(a, a + 8, p + 2, p + 3) == a + 4 && r::find_first_of(a, r::subrange(p + 1, p + 3)) == a + 1;
    ok = ok && adjacent_find(run, run + 6) == run + 1 && adjacent_find(a, a + 8) == a + 8 && adjacent_find(a, a) == a;
    ok = ok && r::adjacent_find(run) == run + 1 && r::adjacent_find(a) == a + 8;
    ok = ok && r::starts_with(a, r::subrange(a, a + 3)) && !r::starts_with(a, p) && r::starts_with(a, r::subrange(a, a));
    ok = ok && r::ends_with(a, p) && !r::ends_with(a, twos) && !r::ends_with(p, a) && r::ends_with(a, r::subrange(a, a));
    ok = ok && r::ends_with(multipass{a}, multipass{a + 8}, multipass{p}, multipass{p + 3});
    int sum = 0;
    for_each(a, a + 3, [&](int v) { sum += v; });
    ok = ok && sum == 4 && for_each_n(a, 2, [&](int v) { sum += v; }) == a + 2 && sum == 7;
    auto each = r::for_each(p, [n = 0](int v) mutable { return n += v; });
    ok = ok && each.in == p + 3 && each.fun(0) == 6;
    auto each_n = r::for_each_n(p, 2, [&](int v) { sum += v; });
    return ok && each_n.in == p + 2 && sum == 10;
}
static_assert(sequences());

constexpr bool comparisons() {
    int a[4] = {1, 2, 3, 4};
    int b[4] = {1, 2, 9, 4};
    int c[3] = {1, 2, 3};
    bool ok = mismatch(a, a + 4, b).first == a + 2 && mismatch(a, a + 4, c, c + 3).first == a + 3;
    auto m = r::mismatch(a, c);
    ok = ok && m.in1 == a + 3 && m.in2 == c + 3 && !equal(a, a + 4, b) && equal(a, a + 3, c) && !equal(a, a + 4, c, c + 3);
    ok = ok && equal(a, a + 3, c, c + 3) && r::equal(c, r::subrange(a, a + 3)) && !r::equal(a, c);
    ok = ok && r::equal(multipass{a}, multipass{a + 3}, multipass{c}, multipass{c + 3});
    ok = ok && !r::equal(multipass{a}, multipass{a + 4}, multipass{c}, multipass{c + 3});
    int x[5] = {1, 2, 2, 3, 1};
    int y[5] = {2, 1, 3, 1, 2};
    int z[5] = {2, 1, 3, 3, 2};
    ok = ok && is_permutation(x, x + 5, y) && !is_permutation(x, x + 5, z) && is_permutation(x, x + 5, y, y + 5);
    ok = ok && !is_permutation(x, x + 5, y, y + 4) && r::is_permutation(x, y) && !r::is_permutation(x, z);
    ok = ok && r::is_permutation(multipass{x}, multipass{x + 5}, multipass{y}, multipass{y + 5});
    ok = ok && !r::is_permutation(multipass{x}, multipass{x + 5}, multipass{y}, multipass{y + 4});
    ok = ok && r::is_permutation(x, y, {}, [](int v) { return v + 1; }, [](int v) { return v + 1; });
    return ok && is_permutation(x, x, y, y);
}
static_assert(comparisons());

constexpr bool folds() {
    int a[4] = {1, 2, 3, 4};
    auto digits = [](int acc, int v) { return acc * 10 + v; };
    bool ok = r::fold_left(a, 0, digits) == 1234 && r::fold_left(a, a, 7, digits) == 7;
    ok = ok && r::fold_right(a, 0, [](int v, int acc) { return acc * 10 + v; }) == 4321;
    auto with = r::fold_left_with_iter(input{a}, end_at{a + 4}, 0L, [](long acc, int v) { return acc + v; });
    static_assert(is_same_v<decltype(with.value), long>);
    return ok && with.in.p == a + 4 && with.value == 10 && r::fold_right(a, a, 5, digits) == 5;
}
static_assert(folds());

// The folds which start from an element: an empty optional for an empty range
static_assert(__cpp_lib_ranges_fold == 202207L);
// The optionals read here are engaged: constant evaluation would reject the access otherwise
// NOLINTBEGIN(bugprone-unchecked-optional-access)
constexpr bool folds_from_an_element() {
    int a[4] = {1, 2, 3, 4};
    auto digits = [](int acc, int v) { return acc * 10 + v; };
    auto backwards = [](int v, int acc) { return acc * 10 + v; };
    bool ok = *r::fold_left_first(a, digits) == 1234 && !r::fold_left_first(a, a, digits);
    ok = ok && *r::fold_right_last(a, backwards) == 4321 && !r::fold_right_last(a, a, backwards);
    ok = ok && *r::fold_right_last(a, a + 1, backwards) == 1 && *r::fold_left_first(a, a + 1, digits) == 1;
    auto with = r::fold_left_first_with_iter(input{a}, end_at{a + 4}, [](long acc, int v) { return acc + v; });
    // The result type is that of the function, not that of the elements
    static_assert(is_same_v<decltype(with.value), std::optional<long>>);
    auto none = r::fold_left_first_with_iter(input{a}, end_at{a}, digits);
    return ok && with.in.p == a + 4 && *with.value == 10 && none.in.p == a && !none.value;
}
static_assert(folds_from_an_element());
// NOLINTEND(bugprone-unchecked-optional-access)

// Results over an rvalue range that is not borrowed are dangling
struct owner {
    int v[3] = {1, 2, 3};
    constexpr int *begin() { return v; }
    constexpr int *end() { return v + 3; }
};
static_assert(is_same_v<decltype(r::find(owner{}, 1)), r::dangling>);
static_assert(is_same_v<decltype(r::search(owner{}, owner{})), r::dangling>);
static_assert(is_same_v<decltype(r::mismatch(owner{}, owner{})), r::mismatch_result<r::dangling, r::dangling>>);
// The algorithm objects are not found by argument-dependent lookup
template <typename R>
concept adl_find = requires(R range) { find(range, 1); };
static_assert(!adl_find<r::subrange<int *>>);

} // namespace

TEST_CASE("non-modifying algorithms agree with a direct computation on pseudo-random inputs") {
    unsigned seed = 1;
    auto next = [&seed](unsigned bound) {
        seed = seed * 25173u + 13849u;
        return static_cast<int>((seed >> 3) % bound);
    };
    for (int round = 0; round < 300; ++round) {
        int a[12], p[3];
        const int n = next(13), m = next(4);
        for (int i = 0; i < n; ++i)
            a[i] = next(3);
        for (int i = 0; i < m; ++i)
            p[i] = next(3);
        int first = n, last = n;
        for (int i = 0; i + m <= n; ++i) {
            int k = 0;
            while (k < m && a[i + k] == p[k])
                ++k;
            if (k == m) {
                if (first == n)
                    first = i;
                last = i;
            }
        }
        if (m == 0) {
            first = 0;
            last = n;
        }
        CHECK(std::search(a, a + n, p, p + m) == a + first);
        CHECK(std::find_end(a, a + n, p, p + m) == a + last);
        CHECK(r::search(a, a + n, p, p + m).begin() == a + first);
        CHECK(r::find_end(a, a + n, p, p + m).begin() == a + last);
    }
}
