// as_rvalue, as_const, enumerate, elements, join, join_with, lazy_split and split
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <ranges>

using namespace std;
namespace r = std::ranges;
namespace v = std::views;

namespace {

template <typename R, size_t N> constexpr bool equals(R &&range, const int (&expected)[N]) {
    size_t i = 0;
    for (auto &&e : range) {
        if (i >= N || static_cast<int>(e) != expected[i])
            return false;
        ++i;
    }
    return i == N;
}

constexpr bool rvalue_const() {
    int a[3] = {1, 2, 3};
    auto rv = a | v::as_rvalue;
    static_assert(is_same_v<r::range_reference_t<decltype(rv)>, int &&> && r::random_access_range<decltype(rv)>);
    bool ok = equals(rv, {1, 2, 3}) && rv.size() == 3 && r::borrowed_range<decltype(rv)>;
    static_assert(is_same_v<decltype(v::iota(0, 2) | v::as_rvalue), r::iota_view<int, int>>);
    auto cv = a | v::as_const;
    static_assert(r::constant_range<decltype(cv)> && is_same_v<r::range_reference_t<decltype(cv)>, const int &>);
    static_assert(is_same_v<decltype(cv), r::ref_view<const int[3]>>);
    static_assert(is_same_v<decltype(v::empty<int> | v::as_const), r::empty_view<const int>>);
    static_assert(is_same_v<decltype(v::all(a) | v::as_const), r::ref_view<const int[3]>>);
    auto f = a | v::filter([](int i) { return i > 1; });
    auto cf = f | v::as_const;
    static_assert(r::constant_range<decltype(cf)>);
    ok = ok && equals(cf, {2, 3}) && equals(cv, {1, 2, 3});
    r::as_const_view view(v::all(a));
    return ok && view.size() == 3 && equals(view, {1, 2, 3});
}
static_assert(rvalue_const());

constexpr bool enumerated() {
    int a[3] = {5, 6, 7};
    auto e = a | v::enumerate;
    static_assert(r::random_access_range<decltype(e)> && r::common_range<decltype(e)> && r::sized_range<decltype(e)>);
    bool ok = e.size() == 3;
    ptrdiff_t n = 0;
    for (auto [index, value] : e) {
        ok = ok && index == n && value == a[n];
        value += 10;
        ++n;
    }
    ok = ok && a[2] == 17 && get<0>(e[2]) == 2 && e.begin().index() == 0 && e.begin().base() == a;
    ok = ok && e.end() - e.begin() == 3 && e.begin() < e.end() && get<1>(*(e.end() - 1)) == 17;
    auto moved = iter_move(e.begin());
    return ok && get<1>(moved) == 15;
}
static_assert(enumerated());

constexpr bool elements() {
    pair<int, int> p[3] = {{1, 10}, {2, 20}, {3, 30}};
    auto k = p | v::keys;
    auto val = p | v::values;
    static_assert(r::random_access_range<decltype(k)> && r::borrowed_range<decltype(k)>);
    bool ok = equals(k, {1, 2, 3}) && equals(val, {10, 20, 30}) && k.size() == 3 && val[2] == 30;
    ok = ok && equals(p | v::elements<1>, {10, 20, 30}) && val.end() - val.begin() == 3 && k.begin() < k.end();
    return ok;
}
static_assert(elements());

constexpr bool joined() {
    int a[3][2] = {{1, 2}, {3, 4}, {5, 6}};
    auto j = a | v::join;
    static_assert(r::bidirectional_range<decltype(j)> && r::common_range<decltype(j)>);
    bool ok = equals(j, {1, 2, 3, 4, 5, 6}) && j.back() == 6 && equals(j | v::reverse, {6, 5, 4, 3, 2, 1});
    // A range of prvalue ranges, cached by the view
    auto made = v::iota(1, 4) | v::transform([](int i) { return v::iota(0, i); });
    auto jm = made | v::join;
    static_assert(r::input_range<decltype(jm)> && !r::forward_range<decltype(jm)>);
    ok = ok && equals(jm, {0, 0, 1, 0, 1, 2});
    int pattern[1] = {0};
    auto jw = a | v::join_with(v::all(pattern));
    static_assert(r::bidirectional_range<decltype(jw)>);
    ok = ok && equals(jw, {1, 2, 0, 3, 4, 0, 5, 6}) && equals(jw | v::reverse, {6, 5, 0, 4, 3, 0, 2, 1});
    ok = ok && equals(a | v::join_with(9), {1, 2, 9, 3, 4, 9, 5, 6});
    ok = ok && equals(made | v::join_with(7), {0, 7, 0, 1, 7, 0, 1, 2});
    return ok;
}
static_assert(joined());

template <typename R> constexpr long long digest(R &&parts) {
    long long result = 0;
    for (auto &&part : parts) {
        int value = 0;
        for (int e : part)
            value = value * 10 + e;
        result = result * 100 + value + 1;
    }
    return result;
}

constexpr bool splits() {
    int a[7] = {1, 0, 2, 3, 0, 4, 0};
    // parts: {1}, {2,3}, {4}, {}
    bool ok = digest(a | v::split(0)) == (((2LL * 100 + 24) * 100 + 5) * 100 + 1);
    ok = ok && digest(a | v::lazy_split(0)) == digest(a | v::split(0));
    int pattern[2] = {0, 2};
    ok = ok && digest(a | v::split(v::all(pattern))) == 2LL * 100 + 3041; // {1}, {3,0,4,0}
    ok = ok && digest(a | v::lazy_split(v::all(pattern))) == digest(a | v::split(v::all(pattern)));
    auto s = a | v::split(0);
    static_assert(r::forward_range<decltype(s)> && r::common_range<decltype(s)>);
    ok = ok && (*s.begin()).size() == 1 && s.begin().base() == a;
    // An input range, split by a pattern of one element
    auto in = r::subrange(fixtures::input{a}, fixtures::end_at{a + 7});
    ok = ok && digest(std::move(in) | v::lazy_split(0)) == digest(a | v::split(0));
    // The empty pattern splits every element apart
    int b[3] = {1, 2, 3};
    ok = ok && digest(b | v::split(v::empty<int>)) == 20304L && digest(b | v::lazy_split(v::empty<int>)) == 20304L;
    return ok;
}
static_assert(splits());

} // namespace

TEST_CASE("composite adaptors") {
    CHECK(rvalue_const());
    CHECK(enumerated());
    CHECK(elements());
    CHECK(joined());
    CHECK(splits());
}

namespace {
constexpr bool lazy_split_inner_operations() {
    int a[5] = {1, 2, 0, 3, 4};
    auto s = a | v::lazy_split(0);
    auto group = *s.begin();
    auto i = group.begin();
    auto j = i;
    ++j;
    bool ok = i == i && !(i == j) && ranges::iter_move(i) == 1;
    ranges::iter_swap(i, j);
    return ok && a[0] == 2 && a[1] == 1;
}
static_assert(lazy_split_inner_operations());

// Over a single pass base, reading a group which follows a delimiter exhausts the base while that group is still the
// current one: the end is not reached before the increment which closes it (LWG 4249)
constexpr bool lazy_split_single_pass_end() {
    int a[5] = {1, 0, 2, 0, 3};
    auto s = r::subrange(fixtures::input{a}, fixtures::end_at{a + 5}) | v::lazy_split(0);
    int groups = 0, sum = 0;
    for (auto o = s.begin(); o != default_sentinel; ++o) {
        for (int e : *o)
            sum = sum * 10 + e;
        if (o == default_sentinel)
            return false;
        ++groups;
    }
    // The case of the issue: stride increments the outer iterator twice after each group it gives
    auto strided = r::subrange(fixtures::input{a}, fixtures::end_at{a + 5}) | v::lazy_split(0) | v::stride(2);
    int strided_sum = 0, strided_groups = 0;
    for (auto group : strided) {
        for (int e : group)
            strided_sum = strided_sum * 10 + e;
        ++strided_groups;
    }
    if (strided_groups != 2 || strided_sum != 13)
        return false;
    // The resolution reuses the flag of the trailing empty group. It has two consequences, which are those of the
    // wording: the only group of a base without delimiter, once read, compares equal to the end; and a group which
    // is skipped without being read leaves the flag set, which gives one empty group more.
    int c[2] = {4, 5};
    auto single = r::subrange(fixtures::input{c}, fixtures::end_at{c + 2}) | v::lazy_split(0);
    auto only = single.begin();
    int read = 0;
    for (int e : *only)
        read = read * 10 + e;
    if (read != 45 || only != default_sentinel)
        return false;
    int d[3] = {1, 0, 2};
    auto skipped = r::subrange(fixtures::input{d}, fixtures::end_at{d + 3}) | v::lazy_split(0);
    int skipped_groups = 0;
    for (auto o = skipped.begin(); o != default_sentinel; ++o)
        ++skipped_groups;
    if (skipped_groups != 3)
        return false;
    int b[2] = {1, 0};
    auto t = r::subrange(fixtures::input{b}, fixtures::end_at{b + 2}) | v::lazy_split(0);
    int trailing = 0;
    for (auto o = t.begin(); o != default_sentinel; ++o) {
        for (int e : *o)
            static_cast<void>(e);
        ++trailing;
    }
    return groups == 3 && sum == 123 && trailing == 2;
}
static_assert(lazy_split_single_pass_end());
} // namespace
