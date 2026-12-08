// Factories, views::all, counted, filter, transform, take, drop, common, reverse and stride
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <ranges>
#include <string_view>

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
constexpr auto even = [](int i) { return i % 2 == 0; };
constexpr auto twice = [](int i) { return 2 * i; };
constexpr auto small = [](int i) { return i < 3; };

constexpr bool factories() {
    bool ok = v::empty<int>.size() == 0 && v::empty<int>.empty() && v::empty<int>.data() == nullptr;
    auto s = v::single(7);
    ok = ok && s.size() == 1 && s.front() == 7 && *s.data() == 7;
    r::single_view<pair<int, int>> sp(in_place, 1, 2);
    ok = ok && sp.front().second == 2;
    auto i = v::iota(1, 5);
    static_assert(r::random_access_range<decltype(i)> && r::common_range<decltype(i)> && r::borrowed_range<decltype(i)>);
    ok = ok && i.size() == 4 && i[2] == 3 && equals(i, {1, 2, 3, 4}) && i.back() == 4;
    ok = ok && i.end() - i.begin() == 4 && i.begin() < i.end() && (i.begin() <=> i.end()) < 0;
    ok = ok && *(i.begin() + 2) == 3 && *(2 + i.begin()) == 3 && *(i.end() - 1) == 4;
    auto u = v::iota(10u, 13u);
    ok = ok && u.size() == 3 && u.begin() - u.end() == -3;
    auto neg = v::iota(-3, 2);
    ok = ok && neg.size() == 5;
    ok = ok && equals(v::iota(0) | v::take(3), {0, 1, 2});
    auto rep = v::repeat(5, 3);
    ok = ok && rep.size() == 3 && equals(rep, {5, 5, 5}) && rep.end() - rep.begin() == 3 && rep[1] == 5;
    ok =
        ok && equals(v::repeat(4) | v::take(2), {4, 4}) && equals(rep | v::drop(2), {5}) && equals(rep | v::take(9), {5, 5, 5});
    r::repeat_view<pair<int, int>, int> pw(piecewise_construct, forward_as_tuple(1, 2), forward_as_tuple(2));
    return ok && pw.size() == 2 && pw.front().first == 1;
}
static_assert(factories());

constexpr bool all_and_counted() {
    int a[4] = {1, 2, 3, 4};
    auto ref = v::all(a);
    static_assert(is_same_v<decltype(ref), r::ref_view<int[4]>> && r::borrowed_range<decltype(ref)>);
    bool ok = ref.size() == 4 && ref.data() == a && &ref.base() == &a && !ref.empty();
    auto owned = v::all(v::single(1));
    static_assert(is_same_v<decltype(owned), r::single_view<int>>);
    struct box {
        int v[2] = {8, 9};
        constexpr int *begin() { return v; }
        constexpr int *end() { return v + 2; }
    };
    auto own = v::all(box{});
    static_assert(is_same_v<decltype(own), r::owning_view<box>> && !r::borrowed_range<decltype(own)>);
    static_assert(is_same_v<v::all_t<box>, r::owning_view<box>>);
    ok = ok && own.size() == 2 && equals(own, {8, 9}) && own.base().v[0] == 8 && own.data()[1] == 9;
    ok = ok && equals(v::counted(a + 1, 2), {2, 3});
    static_assert(is_same_v<decltype(v::counted(a + 1, 2)), span<int>>);
    static_assert(is_same_v<decltype(v::counted(static_cast<const int *>(a), 2)), span<const int>>);
    ok = ok && equals(v::counted(fixtures::multipass{a}, 3), {1, 2, 3});
    return ok;
}
static_assert(all_and_counted());

constexpr bool filter_transform() {
    int a[6] = {1, 2, 3, 4, 5, 6};
    auto f = a | v::filter(even);
    static_assert(r::bidirectional_range<decltype(f)> && r::common_range<decltype(f)> && !r::sized_range<decltype(f)>);
    bool ok = equals(f, {2, 4, 6}) && f.front() == 2 && f.back() == 6 && f.base().size() == 6 && f.pred()(2);
    auto it = f.begin();
    ++it;
    --it;
    ok = ok && *it == 2;
    r::swap(a[0], a[0]);
    auto t = v::transform(a, twice);
    static_assert(r::random_access_range<decltype(t)> && r::sized_range<const decltype(t)>);
    ok = ok && equals(t, {2, 4, 6, 8, 10, 12}) && t.size() == 6 && t[3] == 8 && t.end() - t.begin() == 6;
    ok = ok && *(t.begin() + 1) == 4 && t.begin() < t.end() && (t.begin() <=> t.begin()) == 0;
    const auto &k = t;
    ok = ok && k[0] == 2 && *k.begin() == 2;
    auto both = v::filter(even) | v::transform(twice);
    ok = ok && equals(a | both, {4, 8, 12}) && equals(both(a), {4, 8, 12});
    ok = ok && equals(a | (both | v::take(2)), {4, 8});
    // A function object which cannot be assigned still gives an assignable view
    int offset = 1;
    auto add = [&offset](int i) { return i + offset; };
    auto shifted = a | v::transform(add);
    auto other = a | v::transform(add);
    other = shifted;
    ok = ok && other.front() == 2;
    auto in = r::subrange(fixtures::input{a}, fixtures::end_at{a + 6});
    ok = ok && equals(std::move(in) | v::filter(even) | v::transform(twice), {4, 8, 12});
    return ok;
}
static_assert(filter_transform());

constexpr bool take_drop() {
    int a[6] = {1, 2, 3, 4, 5, 6};
    auto t = a | v::take(2);
    static_assert(r::contiguous_range<decltype(t)> && r::sized_range<decltype(t)>);
    bool ok = equals(t, {1, 2}) && t.size() == 2 && equals(a | v::take(10), {1, 2, 3, 4, 5, 6});
    r::subrange s(a);
    static_assert(is_same_v<decltype(s | v::take(2)), r::subrange<int *>>);
    static_assert(is_same_v<decltype(s | v::drop(2)), r::subrange<int *>>);
    static_assert(is_same_v<decltype(v::iota(0, 9) | v::take(2)), r::iota_view<int, int>>);
    ok = ok && equals(s | v::take(2), {1, 2}) && equals(s | v::drop(4), {5, 6}) && equals(v::iota(0, 5) | v::drop(3), {3, 4});
    ok = ok && equals(v::iota(0, 5) | v::take(2), {0, 1}) &&
         equals(v::empty<int> | v::take(2) | v::filter(even) | v::take(0), {0}) == false;
    string_view text("hello", 5);
    static_assert(is_same_v<decltype(text | v::take(2)), string_view>);
    ok = ok && (text | v::take(2)).size() == 2 && (text | v::drop(3)).size() == 2;
    r::subrange m(fixtures::multipass{a}, fixtures::multipass{a + 6});
    ok = ok && equals(m | v::take(3), {1, 2, 3}) && equals(m | v::drop(4), {5, 6}) &&
         equals(m | v::drop(40) | v::take(0), {0}) == false;
    auto d = r::drop_view(a, 4);
    ok = ok && equals(d, {5, 6}) && d.size() == 2;
    auto dm = r::drop_view(m, 2);
    ok = ok && equals(dm, {3, 4, 5, 6}) && equals(dm, {3, 4, 5, 6});
    auto tv = r::take_view(m, 10);
    ok = ok && equals(tv, {1, 2, 3, 4, 5, 6});
    ok = ok && equals(a | v::take_while(small), {1, 2}) && equals(a | v::drop_while(small), {3, 4, 5, 6});
    ok = ok && (a | v::take_while(small)).pred()(1) && (a | v::drop_while(small)).base().size() == 6;
    static_assert(r::borrowed_range<decltype(a | v::drop(1))> && !r::borrowed_range<decltype(a | v::take_while(small))>);
    return ok;
}
static_assert(take_drop());

constexpr bool common_reverse() {
    int a[4] = {1, 2, 3, 4};
    auto sub = r::subrange(fixtures::multipass{a}, unreachable_sentinel) | v::take(3);
    static_assert(!r::common_range<decltype(sub)>);
    auto c = sub | v::common;
    static_assert(r::common_range<decltype(c)> && r::forward_range<decltype(c)>);
    int sum = 0;
    for (auto it = c.begin(), end = c.end(); it != end; ++it)
        sum += *it;
    bool ok = sum == 6;
    static_assert(is_same_v<decltype(a | v::common), r::ref_view<int[4]>>);
    auto rv = a | v::reverse;
    ok = ok && equals(rv, {4, 3, 2, 1}) && rv.size() == 4 && rv[0] == 4;
    static_assert(is_same_v<decltype(rv | v::reverse), r::ref_view<int[4]>>);
    r::subrange reversed(make_reverse_iterator(a + 4), make_reverse_iterator(a));
    ok = ok && equals(reversed | v::reverse, {1, 2, 3, 4});
    static_assert(is_same_v<decltype(reversed | v::reverse), r::subrange<int *>>);
    ok = ok && equals(a | v::filter(even) | v::reverse, {4, 2});
    ok = ok && equals(v::iota(0, 4) | v::take_while(small) | v::common | v::drop(0), {0, 1, 2});
    return ok;
}
static_assert(common_reverse());

constexpr bool stride() {
    int a[7] = {0, 1, 2, 3, 4, 5, 6};
    auto s = a | v::stride(3);
    static_assert(r::random_access_range<decltype(s)> && r::common_range<decltype(s)> && r::sized_range<decltype(s)>);
    bool ok = equals(s, {0, 3, 6}) && s.size() == 3 && s.stride() == 3 && s[2] == 6 && s.end() - s.begin() == 3;
    ok = ok && equals(s | v::reverse, {6, 3, 0}) && *(s.end() - 2) == 3 && s.begin() < s.end();
    auto it = s.end();
    --it;
    ok = ok && *it == 6 && default_sentinel - s.begin() == 3 && s.begin() - default_sentinel == -3;
    auto in = r::subrange(fixtures::input{a}, fixtures::end_at{a + 7});
    ok = ok && equals(r::stride_view(std::move(in), 2), {0, 2, 4, 6});
    return ok;
}
static_assert(stride());

} // namespace

TEST_CASE("factories and basic adaptors") {
    CHECK(factories());
    CHECK(all_and_counted());
    CHECK(filter_transform());
    CHECK(take_drop());
    CHECK(common_reverse());
    CHECK(stride());
}
