// The remaining members of the views: sentinels, const iteration, conversions to constant iterators, comparisons,
// iter_move and iter_swap
#include "../libstd_harness/harness.h"

#include <ranges>

using namespace std;
namespace r = std::ranges;
namespace v = std::views;

namespace {

// A sentinel of its own type, which can measure the distance
template <typename P> struct stop {
    P p = nullptr;
    stop() = default;
    constexpr explicit stop(P q) : p(q) {}
    template <typename Q>
        requires convertible_to<Q, P>
    constexpr stop(stop<Q> other) : p(other.p) {}
    friend constexpr bool operator==(const int *i, stop s) { return i == s.p; }
    friend constexpr ptrdiff_t operator-(const int *i, stop s) { return i - s.p; }
    friend constexpr ptrdiff_t operator-(stop s, const int *i) { return s.p - i; }
};
// A view with distinct constant iterators and sentinels, so that nothing is simple or common
struct span_view : r::view_interface<span_view> {
    int *p = nullptr;
    int n = 0;
    span_view() = default;
    constexpr span_view(int *q, int count) : p(q), n(count) {}
    constexpr int *begin() { return p; }
    constexpr const int *begin() const { return p; }
    constexpr stop<int *> end() { return stop<int *>(p + n); }
    constexpr stop<const int *> end() const { return stop<const int *>(p + n); }
};
static_assert(r::view<span_view> && !r::common_range<span_view> && r::random_access_range<const span_view>);
static_assert(r::sized_range<span_view>);

template <typename R> constexpr int total(R &&range) {
    int sum = 0;
    for (auto &&e : range) {
        if constexpr (requires { static_cast<int>(e); })
            sum += static_cast<int>(e);
        else
            sum += total(e);
    }
    return sum;
}
template <typename R> constexpr bool measured(R &view) {
    auto first = view.begin();
    auto last = view.end();
    return first != last && !(first == last) && static_cast<size_t>(last - first) == view.size() &&
           static_cast<size_t>(-(first - last)) == view.size();
}
// The constant iterator is built from the mutable one
template <typename V> constexpr bool converts(V &view) {
    r::iterator_t<const V> from = view.begin();
    r::sentinel_t<const V> until = view.end();
    return from == view.begin() && from != until && view.begin() != until;
}
template <typename I> constexpr bool ordered(I first) {
    auto next = first + 1;
    bool ok = first < next && next > first && first <= next && next >= first && (first <=> next) < 0;
    return ok && (1 + first) == next && (next - 1) == first && next - first == 1 && (next -= 1) == first;
}

constexpr bool sentinels() {
    int a[6] = {1, 2, 3, 4, 5, 6};
    span_view s(a, 6);
    auto twice = [](int i) { return i * 2; };

    auto t = s | v::transform(twice);
    bool ok = measured(t) && converts(t) && total(t) == 42 && total(as_const(t)) == 42 && ordered(t.begin());

    auto e = s | v::enumerate;
    ok = ok && measured(e) && converts(e) && e.size() == 6 && as_const(e).size() == 6;
    ok = ok && get<1>(*as_const(e).begin()) == 1;

    pair<int, int> pairs[2] = {{1, 2}, {3, 4}};
    struct pair_view : r::view_interface<pair_view> {
        pair<int, int> *p = nullptr;
        constexpr pair<int, int> *begin() { return p; }
        constexpr const pair<int, int> *begin() const { return p; }
        constexpr pair<int, int> *end() { return p + 2; }
        constexpr const pair<int, int> *end() const { return p + 2; }
    } pv;
    pv.p = pairs;
    auto k = pv | v::keys;
    ok = ok && total(k) == 4 && total(as_const(k)) == 4 && ordered(k.begin()) && measured(k);
    r::iterator_t<const decltype(k)> ck = k.begin();
    ok = ok && *ck == 1;

    auto tk = s | v::take(3);
    ok = ok && total(tk) == 6 && total(as_const(tk)) == 6 && tk.size() == 3;
    auto counted = r::take_view(r::subrange(a, unreachable_sentinel), 2);
    ok = ok && total(counted) == 3;
    r::take_view<span_view> filtered_take(s, 4);
    ok = ok && total(filtered_take) == 10;

    auto tw = s | v::take_while([](int i) { return i < 4; });
    ok = ok && total(tw) == 6 && total(as_const(tw)) == 6;
    r::sentinel_t<const decltype(tw)> tws = tw.end();
    ok = ok && tw.begin() != tws;

    auto dr = s | v::drop(4);
    ok = ok && total(dr) == 11 && total(as_const(dr)) == 11 && dr.size() == 2;
    auto cm = s | v::common;
    ok = ok && total(cm) == 21 && total(as_const(cm)) == 21 && cm.size() == 6;
    auto rv = s | v::as_rvalue;
    ok = ok && total(rv) == 21 && total(as_const(rv)) == 21;
    r::as_const_view<span_view> ac(s);
    ok = ok && total(ac) == 21 && total(as_const(ac)) == 21 && ac.size() == 6;

    auto st = s | v::stride(4);
    ok = ok && total(st) == 6 && total(as_const(st)) == 6 && st.size() == 2 && default_sentinel - st.begin() == 2;
    r::iterator_t<const decltype(st)> cst = st.begin();
    ok = ok && *cst == 1 && cst != default_sentinel && ordered(st.begin());
    return ok;
}
static_assert(sentinels());

constexpr bool zipped_sentinels() {
    int a[4] = {1, 2, 3, 4};
    int b[3] = {5, 6, 7};
    span_view s(a, 4);
    span_view u(b, 3);
    auto z = v::zip(s, u);
    bool ok = r::common_range<decltype(z)> && z.size() == 3 && z.end() - z.begin() == 3 && z.begin() - z.end() == -3;
    r::iterator_t<const decltype(z)> cz = z.begin();
    r::sentinel_t<const decltype(z)> cs = z.end();
    ok = ok && cz != cs && get<0>(*cz) == 1;
    int sum = 0;
    for (auto [x, y] : as_const(z))
        sum += x * y;
    ok = ok && sum == 5 + 12 + 21;

    auto zt = v::zip_transform([](int x, int y) { return x + y; }, s, u);
    ok = ok && total(zt) == 24 && total(as_const(zt)) == 24 && zt.size() == 3 && zt.end() - zt.begin() == 3;
    ok = ok && zt.begin() - zt.end() == -3 && ordered(zt.begin());

    auto ad = s | v::adjacent<2>;
    ok = ok && measured(ad) && converts(ad) && ordered(ad.begin()) && get<1>(ad.begin()[2]) == 4;
    auto at = s | v::adjacent_transform<2>([](int x, int y) { return x * y; });
    ok = ok && total(at) == 20 && total(as_const(at)) == 20 && measured(at) && ordered(at.begin());
    r::iterator_t<const decltype(at)> cat = at.begin();
    ok = ok && *cat == 2;

    auto ch = s | v::chunk(3);
    ok = ok && total(ch) == 10 && total(as_const(ch)) == 10 && ch.size() == 2 && default_sentinel - ch.begin() == 2;
    ok = ok && ordered(ch.begin()) && ch.begin() - default_sentinel == -2;
    r::iterator_t<const decltype(ch)> cch = ch.begin();
    ok = ok && total(*cch) == 6;

    auto sl = s | v::slide(2);
    ok = ok && total(sl) == 15 && total(as_const(sl)) == 15 && sl.size() == 3 && ordered(sl.begin());

    // A forward range with its own sentinel: slide caches the first window and ends with a sentinel
    auto forward = r::subrange(a, unreachable_sentinel) | v::take_while([](int i) { return i < 4; });
    auto fs = forward | v::slide(2);
    ok = ok && total(fs) == 8;

    auto cp = v::cartesian_product(s | v::common, u | v::common);
    ok = ok && cp.size() == 12 && total(v::iota(0, 1)) == 0 && ordered(cp.begin());
    r::iterator_t<const decltype(cp)> ccp = cp.begin();
    ok = ok && get<1>(*ccp) == 5;
    return ok;
}
static_assert(zipped_sentinels());

constexpr bool swaps() {
    int a[4] = {1, 2, 3, 4};
    int b[2][2] = {{5, 6}, {7, 8}};
    auto exchange = [](auto first, auto second) {
        const int x = r::iter_move(first);
        const int y = r::iter_move(second);
        r::iter_swap(first, second);
        return static_cast<int>(r::iter_move(first)) == y && static_cast<int>(r::iter_move(second)) == x;
    };
    auto f = a | v::filter([](int) { return true; });
    bool ok = exchange(f.begin(), r::next(f.begin()));
    auto j = b | v::join;
    ok = ok && exchange(j.begin(), r::next(j.begin(), 2)) && b[0][0] == 7 && b[1][0] == 5;
    int pattern[1] = {0};
    auto jw = b | v::join_with(v::all(pattern));
    ok = ok && exchange(jw.begin(), r::next(jw.begin(), 2)) && pattern[0] == 7 && b[0][0] == 0;
    auto st = a | v::stride(2);
    ok = ok && exchange(st.begin(), r::next(st.begin()));
    auto ls = a | v::lazy_split(9);
    auto part = *ls.begin();
    ok = ok && exchange(part.begin(), r::next(part.begin()));
    auto ad = a | v::pairwise;
    auto first = ad.begin();
    auto second = r::next(first, 2);
    const int x = a[0];
    r::iter_swap(first, second);
    ok = ok && a[2] == x;
    ok = ok && get<0>(r::iter_move(first)) == a[0];
    int c[2] = {1, 2};
    int d[2] = {3, 4};
    auto cp = v::cartesian_product(c, d);
    ok = ok && get<1>(r::iter_move(cp.begin())) == 3;
    auto z = v::zip(c, d);
    r::iter_swap(z.begin(), r::next(z.begin()));
    ok = ok && c[0] == 2 && d[0] == 4;
    auto ch = r::chunk_view(r::subrange(c, c + 2), 2);
    ok = ok && get<0>(r::iter_move(z.begin())) == 2 && total(ch | v::transform([](auto) { return 1; })) == 1;
    auto t = c | v::transform([](int &i) -> int & { return i; });
    ok = ok && is_same_v<decltype(r::iter_move(t.begin())), int &&> && *t.begin() == c[0];
    return ok;
}
static_assert(swaps());

constexpr bool compositions() {
    int a[3] = {1, 2, 3};
    // Views of views, copies and moves of views with caches and non-assignable function objects
    auto base = a | v::filter([](int i) { return i > 0; }) | v::drop_while([](int i) { return i < 2; });
    auto copy = base;
    copy = base;
    auto moved = std::move(copy);
    bool ok = total(moved) == 5 && total(moved | v::reverse) == 5 && total(moved | v::transform([](int i) { return i; })) == 5;
    auto nested = v::single(v::single(v::single(4))) | v::join | v::join;
    ok = ok && total(nested) == 4;
    ok = ok && v::iota(0, 3).front() == 0 && bool(v::iota(0, 3)) && !bool(v::empty<int>);
    return ok;
}
static_assert(compositions());

static_assert(r::borrowed_range<r::empty_view<int>> && r::borrowed_range<r::iota_view<int, int>>);
static_assert(r::borrowed_range<r::ref_view<int[2]>> && r::borrowed_range<r::owning_view<r::subrange<int *>>>);
static_assert(!r::borrowed_range<r::single_view<int>> && !r::borrowed_range<r::repeat_view<int>>);
static_assert(r::borrowed_range<decltype(declval<int (&)[2]>() | v::enumerate)>);
static_assert(r::borrowed_range<decltype(declval<int (&)[2]>() | v::as_const)>);
static_assert(r::borrowed_range<decltype(declval<int (&)[2]>() | v::stride(1))>);
static_assert(r::borrowed_range<decltype(declval<int (&)[2]>() | v::slide(1))>);
static_assert(r::borrowed_range<decltype(declval<int (&)[2]>() | v::chunk(1))>);
static_assert(r::borrowed_range<decltype(declval<int (&)[2]>() | v::reverse)>);
static_assert(r::borrowed_range<decltype(declval<int (&)[2]>() | v::take(1) | v::drop(1) | v::common)>);

} // namespace

TEST_CASE("view protocols") {
    CHECK(sentinels());
    CHECK(zipped_sentinels());
    CHECK(swaps());
    CHECK(compositions());
}
