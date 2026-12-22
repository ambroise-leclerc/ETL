// zip, zip_transform, adjacent, adjacent_transform, chunk, slide, chunk_by, cartesian_product and ranges::to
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
constexpr auto sum2 = [](int a, int b) { return a + b; };
constexpr auto digits = [](auto &&window) {
    int value = 0;
    for (int e : window)
        value = value * 10 + e;
    return value;
};

constexpr bool zips() {
    int a[4] = {1, 2, 3, 4};
    int b[3] = {10, 20, 30};
    auto z = v::zip(a, b);
    static_assert(r::random_access_range<decltype(z)> && r::common_range<decltype(z)> && r::sized_range<decltype(z)>);
    static_assert(r::borrowed_range<decltype(z)>);
    static_assert(is_same_v<r::range_reference_t<decltype(z)>, tuple<int &, int &>>);
    static_assert(is_same_v<decltype(v::zip(a, b, a).begin().operator*()), tuple<int &, int &, int &>>);
    bool ok = z.size() == 3 && get<1>(z[2]) == 30 && z.end() - z.begin() == 3 && z.begin() < z.end();
    ok = ok && get<0>(*(z.begin() + 1)) == 2 && get<0>(*(z.end() - 1)) == 3 && (z.begin() <=> z.end()) < 0;
    for (auto [x, y] : z)
        x += y;
    ok = ok && a[0] == 11 && a[2] == 33 && a[3] == 4;
    ranges::iter_swap(z.begin(), z.begin() + 1);
    ok = ok && a[0] == 22 && b[0] == 20;
    static_assert(is_same_v<decltype(v::zip()), r::empty_view<tuple<>>>);
    auto zi = v::zip(r::subrange(fixtures::input{a}, fixtures::end_at{a + 4}), b);
    int n = 0;
    for (auto &&e : zi)
        n += get<1>(e) > 0;
    ok = ok && n == 3;
    int c[3] = {1, 2, 3};
    auto zt = v::zip_transform(sum2, c, b);
    static_assert(r::random_access_range<decltype(zt)> && r::sized_range<decltype(zt)>);
    ok = ok && zt.size() == 3 && zt[0] == 1 + b[0] && zt.end() - zt.begin() == 3 && zt.begin() < zt.end();
    ok = ok && *(zt.end() - 1) == 3 + b[2];
    static_assert(is_same_v<decltype(v::zip_transform([] { return 1; })), r::empty_view<int>>);
    return ok;
}
static_assert(zips());

constexpr bool adjacents() {
    int a[4] = {1, 2, 3, 4};
    auto p = a | v::pairwise;
    static_assert(r::random_access_range<decltype(p)> && r::common_range<decltype(p)> && r::borrowed_range<decltype(p)>);
    bool ok = p.size() == 3 && get<0>(p[2]) == 3 && get<1>(*p.begin()) == 2 && p.end() - p.begin() == 3;
    ok = ok && get<1>(p.back()) == 4 && p.begin() < p.end();
    auto three = a | v::adjacent<3>;
    ok = ok && three.size() == 2 && get<2>(three[1]) == 4;
    ok = ok && (a | v::adjacent<7>).size() == 0 && (a | v::adjacent<7>).empty();
    static_assert(is_same_v<decltype(a | v::adjacent<0>), r::empty_view<tuple<>>>);
    ok = ok && equals(a | v::pairwise_transform(sum2), {3, 5, 7});
    auto t3 = a | v::adjacent_transform<3>([](int x, int y, int z) { return x * y * z; });
    ok = ok && equals(t3, {6, 24}) && t3.size() == 2 && t3[1] == 24 && equals(t3 | v::reverse, {24, 6});
    return ok;
}
static_assert(adjacents());

constexpr bool chunks() {
    int a[5] = {1, 2, 3, 4, 5};
    auto c = a | v::chunk(2);
    static_assert(r::random_access_range<decltype(c)> && r::common_range<decltype(c)> && r::borrowed_range<decltype(c)>);
    bool ok = c.size() == 3 && digits(c[0]) == 12 && digits(c[2]) == 5 && c.end() - c.begin() == 3;
    ok = ok && equals(c | v::transform(digits), {12, 34, 5}) && equals(c | v::reverse | v::transform(digits), {5, 34, 12});
    auto in = r::subrange(fixtures::input{a}, fixtures::end_at{a + 5});
    auto ci = r::chunk_view(std::move(in), 2);
    static_assert(!r::forward_range<decltype(ci)>);
    int seen = 0;
    for (auto &&chunk : ci)
        for (int e : chunk)
            seen = seen * 10 + e;
    ok = ok && seen == 12345;

    auto s = a | v::slide(3);
    static_assert(r::random_access_range<decltype(s)> && r::common_range<decltype(s)>);
    ok = ok && s.size() == 3 && digits(s[0]) == 123 && digits(s[2]) == 345 && s.end() - s.begin() == 3;
    ok = ok && equals(s | v::transform(digits), {123, 234, 345}) && (a | v::slide(9)).size() == 0;
    // A bidirectional common range caches the last iterator, a forward one the first
    auto even_or_odd = a | v::filter([](int) { return true; });
    ok = ok && equals(even_or_odd | v::slide(2) | v::transform(digits), {12, 23, 34, 45});
    auto m = r::subrange(fixtures::multipass{a}, fixtures::multipass{a + 5});
    ok = ok && equals(m | v::slide(4) | v::transform(digits), {1234, 2345});

    auto by = a | v::chunk_by([](int x, int y) { return x % 3 != 0 && y > x; });
    static_assert(r::bidirectional_range<decltype(by)> && r::common_range<decltype(by)>);
    ok = ok && equals(by | v::transform(digits), {123, 45});
    ok = ok && equals(by | v::reverse | v::transform(digits), {45, 123}) && by.pred()(1, 2);
    return ok;
}
static_assert(chunks());

constexpr bool products() {
    int a[2] = {1, 2};
    int b[3] = {3, 4, 5};
    auto p = v::cartesian_product(a, b);
    static_assert(r::random_access_range<decltype(p)> && r::common_range<decltype(p)> && r::sized_range<decltype(p)>);
    bool ok = p.size() == 6 && p.end() - p.begin() == 6;
    int sum = 0;
    for (auto [x, y] : p)
        sum = sum * 3 + x * y;
    int expected = 0;
    for (int x : a)
        for (int y : b)
            expected = expected * 3 + x * y;
    ok = ok && sum == expected && get<0>(p[4]) == 2 && get<1>(p[4]) == 4;
    auto it = p.end();
    --it;
    ok = ok && get<0>(*it) == 2 && get<1>(*it) == 5;
    it -= 5;
    ok = ok && it == p.begin() && (p.begin() + 3) - p.begin() == 3 && default_sentinel - p.begin() == 6;
    ok = ok && v::cartesian_product(a, v::empty<int>).begin() == v::cartesian_product(a, v::empty<int>).end();
    ok = ok && v::cartesian_product().size() == 1;
    return ok;
}
static_assert(products());

// A container with the members ranges::to looks for
template <typename T> struct bag {
    T items[8] = {};
    size_t n = 0;
    using value_type = T;
    constexpr bag() = default;
    constexpr T *begin() { return items; }
    constexpr T *end() { return items + n; }
    constexpr const T *begin() const { return items; }
    constexpr const T *end() const { return items + n; }
    constexpr void push_back(T value) { items[n++] = value; }
};
template <typename T> struct tagged {
    T total = 0;
    template <r::input_range R> constexpr tagged(from_range_t, R &&range, T start = 0) : total(start) {
        for (auto &&e : range)
            total += e;
    }
};
template <r::input_range R> tagged(from_range_t, R &&) -> tagged<r::range_value_t<R>>;
template <r::input_range R, typename T> tagged(from_range_t, R &&, T) -> tagged<T>;

constexpr bool conversions() {
    int a[3] = {1, 2, 3};
    auto b = r::to<bag<int>>(a);
    bool ok = equals(b, {1, 2, 3});
    auto c = a | r::to<bag<long>>();
    ok = ok && c.n == 3 && c.items[2] == 3;
    auto t = a | r::to<tagged<int>>(10);
    ok = ok && t.total == 16 && (a | r::to<tagged>()).total == 6 && r::to<tagged>(a, 1L).total == 7;
    int nested[2][2] = {{1, 2}, {3, 4}};
    auto n = r::to<bag<bag<int>>>(nested);
    return ok && n.n == 2 && equals(n.items[1], {3, 4});
}
static_assert(conversions());

} // namespace

TEST_CASE("combining adaptors and ranges::to") {
    CHECK(zips());
    CHECK(adjacents());
    CHECK(chunks());
    CHECK(products());
    CHECK(conversions());
}

namespace {
static_assert(is_same_v<r::range_reference_t<decltype(v::pairwise(declval<int (&)[3]>()))>, tuple<int &, int &>>);
static_assert(is_same_v<r::range_value_t<decltype(v::zip(declval<int (&)[3]>(), declval<int (&)[3]>()))>, tuple<int, int>>);

// An int * whose sentinel gives no size
struct unreachable_from {
    const int *p = nullptr;
    friend constexpr bool operator==(const int *i, const unreachable_from &s) { return i == s.p; }
};
using unsized_factor = r::subrange<int *, unreachable_from>;
using unsized_product = r::cartesian_product_view<v::all_t<int (&)[2]>, unsized_factor>;
static_assert(!r::sized_range<unsized_factor>);
static_assert(!sized_sentinel_for<r::iterator_t<unsized_product>, r::iterator_t<unsized_product>>);
using sized_product = decltype(v::cartesian_product(declval<int (&)[2]>(), declval<int (&)[2]>()));
static_assert(sized_sentinel_for<r::iterator_t<sized_product>, r::iterator_t<sized_product>>);

// A common single pass view, and how often its begin() is called
struct single_pass_view : r::view_interface<single_pass_view> {
    struct iterator {
        using value_type = int;
        using difference_type = ptrdiff_t;
        int *p = nullptr;
        constexpr int &operator*() const { return *p; }
        constexpr iterator &operator++() {
            ++p;
            return *this;
        }
        constexpr void operator++(int) { ++p; }
        friend constexpr bool operator==(const iterator &, const iterator &) = default;
    };
    int *first = nullptr;
    int *last = nullptr;
    int *begins = nullptr;
    constexpr single_pass_view(int *f, int *l, int *count) : first(f), last(l), begins(count) {}
    constexpr iterator begin() {
        ++*begins;
        return {first};
    }
    constexpr iterator end() { return {last}; }
};
static_assert(r::input_range<single_pass_view> && !r::forward_range<single_pass_view> && r::common_range<single_pass_view>);

// An empty common product begins at its end. Over a single pass first range, the begin() of that range is not
// called for it: [range.cartesian.view] would call it twice (see the comment of cartesian_product_view).
constexpr bool empty_product_of_single_pass() {
    int a[3] = {1, 2, 3};
    int begins = 0;
    auto p = v::cartesian_product(single_pass_view{a, a + 3, &begins}, v::empty<int>);
    static_assert(r::common_range<decltype(p)>);
    auto first = p.begin();
    if (first != p.end() || first != default_sentinel || begins != 0)
        return false;
    // Over a forward first range, both are made of its begin(), as the wording has it
    auto forward = v::cartesian_product(r::subrange(a, a + 3), v::empty<int>);
    if (forward.begin() != forward.end() || forward.begin() != default_sentinel)
        return false;
    // Not empty: the end is that of the first range
    int b[2] = {7, 8};
    begins = 0;
    auto q = v::cartesian_product(single_pass_view{a, a + 3, &begins}, b);
    int count = 0, sum = 0;
    for (auto [x, y] : q) {
        ++count;
        sum += x * y;
    }
    return count == 6 && sum == (1 + 2 + 3) * (7 + 8) && begins == 1;
}
static_assert(empty_product_of_single_pass());

// A common view whose begin() consumes an element at each call: its empty product is a valid, empty range
struct consuming_view : r::view_interface<consuming_view> {
    using iterator = single_pass_view::iterator;
    int *next = nullptr;
    int *last = nullptr;
    constexpr consuming_view(int *f, int *l) : next(f), last(l) {}
    constexpr iterator begin() { return {next++}; }
    constexpr iterator end() { return {last}; }
};
constexpr bool empty_product_of_consuming_view() {
    int a[3] = {1, 2, 3};
    auto p = v::cartesian_product(consuming_view{a, a + 3}, v::empty<int>);
    static_assert(r::common_range<decltype(p)>);
    auto first = p.begin();
    return first == p.end();
}
static_assert(empty_product_of_consuming_view());
} // namespace
