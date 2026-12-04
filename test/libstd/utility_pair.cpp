// std::pair and its tuple protocol ([pairs])
#include "../libstd_harness/harness.h"

#include <compare>
#include <functional>
#include <tuple>
#include <type_traits>
#include <utility>

namespace {

using std::pair;

struct explicit_default {
    explicit explicit_default() = default;
};
struct explicit_from_int {
    int v;
    constexpr explicit explicit_from_int(int x) : v(x) {}
};
struct move_only {
    int v;
    constexpr move_only(int x) : v(x) {}
    move_only(move_only &&) = default;
    move_only &operator=(move_only &&) = default;
};
struct less_only {
    int v;
    friend constexpr bool operator<(const less_only &a, const less_only &b) { return a.v < b.v; }
};
struct two_arguments {
    int sum;
    constexpr two_arguments(int a, int b) : sum(a + b) {}
};
struct reference_like {
    int &r;
    constexpr const reference_like &operator=(int v) const {
        r = v;
        return *this;
    }
};

static_assert(std::is_same_v<pair<int, long>::first_type, int> && std::is_same_v<pair<int, long>::second_type, long>);
static_assert(std::is_trivially_copy_constructible_v<pair<int, char>> &&
              std::is_trivially_move_constructible_v<pair<int, char>>);
static_assert(std::is_trivially_destructible_v<pair<int, char>>);

// Construction constraints and explicitness
static_assert(std::is_constructible_v<pair<int, long>, short, int>);
static_assert(!std::is_constructible_v<pair<int, int>, int *, int>);
static_assert(std::is_convertible_v<pair<int, int>, pair<long, long>>);
static_assert(std::is_constructible_v<pair<explicit_from_int, int>, int, int>);
static_assert(!std::is_convertible_v<pair<int, int>, pair<explicit_from_int, int>>);
static_assert(std::is_constructible_v<pair<explicit_from_int, int>, pair<int, int>>);
static_assert(!std::is_default_constructible_v<pair<int &, int>>);
static_assert(!std::is_default_constructible_v<pair<explicit_from_int, int>>);
static_assert(std::is_default_constructible_v<pair<explicit_default, int>>);
template <typename T> void take(const T &);
template <typename T> constexpr bool braces = requires { take<T>({}); };
static_assert(braces<pair<int, int>> && !braces<pair<explicit_default, int>>);
static_assert(!std::is_copy_constructible_v<pair<move_only, int>> && std::is_move_constructible_v<pair<move_only, int>>);
// No reference bound to a temporary
static_assert(!std::is_constructible_v<pair<const long &, int>, int, int>);
static_assert(!std::is_constructible_v<pair<const long &, int>, const pair<int, int> &>);
static_assert(std::is_constructible_v<pair<const int &, int>, int &, int>);

// Assignment constraints
static_assert(std::is_copy_assignable_v<pair<int, int>> && std::is_copy_assignable_v<pair<int &, int>>);
static_assert(!std::is_copy_assignable_v<pair<const int, int>> && !std::is_move_assignable_v<pair<const int, int>>);
static_assert(!std::is_copy_assignable_v<pair<move_only, int>> && std::is_move_assignable_v<pair<move_only, int>>);
static_assert(std::is_assignable_v<const pair<int &, int &> &, pair<int, int>>);
static_assert(!std::is_assignable_v<const pair<int, int> &, pair<int, int>>);
static_assert(std::is_nothrow_move_assignable_v<pair<int, int>>);

constexpr bool construction() {
    pair<int, long> a;
    pair<int, long> b{1, 2L};
    pair c{3, 'c'};
    pair<long, long> d = c;
    pair<long, long> e = std::move(b);
    pair<move_only, int> f{4, 5};
    pair<move_only, int> g = std::move(f);
    int x = 1;
    int y = 2;
    pair<int, int> source{7, 8};
    pair<int &, int &> references = source;
    pair<const int &, const int &> constant = std::move(references);
    pair<explicit_from_int, int> h{source};
    const pair<int, int> &&rvalue = std::move(source);
    pair<long, long> i{rvalue};
    static_assert(std::is_same_v<decltype(c), pair<int, char>>);
    return a.first == 0 && a.second == 0 && d.first == 3 && e.second == 2 && g.first.v == 4 && constant.second == 8 &&
           h.first.v == 7 && i.second == 8 && x + y == 3;
}
static_assert(construction());

constexpr bool assignment() {
    pair<int, int> a{1, 2};
    pair<int, int> b{3, 4};
    a = b;
    const bool copied = a.second == 4;
    a = pair<short, short>{5, 6};
    const pair<long, long> wide{7, 8};
    b = wide;
    b = std::move(a);
    int x = 0;
    int y = 0;
    const pair<int &, int &> proxy{x, y};
    proxy = b;
    const bool through = x == 5 && y == 6;
    proxy = pair<int, int>{9, 10};
    const pair<int &, int &> other{b.first, b.second};
    proxy = other;
    proxy = std::move(other); // NOLINT(performance-move-const-arg): selects the const rvalue assignment
    const pair<reference_like, int &> custom{reference_like{x}, y};
    custom = pair<int, int>{11, 12};
    pair<move_only, int> m{1, 2};
    m = pair<move_only, int>{3, 4};
    return copied && through && b.first == 5 && x == 11 && y == 12 && m.first.v == 3;
}
static_assert(assignment());

constexpr bool piecewise() {
    pair<two_arguments, int> p{std::piecewise_construct, std::forward_as_tuple(1, 2), std::tuple<>{}};
    return p.first.sum == 3 && p.second == 0;
}

constexpr bool from_tuple() {
    pair<long, long> p{std::tuple<int, int>{1, 2}};
    p = std::tuple<short, short>{3, 4};
    return p.first == 3 && p.second == 4;
}

constexpr bool swapping() {
    pair<int, int> a{1, 2};
    pair<int, int> b{3, 4};
    a.swap(b);
    swap(a, b);
    std::swap(a, b);
    int w = 1;
    int x = 2;
    int y = 3;
    int z = 4;
    const pair<int &, int &> p{w, x};
    const pair<int &, int &> q{y, z};
    swap(p, q);
    p.swap(q);
    swap(p, q);
    return a.first == 3 && b.second == 2 && w == 3 && z == 2;
}
static_assert(swapping());
static_assert(std::is_nothrow_swappable_v<pair<int, int>>);
static_assert(std::is_swappable_v<const pair<int &, int &>> && !std::is_swappable_v<const pair<int, int>>);

constexpr bool comparisons() {
    pair<int, int> a{1, 2};
    pair<long, long> b{1, 3};
    pair<less_only, int> c{{1}, 0};
    pair<less_only, int> d{{2}, 0};
    return a == a && a != b && a < b && b > a && a <= b && (a <=> b) == std::strong_ordering::less &&
           (c <=> d) == std::weak_ordering::less && c < d;
}
static_assert(comparisons());
static_assert(std::is_same_v<decltype(pair<int, float>{} <=> pair<int, float>{}), std::partial_ordering>);

constexpr bool access() {
    pair<int, long> p{1, 2};
    std::get<0>(p) = 3;
    std::get<long>(p) = 4;
    const auto [first, second] = p;
    return std::get<0>(std::as_const(p)) == 3 && std::get<1>(std::move(p)) == 4 && std::get<int>(p) == 3 && first == 3 &&
           second == 4;
}
static_assert(access());
using int_long = pair<int, long>;
static_assert(std::is_same_v<decltype(std::get<0>(std::declval<int_long>())), int &&>);
static_assert(std::is_same_v<decltype(std::get<0>(std::declval<const int_long>())), const int &&>);
static_assert(std::is_same_v<decltype(std::get<1>(std::declval<const int_long &>())), const long &>);
static_assert(std::is_same_v<decltype(std::get<long>(std::declval<int_long &>())), long &>);
static_assert(std::is_same_v<decltype(std::get<int>(std::declval<const int_long>())), const int &&>);
static_assert(std::is_same_v<decltype(std::get<0>(std::declval<pair<int &, int>>())), int &>);
static_assert(noexcept(std::get<0>(std::declval<int_long &>())));

static_assert(std::tuple_size<int_long>::value == 2);
static_assert(std::tuple_size<const int_long>::value == 2 && std::tuple_size<volatile int_long>::value == 2);
static_assert(std::tuple_size<const volatile int_long>::value == 2);
static_assert(std::is_base_of_v<std::integral_constant<decltype(sizeof 0), 2>, std::tuple_size<const int_long>>);
template <typename T> constexpr bool sized = requires { std::tuple_size<T>::value; };
static_assert(!sized<const int>);
static_assert(std::is_same_v<std::tuple_element<0, int_long>::type, int>);
static_assert(std::is_same_v<std::tuple_element<1, const int_long>::type, const long>);
static_assert(std::is_same_v<std::tuple_element<0, volatile int_long>::type, volatile int>);
static_assert(std::is_same_v<std::tuple_element<0, const volatile int_long>::type, const volatile int>);

// make_pair decays and unwraps reference_wrapper
constexpr bool making() {
    int x = 1;
    const char text[2] = "a";
    auto p = std::make_pair(std::ref(x), text);
    static_assert(std::is_same_v<decltype(p), pair<int &, const char *>>);
    p.first = 2;
    return x == 2 && p.second == text;
}
static_assert(making());

static_assert(std::is_same_v<std::common_type_t<int_long, pair<long, int>>, pair<long, long>>);
static_assert(std::is_same_v<std::common_reference_t<pair<int &, int> &, pair<int, int> &>, pair<int &, int &>>);

} // namespace

TEST_CASE("std::pair at run time, piecewise and tuple-like construction") {
    CHECK(construction());
    CHECK(assignment());
    CHECK(swapping());
    CHECK(piecewise());
    CHECK(from_tuple());
}
