// <tuple> ([tuple]): construction, assignment, element access, comparisons
#include "../libstd_harness/harness.h"

#include <array>
#include <memory>
#include <tuple>
#include <type_traits>
#include <utility>

namespace {

using std::tuple;

static_assert(__cpp_lib_tuple_like == 202207L && __cpp_lib_apply == 201603L && __cpp_lib_make_from_tuple == 201606L);

struct empty {};
struct other_empty {};
struct explicit_default {
    explicit explicit_default() = default;
};
struct explicit_int {
    int v;
    constexpr explicit explicit_int(int x) : v(x) {}
};
struct move_only {
    int v;
    constexpr move_only(int x) : v(x) {}
    constexpr move_only(move_only &&o) noexcept : v(o.v) { o.v = -1; }
    constexpr move_only &operator=(move_only &&o) noexcept {
        v = o.v;
        o.v = -1;
        return *this;
    }
};
struct proxy {
    int *target;
    constexpr const proxy &operator=(int v) const {
        *target = v;
        return *this;
    }
};

// Sizes and special members
static_assert(sizeof(tuple<empty, char>) == 1 && sizeof(tuple<empty, other_empty>) == 1);
static_assert(std::is_trivially_copy_constructible_v<tuple<int, char>> && std::is_trivially_destructible_v<tuple<int, char>>);
static_assert(std::is_nothrow_move_assignable_v<tuple<int, char>>);
static_assert(!std::is_copy_constructible_v<tuple<move_only>> && std::is_move_constructible_v<tuple<move_only>>);
static_assert(!std::is_copy_assignable_v<tuple<move_only>> && std::is_move_assignable_v<tuple<move_only>>);
static_assert(!std::is_copy_assignable_v<tuple<const int>>);
static_assert(std::is_copy_assignable_v<tuple<int &>>);

// Constraints and explicitness
static_assert(std::is_default_constructible_v<tuple<>> && std::is_default_constructible_v<tuple<int, long>>);
static_assert(!std::is_default_constructible_v<tuple<int &>>);
template <typename T> void take(const T &);
template <typename T> constexpr bool braces = requires { take<T>({}); };
static_assert(braces<tuple<int>> && !braces<tuple<explicit_default>>);
static_assert(std::is_convertible_v<int, tuple<long>>);
static_assert(std::is_constructible_v<tuple<explicit_int>, int> && !std::is_convertible_v<int, tuple<explicit_int>>);
static_assert(!std::is_constructible_v<tuple<int, int>, int> && !std::is_constructible_v<tuple<int>, int, int>);
static_assert(!std::is_constructible_v<tuple<int>, int *>);
static_assert(std::is_convertible_v<tuple<short, short>, tuple<int, long>>);
static_assert(!std::is_convertible_v<tuple<int>, tuple<explicit_int>>);
static_assert(std::is_constructible_v<tuple<explicit_int>, tuple<int>>);
static_assert(std::is_constructible_v<tuple<int, int>, std::pair<short, short>>);
static_assert(std::is_constructible_v<tuple<int, int>, std::array<short, 2>>);
static_assert(!std::is_constructible_v<tuple<int, int>, std::array<short, 3>>);
static_assert(!std::is_constructible_v<tuple<const long &>, int>, "no reference to a temporary");
static_assert(!std::is_constructible_v<tuple<const long &>, tuple<int>>);
static_assert(std::is_constructible_v<tuple<const int &>, int &>);
static_assert(std::is_assignable_v<tuple<long, long> &, std::pair<int, int>>);
static_assert(std::is_assignable_v<tuple<long, long> &, std::array<int, 2>>);
static_assert(!std::is_assignable_v<tuple<long, long> &, std::array<int, 3>>);
static_assert(std::is_assignable_v<const tuple<int &> &, tuple<long>>);
static_assert(!std::is_assignable_v<const tuple<int> &, tuple<long>>);
static_assert(!std::is_constructible_v<tuple<move_only>, std::allocator_arg_t, int, const tuple<move_only> &>);
static_assert(std::is_constructible_v<tuple<move_only>, std::allocator_arg_t, int, tuple<move_only>>);

// Deduction guides
static_assert(std::is_same_v<decltype(tuple(1, 'a')), tuple<int, char>>);
static_assert(std::is_same_v<decltype(tuple(std::pair<int, char>(1, 'a'))), tuple<int, char>>);
static_assert(std::is_same_v<decltype(tuple(std::allocator_arg, std::allocator<int>(), 1)), tuple<int>>);

// The tuple protocol
using sample = tuple<char, int, long>;
static_assert(std::tuple_size_v<sample> == 3 && std::tuple_size_v<const sample> == 3 && std::tuple_size_v<tuple<>> == 0);
static_assert(std::is_same_v<std::tuple_element_t<1, const sample>, const int>);
static_assert(std::is_same_v<decltype(std::get<1>(std::declval<sample &>())), int &>);
static_assert(std::is_same_v<decltype(std::get<1>(std::declval<const sample &>())), const int &>);
static_assert(std::is_same_v<decltype(std::get<1>(std::declval<sample>())), int &&>);
static_assert(std::is_same_v<decltype(std::get<1>(std::declval<const sample>())), const int &&>);
static_assert(std::is_same_v<decltype(std::get<0>(std::declval<const tuple<int &>>())), int &>);
static_assert(std::is_same_v<decltype(std::get<long>(std::declval<sample &>())), long &>);
static_assert(std::is_same_v<decltype(std::get<long>(std::declval<const sample>())), const long &&>);

// Common types
static_assert(std::is_same_v<std::common_type_t<tuple<int, char>, tuple<long, char>>, tuple<long, char>>);
static_assert(std::is_same_v<std::common_type_t<tuple<int, int>, std::pair<long, long>>, tuple<long, long>>);
static_assert(std::is_same_v<std::common_type_t<std::array<long, 2>, tuple<int, int>>, tuple<long, long>>);
static_assert(std::is_same_v<std::common_reference_t<tuple<int &>, tuple<const int &>>, tuple<const int &>>);

constexpr bool construction() {
    tuple<int, long> a;
    tuple<int, long> b(1, 2L);
    tuple<int, long> c(b);
    tuple<long, long> d(b);
    tuple<long, long> e(std::pair<int, int>(3, 4));
    tuple<long, long> f(std::array<int, 2>{{5, 6}});
    tuple<move_only, int> g(7, 8);
    tuple<move_only, int> h(std::move(g));
    return std::get<0>(a) == 0 && std::get<1>(a) == 0 && std::get<1>(c) == 2 && std::get<1>(d) == 2 && std::get<0>(e) == 3 &&
           std::get<1>(f) == 6 && std::get<0>(h).v == 7 && std::get<0>(g).v == -1;
}
static_assert(construction());

constexpr bool assignment() {
    int x = 0;
    int y = 0;
    tuple<int &, int> refs(x, 0);
    refs = tuple<int, int>(1, 2);
    const tuple<proxy> p(proxy{&y});
    p = tuple<int>(3);
    tuple<long, long> wide;
    wide = std::pair<int, int>(4, 5);
    bool ok = x == 1 && std::get<1>(refs) == 2 && y == 3 && std::get<1>(wide) == 5;
    wide = std::array<int, 2>{{6, 7}};
    ok = ok && std::get<0>(wide) == 6;
    tuple<int, long> a(1, 2L);
    tuple<int, long> b(3, 4L);
    a.swap(b);
    ok = ok && std::get<0>(a) == 3 && std::get<1>(b) == 2;
    swap(a, b);
    ok = ok && std::get<0>(a) == 1;
    int m = 1;
    int n = 2;
    const tuple<int &> left(m);
    const tuple<int &> right(n);
    swap(left, right);
    return ok && m == 2 && n == 1;
}
static_assert(assignment());

constexpr bool comparisons() {
    const tuple<int, long> a(1, 2L);
    const tuple<long, int> b(1L, 2);
    const tuple<int, int> c(1, 3);
    return a == b && a != c && a < c && (a <=> b) == 0 && a == std::pair<int, int>(1, 2) && a == std::array<int, 2>{{1, 2}} &&
           std::array<int, 2>{{1, 2}} == a && (a <=> std::pair<int, int>(1, 3)) < 0 && tuple<>() == tuple<>() &&
           (tuple<>() <=> tuple<>()) == 0;
}
static_assert(comparisons());

constexpr bool access_by_type_and_bindings() {
    tuple<int, long> t(1, 2L);
    auto &[i, l] = t;
    i = 5;
    std::get<long>(t) = 6;
    const std::array<int, 2> a{{7, 8}};
    const auto [x, y] = a;
    const auto [first, second] = std::pair<int, int>(9, 10);
    return std::get<int>(t) == 5 && l == 6 && x == 7 && y == 8 && first == 9 && second == 10;
}
static_assert(access_by_type_and_bindings());

constexpr bool factories() {
    int n = 1;
    auto made = std::make_tuple(n, std::ref(n));
    static_assert(std::is_same_v<decltype(made), tuple<int, int &>>);
    int two = 2;
    auto forwarded = std::forward_as_tuple(n, static_cast<int &&>(two));
    static_assert(std::is_same_v<decltype(forwarded), tuple<int &, int &&>>);
    int a = 0;
    std::tie(a, std::ignore) = tuple<int, int>(3, 4);
    std::get<1>(made) = 5;
    auto joined = std::tuple_cat(tuple<int, long>(1, 2L), std::pair<char, int>('c', 4), std::array<int, 2>{{5, 6}}, tuple<>());
    static_assert(std::is_same_v<decltype(joined), tuple<int, long, char, int, int, int>>);
    static_assert(std::is_same_v<decltype(std::tuple_cat()), tuple<>>);
    auto moved = std::tuple_cat(tuple<move_only>(7));
    return std::get<1>(forwarded) == 2 && n == 5 && a == 3 && std::get<2>(joined) == 'c' && std::get<5>(joined) == 6 &&
           std::get<0>(moved).v == 7;
}
static_assert(factories());

// std::array is tuple-like, also for pair
static_assert(std::tuple_size_v<std::array<int, 3>> == 3 && std::tuple_size_v<const std::array<int, 0>> == 0);
static_assert(std::is_same_v<std::tuple_element_t<1, const std::array<int, 2>>, const int>);
static_assert(std::is_same_v<decltype(std::get<0>(std::declval<std::array<int, 2>>())), int &&>);
static_assert(std::is_same_v<decltype(std::get<0>(std::declval<const std::array<int, 2>>())), const int &&>);
static_assert(std::pair<long, long>(std::array<int, 2>{{1, 2}}).second == 2);
static_assert(std::pair<long, long>(tuple<int, int>(3, 4)).first == 3);

// A one-element tuple copies itself, even when its element accepts anything
struct greedy {
    int copies = 0;
    constexpr greedy() = default;
    constexpr greedy(const greedy &o) : copies(o.copies + 1) {}
    // NOLINTNEXTLINE(bugprone-forwarding-reference-overload): the case under test
    template <typename T> constexpr greedy(T &&) : copies(100) {}
};
constexpr bool nested() {
    tuple<greedy> a;
    tuple<greedy> b(a);
    tuple<tuple<int>> outer(tuple<int>(1));
    tuple<tuple<int>> copy(outer);
    tuple<tuple<>> none;
    auto joined = std::tuple_cat(outer);
    return std::get<0>(b).copies == 1 && std::get<0>(std::get<0>(copy)) == 1 && none == none &&
           std::get<0>(std::get<0>(joined)) == 1;
}
static_assert(nested());

struct pair_of_int {
    int a;
    int b;
};
constexpr int add(int a, int b) noexcept { return a + b; }
static_assert(std::apply(add, tuple<int, int>(1, 2)) == 3);
static_assert(std::apply(add, std::pair<int, int>(3, 4)) == 7);
static_assert(std::apply(add, std::array<int, 2>{{5, 6}}) == 11);
static_assert(noexcept(std::apply(add, std::declval<tuple<int, int>>())));
static_assert(std::make_from_tuple<pair_of_int>(tuple<int, int>(1, 2)).b == 2);
static_assert(std::make_from_tuple<int>(tuple<>()) == 0);

// Allocator-extended construction
struct allocator_aware {
    using allocator_type = int;
    int alloc = 0;
    int value = 0;
    constexpr allocator_aware() = default;
    constexpr allocator_aware(int v) : value(v) {}
    constexpr allocator_aware(std::allocator_arg_t, int a) : alloc(a) {}
    constexpr allocator_aware(std::allocator_arg_t, int a, int v) : alloc(a), value(v) {}
    constexpr allocator_aware(std::allocator_arg_t, int a, const allocator_aware &o) : alloc(a), value(o.value) {}
};
struct trailing_allocator {
    using allocator_type = int;
    int alloc = 0;
    constexpr trailing_allocator() = default;
    constexpr explicit trailing_allocator(int a) : alloc(a) {}
    constexpr trailing_allocator(const trailing_allocator &, int a) : alloc(a) {}
};
static_assert(std::uses_allocator_v<tuple<int>, int>);

constexpr bool allocator_extended() {
    using t = tuple<allocator_aware, trailing_allocator, int>;
    t a(std::allocator_arg, 42);
    t b(std::allocator_arg, 43, allocator_aware(1), trailing_allocator(), 2);
    t c(std::allocator_arg, 44, b);
    tuple<allocator_aware> d(std::allocator_arg, 45, tuple<int>(3));
    tuple<allocator_aware, allocator_aware> e(std::allocator_arg, 46, std::pair<int, int>(4, 5));
    tuple<> none(std::allocator_arg, 1);
    return std::get<0>(a).alloc == 42 && std::get<1>(a).alloc == 42 && std::get<2>(a) == 0 && std::get<0>(b).alloc == 43 &&
           std::get<0>(b).value == 1 && std::get<2>(b) == 2 && std::get<1>(c).alloc == 44 && std::get<0>(d).value == 3 &&
           std::get<0>(d).alloc == 45 && std::get<1>(e).value == 5 && std::get<1>(e).alloc == 46 && none == tuple<>();
}
static_assert(allocator_extended());

// The results of the element assignments and swaps are discarded: no operator, of theirs is run
struct token {
    friend void operator,(token, token) noexcept(false);
};
struct returns_token {
    returns_token() = default;
    returns_token(returns_token &&) = default;
    constexpr token operator=(returns_token &&) noexcept { return {}; }
    constexpr token operator=(const returns_token &) noexcept { return {}; }
    friend constexpr token swap(returns_token &, returns_token &) noexcept { return {}; }
    friend constexpr token swap(const returns_token &, const returns_token &) noexcept { return {}; }
};
// operator, is declared and never defined: using it would not be a constant expression
constexpr bool discards_results() {
    tuple<returns_token, returns_token> a;
    tuple<returns_token, returns_token> b;
    a = std::move(b);
    a.swap(b);
    return true;
}
static_assert(discards_results());

} // namespace

TEST_CASE("tuple construction, assignment and comparison at run time") {
    CHECK(construction());
    CHECK(assignment());
    CHECK(comparisons());
    CHECK(access_by_type_and_bindings());
    CHECK(factories());
    CHECK(allocator_extended());
    CHECK(nested());
}
