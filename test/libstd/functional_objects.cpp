// Function objects, comparisons, hash and searcher of <functional>
#include "../libstd_harness/harness.h"

#include <cstdint>
#include <functional>
#include <type_traits>
#include <utility>

namespace {

static_assert(__cpp_lib_transparent_operators == 201510L);

template <typename Op, typename T> constexpr bool transparent = requires { typename Op::is_transparent; };

static_assert(std::plus<int>()(2, 3) == 5 && std::plus<>()(2, 3L) == 5L);
static_assert(std::minus<int>()(7, 3) == 4 && std::minus<>()(7, 3) == 4);
static_assert(std::multiplies<int>()(2, 3) == 6 && std::multiplies<>()(2, 3) == 6);
static_assert(std::divides<int>()(7, 2) == 3 && std::divides<>()(7, 2) == 3);
static_assert(std::modulus<int>()(7, 2) == 1 && std::modulus<>()(7, 2) == 1);
static_assert(std::negate<int>()(7) == -7 && std::negate<>()(7) == -7);
static_assert(std::equal_to<int>()(1, 1) && std::equal_to<>()(1, 1L));
static_assert(std::not_equal_to<int>()(1, 2) && std::not_equal_to<>()(1, 2));
static_assert(std::greater<int>()(2, 1) && std::greater<>()(2, 1));
static_assert(std::less<int>()(1, 2) && std::less<>()(1, 2));
static_assert(std::greater_equal<int>()(2, 2) && std::greater_equal<>()(2, 2));
static_assert(std::less_equal<int>()(2, 2) && std::less_equal<>()(2, 2));
static_assert(std::logical_and<bool>()(true, true) && std::logical_and<>()(1, 2));
static_assert(std::logical_or<bool>()(false, true) && std::logical_or<>()(0, 2));
static_assert(std::logical_not<bool>()(false) && std::logical_not<>()(0));
static_assert(std::bit_and<int>()(6, 3) == 2 && std::bit_and<>()(6, 3) == 2);
static_assert(std::bit_or<int>()(6, 3) == 7 && std::bit_or<>()(6, 3) == 7);
static_assert(std::bit_xor<int>()(6, 3) == 5 && std::bit_xor<>()(6, 3) == 5);
static_assert(std::bit_not<int>()(0) == -1 && std::bit_not<>()(0) == -1);
static_assert(std::is_same_v<std::plus<>::is_transparent, std::less<>::is_transparent>);
static_assert(!std::is_invocable_v<std::plus<>, int *, int *>);

static_assert(std::identity()(3) == 3 && std::is_same_v<decltype(std::identity()(std::declval<int &>())), int &>);
static_assert(std::ranges::equal_to()(1, 1) && std::ranges::not_equal_to()(1, 2));
static_assert(std::ranges::less()(1, 2) && std::ranges::greater()(2, 1));
static_assert(std::ranges::less_equal()(2, 2) && std::ranges::greater_equal()(2, 2));
struct only_less {
    friend constexpr bool operator<(only_less, only_less) { return true; }
};
static_assert(!std::is_invocable_v<std::ranges::less, only_less, only_less>);
static_assert(std::compare_three_way()(1, 2) < 0);

// noexcept covers the conversion of the result to bool
struct throwing_bool {
    operator bool() const noexcept(false);
};
struct proxied {
    friend throwing_bool operator==(proxied, proxied) noexcept { return {}; }
    friend throwing_bool operator!=(proxied, proxied) noexcept { return {}; }
    friend throwing_bool operator<(proxied, proxied) noexcept { return {}; }
    friend throwing_bool operator>(proxied, proxied) noexcept { return {}; }
    friend throwing_bool operator<=(proxied, proxied) noexcept { return {}; }
    friend throwing_bool operator>=(proxied, proxied) noexcept { return {}; }
};
template <typename Op, typename T> constexpr bool nothrow_comparison = noexcept(Op()(std::declval<T>(), std::declval<T>()));
static_assert(!nothrow_comparison<std::ranges::equal_to, proxied> && !nothrow_comparison<std::ranges::not_equal_to, proxied>);
static_assert(!nothrow_comparison<std::ranges::less, proxied> && !nothrow_comparison<std::ranges::greater, proxied>);
static_assert(!nothrow_comparison<std::ranges::less_equal, proxied>);
static_assert(!nothrow_comparison<std::ranges::greater_equal, proxied>);
static_assert(nothrow_comparison<std::ranges::less, int> && nothrow_comparison<std::ranges::greater_equal, int *>);

constexpr bool constant_pointer_order() {
    const int values[2] = {};
    const int *first = values; // C++26 no longer compares arrays
    return std::ranges::less()(first, first + 1) && std::ranges::greater()(first + 1, first) &&
           std::ranges::less_equal()(first, first) && !std::ranges::greater_equal()(first, first + 1);
}
static_assert(constant_pointer_order());

// A < rewritten from <=> is not a pointer comparison, even for a class converting to a pointer
struct keyed_pointer {
    int key;
    constexpr operator int *() const { return nullptr; }
    friend constexpr std::strong_ordering operator<=>(const keyed_pointer &a, const keyed_pointer &b) {
        return a.key <=> b.key;
    }
    friend constexpr bool operator==(const keyed_pointer &a, const keyed_pointer &b) { return a.key == b.key; }
};
TEST_CASE("ranges::less keeps the comparison rewritten from <=> at run time", "[libstd][functional]") {
    volatile int low = 1;
    const keyed_pointer a{low}, b{2};
    CHECK(std::ranges::less()(a, b));
    CHECK(!std::ranges::less()(b, a));
}

// hash
enum class color : unsigned char { red = 1 };
struct unhashable {};
static_assert(std::is_default_constructible_v<std::hash<int>> && std::is_default_constructible_v<std::hash<color>>);
static_assert(!std::is_default_constructible_v<std::hash<unhashable>> && !std::is_copy_constructible_v<std::hash<unhashable>>);
static_assert(!std::is_copy_assignable_v<std::hash<unhashable>>);
static_assert(std::is_same_v<decltype(std::hash<long>()(1L)), std::size_t>);
static_assert(noexcept(std::hash<int>()(1)));

template <typename T> bool hashes(T a) { return std::hash<T>()(a) == std::hash<T>()(T(a)); }

constexpr bool search() {
    const char text[] = {'a', 'b', 'a', 'c'};
    const char pattern[] = {'a', 'c'};
    const char absent[] = {'c', 'a'};
    std::default_searcher searcher(pattern + 0, pattern + 2);
    auto found = searcher(text + 0, text + 4);
    auto missing = std::default_searcher(absent + 0, absent + 2)(text + 0, text + 4);
    auto empty = std::default_searcher(pattern + 0, pattern + 0)(text + 0, text + 4);
    auto custom = std::default_searcher(pattern + 0, pattern + 1, std::not_equal_to<>())(text + 0, text + 4);
    return found.first == text + 2 && found.second == text + 4 && missing.first == text + 4 && missing.second == text + 4 &&
           empty.first == text && empty.second == text && custom.first == text + 1;
}
static_assert(search());

} // namespace

TEST_CASE("hash of the scalar types") {
    int object = 0;
    CHECK(hashes(true));
    CHECK(hashes('c'));
    CHECK(hashes(-5));
    CHECK(hashes(123456789012345LL));
    CHECK(hashes(1.5F));
    CHECK(hashes(2.5));
    CHECK(hashes(3.5L));
    CHECK(hashes(color::red));
    CHECK(hashes(&object));
    CHECK(hashes(nullptr));
    CHECK(std::hash<double>()(0.0) == std::hash<double>()(-0.0));
    CHECK(std::hash<int>()(1) != std::hash<int>()(2));
    CHECK(search());
}

TEST_CASE("ranges comparisons order unrelated pointers like their addresses") {
    int first = 0;
    int second = 0;
    int *p = &first;
    int *q = &second;
    const bool below = reinterpret_cast<std::uintptr_t>(p) < reinterpret_cast<std::uintptr_t>(q);
    CHECK(std::ranges::less()(p, q) == below);
    CHECK(std::ranges::greater()(p, q) != below);
    CHECK(std::ranges::less_equal()(p, q) == below);
    CHECK(std::ranges::greater_equal()(p, q) != below);
    CHECK(!std::ranges::equal_to()(p, q) && std::ranges::not_equal_to()(p, q));
}

// [func.search.default]: the search runs on a copy of the predicate, which therefore need not be callable as const
struct counting_equal {
    int calls = 0;
    constexpr bool operator()(int a, int b) {
        ++calls;
        return a == b;
    }
};
constexpr bool searches_with_a_mutable_predicate() {
    const int text[]{1, 2, 3, 2, 3};
    const int pattern[]{2, 3};
    const std::default_searcher searcher(pattern + 0, pattern + 2, counting_equal{});
    const auto found = searcher(text + 0, text + 5);
    return found.first == text + 1 && found.second == text + 3;
}
static_assert(searches_with_a_mutable_predicate());
