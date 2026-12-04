// The <utility> functions, integer comparisons and tags
#include "../libstd_harness/harness.h"

#include <type_traits>
#include <utility>

namespace {

struct movable {
    int value = 0;
    constexpr movable() = default;
    constexpr movable(int v) : value(v) {}
    constexpr movable(movable &&other) noexcept : value(other.value) { other.value = -1; }
    constexpr movable &operator=(movable &&other) noexcept {
        value = other.value;
        other.value = -1;
        return *this;
    }
};
struct throwing_move {
    throwing_move() = default;
    throwing_move(const throwing_move &) = default;
    throwing_move(throwing_move &&) noexcept(false);
};
struct move_only_throwing {
    move_only_throwing(move_only_throwing &&) noexcept(false);
};

// NOLINTBEGIN(bugprone-use-after-move): the moved-from state is under test
constexpr bool moves() {
    movable a{1};
    movable b = std::move(a);
    movable c = std::exchange(b, movable{5});
    int x = 1;
    int old = std::exchange(x, 2L);
    return a.value == -1 && b.value == 5 && c.value == 1 && old == 1 && x == 2;
}
// NOLINTEND(bugprone-use-after-move)

static_assert(moves());
static_assert(noexcept(std::exchange(std::declval<int &>(), 1)));
static_assert(noexcept(std::move(std::declval<int &>())));
static_assert(std::is_same_v<decltype(std::move(std::declval<int &>())), int &&>);
static_assert(std::is_same_v<decltype(std::forward<int &>(std::declval<int &>())), int &>);
static_assert(std::is_same_v<decltype(std::forward<int>(std::declval<int &>())), int &&>);

static_assert(std::is_same_v<decltype(std::forward_like<int &>(std::declval<long &>())), long &>);
static_assert(std::is_same_v<decltype(std::forward_like<const int &>(std::declval<long &>())), const long &>);
static_assert(std::is_same_v<decltype(std::forward_like<int>(std::declval<long &>())), long &&>);
static_assert(std::is_same_v<decltype(std::forward_like<const int &&>(std::declval<long &&>())), const long &&>);
static_assert(std::is_same_v<decltype(std::forward_like<int &>(std::declval<const long &>())), const long &>);
static_assert(noexcept(std::forward_like<int>(std::declval<long &>())));

static_assert(std::is_same_v<decltype(std::move_if_noexcept(std::declval<movable &>())), movable &&>);
static_assert(std::is_same_v<decltype(std::move_if_noexcept(std::declval<throwing_move &>())), const throwing_move &>);
static_assert(std::is_same_v<decltype(std::move_if_noexcept(std::declval<move_only_throwing &>())), move_only_throwing &&>);

static_assert(std::is_same_v<decltype(std::as_const(std::declval<int &>())), const int &>);
template <typename T> constexpr bool as_const_accepts = requires(T &&t) { std::as_const(static_cast<T &&>(t)); };
static_assert(as_const_accepts<int &> && !as_const_accepts<int>);

static_assert(std::is_same_v<decltype(std::declval<int>()), int &&>);
static_assert(std::is_same_v<decltype(std::declval<void>()), void>);

// Integer comparisons across signedness
static_assert(!std::cmp_equal(-1, 0xFFFFFFFFFFFFFFFFull) && std::cmp_equal(5, 5u) && std::cmp_equal(5u, 5L));
static_assert(std::cmp_not_equal(-1, ~0u) && std::cmp_less(-1, 0u) && !std::cmp_less(0u, -1) && std::cmp_less(1u, 2));
static_assert(std::cmp_greater(0u, -1) && std::cmp_less_equal(-1, 0u) && std::cmp_less_equal(2, 2u));
static_assert(std::cmp_greater_equal(0u, -1) && !std::cmp_greater_equal(-1, 0u));
static_assert(std::in_range<unsigned char>(255) && !std::in_range<unsigned char>(256) && !std::in_range<unsigned>(-1));
static_assert(std::in_range<signed char>(-128) && !std::in_range<signed char>(-129) && !std::in_range<signed char>(128u));
static_assert(std::in_range<long long>(0ull) && !std::in_range<long long>(~0ull) && std::in_range<unsigned long long>(~0ull));
static_assert(noexcept(std::cmp_less(1, 2u)) && noexcept(std::in_range<int>(1)));
template <typename T> constexpr bool comparable = requires(T t) { std::cmp_equal(t, 1); };
static_assert(comparable<int> && !comparable<bool> && !comparable<char> && !comparable<char8_t> && !comparable<float>);

enum class color : unsigned char { red = 3 };
static_assert(std::to_underlying(color::red) == 3);
static_assert(std::is_same_v<decltype(std::to_underlying(color::red)), unsigned char>);
static_assert(noexcept(std::to_underlying(color::red)));

constexpr int half(int x) {
    if (x % 2 != 0)
        std::unreachable();
    return x / 2;
}
static_assert(half(4) == 2);
static_assert(std::is_same_v<decltype(std::unreachable()), void>);

// Tags have explicit default constructors
template <typename T> void take(const T &);
template <typename T> constexpr bool braces = requires { take<T>({}); };
static_assert(!braces<std::piecewise_construct_t> && !braces<std::in_place_t> && !braces<std::in_place_type_t<int>> &&
              !braces<std::in_place_index_t<1>>);
static_assert(std::is_same_v<decltype(std::in_place), const std::in_place_t>);
static_assert(std::is_same_v<decltype(std::in_place_type<int>), const std::in_place_type_t<int>>);
static_assert(std::is_same_v<decltype(std::in_place_index<2>), const std::in_place_index_t<2>>);
static_assert(std::is_same_v<decltype(std::piecewise_construct), const std::piecewise_construct_t>);

static_assert(__cpp_lib_exchange_function == 201304L && __cpp_lib_forward_like == 202207L && __cpp_lib_as_const == 201510L);
static_assert(__cpp_lib_integer_comparison_functions == 202002L && __cpp_lib_to_underlying == 202102L);
static_assert(__cpp_lib_unreachable == 202202L);

} // namespace

TEST_CASE("std::exchange and std::cmp_less at run time") {
    int x = 4;
    CHECK_EQ(std::exchange(x, 7), 4);
    CHECK_EQ(x, 7);
    int negative = -x;
    CHECK(std::cmp_less(negative, 1u));
    CHECK_EQ(half(x + 1), 4);
}
