// <numeric> ([numeric.ops]) and, in C++26, saturation arithmetic ([numeric.sat]). Also compiled for AVR, where
// int has 16 bits.
#include "../libstd_harness/harness.h"

#include <array>
#include <limits>
#include <numeric>
#include <ranges>

using namespace std;

namespace {

constexpr array<int, 4> values{1, 2, 3, 4};

constexpr bool folds() {
    const auto times = [](long a, long b) { return a * b; };
    return accumulate(values.begin(), values.end(), 0) == 10 && accumulate(values.begin(), values.end(), 1L, times) == 24 &&
           reduce(values.begin(), values.end()) == 10 && reduce(values.begin(), values.end(), 5) == 15 &&
           inner_product(values.begin(), values.end(), values.begin(), 0) == 30 &&
           transform_reduce(values.begin(), values.end(), values.begin(), 0) == 30 &&
           transform_reduce(values.begin(), values.end(), 0, plus<>(), [](int x) { return x * 10; }) == 100;
}
static_assert(folds());

constexpr bool scans() {
    array<int, 4> out{};
    partial_sum(values.begin(), values.end(), out.begin());
    if (out != array{1, 3, 6, 10})
        return false;
    adjacent_difference(out.begin(), out.end(), out.begin()); // in place
    if (out != values)
        return false;
    exclusive_scan(out.begin(), out.end(), out.begin(), 100); // in place
    if (out != array{100, 101, 103, 106})
        return false;
    inclusive_scan(values.begin(), values.end(), out.begin());
    if (out != array{1, 3, 6, 10})
        return false;
    inclusive_scan(values.begin(), values.end(), out.begin(), plus<>(), 100);
    if (out != array{101, 103, 106, 110})
        return false;
    const auto doubled = [](int x) { return 2 * x; };
    transform_inclusive_scan(values.begin(), values.end(), out.begin(), plus<>(), doubled);
    if (out != array{2, 6, 12, 20})
        return false;
    transform_exclusive_scan(values.begin(), values.end(), out.begin(), 0, plus<>(), doubled);
    if (out != array{0, 2, 6, 12})
        return false;
    iota(out.begin(), out.end(), 7);
    if (out != array{7, 8, 9, 10})
        return false;
    const auto [last, next] = ranges::iota(out, 1);
    return last == out.end() && next == 5 && out == values;
}
static_assert(scans());

static_assert(gcd(12, 18) == 6 && gcd(-12, 18) == 6 && gcd(0, 0) == 0 && gcd(0, -5) == 5);
static_assert(gcd(static_cast<signed char>(-128), 192L) == 64);
static_assert(lcm(4, 6) == 12 && lcm(-4, 6) == 12 && lcm(0, 6) == 0);
static_assert(is_same_v<decltype(gcd(1, 1L)), long>);

constexpr int int_min = numeric_limits<int>::min();
constexpr int int_max = numeric_limits<int>::max();
static_assert(midpoint(1, 4) == 2 && midpoint(4, 1) == 3 && midpoint(int_min, int_max) == -1);
static_assert(midpoint(int_max, int_min) == 0 &&
              midpoint(0u, numeric_limits<unsigned>::max()) == numeric_limits<unsigned>::max() / 2);
static_assert(midpoint(static_cast<signed char>(-1), static_cast<signed char>(1)) == 0);
static_assert(midpoint(1.0F, 4.0F) == 2.5F &&
              midpoint(numeric_limits<float>::max(), numeric_limits<float>::max()) == numeric_limits<float>::max());
constexpr bool pointers() {
    const int *first = values.data();
    return midpoint(first, first + 3) == first + 1 && midpoint(first + 3, first) == first + 2;
}
static_assert(pointers());

#if __cplusplus > 202302L
static_assert(__cpp_lib_saturation_arithmetic == 202603L);
static_assert(saturating_add(1, 2) == 3 && saturating_add(int_max, 1) == int_max && saturating_add(int_min, -1) == int_min);
static_assert(saturating_add<unsigned char>(200, 100) == 255 && saturating_sub<unsigned char>(1, 2) == 0);
static_assert(saturating_sub(int_min, 1) == int_min && saturating_sub(int_max, -1) == int_max &&
              saturating_sub(0, int_min) == int_max);
static_assert(saturating_mul(int_max, 2) == int_max && saturating_mul(int_max, -2) == int_min &&
              saturating_mul(int_min, -1) == int_max && saturating_mul<signed char>(-3, 4) == -12);
static_assert(saturating_div(int_min, -1) == int_max && saturating_div(7, 2) == 3);
static_assert(saturating_cast<unsigned char>(-1) == 0 && saturating_cast<unsigned char>(1000) == 255 &&
              saturating_cast<signed char>(-1000L) == -128 &&
              saturating_cast<int>(numeric_limits<unsigned long>::max()) == int_max);

template <typename T>
concept saturates = requires(T x) { saturating_add(x, x); };
static_assert(saturates<int> && !saturates<bool> && !saturates<char> && !saturates<float>);
#endif

} // namespace

TEST_CASE("numeric operations at run time") {
    CHECK(folds());
    CHECK(scans());
    volatile int big = int_max;
    CHECK_EQ(midpoint(static_cast<int>(big), static_cast<int>(big) - 2), int_max - 1);
#if __cplusplus > 202302L
    CHECK_EQ(saturating_add(static_cast<int>(big), 1), int_max);
#endif
}
