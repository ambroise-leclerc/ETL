// <compare> ([compare])
#include "../libstd_harness/harness.h"

#include <compare>
#include <limits>

static_assert(__cpp_lib_three_way_comparison == 201907L);

using std::partial_ordering;
using std::strong_ordering;
using std::weak_ordering;

// Results of every relational operator against the literal 0, in both orders
template <typename Order> constexpr bool table(Order v, bool eq, bool lt, bool gt) {
    const bool le = lt || eq;
    const bool ge = gt || eq;
    static_assert(noexcept(v == 0) && noexcept(v < 0) && noexcept(0 < v) && noexcept(v <=> 0) && noexcept(0 <=> v));
    static_assert(noexcept(v > 0) && noexcept(v <= 0) && noexcept(v >= 0) && noexcept(0 >= v) && noexcept(v == v));
    return (v == 0) == eq && (0 == v) == eq && (v != 0) != eq && (v < 0) == lt && (v > 0) == gt && (v <= 0) == le &&
           (v >= 0) == ge && (0 < v) == gt && (0 > v) == lt && (0 <= v) == ge && (0 >= v) == le && ((v <=> 0) == v) &&
           std::is_eq(v) == eq && std::is_neq(v) != eq && std::is_lt(v) == lt && std::is_gt(v) == gt && std::is_lteq(v) == le &&
           std::is_gteq(v) == ge;
}
static_assert(table(partial_ordering::less, false, true, false));
static_assert(table(partial_ordering::equivalent, true, false, false));
static_assert(table(partial_ordering::greater, false, false, true));
static_assert(table(partial_ordering::unordered, false, false, false));
static_assert(table(weak_ordering::less, false, true, false) && table(weak_ordering::greater, false, false, true));
static_assert(table(weak_ordering::equivalent, true, false, false));
static_assert(table(strong_ordering::less, false, true, false) && table(strong_ordering::greater, false, false, true));
static_assert(table(strong_ordering::equal, true, false, false) && table(strong_ordering::equivalent, true, false, false));
static_assert((0 <=> partial_ordering::less) == partial_ordering::greater);
static_assert((0 <=> weak_ordering::greater) == weak_ordering::less);
static_assert((0 <=> strong_ordering::less) == strong_ordering::greater);
static_assert((0 <=> partial_ordering::unordered) == partial_ordering::unordered);
static_assert(partial_ordering::unordered != partial_ordering::equivalent);

static_assert(partial_ordering(weak_ordering::less) == partial_ordering::less);
static_assert(partial_ordering(strong_ordering::greater) == partial_ordering::greater);
static_assert(weak_ordering(strong_ordering::equal) == weak_ordering::equivalent);
static_assert(noexcept(partial_ordering(strong_ordering::less)) && noexcept(weak_ordering(strong_ordering::less)));
static_assert(sizeof(strong_ordering) == 1);

using std::common_comparison_category_t;
static_assert(__is_same(common_comparison_category_t<>, strong_ordering));
static_assert(__is_same(common_comparison_category_t<strong_ordering, strong_ordering>, strong_ordering));
static_assert(__is_same(common_comparison_category_t<strong_ordering, weak_ordering>, weak_ordering));
static_assert(__is_same(common_comparison_category_t<weak_ordering, partial_ordering, strong_ordering>, partial_ordering));
static_assert(__is_same(common_comparison_category_t<strong_ordering, int>, void));
static_assert(__is_same(std::common_comparison_category<weak_ordering>::type, weak_ordering));

struct version_number {
    int major, minor;
    auto operator<=>(const version_number &) const = default;
};
struct unordered_only {
    friend bool operator==(unordered_only, unordered_only);
};
static_assert(std::three_way_comparable<int, strong_ordering> && std::three_way_comparable<float>);
static_assert(!std::three_way_comparable<float, weak_ordering> && !std::three_way_comparable<unordered_only>);
static_assert(std::three_way_comparable<version_number, strong_ordering>);
static_assert(std::three_way_comparable_with<int, long, strong_ordering> &&
              !std::three_way_comparable_with<int, version_number>);
static_assert(__is_same(std::compare_three_way_result_t<int>, strong_ordering));
static_assert(__is_same(std::compare_three_way_result<float, double>::type, partial_ordering));
template <typename T>
concept has_result = requires { typename std::compare_three_way_result<T>::type; };
static_assert(has_result<int> && !has_result<unordered_only>);

static_assert(std::compare_three_way()(1, 2) == strong_ordering::less);
static_assert(std::compare_three_way()(version_number{1, 2}, version_number{1, 2}) == 0);
template <typename T>
concept three_way_callable = requires(T v) { std::compare_three_way()(v, v); };
static_assert(three_way_callable<int> && !three_way_callable<unordered_only>);
template <typename T>
concept transparent = requires { typename T::is_transparent; };
static_assert(transparent<std::compare_three_way>);

// Named orders found by argument-dependent lookup, then <=>, then == and <
namespace user {
struct custom {
    int value;
};
constexpr strong_ordering strong_order(custom a, custom b) noexcept { return a.value <=> b.value; }
struct weak_only {
    int value;
};
constexpr weak_ordering weak_order(weak_only a, weak_only b) { return a.value <=> b.value; }
struct partial_only {
    int value;
};
constexpr partial_ordering partial_order(partial_only, partial_only) noexcept { return partial_ordering::unordered; }
struct legacy {
    int value;
    constexpr bool operator==(const legacy &o) const noexcept { return value == o.value; }
    constexpr bool operator<(const legacy &o) const noexcept { return value < o.value; }
};
} // namespace user

template <typename F, typename T, typename U = T>
concept orders = requires(F f, T t, U u) { f(t, u); };
using strong_t = decltype(std::strong_order);
using weak_t = decltype(std::weak_order);
using partial_t = decltype(std::partial_order);
using strong_fallback_t = decltype(std::compare_strong_order_fallback);
using weak_fallback_t = decltype(std::compare_weak_order_fallback);
using partial_fallback_t = decltype(std::compare_partial_order_fallback);

static_assert(std::strong_order(user::custom{1}, user::custom{2}) == strong_ordering::less);
static_assert(std::weak_order(user::custom{1}, user::custom{1}) == weak_ordering::equivalent);
static_assert(std::partial_order(user::custom{2}, user::custom{1}) == partial_ordering::greater);
static_assert(std::weak_order(user::weak_only{1}, user::weak_only{2}) == weak_ordering::less);
static_assert(std::partial_order(user::weak_only{1}, user::weak_only{2}) == partial_ordering::less);
static_assert(std::partial_order(user::partial_only{1}, user::partial_only{2}) == partial_ordering::unordered);
static_assert(std::strong_order(1, 2) == strong_ordering::less && std::weak_order(2, 1) == weak_ordering::greater);
static_assert(std::partial_order(1, 1) == partial_ordering::equivalent);
static_assert(!orders<strong_t, int, long> && !orders<strong_t, user::weak_only> && !orders<weak_t, user::partial_only>);
static_assert(!orders<strong_t, user::legacy> && !orders<partial_t, user::legacy>);
static_assert(noexcept(std::strong_order(user::custom{1}, user::custom{2})) && noexcept(std::strong_order(1, 2)));
static_assert(!noexcept(std::weak_order(user::weak_only{1}, user::weak_only{2})));
static_assert(!noexcept(std::partial_order(user::weak_only{1}, user::weak_only{2})));

static_assert(std::compare_strong_order_fallback(user::legacy{1}, user::legacy{2}) == strong_ordering::less);
static_assert(std::compare_weak_order_fallback(user::legacy{2}, user::legacy{2}) == weak_ordering::equivalent);
static_assert(std::compare_partial_order_fallback(user::legacy{3}, user::legacy{2}) == partial_ordering::greater);
static_assert(std::compare_strong_order_fallback(user::custom{2}, user::custom{2}) == strong_ordering::equal);
static_assert(std::compare_weak_order_fallback(user::weak_only{2}, user::weak_only{1}) == weak_ordering::greater);
static_assert(std::compare_partial_order_fallback(1, 2) == partial_ordering::less);
static_assert(noexcept(std::compare_strong_order_fallback(user::legacy{1}, user::legacy{2})));
static_assert(noexcept(std::compare_partial_order_fallback(user::legacy{1}, user::legacy{2})));
static_assert(!orders<strong_fallback_t, unordered_only> && !orders<weak_fallback_t, int, long>);
static_assert(!orders<partial_fallback_t, unordered_only>);

// Floating point: totalOrder, then the weak order of [cmp.alg]
template <typename T> constexpr bool floating() {
    using L = std::numeric_limits<T>;
    const T nan = L::quiet_NaN();
    const T inf = L::infinity();
    const T values[] = {-nan, -inf,     -L::max(), T(-1), -L::denorm_min(), T(-0.0), T(0.0), L::denorm_min(),
                        T(1), L::max(), inf,       nan};
    constexpr int count = sizeof(values) / sizeof(values[0]);
    bool ok = true;
    for (int i = 0; i < count; ++i) {
        for (int j = 0; j < count; ++j) {
            ok = ok && std::strong_order(values[i], values[j]) == (i <=> j);
            // -0 and +0 are equivalent
            const int a = i == 6 ? 5 : i;
            const int b = j == 6 ? 5 : j;
            ok = ok && std::weak_order(values[i], values[j]) == (a <=> b);
        }
    }
    return ok && std::partial_order(nan, T(1)) == partial_ordering::unordered &&
           std::partial_order(T(-0.0), T(0.0)) == partial_ordering::equivalent &&
           std::compare_partial_order_fallback(T(1), T(2)) == partial_ordering::less;
}
static_assert(floating<float>());
static_assert(floating<double>());
static_assert(floating<long double>());

// Operators accepting rvalues only
struct Rvalue {};
constexpr bool operator==(Rvalue &&, Rvalue &&) noexcept { return false; }
constexpr bool operator<(Rvalue &&, Rvalue &&) noexcept { return true; }
static_assert(std::compare_strong_order_fallback(Rvalue{}, Rvalue{}) == strong_ordering::less);
static_assert(std::compare_weak_order_fallback(Rvalue{}, Rvalue{}) == std::weak_ordering::less);
static_assert(std::compare_partial_order_fallback(Rvalue{}, Rvalue{}) == partial_ordering::less);
static_assert(noexcept(std::compare_strong_order_fallback(Rvalue{}, Rvalue{})));

static int storage[2];

// Pointers of different types are compared once converted to their composite type, which moves a second base
struct FirstBase {
    int first;
};
struct SecondBase {
    int second;
};
struct BothBases : FirstBase, SecondBase {};
static BothBases bases[2];
static_assert(std::compare_three_way()(&bases[0], static_cast<SecondBase *>(&bases[0])) == strong_ordering::equal);
struct SecondBaseHandle {
    SecondBase *target;
    constexpr operator SecondBase *() const noexcept { return target; }
};

TEST_CASE("pointers to a derived class and to its base compare as the base pointers", "[libstd][core]") {
    BothBases *derived = &bases[0];
    SecondBase *base = &bases[0];
    CHECK(derived == base);
    CHECK(std::compare_three_way()(derived, base) == strong_ordering::equal);
    CHECK(std::compare_three_way()(base, derived) == strong_ordering::equal);
    CHECK(std::compare_three_way()(&bases[1], base) == strong_ordering::greater);
    CHECK(std::compare_three_way()(base, static_cast<const BothBases *>(&bases[1])) == strong_ordering::less);
    BothBases *none = nullptr;
    CHECK(std::compare_three_way()(none, static_cast<SecondBase *>(nullptr)) == strong_ordering::equal);
}
TEST_CASE("comparisons at run time", "[libstd][core]") {
    CHECK(floating<float>());
    CHECK(floating<double>());
    CHECK(floating<long double>());
    CHECK(std::compare_three_way()(&storage[0], &storage[1]) == strong_ordering::less);
    CHECK(std::compare_three_way()(&storage[1], &storage[1]) == strong_ordering::equal);
}
