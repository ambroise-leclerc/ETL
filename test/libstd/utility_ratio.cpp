// <ratio> ([ratio])
#include "../libstd_harness/harness.h"

#include <cstdint>
#include <ratio>
#include <type_traits>

namespace {

using std::ratio;
constexpr intmax_t max = INTMAX_MAX;

static_assert(ratio<6, -4>::num == -3 && ratio<6, -4>::den == 2);
static_assert(ratio<-6, -4>::num == 3 && ratio<0, -7>::num == 0 && ratio<0, -7>::den == 1);
static_assert(ratio<5>::den == 1);
static_assert(std::is_same_v<ratio<2, 4>::type, ratio<1, 2>>);

template <typename R, intmax_t N, intmax_t D = 1> constexpr bool is = std::is_same_v<R, ratio<N, D>>;

static_assert(is<std::ratio_add<ratio<1, 2>, ratio<1, 3>>, 5, 6>);
static_assert(is<std::ratio_add<ratio<1, 6>, ratio<1, 3>>, 1, 2>);
static_assert(is<std::ratio_add<ratio<-1, 2>, ratio<1, 2>>, 0>);
static_assert(is<std::ratio_add<ratio<1, max>, ratio<1, max>>, 2, max>);
static_assert(is<std::ratio_subtract<ratio<1, 2>, ratio<1, 3>>, 1, 6>);
// Cross products overflowing intmax_t, with a representable result
static_assert(is<std::ratio_add<ratio<max, 2>, ratio<-max, 3>>, max, 6>);
static_assert(is<std::ratio_subtract<ratio<-max, 2>, ratio<-max, 3>>, -max, 6>);
static_assert(is<std::ratio_subtract<ratio<max, 3>, ratio<max, 3>>, 0>);
static_assert(is<std::ratio_add<ratio<max, 4>, ratio<max, 4>>, max, 2>);
static_assert(is<std::ratio_subtract<ratio<1, 3>, ratio<1, 2>>, -1, 6>);
static_assert(is<std::ratio_multiply<ratio<2, 3>, ratio<3, 4>>, 1, 2>);
static_assert(is<std::ratio_multiply<ratio<max, 3>, ratio<3, max>>, 1>);
static_assert(is<std::ratio_multiply<ratio<0>, ratio<5, 7>>, 0>);
static_assert(is<std::ratio_divide<ratio<2, 3>, ratio<-4, 3>>, -1, 2>);
static_assert(is<std::ratio_divide<ratio<max>, ratio<max>>, 1>);

// NOLINTBEGIN(bugprone-macro-parentheses): the arguments are type and trait names
#define COMPARISON(name, A, B, expected)                                                                                       \
    static_assert(std::name<A, B>::value == (expected));                                                                       \
    static_assert(std::name##_v<A, B> == (expected));                                                                          \
    static_assert(std::is_base_of_v<std::bool_constant<(expected)>, std::name<A, B>>)

using half = ratio<1, 2>;
using two_quarters = ratio<2, 4>;
using third = ratio<1, 3>;
using minus_half = ratio<-1, 2>;
using minus_third = ratio<-1, 3>;
using near_one = ratio<max - 1, max>;
using nearer_one = ratio<max - 2, max - 1>;
using zero = ratio<0>;
using seven_thirds = ratio<7, 3>;
using five_halves = ratio<5, 2>;

COMPARISON(ratio_equal, half, two_quarters, true);
COMPARISON(ratio_equal, half, third, false);
COMPARISON(ratio_not_equal, half, third, true);
COMPARISON(ratio_less, third, half, true);
COMPARISON(ratio_less, half, third, false);
COMPARISON(ratio_less, half, half, false);
COMPARISON(ratio_less, minus_half, minus_third, true);
COMPARISON(ratio_less, minus_third, minus_half, false);
COMPARISON(ratio_less, minus_half, third, true);
COMPARISON(ratio_less, zero, third, true);
COMPARISON(ratio_less, seven_thirds, five_halves, true);
COMPARISON(ratio_less, nearer_one, near_one, true);
COMPARISON(ratio_less, near_one, nearer_one, false);
COMPARISON(ratio_less_equal, half, half, true);
COMPARISON(ratio_less_equal, half, third, false);
COMPARISON(ratio_greater, half, third, true);
COMPARISON(ratio_greater, half, half, false);
COMPARISON(ratio_greater_equal, half, half, true);
COMPARISON(ratio_greater_equal, third, half, false);

static_assert(std::atto::num == 1 && std::atto::den == 1000000000000000000);
static_assert(is<std::femto, 1, 1000000000000000> && is<std::pico, 1, 1000000000000> && is<std::nano, 1, 1000000000>);
static_assert(is<std::micro, 1, 1000000> && is<std::milli, 1, 1000> && is<std::centi, 1, 100> && is<std::deci, 1, 10>);
static_assert(is<std::deca, 10> && is<std::hecto, 100> && is<std::kilo, 1000> && is<std::mega, 1000000>);
static_assert(is<std::giga, 1000000000> && is<std::tera, 1000000000000> && is<std::peta, 1000000000000000>);
static_assert(is<std::exa, 1000000000000000000>);

// intmax_t cannot represent 10^21 nor 10^24: these names must not exist, or the declarations below would be ambiguous
namespace probe {
struct yocto {};
struct zepto {};
struct zetta {};
struct yotta {};
} // namespace probe
using namespace probe;
using namespace std;
static_assert(sizeof(intmax_t) == 8 && sizeof(yocto) + sizeof(zepto) + sizeof(zetta) + sizeof(yotta) == 4);

// NOLINTEND(bugprone-macro-parentheses)

} // namespace
