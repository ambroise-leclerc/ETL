/// @file test/libstd/logical_traits.cpp
/// @brief Compile-time and runtime tests for std::conjunction, std::disjunction and std::negation
#include "../libstd_harness/harness.h"

#include <type_traits>

static_assert(__cpp_lib_logical_traits == 201510L);

using namespace std;

namespace {

// Ill-formed as soon as it is instantiated: naming it as an operand is fine, reading its value is not.
template <typename T> struct Poison {
    static_assert(sizeof(T) == 0, "this operand must not be instantiated");
};

// Operands whose value is not a bool
struct Zero  { static constexpr int value = 0; };
struct Two   { static constexpr int value = 2; };
struct Three { static constexpr long value = 3; };

template <typename Base, typename T> constexpr bool derivesFrom = __is_base_of(Base, T);

// No operand
static_assert(derivesFrom<true_type, conjunction<>>);
static_assert(derivesFrom<false_type, disjunction<>>);
static_assert(conjunction_v<>);
static_assert(!disjunction_v<>);

// One operand: the operand itself is the base
static_assert(derivesFrom<Two, conjunction<Two>>);
static_assert(derivesFrom<Two, disjunction<Two>>);
static_assert(derivesFrom<Zero, conjunction<Zero>>);
static_assert(derivesFrom<Zero, disjunction<Zero>>);
static_assert(conjunction<Two>::value == 2);

// Many operands: the first decisive operand, else the last one, is the base
static_assert(derivesFrom<Three, conjunction<Two, Three>>);
static_assert(derivesFrom<Zero, conjunction<Two, Zero, Three>>);
static_assert(derivesFrom<Two, disjunction<Two, Three>>);
static_assert(derivesFrom<Three, disjunction<Zero, Three, Two>>);
static_assert(derivesFrom<Zero, disjunction<false_type, Zero>>);
static_assert(!derivesFrom<true_type, conjunction<Two, Three>>);
static_assert(conjunction<Two, Three>::value == 3);
static_assert(disjunction<Zero, Three>::value == 3);

static_assert(conjunction_v<true_type, true_type, true_type>);
static_assert(!conjunction_v<true_type, true_type, false_type>);
static_assert(disjunction_v<false_type, false_type, true_type>);
static_assert(!disjunction_v<false_type, false_type, false_type>);

// Short circuit
static_assert(!conjunction_v<false_type, Poison<int>>);
static_assert(!conjunction_v<true_type, Zero, Poison<int>, Poison<char>>);
static_assert(disjunction_v<true_type, Poison<int>>);
static_assert(disjunction_v<false_type, Two, Poison<int>, Poison<char>>);
static_assert(derivesFrom<Zero, conjunction<Zero, Poison<int>>>);
static_assert(derivesFrom<Two, disjunction<Two, Poison<int>>>);

// Negation always derives from bool_constant
static_assert(derivesFrom<false_type, negation<Two>>);
static_assert(derivesFrom<true_type, negation<Zero>>);
static_assert(derivesFrom<false_type, negation<true_type>>);
static_assert(negation_v<false_type>);
static_assert(!negation_v<Three>);
static_assert(negation_v<negation<Two>>);

// The variable templates are constant boolean expressions
static_assert(is_same_v<decltype(conjunction_v<Two>), const bool>);
static_assert(is_same_v<decltype(disjunction_v<Three>), const bool>);
static_assert(is_same_v<decltype(negation_v<Two>), const bool>);
static_assert(conjunction_v<Two> == true);
static_assert(disjunction_v<Three> == true);
static_assert(noexcept(conjunction_v<Two> && disjunction_v<Two> && negation_v<Two>));

} // namespace

TEST_CASE("std::conjunction, std::disjunction, std::negation") {
    CHECK_EQ((conjunction<Two, Three>::value), 3);
    CHECK_EQ((disjunction<Zero, Two>::value), 2);
    CHECK(negation<Zero>{}());
}
