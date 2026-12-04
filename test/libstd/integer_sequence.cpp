/// @file test/libstd/integer_sequence.cpp
/// @brief Compile-time and runtime tests for std::integer_sequence and its aliases
#include "../libstd_harness/harness.h"

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

static_assert(__cpp_lib_integer_sequence == 201304L);

using namespace std;

namespace {

template <typename T> constexpr bool checkType() {
    using empty = make_integer_sequence<T, T(0)>;
    using one = make_integer_sequence<T, T(1)>;
    using seven = make_integer_sequence<T, T(7)>;

    static_assert(is_same_v<empty, integer_sequence<T>>);
    static_assert(is_same_v<one, integer_sequence<T, T(0)>>);
    static_assert(is_same_v<seven, integer_sequence<T, T(0), T(1), T(2), T(3), T(4), T(5), T(6)>>);

    static_assert(is_same_v<typename empty::value_type, T>);
    static_assert(is_same_v<typename seven::value_type, T>);
    static_assert(is_same_v<typename integer_sequence<T, T(4), T(2)>::value_type, T>);

    static_assert(is_same_v<decltype(empty::size()), size_t>);
    static_assert(noexcept(seven::size()));
    static_assert(empty::size() == 0);
    static_assert(one::size() == 1);
    static_assert(seven::size() == 7);
    static_assert(integer_sequence<T, T(4), T(2)>::size() == 2);
    return true;
}

static_assert(checkType<char>());
static_assert(checkType<signed char>());
static_assert(checkType<unsigned char>());
static_assert(checkType<short>());
static_assert(checkType<unsigned short>());
static_assert(checkType<int>());
static_assert(checkType<unsigned int>());
static_assert(checkType<long>());
static_assert(checkType<unsigned long>());
static_assert(checkType<long long>());
static_assert(checkType<unsigned long long>());
static_assert(checkType<int8_t>());
static_assert(checkType<uint64_t>());
static_assert(checkType<size_t>());

static_assert(is_same_v<index_sequence<>, integer_sequence<size_t>>);
static_assert(is_same_v<index_sequence<3, 1>, integer_sequence<size_t, 3, 1>>);
static_assert(is_same_v<make_index_sequence<0>, index_sequence<>>);
static_assert(is_same_v<make_index_sequence<5>, index_sequence<0, 1, 2, 3, 4>>);
static_assert(make_index_sequence<140>::size() == 140);
static_assert(is_same_v<index_sequence_for<>, index_sequence<>>);
static_assert(is_same_v<index_sequence_for<int, void, char &>, index_sequence<0, 1, 2>>);
static_assert(make_integer_sequence<unsigned char, 255>::size() == 255);

// Consumes a sequence the way std::tuple does: the values are the indices 0..N-1
template <typename T, T... Ints> constexpr long long sum(integer_sequence<T, Ints...>) {
    return (0LL + ... + static_cast<long long>(Ints));
}
static_assert(sum(make_index_sequence<10>{}) == 45);
static_assert(sum(make_integer_sequence<char, 18>{}) == 153);

} // namespace

TEST_CASE("std::integer_sequence") {
    CHECK_EQ(sum(make_integer_sequence<int, 100>{}), 4950);
    CHECK_EQ((index_sequence<4, 2, 3>::size()), 3u);
}
