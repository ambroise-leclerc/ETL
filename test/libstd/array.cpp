/// @file test/libstd/array.cpp
/// @date 01/07/2026
/// @author Ambroise Leclerc
/// @brief Tests for <array>
//
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#include "../libstd_harness/harness.h"

#include <array>
#include <stdexcept>
#include <type_traits>

using namespace std;

TEST_CASE("std::array const accessors") {
    array<int, 3> values;
    values[0] = 1;
    values[1] = 2;
    values[2] = 3;
    const array<int, 3> &constValues = values;
    using const_pointer = typename array<int, 3>::const_pointer;
    using const_data_type = decltype(constValues.data());

    CHECK((is_same_v<const_pointer, const int *>));
    CHECK((is_same_v<const_data_type, const int *>));

    CHECK(constValues.data() == values.data());
    CHECK(constValues.front() == 1);
    CHECK(constValues.back() == 3);
    CHECK(constValues[1] == 2);
    CHECK(constValues.at(2) == 3);

    CHECK(constValues.rbegin().base() == constValues.end());
    CHECK(*constValues.rbegin() == 3);
    CHECK(constValues.rend().base() == constValues.begin());

    CHECK(constValues.crbegin().base() == constValues.cend());
    CHECK(*constValues.crbegin() == 3);
    CHECK(constValues.crend().base() == constValues.cbegin());
}

TEST_CASE("std::array zero-sized specialization") {
    array<int, 0> values{};
    const array<int, 0> &constValues = values;

    CHECK(values.empty());
    CHECK(values.size() == 0);
    CHECK(values.max_size() == 0);

    CHECK(values.data() == nullptr);
    CHECK(constValues.data() == nullptr);
    CHECK(values.begin() == values.end());
    CHECK(constValues.begin() == constValues.end());
    CHECK(values.cbegin() == values.cend());
    CHECK(constValues.cbegin() == constValues.cend());
    CHECK(values.rbegin().base() == values.end());
    CHECK(constValues.rbegin().base() == constValues.end());
    CHECK(constValues.crbegin().base() == constValues.cend());

    CHECK_THROWS_AS(values.at(0), out_of_range);
    CHECK_THROWS_AS(constValues.at(0), out_of_range);
    // Preconditions of the hardened library: there, the violation traps (libstd-hardening)
#if !ETLSTD_HARDENED
    CHECK_THROWS_AS(values[0], out_of_range);
    CHECK_THROWS_AS(constValues[0], out_of_range);
    CHECK_THROWS_AS(values.front(), out_of_range);
    CHECK_THROWS_AS(constValues.front(), out_of_range);
    CHECK_THROWS_AS(values.back(), out_of_range);
    CHECK_THROWS_AS(constValues.back(), out_of_range);
#endif
}

namespace conformance {

// Aggregate, constant evaluation, deduction, ordering and zero size
constexpr array deduced{3, 1, 2};
static_assert(std::is_same_v<decltype(deduced), const array<int, 3>>);
static_assert(std::is_aggregate_v<array<int, 3>> && std::is_aggregate_v<array<int, 0>>);
static_assert(sizeof(array<int, 3>) == 3 * sizeof(int));
static_assert(deduced < array<int, 3>{3, 2, 0} && (deduced <=> deduced) == 0 && deduced != array<int, 3>{});
constexpr bool mutates() {
    array<int, 3> a{1, 2, 3};
    array<int, 3> b{};
    b.fill(7);
    swap(a, b);
    a.at(0) = 1;
    b.back() = 9;
    int sum = 0;
    for (auto it = b.rbegin(); it != b.rend(); ++it)
        sum = sum * 10 + *it;
    return a == array<int, 3>{1, 7, 7} && sum == 921 && get<1>(b) == 2 && *b.data() == 1;
}
static_assert(mutates());

constexpr array<int, 0> none{};
static_assert(none.empty() && none.size() == 0 && none.begin() == none.end() && none == array<int, 0>{});
struct NoDefault {
    NoDefault() = delete;
};
static_assert(std::is_swappable_v<array<NoDefault, 0>>);

struct MoveOnly {
    int value;
    constexpr explicit MoveOnly(int v) : value(v) {}
    constexpr MoveOnly(MoveOnly &&other) noexcept : value(other.value) { other.value = -1; }
};
constexpr bool converts() {
    const char text[] = "ab";
    const auto copied = to_array(text);
    const auto longs = to_array<long>({1, 2});
    MoveOnly source[2]{MoveOnly(4), MoveOnly(5)};
    const auto moved = to_array(std::move(source));
    // NOLINTNEXTLINE(bugprone-use-after-move): the moved-from elements are checked
    return copied.size() == 3 && copied[1] == 'b' && longs[1] == 2L && moved[1].value == 5 && source[1].value == -1;
}
static_assert(converts());

} // namespace conformance

TEST_CASE("std::array reports an out of range index") {
    array<int, 2> a{1, 2};
    CHECK_THROWS_AS(a.at(2), out_of_range);
    array<int, 0> empty{};
    CHECK_THROWS_AS(empty.at(0), out_of_range);
}

// Comparing arrays must not find, by argument dependent lookup, the algorithms of the namespace of the elements
namespace lookup {
struct Item {
    int value;
    friend constexpr auto operator<=>(const Item &, const Item &) = default;
};
template <typename Compare>
void lexicographical_compare_three_way(const Item *, const Item *, const Item *, const Item *, Compare) = delete;
void equal(const Item *, const Item *, const Item *) = delete;
} // namespace lookup
static_assert(std::array<lookup::Item, 1>{{{1}}} == std::array<lookup::Item, 1>{{{1}}});
static_assert(std::array<lookup::Item, 1>{{{1}}} < std::array<lookup::Item, 1>{{{2}}});
