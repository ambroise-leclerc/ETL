/// @file test/libstd/memory.cpp
/// @data 06/06/2016 22:23:53
/// @author Ambroise Leclerc
/// @brief BDD tests for <tuple>
//
// Copyright (c) 2016, Ambroise Leclerc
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
#include "../libstd_harness/bdd.h"
#include <string.h>
#include <string>
#include <tuple>

#define __Mock_Mock__
#include <tuple>

using namespace std;

namespace {

struct Empty {};

struct MoveOnly {
    int value;

    constexpr explicit MoveOnly(int v) : value(v) {}
    MoveOnly(const MoveOnly &) = delete;
    MoveOnly &operator=(const MoveOnly &) = delete;
    constexpr MoveOnly(MoveOnly &&other) noexcept : value(other.value) { other.value = -1; }
    constexpr MoveOnly &operator=(MoveOnly &&other) noexcept {
        value = other.value;
        other.value = -1;
        return *this;
    }
};

class Serializer {
public:
    std::string output;

    // libstd has no std::to_string
    void f(std::size_t s) {
        if (s >= 10)
            f(s / 10);
        output.push_back(static_cast<char>('0' + s % 10));
    }

    template <typename T, T... Indices> void transform(integer_sequence<T, Indices...>) {
        int ignore[]{(f(Indices), 0)...};
        (void)ignore;
    }
};

static_assert(tuple_size<tuple<>>::value == 0);
static_assert(tuple_size_v<tuple<int, long>> == 2);
static_assert(is_same_v<tuple_element_t<1, tuple<char, int, bool>>, int>);
static_assert(is_same_v<decltype(get<0>(declval<tuple<int, bool> &>())), int &>);
static_assert(is_same_v<decltype(get<1>(declval<const tuple<int, bool> &>())), const bool &>);
static_assert(is_same_v<decltype(get<0>(declval<tuple<int> &&>())), int &&>);
static_assert(is_same_v<decltype(get<0>(declval<const tuple<int> &&>())), const int &&>);
static_assert(sizeof(tuple<Empty, uint8_t>) == sizeof(uint8_t));

} // namespace

const auto std_integer_sequence_scenario = bdd::scenario("std::integer_sequence", "[libstd][tuple]", [] {
    using seq5 = make_integer_sequence<int, 5>;
    using seq10 = make_index_sequence<10>;
    using seq18 = make_integer_sequence<char, 18>;
    using seq140 = make_integer_sequence<uint64_t, 140>;
    bdd::require(seq5::size() == 5);
    bdd::require(seq10::size() == 10);
    bdd::require(seq18::size() == 18);
    bdd::require(seq140::size() == 140);

    Serializer s;
    s.transform(index_sequence<4, 2, 3, 1, 5>{});
    bdd::require(strcmp(s.output.c_str(), "42315") == 0);

    s.transform(make_integer_sequence<uint8_t, 12>{});
    bdd::require(strcmp(s.output.c_str(), "4231501234567891011") == 0);

    s.transform(make_index_sequence<13>{});
    bdd::require(strcmp(s.output.c_str(), "42315012345678910110123456789101112") == 0);
});

const auto std_tuple_scenario = bdd::scenario("std::tuple", "[libstd][tuple]", [] {
    bdd::given("heterogeneous values constructed in place", [&] {
        tuple<int, bool, std::string> values(42, true, "embedded");

        bdd::then("get exposes the stored elements", [&] {
            bdd::require(get<0>(values) == 42);
            bdd::require(get<1>(values));
            bdd::require(strcmp(get<2>(values).c_str(), "embedded") == 0);
        });
    });

    bdd::given("a tuple with references produced by tie", [&] {
        int number = 3;
        bool enabled = false;
        tuple<int &, bool &> refs = tie(number, enabled);

        bdd::when("assigning from another tuple", [&] {
            refs = make_tuple(9, true);

            bdd::then("the referenced objects are updated", [&] {
                bdd::require(number == 9);
                bdd::require(enabled);
            });
        });

        bdd::when("ignore is used during assignment", [&] {
            tie(number, ignore) = make_tuple(12, "unused");

            bdd::then("only selected elements are updated", [&] {
                bdd::require(number == 12);
                bdd::require_false(enabled);
            });
        });
    });

    bdd::given("a tuple built with make_tuple", [&] {
        int counter = 7;
        auto values = make_tuple("ticks", ref(counter), 4u);

        bdd::then("reference_wrapper arguments remain references", [&] {
            static_assert(is_same_v<decltype(values), tuple<const char *, int &, unsigned int>>);
            get<1>(values) = 11;
            bdd::require(counter == 11);
            bdd::require(get<0>(values) == "ticks"); // the same literal
            bdd::require(get<2>(values) == 4u);
        });
    });

    bdd::given("a tuple converted from another tuple type", [&] {
        tuple<short, uint8_t> small_values(5, 1);

        bdd::when("constructing and assigning a wider tuple", [&] {
            tuple<int, bool> converted(small_values);
            tuple<long, int> assigned(0, 0);
            assigned = converted;

            bdd::then("element-wise conversions are preserved", [&] {
                bdd::require(get<0>(converted) == 5);
                bdd::require(get<1>(converted));
                bdd::require(get<0>(assigned) == 5);
                bdd::require(get<1>(assigned) == 1);
            });
        });
    });

    bdd::given("a tuple containing a move-only value", [&] {
        tuple<MoveOnly, int> moved(MoveOnly(17), 5);

        bdd::then("move construction stores the value once", [&] {
            bdd::require(get<0>(moved).value == 17);
            bdd::require(get<1>(moved) == 5);
        });
    });

    bdd::given("a tuple of empty and non-empty types", [&] {
        tuple<Empty, uint8_t> compact(Empty{}, 9);

        bdd::then("empty elements do not add payload storage", [&] {
            bdd::require(get<1>(compact) == 9);
            bdd::require(sizeof(compact) == sizeof(uint8_t));
        });
    });

    bdd::given("a tuple destructured with structured bindings", [&] {
        tuple<int, std::string, bool> values(3, "abc", true);

        bdd::when("binding by value", [&] {
            auto [number, text, flag] = values;

            bdd::then("each binding reads the matching element", [&] {
                bdd::require(number == 3); // NOLINT(clang-analyzer-core.NullDereference): false positive on the binding
                bdd::require(strcmp(text.c_str(), "abc") == 0);
                bdd::require(flag);
            });
        });

        bdd::when("binding by reference", [&] {
            auto &[number, text, flag] = values;
            number = 9;

            bdd::then("the binding aliases the tuple's storage", [&] { bdd::require(get<0>(values) == 9); });
        });
    });
});
