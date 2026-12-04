/// @file test/libstd/vector.cpp
/// @data 28/09/2017 17:49:53
/// @author Ambroise Leclerc
/// @brief BDD tests for <vector>
//
// Copyright (c) 2017, Ambroise Leclerc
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

#define __Mock_Mock__
#include <new> // placement new, which <memory> uses without including <new>

#include "iterator_fixtures.h"
#include "ownership_fixtures.h"

#include <algorithm>
#include <memory>
#include <ranges>
#include <stdexcept>
#include <string>
#include <vector>

using namespace std;

namespace {
struct CountingObject {
    static int liveObjects;
    static int copyCount;
    static int moveCount;

    int value;

    CountingObject(int initial = 0) : value(initial) { ++liveObjects; }

    CountingObject(const CountingObject &other) : value(other.value) {
        ++liveObjects;
        ++copyCount;
    }

    // NOLINTNEXTLINE(performance-noexcept-move-constructor)
    CountingObject(CountingObject &&other) : value(other.value) {
        other.value = -1;
        ++liveObjects;
        ++moveCount;
    }

    CountingObject &operator=(const CountingObject &other) {
        value = other.value;
        ++copyCount;
        return *this;
    }

    // NOLINTNEXTLINE(performance-noexcept-move-constructor)
    CountingObject &operator=(CountingObject &&other) {
        value = other.value;
        other.value = -1;
        ++moveCount;
        return *this;
    }

    ~CountingObject() { --liveObjects; }
};

int CountingObject::liveObjects = 0;
int CountingObject::copyCount = 0;
int CountingObject::moveCount = 0;

void resetCounts() {
    CountingObject::liveObjects = 0;
    CountingObject::copyCount = 0;
    CountingObject::moveCount = 0;
}
} // namespace

const auto vector_starts_empty_scenario = bdd::scenario("vector starts empty", "[libstd][vector]", [] {
    vector<char> values;

    bdd::require(values.empty());
    bdd::require(values.size() == 0);
    bdd::require(values.capacity() == 0);
    bdd::require(values.begin() == values.end());
});

const auto vector_supports_construction_and_assignment_from_ranges_scenario =
    bdd::scenario("vector supports construction and assignment from ranges", "[libstd][vector]", [] {
        const int initial[] = {1, 2, 3, 4};
        const int replacement[] = {8, 6, 4};

        vector<int> values(initial, initial + 4);
        bdd::require(values.size() == 4);
        bdd::require(values.capacity() >= values.size());
        bdd::require(values.front() == 1);
        bdd::require(values.back() == 4);

        values.assign(5, 9);
        bdd::require(values.size() == 5);
        bdd::require(values.capacity() >= 5);
        for (size_t index = 0; index < values.size(); ++index) {
            bdd::require(values[index] == 9);
        }

        values.assign(replacement, replacement + 3);
        bdd::require(values.size() == 3);
        bdd::require(values[0] == 8);
        bdd::require(values[1] == 6);
        bdd::require(values[2] == 4);

        vector<int> copy(values);
        vector<int> moved(std::move(copy));
        bdd::require(moved.size() == 3);
        bdd::require(moved[0] == 8);
        bdd::require(moved[2] == 4);
        // NOLINTNEXTLINE(bugprone-use-after-move): the moved-from state is checked
        bdd::require(copy.empty());
    });

const auto vector_reserves_and_resizes_without_losing_elements_scenario =
    bdd::scenario("vector reserves and resizes without losing elements", "[libstd][vector]", [] {
        vector<char> values;

        values.reserve(4);
        bdd::require(values.capacity() >= 4);
        bdd::require(values.empty());

        values.push_back('a');
        values.emplace_back('b');
        values.resize(4, 'z');
        bdd::require(values.size() == 4);
        bdd::require(values[0] == 'a');
        bdd::require(values[1] == 'b');
        bdd::require(values[2] == 'z');
        bdd::require(values[3] == 'z');

        values.resize(1);
        bdd::require(values.size() == 1);
        bdd::require(values.front() == 'a');

        values.pop_back();
        bdd::require(values.empty());
    });

const auto vector_manages_non_trivial_element_lifetimes_scenario =
    bdd::scenario("vector manages non-trivial element lifetimes", "[libstd][vector]", [] {
        resetCounts();

        {
            vector<CountingObject> values;
            values.emplace_back(7);

            CountingObject copySource(9);
            values.push_back(copySource);
            bdd::require(CountingObject::liveObjects == 3);

            values.reserve(64);
            bdd::require(values.size() == 2);
            bdd::require(values[0].value == 7);
            bdd::require(values[1].value == 9);

            values.resize(3, CountingObject(11));
            bdd::require(values.size() == 3);
            bdd::require(values[2].value == 11);
            bdd::require(CountingObject::liveObjects == 4);

            values.assign(2, CountingObject(5));
            bdd::require(values.size() == 2);
            bdd::require(values[0].value == 5);
            bdd::require(values[1].value == 5);
            bdd::require(CountingObject::liveObjects == 3);
        }

        bdd::require(CountingObject::liveObjects == 0);
        bdd::require(CountingObject::copyCount > 0);
        // Growth copies elements whose move may throw
        bdd::require(CountingObject::moveCount == 0);
    });

namespace {

using fixtures::Item;
using fixtures::fuse;
using fixtures::live;

bool holds_items(const vector<Item> &v, std::initializer_list<int> expected) {
    return std::equal(v.begin(), v.end(), expected.begin(), expected.end(),
                      [](const Item &item, int value) { return item.value == value; });
}
bool holds_ints(const vector<int> &v, std::initializer_list<int> expected) {
    return std::equal(v.begin(), v.end(), expected.begin(), expected.end());
}

constexpr bool in_constant_evaluation() {
    vector<int> v{1, 2, 3};
    v.insert(v.begin() + 1, 2, v[2]); // 1 3 3 2 3, the value aliases an element
    v.emplace(v.begin(), v.back());   // 3 1 3 3 2 3
    v.erase(v.begin());               // 1 3 3 2 3
    erase(v, 3);                      // 1 2
    v.append_range(std::views::iota(7, 9));
    v.shrink_to_fit();
    vector<int> w = v;
    w.reserve(16);
    w.insert(w.begin() + 1, {5, 6});
    return v.size() == 4 && v[3] == 8 && w.size() == 6 && w[1] == 5 && w > v && v == vector<int>{1, 2, 7, 8} &&
           *v.rbegin() == 8 && v.capacity() == 4;
}
static_assert(in_constant_evaluation());

// Incomplete element types
struct Tree {
    vector<Tree> children;
};
static_assert(std::contiguous_iterator<vector<int>::iterator> && std::contiguous_iterator<vector<int>::const_iterator>);
static_assert(std::ranges::contiguous_range<vector<int>>);
static_assert(std::is_nothrow_move_constructible_v<vector<Item>> && std::is_nothrow_move_assignable_v<vector<Item>>);
static_assert(std::is_nothrow_swappable_v<vector<Item>>);
template <typename V> concept complete = requires { sizeof(V); };
static_assert(!complete<vector<bool>>);

template <typename T> struct Tiny {
    using value_type = T;
    using size_type = unsigned char;
    T *allocate(size_type n) { return std::allocator<T>().allocate(n); }
    void deallocate(T *p, size_type n) { std::allocator<T>().deallocate(p, n); }
    size_type max_size() const { return 10; }
    friend bool operator==(const Tiny &, const Tiny &) { return true; }
};

// Runs operation on a new vector with the n-th operation failing, for every n: no element nor buffer may be lost,
// and with strong, the vector keeps its value
template <typename Operation> void fail_everywhere(bool strong, size_t reserved, Operation operation) {
    for (int n = 0;; ++n) {
        bool failed = false;
        {
            vector<Item> v;
            v.reserve(reserved);
            v.emplace_back(1);
            v.emplace_back(2);
            v.emplace_back(3);
            fuse = n;
            try {
                operation(v);
            } catch (const fixtures::failure &) {
                failed = true;
            }
            fuse = -1;
            if (failed && strong)
                CHECK(holds_items(v, {1, 2, 3}));
            CHECK_EQ(live, static_cast<int>(v.size()));
        }
        CHECK_EQ(live, 0);
        if (!failed)
            break;
    }
}

} // namespace

TEST_CASE("vector constructors and deduction guides", "[libstd][vector]") {
    CHECK(holds_ints(vector<int>(3), {0, 0, 0}));
    CHECK(holds_ints(vector<int>(2, 7), {7, 7}));
    int source[] = {1, 2, 3};
    vector deduced(source, source + 3);
    static_assert(std::is_same_v<decltype(deduced), vector<int>>);
    vector from(std::from_range, source);
    static_assert(std::is_same_v<decltype(from), vector<int>>);
    CHECK(from == deduced);
    vector<int> single(fixtures::legacy_input{source}, fixtures::legacy_input{source + 3});
    CHECK(single == deduced);
    vector<int> moved(std::move(single), std::allocator<int>());
    CHECK(moved == deduced);
    CHECK(moved.get_allocator() == std::allocator<int>());
    Tree tree;
    tree.children.emplace_back();
    tree.children.front().children.emplace_back();
    CHECK_EQ(tree.children.size(), 1U);
}

namespace {
struct counted_element {
    static inline int alive = 0;
    counted_element(int) { ++alive; }
    counted_element(const counted_element &) { ++alive; }
    counted_element &operator=(const counted_element &) = default;
    ~counted_element() { --alive; }
};
// An iterator whose increment past a read element throws, so that std::distance() succeeds
template <typename Category> struct throwing_increment {
    using iterator_category = Category;
    using value_type = int;
    using difference_type = std::ptrdiff_t;
    using pointer = const int *;
    using reference = const int &;
    const int *p;
    const int *bad;
    static inline bool read = false;
    const int &operator*() const {
        read = p == bad;
        return *p;
    }
    throwing_increment &operator++() {
        if (read && p == bad)
            throw 1;
        ++p;
        return *this;
    }
    throwing_increment operator++(int) {
        auto old = *this;
        ++*this;
        return old;
    }
    friend bool operator==(const throwing_increment &a, const throwing_increment &b) { return a.p == b.p; }
};
template <typename Category> bool destroys_what_it_built() {
    const int values[3] = {1, 2, 3};
    bool thrown = false;
    try {
        const std::vector<counted_element> v(throwing_increment<Category>{values, values + 1},
                                             throwing_increment<Category>{values + 3, values + 1});
    } catch (int) {
        thrown = true;
    }
    return thrown && counted_element::alive == 0;
}
} // namespace
TEST_CASE("vector destroys an element when the source iterator then throws", "[libstd][vector]") {
    CHECK(destroys_what_it_built<std::input_iterator_tag>());
    CHECK(destroys_what_it_built<std::forward_iterator_tag>());
}

TEST_CASE("vector assignment", "[libstd][vector]") {
    vector<int> v{1, 2, 3};
    v = v;
    CHECK(holds_ints(v, {1, 2, 3}));
    v = std::move(v); // NOLINT(clang-diagnostic-self-move)
    CHECK(holds_ints(v, {1, 2, 3}));
    v.assign(2, v[2]);
    CHECK(holds_ints(v, {3, 3}));
    v.assign(5, v[0]);
    CHECK(holds_ints(v, {3, 3, 3, 3, 3}));
    int source[] = {4, 5, 6};
    v.assign(fixtures::legacy_input{source}, fixtures::legacy_input{source + 3});
    CHECK(holds_ints(v, {4, 5, 6}));
    v.assign_range(std::views::iota(0, 2));
    CHECK(holds_ints(v, {0, 1}));
    v = {9};
    CHECK(holds_ints(v, {9}));
}

TEST_CASE("vector access, capacity and iterators", "[libstd][vector]") {
    vector<int> v{1, 2, 3};
    CHECK_EQ(v.at(2), 3);
    CHECK_THROWS_AS(static_cast<void>(v.at(3)), std::out_of_range);
    CHECK_THROWS_AS(static_cast<void>(std::as_const(v).at(3)), std::out_of_range);
    CHECK_EQ(v.data(), std::to_address(v.begin()));
    CHECK_EQ(*v.crbegin(), 3);
    CHECK_EQ(v.cend() - v.begin(), 3);
    vector<int> empty;
    CHECK(empty.data() == nullptr);
    CHECK(empty.begin() == empty.end());
    v.reserve(20);
    CHECK_EQ(v.capacity(), 20U);
    v.shrink_to_fit();
    CHECK_EQ(v.capacity(), 3U);
    v.clear();
    v.shrink_to_fit();
    CHECK_EQ(v.capacity(), 0U);
}

TEST_CASE("vector sizes are checked before they are narrowed", "[libstd][vector]") {
    vector<char, Tiny<char>> v;
    CHECK_EQ(v.max_size(), 10);
    CHECK_THROWS_AS(v.reserve(11), std::length_error);
    CHECK_THROWS_AS(v.resize(11), std::length_error);
    // 257 would be 1 once narrowed
    CHECK_THROWS_AS(v.assign_range(std::views::iota(0, 257)), std::length_error);
    CHECK_THROWS_AS(v.append_range(std::views::iota(0, 257)), std::length_error);
    CHECK_THROWS_AS(v.insert_range(v.begin(), std::views::iota(0, 257)), std::length_error);
    v.resize(7);
    v.push_back('a');
    CHECK_EQ(v.capacity(), 10);
    v.resize(10);
    CHECK_THROWS_AS(v.push_back('b'), std::length_error);
    CHECK_THROWS_AS(v.insert(v.begin(), 1, 'b'), std::length_error);
    CHECK_EQ(v.size(), 10);
    vector<char> w;
    CHECK_THROWS_AS(w.reserve(static_cast<size_t>(-1)), std::length_error);
    CHECK_THROWS_AS(vector<int>(static_cast<size_t>(-1)), std::length_error);
}

TEST_CASE("vector insertion and erasure", "[libstd][vector]") {
    for (size_t reserved : {size_t{0}, size_t{16}}) {
        vector<int> v;
        v.reserve(reserved);
        v = {1, 2, 3};
        CHECK_EQ(*v.insert(v.begin() + 1, v[2]), 3);
        CHECK(holds_ints(v, {1, 3, 2, 3}));
        v.emplace(v.end(), v[0]);
        CHECK(holds_ints(v, {1, 3, 2, 3, 1}));
        int source[] = {7, 8};
        v.insert(v.begin(), source, source + 2);
        v.insert(v.begin() + 1, fixtures::legacy_input{source}, fixtures::legacy_input{source + 2});
        CHECK(holds_ints(v, {7, 7, 8, 8, 1, 3, 2, 3, 1}));
        v.insert_range(v.begin() + 1, std::views::iota(4, 6));
        v.insert(v.end(), 2, v.front());
        CHECK(holds_ints(v, {7, 4, 5, 7, 8, 8, 1, 3, 2, 3, 1, 7, 7}));
        CHECK_EQ(erase_if(v, [](int i) { return i > 3; }), 8U);
        CHECK(holds_ints(v, {1, 3, 2, 3, 1}));
        CHECK_EQ(erase(v, 3), 2U);
        CHECK(v.erase(v.begin(), v.begin()) == v.begin());
        CHECK_EQ(*v.erase(v.begin()), 2);
        v.pop_back();
        CHECK(holds_ints(v, {2}));
    }
}

TEST_CASE("vector comparisons and swap", "[libstd][vector]") {
    vector<int> a{1, 2};
    vector<int> b{1, 3};
    CHECK(a < b && a != b && (a <=> a) == std::strong_ordering::equal);
    swap(a, b);
    CHECK(holds_ints(a, {1, 3}) && holds_ints(b, {1, 2}));
    vector<string> words{"b", "a"};
    words.insert(words.begin(), words[1]);
    CHECK(words.size() == 3 && words[0] == "a" && words[1] == "b" && words[2] == "a");
}

TEST_CASE("vector never leaks and keeps its value when it must", "[libstd][vector]") {
    for (size_t reserved : {size_t{3}, size_t{8}}) {
        const bool full = reserved == 3;
        const Item extra(9);
        --live; // not an element of the vectors under test
        fail_everywhere(true, reserved, [&](vector<Item> &v) { v.push_back(extra); });
        fail_everywhere(true, reserved, [](vector<Item> &v) { v.emplace_back(4); });
        fail_everywhere(true, reserved, [](vector<Item> &v) { v.reserve(32); });
        fail_everywhere(true, reserved, [](vector<Item> &v) { v.resize(6); });
        fail_everywhere(true, reserved, [](vector<Item> &v) { v.resize(6, v[0]); });
        fail_everywhere(true, reserved, [](vector<Item> &v) { v.shrink_to_fit(); });
        fail_everywhere(full, reserved, [&](vector<Item> &v) { v.insert(v.begin() + 1, extra); });
        fail_everywhere(false, reserved, [&](vector<Item> &v) { v.insert(v.begin() + 1, 3, extra); });
        fail_everywhere(false, reserved, [](vector<Item> &v) {
            int source[] = {7, 8};
            v.insert(v.begin(), fixtures::legacy_input{source}, fixtures::legacy_input{source + 2});
        });
        fail_everywhere(false, reserved, [](vector<Item> &v) { v.append_range(std::views::iota(0, 4)); });
        fail_everywhere(false, reserved, [](vector<Item> &v) { v.assign(6, v[1]); });
        fail_everywhere(false, reserved, [](vector<Item> &v) { v.erase(v.begin()); });
        // NOLINTNEXTLINE(performance-unnecessary-copy-initialization): the copy is what may fail
        fail_everywhere(true, reserved, [](vector<Item> &v) { vector<Item> copy(v); });
        ++live;
    }
    CHECK_EQ(live, 0);
}

TEST_CASE("vector from single pass ranges", "[libstd][vector]") {
    int source[] = {1, 2, 3};
    const auto range = [&source] { return std::ranges::subrange(fixtures::input{source}, fixtures::end_at{source + 3}); };
    vector<int> v(std::from_range, range());
    CHECK(holds_ints(v, {1, 2, 3}));
    v.append_range(range());
    CHECK(holds_ints(v, {1, 2, 3, 1, 2, 3}));
    v.insert_range(v.begin() + 1, range());
    CHECK(holds_ints(v, {1, 1, 2, 3, 2, 3, 1, 2, 3}));
    v.assign_range(range());
    CHECK(holds_ints(v, {1, 2, 3}));
    v.resize(1);
    v.assign_range(range());
    CHECK(holds_ints(v, {1, 2, 3}));
    vector deduced(std::from_range, source, std::allocator<int>());
    CHECK(deduced == v);
    int value = 4;
    v.insert(v.begin(), std::move(value)); // NOLINT(performance-move-const-arg): the rvalue overload
    v.push_back(5);
    CHECK(holds_ints(v, {4, 1, 2, 3, 5}));
}
