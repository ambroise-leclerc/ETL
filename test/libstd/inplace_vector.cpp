// <inplace_vector> ([inplace.vector], C++26): triviality, construction and assignment, capacity failures, element
// lifetimes, insertion and erasure, the optional<T&> returned by try_push_back, comparisons
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#if __cplusplus > 202302L

#include <array>
#include <inplace_vector>
#include <ranges>
#include <type_traits>
#include <utility>

#if !defined(__AVR__)
#include <version>
#endif

using namespace std;
namespace r = std::ranges;

static_assert(__cpp_lib_inplace_vector == 202603L);

namespace {

// Counts the objects alive and, with exceptions, throws on request when one is copied
struct tracked {
    static inline int alive = 0;
    static inline int copies_left = -1;
    int value = 0;
    tracked() { ++alive; }
    tracked(int v) : value(v) { ++alive; }
    tracked(const tracked &other) : value(other.value) {
#if defined(__cpp_exceptions)
        if (copies_left == 0)
            throw 1;
#endif
        if (copies_left > 0)
            --copies_left;
        ++alive;
    }
    tracked(tracked &&other) noexcept : value(other.value) {
        other.value = -1;
        ++alive;
    }
    tracked &operator=(const tracked &) = default;
    tracked &operator=(tracked &&other) noexcept {
        value = other.value;
        other.value = -1;
        return *this;
    }
    ~tracked() { --alive; }
    friend bool operator==(const tracked &, const tracked &) = default;
};

struct move_only {
    int value = 0;
    move_only() = default;
    move_only(int v) : value(v) {}
    move_only(move_only &&) = default;
    move_only &operator=(move_only &&) = default;
};

struct no_default {
    int value;
    constexpr no_default(int v) : value(v) {}
};
struct pinned {
    pinned() = delete;
    pinned(const pinned &) = delete;
};

template <typename V> constexpr bool holds(const V &v, initializer_list<int> expected) {
    if (v.size() != expected.size())
        return false;
    const int *e = expected.begin();
    for (const auto &element : v) {
        if constexpr (requires { element.value; }) {
            if (element.value != *e++)
                return false;
        } else {
            if (element != *e++)
                return false;
        }
    }
    return true;
}

using ints = inplace_vector<int, 8>;

static_assert(is_same_v<ints::value_type, int> && is_same_v<ints::size_type, size_t> && is_same_v<ints::pointer, int *>);
static_assert(r::contiguous_range<ints> && r::contiguous_range<const ints> && r::sized_range<ints> && !r::view<ints>);
static_assert(is_convertible_v<ints::iterator, ints::const_iterator> &&
              !is_convertible_v<ints::const_iterator, ints::iterator>);
static_assert(ints::capacity() == 8 && ints::max_size() == 8);
// The size takes the smallest type which holds the capacity
static_assert(sizeof(inplace_vector<char, 7>) == 8 && sizeof(inplace_vector<char, 255>) == 256);

// [inplace.vector.overview]: trivial special members
static_assert(is_trivially_copyable_v<ints> && is_trivially_destructible_v<ints> &&
              !is_trivially_default_constructible_v<ints>);
static_assert(is_trivially_copyable_v<inplace_vector<no_default, 2>>);
static_assert(!is_trivially_copy_constructible_v<inplace_vector<tracked, 2>> &&
              !is_trivially_destructible_v<inplace_vector<tracked, 2>>);
static_assert(is_trivially_move_constructible_v<inplace_vector<move_only, 2>> &&
              is_trivially_move_assignable_v<inplace_vector<move_only, 2>> &&
              is_trivially_destructible_v<inplace_vector<move_only, 2>>);
// No capacity: empty and trivial, whatever the element type is
static_assert(is_empty_v<inplace_vector<tracked, 0>> && is_trivially_copyable_v<inplace_vector<tracked, 0>> &&
              is_trivially_default_constructible_v<inplace_vector<tracked, 0>>);
static_assert(is_empty_v<inplace_vector<pinned, 0>> && is_trivially_copyable_v<inplace_vector<pinned, 0>> &&
              is_trivially_default_constructible_v<inplace_vector<pinned, 0>>);
static_assert(noexcept(declval<ints &>().swap(declval<ints &>())) &&
              is_nothrow_move_constructible_v<inplace_vector<tracked, 2>> &&
              is_nothrow_move_assignable_v<inplace_vector<tracked, 2>>);
static_assert(is_constructible_v<ints, size_t, int> && !is_convertible_v<size_t, ints>);

// try_push_back returns optional<reference>
static_assert(is_same_v<decltype(declval<ints &>().try_push_back(1)), optional<int &>>);
static_assert(is_trivially_copyable_v<optional<int &>> && is_convertible_v<optional<int &>, optional<const int &>> &&
              !is_constructible_v<optional<int &>, optional<const int &>>);
static_assert(!is_constructible_v<optional<const long &>, int &> &&
              !is_constructible_v<optional<const long &>, optional<int &>>);
static_assert(r::view<optional<int &>> && r::borrowed_range<optional<int &>> && r::contiguous_range<optional<int &>>);

// Trivial element types work in constant expressions
constexpr ints constant{1, 2, 3};
static_assert(holds(constant, {1, 2, 3}) && constant.front() == 1 && constant.back() == 3 && constant[1] == 2);

constexpr bool constant_modifiers() {
    ints v(2, 7);
    v.push_back(1);
    v.insert(v.begin(), 5);
    v.insert(v.begin() + 1, 2, v[0]);
    if (!holds(v, {5, 5, 5, 7, 7, 1}))
        return false;
    v.erase(v.begin(), v.begin() + 3);
    v.pop_back();
    v.resize(4);
    if (!holds(v, {7, 7, 0, 0}))
        return false;
    ints copy = v;
    copy.assign({4, 3});
    copy.swap(v);
    return holds(v, {4, 3}) && holds(copy, {7, 7, 0, 0}) && v < copy && v != copy && erase(copy, 7) == 2 && copy.size() == 2;
}
static_assert(constant_modifiers());

constexpr bool constant_try() {
    inplace_vector<int, 1> v;
    optional<int &> first = v.try_push_back(3);
    optional<int &> second = v.try_emplace_back(4);
    if (!first)
        return false;
    *first += 1;
    return second == nullopt && v[0] == 4 && second.value_or(9) == 9;
}
static_assert(constant_try());

#if defined(__cpp_lib_constexpr_inplace_vector)
constexpr bool constant_non_trivial() {
    inplace_vector<no_default, 3> v;
    v.emplace_back(1);
    v.emplace(v.begin(), 2);
    return holds(v, {2, 1});
}
static_assert(constant_non_trivial());
#endif

} // namespace

TEST_CASE("inplace_vector construction and assignment") {
    ints none;
    ints sized(3);
    ints filled(2, 9);
    CHECK(none.empty() && holds(sized, {0, 0, 0}) && holds(filled, {9, 9}));
    int source[3]{1, 2, 3};
    ints from_pointers(source, source + 3);
    ints from_single_pass(fixtures::legacy_input{source}, fixtures::legacy_input{source + 3});
    ints from_view(from_range, views::iota(1, 4));
    ints from_array(from_range, array<int, 3>{1, 2, 3});
    CHECK(holds(from_pointers, {1, 2, 3}) && holds(from_single_pass, {1, 2, 3}));
    CHECK(holds(from_view, {1, 2, 3}) && holds(from_array, {1, 2, 3}));
    CHECK((r::to<ints>(views::iota(0, 2)) == ints{0, 1}));

    ints v{4, 5};
    v = from_pointers;
    CHECK(holds(v, {1, 2, 3}));
    v = ints(2, 7);
    CHECK(holds(v, {7, 7}));
    v = {6};
    CHECK(holds(v, {6}));
    v.assign(3, 2);
    CHECK(holds(v, {2, 2, 2}));
    v.assign(source, source + 2);
    CHECK(holds(v, {1, 2}));
    v.assign(fixtures::legacy_input{source}, fixtures::legacy_input{source + 3});
    CHECK(holds(v, {1, 2, 3}));
    v.assign_range(views::iota(4, 6));
    CHECK(holds(v, {4, 5}));
    ints &same = v;
    v = same;
    CHECK(holds(v, {4, 5}));
}

TEST_CASE("inplace_vector element access and iterators") {
    ints v{1, 2, 3};
    const ints &c = v;
    CHECK(v.at(2) == 3 && c.at(0) == 1 && c[1] == 2 && c.front() == 1 && c.back() == 3);
    CHECK(v.data() == &v.front() && c.data() == &c[0]);
    CHECK(v.end() - v.begin() == 3 && *v.rbegin() == 3 && *c.crbegin() == 3 && c.cend() - c.cbegin() == 3);
    v.at(0) = 7;
    CHECK(v[0] == 7);
    v.reserve(8);
    v.shrink_to_fit();
    CHECK(v.size() == 3 && v.capacity() == 8);
    v.clear();
    CHECK(v.empty() && v.begin() == v.end());
}

TEST_CASE("inplace_vector insertion and erasure") {
    inplace_vector<int, 12> v{1, 2, 3};
    CHECK(*v.insert(v.begin() + 1, 9) == 9);
    CHECK(holds(v, {1, 9, 2, 3}));
    // The argument is an element which moves
    v.insert(v.begin(), v[3]);
    v.emplace(v.begin() + 1, v.back());
    CHECK(holds(v, {3, 3, 1, 9, 2, 3}));
    v.emplace(v.end(), 4);
    CHECK(holds(v, {3, 3, 1, 9, 2, 3, 4}));
    v.erase(v.begin());
    CHECK(v.erase(v.begin(), v.begin()) == v.begin());
    v.erase(v.begin() + 2, v.end() - 1);
    CHECK(holds(v, {3, 1, 4}));

    int source[2]{7, 8};
    v.insert(v.begin() + 1, source, source + 2);
    v.insert(v.end(), fixtures::legacy_input{source}, fixtures::legacy_input{source + 1});
    CHECK(holds(v, {3, 7, 8, 1, 4, 7}));
    v.insert_range(v.begin(), views::iota(0, 2));
    v.append_range(source);
    CHECK(holds(v, {0, 1, 3, 7, 8, 1, 4, 7, 7, 8}));
    CHECK(v.insert(v.begin() + 2, 0, 5) == v.begin() + 2);
    v.insert(v.begin(), {5, 6});
    CHECK(v.size() == 12 && v[0] == 5 && v[1] == 6 && v[2] == 0);
    CHECK_EQ(erase(v, 7), 3u);
    CHECK_EQ(erase_if(v, [](int i) { return i % 2 == 0; }), 5u);
    CHECK(holds(v, {5, 1, 3, 1}));
}

TEST_CASE("inplace_vector without room") {
    inplace_vector<int, 2> v{1};
    optional<int &> second = v.try_push_back(2);
    CHECK(second.has_value() && &*second == &v.back());
    CHECK(!v.try_push_back(3).has_value() && !v.try_emplace_back(3) && holds(v, {1, 2}));
    for (int &element : v.try_push_back(3))
        element = 0;
    for (int &element : second)
        element = 4;
    CHECK(holds(v, {1, 4}));
    v.pop_back();
    CHECK(v.unchecked_push_back(5) == 5 && v.size() == 2);
    v.pop_back();
    CHECK(v.unchecked_emplace_back(6) == 6 && holds(v, {1, 6}));

    inplace_vector<int, 0> none;
    inplace_vector<int, 0> copy = none;
    CHECK(none.empty() && none.size() == 0 && none.begin() == none.end() && none.data() == nullptr);
    CHECK(!none.try_push_back(1) && none == copy && none.erase(none.begin(), none.end()) == none.end());
    none.swap(copy);
    none.clear();

#if defined(__cpp_exceptions)
    int source[3]{7, 8, 9};
    CHECK_THROWS_AS(v.push_back(3), std::bad_alloc);
    CHECK_THROWS_AS(v.emplace_back(3), std::bad_alloc);
    CHECK_THROWS_AS(v.insert(v.begin(), 3), std::bad_alloc);
    CHECK_THROWS_AS(v.emplace(v.end(), 3), std::bad_alloc);
    CHECK_THROWS_AS(v.resize(3), std::bad_alloc);
    CHECK_THROWS_AS(v.resize(3, 1), std::bad_alloc);
    CHECK_THROWS_AS(v.reserve(3), std::bad_alloc);
    CHECK_THROWS_AS(v.assign(3, 1), std::bad_alloc);
    CHECK_THROWS_AS(v.assign(source, source + 3), std::bad_alloc);
    CHECK_THROWS_AS(v.assign_range(views::iota(0, 3)), std::bad_alloc);
    CHECK_THROWS_AS((v = {1, 2, 3}), std::bad_alloc);
    CHECK_THROWS_AS((inplace_vector<int, 2>(3)), std::bad_alloc);
    CHECK_THROWS_AS((inplace_vector<int, 2>{1, 2, 3}), std::bad_alloc);
    CHECK_THROWS_AS((inplace_vector<int, 2>(from_range, views::iota(0, 3))), std::bad_alloc);
    CHECK_THROWS_AS(none.push_back(1), std::bad_alloc);
    CHECK_THROWS_AS(none.insert(none.begin(), 1), std::bad_alloc);
    CHECK_THROWS_AS(v.at(2), std::out_of_range);
    CHECK(holds(v, {1, 6}));

    // An insertion which does not fit has no effects, even when the length of its source is not known
    inplace_vector<int, 3> w{1, 2};
    CHECK_THROWS_AS(w.insert(w.begin(), 2, 0), std::bad_alloc);
    CHECK_THROWS_AS(w.insert(w.begin(), source, source + 2), std::bad_alloc);
    CHECK_THROWS_AS(w.insert(w.begin(), fixtures::legacy_input{source}, fixtures::legacy_input{source + 2}), std::bad_alloc);
    CHECK_THROWS_AS(w.insert_range(w.begin(), source), std::bad_alloc);
    CHECK_THROWS_AS(w.append_range(source), std::bad_alloc);
    CHECK_THROWS_AS(w.append_range(r::subrange(fixtures::input{source}, fixtures::end_at{source + 2})), std::bad_alloc);
    CHECK(holds(w, {1, 2}));
#endif
}

TEST_CASE("inplace_vector element lifetimes") {
    tracked::copies_left = -1;
    {
        inplace_vector<tracked, 6> v;
        CHECK_EQ(tracked::alive, 0);
        v.emplace_back(1);
        v.emplace_back(2);
        v.insert(v.begin(), v[1]);
        CHECK(holds(v, {2, 1, 2}) && tracked::alive == 3);
        inplace_vector<tracked, 6> copy = v;
        inplace_vector<tracked, 6> moved = std::move(copy);
        CHECK(holds(moved, {2, 1, 2}) && moved == v && tracked::alive == 9);
        moved.erase(moved.begin());
        CHECK(holds(moved, {1, 2}) && tracked::alive == 8);
        copy = moved;
        CHECK(holds(copy, {1, 2}) && tracked::alive == 7);
        swap(copy, v);
        CHECK(holds(copy, {2, 1, 2}) && holds(v, {1, 2}) && tracked::alive == 7);
        v.swap(copy);
        CHECK(holds(v, {2, 1, 2}) && holds(copy, {1, 2}));
        v = std::move(copy);
        CHECK(holds(v, {1, 2}) && tracked::alive == 6);
        v.resize(4);
        CHECK(holds(v, {1, 2, 0, 0}) && tracked::alive == 8);
        v.resize(1);
        v.clear();
        CHECK_EQ(tracked::alive, 4);
    }
    CHECK_EQ(tracked::alive, 0);

#if defined(__cpp_exceptions)
    {
        inplace_vector<tracked, 6> v;
        v.emplace_back(1);
        const tracked source[3]{4, 5, 6};
        tracked::copies_left = 1;
        CHECK_THROWS_AS(v.append_range(source), int);
        CHECK(holds(v, {1}) && tracked::alive == 4);
        tracked::copies_left = 1;
        CHECK_THROWS_AS(v.resize(4, source[0]), int);
        CHECK(holds(v, {1}) && tracked::alive == 4);
        tracked::copies_left = 2;
        CHECK_THROWS_AS(v.insert(v.begin(), 3, source[1]), int);
        CHECK(holds(v, {1}) && tracked::alive == 4);
        tracked::copies_left = 2;
        CHECK_THROWS_AS((inplace_vector<tracked, 6>(source, source + 3)), int);
        CHECK_EQ(tracked::alive, 4);
        tracked::copies_left = 0;
        CHECK_THROWS_AS(v.push_back(source[0]), int);
        CHECK(holds(v, {1}) && tracked::alive == 4);
        tracked::copies_left = -1;
    }
    CHECK_EQ(tracked::alive, 0);
#endif
}

TEST_CASE("inplace_vector of move-only and non default constructible elements") {
    inplace_vector<move_only, 4> v;
    v.push_back(move_only(1));
    v.emplace_back(3);
    v.insert(v.begin() + 1, move_only(2));
    CHECK(holds(v, {1, 2, 3}));
    inplace_vector<move_only, 4> w = std::move(v);
    w.erase(w.begin());
    v = std::move(w);
    CHECK(holds(v, {2, 3}) && v.try_push_back(move_only(4)).has_value());

    inplace_vector<no_default, 4> n{1, 2};
    n.emplace(n.begin(), 0);
    n.resize(4, no_default(5));
    CHECK(holds(n, {0, 1, 2, 5}));
}

// A move assignment onto itself empties this element
struct forgets {
    int value;
    forgets &operator=(forgets &&other) noexcept {
        const int moved = other.value;
        other.value = 0;
        value = moved;
        if (this == &other)
            value = 0;
        return *this;
    }
    forgets(forgets &&) = default;
    explicit forgets(int v) : value(v) {}
};

TEST_CASE("inplace_vector swapped with itself") {
    inplace_vector<forgets, 2> v;
    v.emplace_back(5);
    v.swap(v);
    CHECK_EQ(v.size(), 1u);
    CHECK_EQ(v[0].value, 5);
}

TEST_CASE("inplace_vector comparisons") {
    ints a{1, 2}, b{1, 3}, c{1, 2, 0};
    CHECK(a == a && a != b && a < b && a < c && b > c);
    CHECK((a <=> b) == strong_ordering::less);
    static_assert(is_same_v<decltype(a <=> b), strong_ordering>);
}

TEST_CASE("optional of a reference") {
    int a = 1, b = 2;
    optional<int &> o;
    CHECK(!o && o == nullopt && o.begin() == o.end());
    o = optional<int &>(a);
    CHECK(o && o != nullopt && *o == 1 && o.operator->() == &a && o.end() - o.begin() == 1);
    CHECK(&o.emplace(b) == &b && o.value_or(0) == 2);
    optional<int &> other(in_place, a);
    o.swap(other);
    CHECK(&*o == &a && &*other == &b);
    CHECK(o.and_then([](int &i) { return optional<int &>(i); }).has_value());
    o.reset();
    const optional<int &> alternative = o.or_else([&] { return optional<int &>(b); });
    CHECK(alternative && &*alternative == &b);
    o = nullopt;
    optional<const int &> view = o;
    CHECK(!view.has_value());
}

#else
TEST_CASE("inplace_vector needs C++26") { CHECK(true); }
#endif
