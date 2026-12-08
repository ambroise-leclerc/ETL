// <optional> ([optional]): construction, assignment and lifetimes, observers, monadic operations, comparisons, hash,
// and in C++26 the range support and optional<T&>
// The tests access engaged optionals which clang-tidy cannot prove so, read moved-from ones and copy on purpose
// NOLINTBEGIN(bugprone-unchecked-optional-access,bugprone-use-after-move,clang-analyzer-cplusplus.Move,performance-use-std-move)
#include "../libstd_harness/harness.h"

#include <optional>
#include <type_traits>
#include <utility>

#if __cplusplus > 202302L
#include <ranges>
#endif

using namespace std;

namespace {

struct tracked {
    static inline int alive = 0;
    int value = 0;
    tracked(int v) : value(v) { ++alive; }
    tracked(const tracked &other) : value(other.value) { ++alive; }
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
};

struct move_only {
    int value;
    constexpr explicit move_only(int v) : value(v) {}
    move_only(move_only &&) = default;
    move_only &operator=(move_only &&) = default;
};
struct immovable {
    int value;
    constexpr explicit immovable(int v) : value(v) {}
    immovable(const immovable &) = delete;
};

// Triviality follows the contained type ([optional.ctor], [optional.assign], [optional.dtor])
static_assert(is_trivially_copyable_v<optional<int>> && is_trivially_destructible_v<optional<int>>);
static_assert(!is_trivially_destructible_v<optional<tracked>> && is_nothrow_move_constructible_v<optional<tracked>>);
static_assert(!is_copy_constructible_v<optional<move_only>> && is_move_constructible_v<optional<move_only>> &&
              !is_copy_assignable_v<optional<move_only>> && is_move_assignable_v<optional<move_only>>);
static_assert(!is_copy_constructible_v<optional<immovable>> && !is_move_constructible_v<optional<immovable>>);
static_assert(is_copy_constructible_v<optional<const int>> && !is_copy_assignable_v<optional<const int>>);
static_assert(is_convertible_v<int, optional<long>> && is_convertible_v<optional<int>, optional<long>>);
static_assert(is_convertible_v<nullopt_t, optional<int>> && !is_default_constructible_v<nullopt_t>);
static_assert(is_same_v<decltype(optional(1)), optional<int>>);
static_assert(is_same_v<decltype(make_optional(1)), optional<int>>);
static_assert(is_same_v<decltype(make_optional<long>(1)), optional<long>>);
static_assert(is_same_v<optional<int>::value_type, int>);

constexpr bool states() {
    optional<int> a;
    optional<int> b(2);
    if (a || a.has_value() || !b || *b != 2)
        return false;
    a = b;
    b = nullopt;
    if (*a != 2 || b)
        return false;
    a.swap(b);
    swap(a, b);
    swap(a, b);
    if (a || *b != 2)
        return false;
    b = {};
    if (b)
        return false;
    b.emplace(5);
    a = std::move(b);
    a.reset();
    a = 7;
    optional<long> wider(a);
    wider = a;
    return *a == 7 && *wider == 7L && a.value_or(1) == 7 && optional<int>().value_or(1) == 1;
}
static_assert(states());

constexpr bool lifetimes() {
    struct counted {
        int *count;
        constexpr explicit counted(int &c) : count(&c) { ++*count; }
        constexpr counted(const counted &other) : count(other.count) { ++*count; }
        constexpr counted &operator=(const counted &) = default;
        constexpr ~counted() { --*count; }
    };
    int alive = 0;
    {
        optional<counted> a(in_place, alive);
        optional<counted> b;
        b = a;
        optional<counted> c(b);
        c.reset();
        c = a;
        c.emplace(alive);
        if (alive != 3)
            return false;
    }
    return alive == 0;
}
static_assert(lifetimes());

constexpr bool monadic() {
    const optional<int> two(2);
    const optional<int> none;
    const auto halve = [](int v) { return v % 2 == 0 ? optional<int>(v / 2) : optional<int>(); };
    if (*two.and_then(halve) != 1 || none.and_then(halve))
        return false;
    if (*two.transform([](int v) { return v + 1L; }) != 3L || none.transform([](int v) { return v; }))
        return false;
    // The result need not be movable
    const auto made = two.transform([](int v) { return immovable(v); });
    if (made->value != 2)
        return false;
    if (*none.or_else([] { return optional<int>(4); }) != 4 || *two.or_else([] { return optional<int>(4); }) != 2)
        return false;
    optional<move_only> owner(in_place, 3);
    auto moved = std::move(owner).or_else([] { return optional<move_only>(); });
    return moved->value == 3 && *std::move(moved).transform([](move_only &&m) { return m.value; }) == 3;
}
static_assert(monadic());

constexpr bool comparisons() {
    const optional<int> none, one(1), two(2);
    const optional<long> long_one(1L);
    return none == none && none != one && one == long_one && none < one && one < two && two > one && one <= one &&
           one >= none && (one <=> two) < 0 && (none <=> one) < 0 && none == nullopt && one != nullopt && nullopt < one &&
           one == 1 && 1 == one && one != 2 && none < 0 && !(0 < none) && two > 1 && 3 > none && one <= 1 && 1 >= one &&
           (one <=> 2) < 0 && (none <=> 0) < 0;
}
static_assert(comparisons());

#if __cplusplus > 202302L
static_assert(__cpp_lib_optional == 202506L && __cpp_lib_optional_range_support == 202406L);
static_assert(ranges::contiguous_range<optional<int>> && ranges::view<optional<int>>);
static_assert(ranges::borrowed_range<optional<int &>> && !ranges::borrowed_range<optional<int>>);
static_assert(is_trivially_copyable_v<optional<int &>> && sizeof(optional<int &>) == sizeof(int *));
// Nothing refers to a temporary
static_assert(!is_constructible_v<optional<const int &>, int>);
static_assert(!is_constructible_v<optional<const long &>, int &>);
static_assert(!is_constructible_v<optional<const int &>, optional<int> &&>);
static_assert(is_constructible_v<optional<const int &>, optional<int> &>);
static_assert(is_constructible_v<optional<int &>, optional<int> &> &&
              !is_constructible_v<optional<int &>, const optional<int> &>);

template <typename O>
concept has_iterator = requires { typename O::iterator; };
static_assert(has_iterator<optional<int &>> && !has_iterator<optional<int (&)[]>> && !has_iterator<optional<void (&)()>>);

constexpr bool ranges_of_one() {
    optional<int> some(3);
    int sum = 0;
    for (int &v : some)
        sum += v++;
    for (int v : optional<int>())
        sum += v;
    return sum == 3 && *some == 4 && some.end() - some.begin() == 1;
}
static_assert(ranges_of_one());

constexpr bool references() {
    int x = 1, y = 2;
    optional<int> owner(5);
    optional<int &> r(x);
    optional<const int &> from_owner(owner);
    optional<const int &> from_reference(r);
    if (&*r != &x || &*from_owner != &*owner || &*from_reference != &x)
        return false;
    r.emplace(y);
    *r = 7; // assigns to the referent
    optional<int &> other(x);
    r.swap(other);
    if (y != 7 || &*r != &x || &*other != &y)
        return false;
    for (int &v : r)
        v = 9;
    auto member = r.transform([](int &v) -> int & { return v; });
    static_assert(is_same_v<decltype(member), optional<int &>>);
    optional<int> value = r; // copies the referent
    return x == 9 && &*member == &x && *value == 9 && r == other.transform([](int) { return 9; }) && r.value_or(0) == 9 &&
           optional<int &>().value_or(4) == 4;
}
static_assert(references());
#endif

} // namespace

TEST_CASE("optional destroys what it holds, once") {
    {
        optional<tracked> a(in_place, 1);
        optional<tracked> b;
        b = std::move(a);
        CHECK_EQ(a->value, -1); // still engaged, moved from
        CHECK_EQ(b->value, 1);
        a.reset();
        a.swap(b);
        CHECK(!b);
        CHECK_EQ(a->value, 1);
        b = a;
        optional<tracked> c(std::move(b));
        c = nullopt;
        c = tracked(4);
        CHECK_EQ(c->value, 4);
        CHECK_EQ(tracked::alive, 3);
    }
    CHECK_EQ(tracked::alive, 0);
}

TEST_CASE("hash of optional") {
    const optional<int> seven(7);
    CHECK_EQ(hash<optional<int>>{}(seven), hash<int>{}(7));
    CHECK_EQ(hash<optional<int>>{}(optional<int>()), hash<optional<int>>{}(nullopt));
}

#if defined(__cpp_exceptions)
TEST_CASE("value throws on an empty optional") {
    optional<int> none;
    bool thrown = false;
    try {
        static_cast<void>(none.value());
    } catch (const bad_optional_access &error) { thrown = error.what() != nullptr; }
    CHECK(thrown);
    optional<int> two(2); // value() of a temporary would be a reference to it
    CHECK_EQ(two.value(), 2);
}
#endif
// NOLINTEND(bugprone-unchecked-optional-access,bugprone-use-after-move,clang-analyzer-cplusplus.Move,performance-use-std-move)
