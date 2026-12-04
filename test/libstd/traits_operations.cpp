// Constructibility, assignability, destructibility, swappability and conversions
#include "../libstd_harness/harness.h"

#include <type_traits>
#include <utility>

namespace {

struct trivial {
    int v;
};
// NOLINTBEGIN(performance-noexcept-move-constructor): potentially throwing operations are under test
struct throwing {
    throwing() {}
    throwing(int) {}
    throwing(const throwing &) {}
    throwing(throwing &&) {}
    throwing &operator=(const throwing &) { return *this; }
    throwing &operator=(throwing &&) { return *this; }
    ~throwing() {}
};
// NOLINTEND(performance-noexcept-move-constructor)

struct nothrow_user {
    nothrow_user() noexcept {}
    nothrow_user(const nothrow_user &) noexcept {}
    nothrow_user &operator=(const nothrow_user &) noexcept { return *this; }
    ~nothrow_user() {}
};
struct immovable {
    immovable() = default;
    immovable(const immovable &) = delete;
    immovable &operator=(const immovable &) = delete;
};
struct deleted_destructor {
    ~deleted_destructor() = delete;
};
class private_destructor {
    ~private_destructor() = default;
};
struct throwing_destructor {
    ~throwing_destructor() noexcept(false) {} // NOLINT(bugprone-unsafe-to-allow-exceptions): the case under test
};
struct explicit_from_int {
    explicit explicit_from_int(int) {}
};
struct converts_throwing {
    operator int() const { return 0; }
};
struct abstract {
    virtual void f() = 0;
};

#define TRAIT(trait, expected, ...)                                                                                      \
    static_assert(std::trait<__VA_ARGS__>::value == (expected));                                                         \
    static_assert(std::trait##_v<__VA_ARGS__> == (expected))

TRAIT(is_constructible, true, trivial);
TRAIT(is_constructible, true, throwing, int);
TRAIT(is_constructible, false, int, int *);
TRAIT(is_constructible, false, abstract);
TRAIT(is_constructible, false, void);
TRAIT(is_default_constructible, true, int[2]);
TRAIT(is_default_constructible, false, int[]);
TRAIT(is_default_constructible, false, int &);
TRAIT(is_copy_constructible, true, int &);
TRAIT(is_copy_constructible, false, immovable);
TRAIT(is_copy_constructible, false, void);
TRAIT(is_move_constructible, true, int &&);
TRAIT(is_move_constructible, false, immovable);
TRAIT(is_assignable, true, int &, long);
TRAIT(is_assignable, false, int, int);
TRAIT(is_copy_assignable, true, trivial);
TRAIT(is_copy_assignable, false, const int);
TRAIT(is_copy_assignable, false, void);
TRAIT(is_move_assignable, true, throwing);
TRAIT(is_move_assignable, false, immovable);
TRAIT(is_destructible, true, int);
TRAIT(is_destructible, true, int &);
TRAIT(is_destructible, true, trivial[2]);
TRAIT(is_destructible, false, trivial[]);
TRAIT(is_destructible, false, void);
TRAIT(is_destructible, false, void());
TRAIT(is_destructible, false, deleted_destructor);
TRAIT(is_destructible, false, private_destructor);
TRAIT(is_destructible, true, abstract);

TRAIT(is_trivially_constructible, true, trivial);
TRAIT(is_trivially_constructible, false, throwing, int);
TRAIT(is_trivially_default_constructible, true, int);
TRAIT(is_trivially_default_constructible, false, throwing);
TRAIT(is_trivially_copy_constructible, true, trivial);
TRAIT(is_trivially_copy_constructible, false, throwing);
TRAIT(is_trivially_move_constructible, true, trivial);
TRAIT(is_trivially_move_constructible, false, throwing);
TRAIT(is_trivially_assignable, true, trivial &, trivial);
TRAIT(is_trivially_assignable, false, throwing &, throwing);
TRAIT(is_trivially_copy_assignable, true, int);
TRAIT(is_trivially_copy_assignable, false, throwing);
TRAIT(is_trivially_move_assignable, true, trivial);
TRAIT(is_trivially_move_assignable, false, throwing);
TRAIT(is_trivially_destructible, true, trivial[3]);
TRAIT(is_trivially_destructible, true, int &);
TRAIT(is_trivially_destructible, false, throwing);
TRAIT(is_trivially_destructible, false, deleted_destructor);
TRAIT(is_trivially_destructible, false, void);
TRAIT(is_trivially_destructible, false, int[]);

TRAIT(is_nothrow_constructible, true, int, long);
TRAIT(is_nothrow_constructible, false, throwing, int);
TRAIT(is_nothrow_default_constructible, true, nothrow_user);
TRAIT(is_nothrow_default_constructible, false, throwing);
TRAIT(is_nothrow_copy_constructible, true, nothrow_user);
TRAIT(is_nothrow_copy_constructible, false, throwing);
TRAIT(is_nothrow_move_constructible, true, trivial);
TRAIT(is_nothrow_move_constructible, false, throwing);
TRAIT(is_nothrow_assignable, true, int &, int);
TRAIT(is_nothrow_assignable, false, throwing &, throwing);
TRAIT(is_nothrow_copy_assignable, true, nothrow_user);
TRAIT(is_nothrow_copy_assignable, false, throwing);
TRAIT(is_nothrow_move_assignable, true, trivial);
TRAIT(is_nothrow_move_assignable, false, throwing);
TRAIT(is_nothrow_destructible, true, throwing);
TRAIT(is_nothrow_destructible, true, int &);
TRAIT(is_nothrow_destructible, false, throwing_destructor);
TRAIT(is_nothrow_destructible, false, throwing_destructor[2]);
TRAIT(is_nothrow_destructible, false, void);

// Swappability, with argument-dependent lookup
namespace user {
struct adl {
    adl(const adl &) = delete;
};
void swap(adl &, adl &) noexcept(false);
struct left {};
struct right {};
void swap(left &, right &) noexcept;
void swap(right &, left &) noexcept;
struct throwing_rows {};
void swap(throwing_rows (&)[2], throwing_rows (&)[2]) noexcept(false);
} // namespace user

TRAIT(is_swappable, true, int);
TRAIT(is_swappable, true, int[2][3]);
TRAIT(is_swappable, true, user::adl);
TRAIT(is_swappable, true, user::adl[2]);
TRAIT(is_swappable, false, immovable);
// The nothrow trait of an array sees the overloads for its element arrays
TRAIT(is_nothrow_swappable, true, int[3][2]);
TRAIT(is_nothrow_swappable, false, user::throwing_rows[2]);
TRAIT(is_nothrow_swappable, false, user::throwing_rows[3][2]);
TRAIT(is_swappable, false, immovable[2]);
TRAIT(is_swappable, false, const int);
TRAIT(is_swappable, false, void);
TRAIT(is_swappable, false, int[]);
TRAIT(is_swappable_with, true, int &, int &);
TRAIT(is_swappable_with, false, int, int);
TRAIT(is_swappable_with, true, user::left &, user::right &);
TRAIT(is_swappable_with, false, void, void);
TRAIT(is_nothrow_swappable, true, int[4]);
TRAIT(is_nothrow_swappable, false, user::adl);
TRAIT(is_nothrow_swappable, false, user::adl[2]);
TRAIT(is_nothrow_swappable, false, throwing);
TRAIT(is_nothrow_swappable_with, true, user::left &, user::right &);
TRAIT(is_nothrow_swappable_with, false, int &, long &);

// Conversions
TRAIT(is_convertible, true, int, long);
TRAIT(is_convertible, true, int &, int);
TRAIT(is_convertible, true, void, void);
TRAIT(is_convertible, true, const void, volatile void);
TRAIT(is_convertible, false, void, int);
TRAIT(is_convertible, false, int, void);
TRAIT(is_convertible, true, int[2], int *);
TRAIT(is_convertible, false, int *, int[2]);
TRAIT(is_convertible, true, void(), void (*)());
TRAIT(is_convertible, false, void (*)(), void());
TRAIT(is_convertible, false, int, explicit_from_int);
TRAIT(is_convertible, false, immovable &, immovable);
TRAIT(is_convertible, true, converts_throwing, int);
TRAIT(is_nothrow_convertible, true, int, long);
TRAIT(is_nothrow_convertible, true, void, void);
TRAIT(is_nothrow_convertible, false, converts_throwing, int);
TRAIT(is_nothrow_convertible, false, int, explicit_from_int);

static_assert(__cpp_lib_is_swappable == 201603L && __cpp_lib_is_nothrow_convertible == 201806L);

constexpr bool swaps() {
    int a[2][2] = {{1, 2}, {3, 4}};
    int b[2][2] = {{5, 6}, {7, 8}};
    std::swap(a, b);
    int x = 1;
    int y = 2;
    std::swap(x, y);
    return a[1][1] == 8 && b[0][0] == 1 && x == 2 && y == 1;
}
static_assert(swaps());
static_assert(noexcept(std::swap(std::declval<int &>(), std::declval<int &>())));
static_assert(!noexcept(std::swap(std::declval<throwing &>(), std::declval<throwing &>())));

} // namespace

TEST_CASE("std::swap exchanges values and arrays at run time") {
    int a[3] = {1, 2, 3};
    int b[3] = {4, 5, 6};
    std::swap(a, b);
    CHECK_EQ(a[2], 6);
    CHECK_EQ(b[0], 1);
}
