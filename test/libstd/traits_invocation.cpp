// invoke_result and the invocability traits
#include "../libstd_harness/harness.h"

#include <functional>
#include <type_traits>
#include <utility>

namespace {

struct object {
    int member;
    long function(int) noexcept { return 0; }
    int qualified() const & { return member; }
};
struct derived : object {};
struct functor {
    int operator()(int) & noexcept { return 1; }
    long operator()(int) && { return 2; }
};
struct immovable {
    immovable() = default;
    immovable(immovable &&) = delete;
};
immovable make_immovable() noexcept;
struct throwing_conversion {
    operator int() const;
};
throwing_conversion make_throwing() noexcept;
struct unrelated {};

template <typename F, typename... Args> constexpr bool has_result = requires { typename std::invoke_result<F, Args...>::type; };

#define RESULT(expected, ...)                                                                                                  \
    static_assert(std::is_same_v<std::invoke_result<__VA_ARGS__>::type, expected>);                                            \
    static_assert(std::is_same_v<std::invoke_result_t<__VA_ARGS__>, expected>)
#define TRAIT(trait, expected, ...)                                                                                            \
    static_assert(std::trait<__VA_ARGS__>::value == (expected));                                                               \
    static_assert(std::trait##_v<__VA_ARGS__> == (expected))

RESULT(int, functor &, int);
RESULT(long, functor, int);
RESULT(long, long (object::*)(int) noexcept, object &, int);
RESULT(long, long (object::*)(int) noexcept, derived *, int);
RESULT(long, long (object::*)(int) noexcept, std::reference_wrapper<object>, int);
RESULT(int &, int object::*, object &);
RESULT(const int &, int object::*, const object *);
RESULT(int &&, int object::*, object);
RESULT(int, int (object::*)() const &, const object &);
static_assert(!has_result<int>);
static_assert(!has_result<functor &>);
static_assert(!has_result<int object::*, unrelated &>);
static_assert(!has_result<long (object::*)(int) noexcept, const object &, int>);

TRAIT(is_invocable, true, void (*)(int), long);
TRAIT(is_invocable, false, void (*)(int));
TRAIT(is_invocable, false, int);
TRAIT(is_invocable, false, void);
TRAIT(is_invocable, true, int object::*, derived);
TRAIT(is_invocable_r, true, void, functor &, int);
TRAIT(is_invocable_r, true, long, functor &, int);
TRAIT(is_invocable_r, false, int *, functor &, int);
TRAIT(is_invocable_r, true, immovable, immovable (*)() noexcept);
TRAIT(is_invocable_r, false, int[1], functor &, int);
// A reference must not bind to a temporary
TRAIT(is_invocable_r, false, const long &, functor &, int);
TRAIT(is_invocable_r, true, const int &, int object::*, object &);
TRAIT(is_nothrow_invocable, true, functor &, int);
TRAIT(is_nothrow_invocable, false, functor, int);
TRAIT(is_nothrow_invocable, true, long (object::*)(int) noexcept, object *, int);
TRAIT(is_nothrow_invocable, true, int object::*, object &);
TRAIT(is_nothrow_invocable, false, int (object::*)() const &, const object &);
TRAIT(is_nothrow_invocable, false, int);
TRAIT(is_nothrow_invocable_r, true, long, functor &, int);
TRAIT(is_nothrow_invocable_r, true, void, functor &, int);
TRAIT(is_nothrow_invocable_r, false, void, functor, int);
TRAIT(is_nothrow_invocable_r, false, int, throwing_conversion (*)() noexcept);
TRAIT(is_nothrow_invocable_r, true, immovable, immovable (*)() noexcept);

static_assert(__cpp_lib_is_invocable == 201703L);

// invoke_r never returns a reference to the temporary that a result would be bound to
struct result_base {};
struct derived_result : result_base {};
static_assert(!std::is_invocable_r_v<const int &, int (*)()>);
static_assert(!std::is_invocable_r_v<int &&, int (*)()>);
static_assert(!std::is_invocable_r_v<const int &, long &(*)()>);
static_assert(!std::is_invocable_r_v<const result_base &, derived_result (*)()>);
static_assert(std::is_invocable_r_v<const int &, int &(*)()>);
static_assert(std::is_invocable_r_v<const int &, int &&(*)()>);
static_assert(std::is_invocable_r_v<const result_base &, derived_result &(*)()>);

} // namespace

TEST_CASE("std::invoke agrees with the traits") {
    object o{3};
    CHECK_EQ(std::invoke(&object::member, o), 3);
    CHECK_EQ(std::invoke(&object::qualified, &o), 3);
}
