// <typeinfo> ([support.rtti])
#include "../libstd_harness/harness.h"

#include <typeinfo>

static_assert(__cpp_lib_constexpr_typeinfo == 202106L);
static_assert(!__is_constructible(std::type_info, const std::type_info &));
static_assert(!__is_assignable(std::type_info &, const std::type_info &));
static_assert(__has_virtual_destructor(std::type_info));
static_assert(__is_base_of(std::exception, std::bad_cast) && __is_base_of(std::exception, std::bad_typeid));
static_assert(noexcept(std::bad_cast()) && noexcept(std::bad_typeid().what())); // NOLINT(bugprone-throw-keyword-missing)
static_assert(__is_nothrow_assignable(std::bad_cast &, const std::bad_cast &));
static_assert(__is_nothrow_assignable(std::bad_typeid &, const std::bad_typeid &));

#if defined(__cpp_rtti)
struct Base {
    virtual ~Base() = default;
};
struct Derived : Base {};
struct Other : Base {};

static_assert(typeid(int) == typeid(const int));
// Also where GCC does not fold the comparison of two distinct objects: on AVR, and with -fsanitize=undefined
static_assert(typeid(int) != typeid(long));
static_assert(typeid(Base) != typeid(Derived) && typeid(Derived) == typeid(const Derived &));
static_assert(typeid(int *) != typeid(const int *));
constexpr bool sameType(const std::type_info &left, const std::type_info &right) { return left == right; }
static_assert(sameType(typeid(Other), typeid(Other)) && !sameType(typeid(Other), typeid(Derived)));
static_assert(noexcept(typeid(int).name()) && noexcept(typeid(int).hash_code()));

TEST_CASE("type_info identifies the dynamic type", "[libstd][support]") {
    Derived derived;
    const Base &base = derived;
    const std::type_info &info = typeid(base);
    CHECK(info == typeid(Derived));
    CHECK(info != typeid(Base));
    CHECK_EQ(info.hash_code(), typeid(Derived).hash_code());
    CHECK(info.name()[0] != '\0');
    CHECK(typeid(Derived).before(typeid(Other)) != typeid(Other).before(typeid(Derived)));
    CHECK(!info.before(typeid(Derived)));
}
#endif

#if defined(__cpp_rtti) && defined(__cpp_exceptions)
TEST_CASE("the language throws bad_cast and bad_typeid", "[libstd][support]") {
    Other other;
    Base &base = other;
    CHECK_THROWS_AS(static_cast<void>(dynamic_cast<Derived &>(base)), std::bad_cast);
    Base *volatile none = nullptr;
    Base *const null = none;
    CHECK_THROWS_AS(static_cast<void>(typeid(*null).name()), std::bad_typeid);
}
#endif

TEST_CASE("bad_cast and bad_typeid explain themselves", "[libstd][support]") {
    const std::bad_cast cast;
    const std::bad_typeid id;
    const std::exception &first = cast;
    const std::exception &second = id;
    CHECK(first.what()[0] != '\0');
    CHECK(second.what()[0] != '\0');
}
