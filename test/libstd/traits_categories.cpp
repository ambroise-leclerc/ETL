// Primary and composite type categories, properties and relations ([meta.unary], [meta.rel])
#include "../libstd_harness/harness.h"

#include <type_traits>

namespace {

struct empty {};
struct final_type final {};
struct base {};
struct derived : base {};
struct polymorphic {
    virtual void f() {}
};
struct abstract {
    virtual void f() = 0;
};
struct virtual_destructor {
    virtual ~virtual_destructor() = default;
};
struct non_trivial {
    non_trivial() : value(1) {}
    int value;
};
struct mixed_access {
    int a;

private:
    int b;
};
struct aggregate {
    int a;
};
struct padded {
    char c;
    long l;
};
union a_union {
    int i;
};
enum plain { plain_value };
enum class scoped : short { value };
struct incomplete_class;

// NOLINTBEGIN(bugprone-macro-parentheses): the arguments are type and trait names
// Each trait is checked with its value, its _v form and its cv-qualified argument
#define CATEGORY(trait, T, expected)                                                                                     \
    static_assert(std::trait<T>::value == (expected));                                                                   \
    static_assert(std::trait##_v<T> == (expected));                                                                      \
    static_assert(std::trait##_v<std::add_cv_t<T>> == (expected))
#define TRAIT(trait, expected, ...)                                                                                      \
    static_assert(std::trait<__VA_ARGS__>::value == (expected));                                                         \
    static_assert(std::trait##_v<__VA_ARGS__> == (expected))

CATEGORY(is_void, void, true);
CATEGORY(is_void, int, false);
CATEGORY(is_null_pointer, decltype(nullptr), true);
CATEGORY(is_null_pointer, int *, false);
CATEGORY(is_integral, bool, true);
CATEGORY(is_integral, char8_t, true);
CATEGORY(is_integral, wchar_t, true);
CATEGORY(is_integral, unsigned long long, true);
CATEGORY(is_integral, float, false);
CATEGORY(is_integral, plain, false);
CATEGORY(is_floating_point, long double, true);
CATEGORY(is_floating_point, int, false);
#if defined(__STDCPP_FLOAT32_T__)
CATEGORY(is_floating_point, decltype(0.0f32), true);
#endif
TRAIT(is_array, true, int[]);
TRAIT(is_array, true, const int[2][3]);
TRAIT(is_array, false, int *);
CATEGORY(is_pointer, int *, true);
CATEGORY(is_pointer, void (*)(), true);
CATEGORY(is_pointer, int base::*, false);
TRAIT(is_lvalue_reference, true, int &);
TRAIT(is_lvalue_reference, false, int &&);
TRAIT(is_rvalue_reference, true, int &&);
TRAIT(is_rvalue_reference, false, int &);
TRAIT(is_reference, true, void (&)());
TRAIT(is_reference, false, int);
CATEGORY(is_member_object_pointer, int base::*, true);
TRAIT(is_member_object_pointer, false, void (base::*)());
TRAIT(is_member_function_pointer, true, void (base::*)() const && noexcept);
CATEGORY(is_member_function_pointer, int base::*, false);
CATEGORY(is_enum, plain, true);
CATEGORY(is_enum, scoped, true);
CATEGORY(is_union, a_union, true);
CATEGORY(is_class, a_union, false);
CATEGORY(is_class, incomplete_class, true);
TRAIT(is_function, true, void());
TRAIT(is_function, true, int(int, ...) const volatile & noexcept);
TRAIT(is_function, false, void (*)());
TRAIT(is_function, false, void (&)());
TRAIT(is_function, false, int);

CATEGORY(is_arithmetic, float, true);
CATEGORY(is_arithmetic, plain, false);
CATEGORY(is_fundamental, void, true);
CATEGORY(is_fundamental, decltype(nullptr), true);
CATEGORY(is_fundamental, int *, false);
CATEGORY(is_compound, int *, true);
CATEGORY(is_compound, int, false);
CATEGORY(is_object, int, true);
CATEGORY(is_object, int *, true);
TRAIT(is_object, true, int[]);
TRAIT(is_object, false, void);
TRAIT(is_object, false, int &);
TRAIT(is_object, false, void());
CATEGORY(is_scalar, scoped, true);
CATEGORY(is_scalar, decltype(nullptr), true);
CATEGORY(is_scalar, int base::*, true);
CATEGORY(is_scalar, empty, false);
CATEGORY(is_member_pointer, void (base::*)(), true);
CATEGORY(is_member_pointer, int *, false);

TRAIT(is_const, true, const int);
TRAIT(is_const, false, const int &);
TRAIT(is_const, false, const int *);
TRAIT(is_volatile, true, volatile int);
TRAIT(is_volatile, false, const int);
TRAIT(is_trivial, true, aggregate);
TRAIT(is_trivial, false, non_trivial);
TRAIT(is_trivially_copyable, true, non_trivial);
TRAIT(is_trivially_copyable, false, virtual_destructor);
TRAIT(is_standard_layout, true, aggregate);
TRAIT(is_standard_layout, false, mixed_access);
TRAIT(is_empty, true, empty);
TRAIT(is_empty, false, aggregate);
TRAIT(is_empty, false, int);
TRAIT(is_polymorphic, true, polymorphic);
TRAIT(is_polymorphic, false, empty);
TRAIT(is_abstract, true, abstract);
TRAIT(is_abstract, false, polymorphic);
TRAIT(is_final, true, final_type);
TRAIT(is_final, false, empty);
TRAIT(is_final, false, int);
TRAIT(is_aggregate, true, aggregate);
TRAIT(is_aggregate, true, int[2]);
TRAIT(is_aggregate, false, non_trivial);
TRAIT(is_signed, true, signed char);
TRAIT(is_signed, true, const double);
TRAIT(is_signed, false, unsigned);
TRAIT(is_signed, false, scoped);
TRAIT(is_unsigned, true, bool);
TRAIT(is_unsigned, false, int);
TRAIT(is_unsigned, false, empty);
TRAIT(is_bounded_array, true, int[2]);
TRAIT(is_bounded_array, false, int[]);
TRAIT(is_unbounded_array, true, int[][2]);
TRAIT(is_unbounded_array, false, int[2]);
TRAIT(is_scoped_enum, true, scoped);
TRAIT(is_scoped_enum, false, plain);
TRAIT(is_scoped_enum, false, int);
TRAIT(has_virtual_destructor, true, virtual_destructor);
TRAIT(has_virtual_destructor, false, polymorphic);
TRAIT(has_unique_object_representations, true, unsigned);
TRAIT(has_unique_object_representations, true, unsigned[2]);
#if !defined(__AVR__)
TRAIT(has_unique_object_representations, false, padded);
#endif

#if defined(__cpp_lib_is_implicit_lifetime)
static_assert(__cpp_lib_is_implicit_lifetime == 202302L);
// [basic.types.general]: scalar types, arrays, and the classes of [class.prop]
struct destroyed_by_the_user {
    int value;
    ~destroyed_by_the_user() {}
};
struct holds_a_destroyed_member { // an aggregate: its own destructor is not user-provided
    destroyed_by_the_user member;
};
struct trivially_copied { // no aggregate, but its copy constructor is trivial, as its destructor
    explicit trivially_copied(int v) : value(v) {}
    int value;
};
struct never_trivial {
    never_trivial() : value(1) {}
    never_trivial(const never_trivial &other) : value(other.value) {}
    int value;
};
CATEGORY(is_implicit_lifetime, int, true);
CATEGORY(is_implicit_lifetime, int *, true);
CATEGORY(is_implicit_lifetime, decltype(nullptr), true);
CATEGORY(is_implicit_lifetime, scoped, true);
CATEGORY(is_implicit_lifetime, int aggregate::*, true);
CATEGORY(is_implicit_lifetime, int[2], true);
CATEGORY(is_implicit_lifetime, aggregate, true);
CATEGORY(is_implicit_lifetime, a_union, true);
CATEGORY(is_implicit_lifetime, holds_a_destroyed_member, true);
CATEGORY(is_implicit_lifetime, trivially_copied, true);
CATEGORY(is_implicit_lifetime, never_trivial[2], true); // an array, whatever its elements
CATEGORY(is_implicit_lifetime, destroyed_by_the_user, false);
CATEGORY(is_implicit_lifetime, never_trivial, false);
CATEGORY(is_implicit_lifetime, virtual_destructor, false);
CATEGORY(is_implicit_lifetime, void, false);
TRAIT(is_implicit_lifetime, true, int[]);
TRAIT(is_implicit_lifetime, false, int &);
TRAIT(is_implicit_lifetime, false, int &&);
TRAIT(is_implicit_lifetime, false, int());
static_assert(std::is_base_of_v<std::true_type, std::is_implicit_lifetime<int>>);
static_assert(std::is_base_of_v<std::false_type, std::is_implicit_lifetime<void>>);
#endif
#if defined(__cpp_lib_reference_from_temporary)
TRAIT(reference_constructs_from_temporary, true, const long &, int);
TRAIT(reference_constructs_from_temporary, false, const int &, int &);
TRAIT(reference_converts_from_temporary, true, int &&, long);
TRAIT(reference_converts_from_temporary, false, int, int);
#endif

// Property queries
static_assert(std::alignment_of<long>::value == alignof(long) && std::alignment_of_v<char[3]> == 1);
static_assert(std::rank<int>::value == 0 && std::rank_v<int[]> == 1 && std::rank_v<int[2][3]> == 2);
static_assert(std::extent<int>::value == 0 && std::extent_v<int[]> == 0 && std::extent_v<int[2]> == 2);
static_assert(std::extent_v<int[2][3], 1> == 3 && std::extent_v<int[][3], 1> == 3 && std::extent_v<int[2], 1> == 0);

// Relations
TRAIT(is_same, true, int, int);
TRAIT(is_same, false, int, const int);
TRAIT(is_base_of, true, base, derived);
TRAIT(is_base_of, true, base, base);
TRAIT(is_base_of, false, derived, base);
TRAIT(is_base_of, false, int, int);

#if defined(__cpp_lib_is_layout_compatible)
struct layout {
    int b;
};
TRAIT(is_layout_compatible, true, aggregate, layout);
TRAIT(is_layout_compatible, false, aggregate, padded);
static_assert(std::is_corresponding_member(&aggregate::a, &layout::b));
#endif
#if defined(__cpp_lib_is_pointer_interconvertible)
TRAIT(is_pointer_interconvertible_base_of, true, base, derived);
TRAIT(is_pointer_interconvertible_base_of, false, derived, base);
static_assert(std::is_pointer_interconvertible_with_class(&aggregate::a));
#endif

// Constants and helpers
static_assert(std::integral_constant<int, 3>::value == 3 && std::integral_constant<int, 3>{}() == 3);
static_assert(std::is_same_v<std::integral_constant<int, 3>::value_type, int>);
static_assert(std::is_same_v<std::integral_constant<int, 3>::type, std::integral_constant<int, 3>>);
static_assert(noexcept(static_cast<int>(std::integral_constant<int, 3>{})));
static_assert(std::is_same_v<std::true_type, std::bool_constant<true>>);
static_assert(std::is_same_v<std::false_type, std::integral_constant<bool, false>>);
static_assert(std::is_same_v<std::void_t<int, empty>, void>);

constexpr int evaluated() { return std::is_constant_evaluated() ? 1 : 2; }
static_assert(evaluated() == 1);
static_assert(noexcept(std::is_constant_evaluated()));

static_assert(__cpp_lib_bool_constant == 201505L && __cpp_lib_void_t == 201411L);
static_assert(__cpp_lib_is_null_pointer == 201309L && __cpp_lib_is_final == 201402L && __cpp_lib_is_aggregate == 201703L);
static_assert(__cpp_lib_bounded_array_traits == 201902L && __cpp_lib_is_scoped_enum == 202011L);
static_assert(__cpp_lib_has_unique_object_representations == 201606L && __cpp_lib_is_constant_evaluated == 201811L);
static_assert(__cpp_lib_type_trait_variable_templates == 201510L);
#if defined(__GNUC__) && !defined(__clang__)
static_assert(__cpp_lib_reference_from_temporary == 202202L && __cpp_lib_is_layout_compatible == 201907L);
static_assert(__cpp_lib_is_pointer_interconvertible == 201907L);
#endif

// NOLINTEND(bugprone-macro-parentheses)

} // namespace

TEST_CASE("is_constant_evaluated is false at run time") {
    int runtime = evaluated();
    CHECK_EQ(runtime, 2);
}
