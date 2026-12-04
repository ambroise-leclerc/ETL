// Type transformations ([meta.trans])
#include "../libstd_harness/harness.h"

#include <cstddef>
#include <type_traits>

namespace {

#define SAME(trait, expected, ...)                                                                                             \
    static_assert(std::is_same_v<typename std::trait<__VA_ARGS__>::type, expected>);                                           \
    static_assert(std::is_same_v<std::trait##_t<__VA_ARGS__>, expected>)

template <template <typename...> class Trait, typename... T> constexpr bool has_type = requires { typename Trait<T...>::type; };

using cv = const volatile int;
using abominable = void() const;

SAME(remove_const, volatile int, cv);
SAME(remove_volatile, const int, cv);
SAME(remove_cv, int, cv);
SAME(remove_cv, const int *, const int *volatile);
SAME(add_const, const int, int);
SAME(add_volatile, volatile int, int);
SAME(add_cv, cv, int);
SAME(add_const, int &, int &);
SAME(remove_reference, int, int &);
SAME(remove_reference, const int, const int &&);
SAME(add_lvalue_reference, int &, int);
SAME(add_lvalue_reference, int &, int &&);
SAME(add_lvalue_reference, void, void);
SAME(add_lvalue_reference, abominable, abominable);
SAME(add_lvalue_reference, void (&)(), void());
SAME(add_rvalue_reference, int &&, int);
SAME(add_rvalue_reference, int &, int &);
SAME(add_rvalue_reference, const void, const void);
SAME(add_rvalue_reference, abominable, abominable);
SAME(remove_pointer, int, int *);
SAME(remove_pointer, int, int *const volatile);
SAME(remove_pointer, int, int);
SAME(add_pointer, int *, int &);
SAME(add_pointer, void *, void);
SAME(add_pointer, void (*)(), void());
SAME(add_pointer, abominable, abominable);
SAME(remove_extent, int[3], int[2][3]);
SAME(remove_extent, int, int[]);
SAME(remove_all_extents, const int, const int[2][3]);
SAME(remove_all_extents, int, int[][4]);

enum plain { plain_value };
enum class scoped : short { value };

SAME(make_signed, int, unsigned);
SAME(make_signed, signed char, char);
SAME(make_signed, const long, const unsigned long);
SAME(make_signed, volatile long long, volatile long long);
SAME(make_signed, short, scoped);
SAME(make_unsigned, unsigned char, char);
SAME(make_unsigned, const volatile unsigned, cv);
SAME(make_unsigned, unsigned short, scoped);
static_assert(sizeof(std::make_signed_t<wchar_t>) == sizeof(wchar_t) && std::is_signed_v<std::make_signed_t<wchar_t>>);
static_assert(sizeof(std::make_unsigned_t<char32_t>) == sizeof(char32_t) && std::is_unsigned_v<std::make_unsigned_t<char32_t>>);
static_assert(sizeof(std::make_signed_t<plain>) == sizeof(plain));
// The smallest rank of the matching size
static_assert(std::is_same_v<std::make_unsigned_t<char16_t>, unsigned short>);
static_assert(!has_type<std::make_signed, bool> && !has_type<std::make_signed, float> && !has_type<std::make_unsigned, int &>);

SAME(type_identity, int &, int &);
SAME(remove_cvref, int, const volatile int &&);
SAME(remove_cvref, int[2], const int (&)[2]);
SAME(decay, int, const int &);
SAME(decay, int *, int[2]);
SAME(decay, const int *, const int (&)[]);
SAME(decay, void (*)(), void());
SAME(decay, void, const void);
SAME(decay, abominable, abominable);
SAME(enable_if, void, true);
SAME(enable_if, int, true, int);
template <bool B> constexpr bool enabled = requires { typename std::enable_if<B>::type; };
static_assert(enabled<true> && !enabled<false>);
SAME(conditional, int, true, int, long);
SAME(conditional, long, false, int, long);
SAME(underlying_type, short, scoped);
static_assert(!has_type<std::underlying_type, int>);
SAME(unwrap_reference, int &, std::reference_wrapper<int>);
SAME(unwrap_reference, const std::reference_wrapper<int>, const std::reference_wrapper<int>);
SAME(unwrap_ref_decay, int &, const std::reference_wrapper<int> &);
SAME(unwrap_ref_decay, int *, int[3]);

static_assert(__cpp_lib_type_identity == 201806L && __cpp_lib_remove_cvref == 201711L && __cpp_lib_unwrap_ref == 201811L);

} // namespace
