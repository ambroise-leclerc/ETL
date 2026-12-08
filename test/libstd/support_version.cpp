// <version> ([version.syn]): the macros of <version> are those of the headers
#include "../libstd_harness/harness.h"

#include <version>

static_assert(__cpp_lib_atomic_ref == 201806L);
static_assert(__cpp_lib_atomic_wait == 201907L);
static_assert(__cpp_lib_bit_cast == 201806L);
static_assert(__cpp_lib_bitops == 201907L);
static_assert(__cpp_lib_byte == 201603L);
static_assert(__cpp_lib_byteswap == 202110L);
static_assert(__cpp_lib_chrono_udls == 201304L);
static_assert(__cpp_lib_concepts == 202207L);
static_assert(__cpp_lib_constexpr_charconv == 202207L);
#if defined(__AVR__)
#if defined(__cpp_lib_constexpr_typeinfo)
#error "type_info comparisons are not all constant expressions on AVR"
#endif
#else
static_assert(__cpp_lib_constexpr_typeinfo == 202106L);
#endif
static_assert(__cpp_lib_coroutine == 201902L);
static_assert(__cpp_lib_destroying_delete == 201806L);
static_assert(__cpp_lib_endian == 201907L);
static_assert(__cpp_lib_hardware_interference_size == 201703L);
static_assert(__cpp_lib_int_pow2 == 202002L);
static_assert(__cpp_lib_integer_sequence == 201304L);
static_assert(__cpp_lib_launder == 201606L);
static_assert(__cpp_lib_logical_traits == 201510L);
static_assert(__cpp_lib_ranges == 202302L);
static_assert(__cpp_lib_source_location == 201907L);
static_assert(__cpp_lib_span == 202002L);
static_assert(__cpp_lib_three_way_comparison == 201907L);
static_assert(__cpp_lib_uncaught_exceptions == 201411L);

// The headers redefine them identically, which the compiler checks
#include <atomic>
#include <bit>
#include <charconv>
#include <compare>
#include <concepts>
#include <coroutine>
#include <cstddef>
#include <exception>
#include <new>
#include <iterator>
#include <ranges>
#include <source_location>
#include <span>
#include <type_traits>
#include <typeinfo>
#include <utility>

TEST_CASE("feature-test macros are consistent", "[libstd][support]") { CHECK(__cpp_lib_byte == 201603L); }
