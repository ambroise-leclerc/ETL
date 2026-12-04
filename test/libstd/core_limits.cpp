// <limits> ([limits]), with the widths of the target
#include "../libstd_harness/harness.h"

#include <cfloat>
#include <climits>
#include <cstdint>
#include <limits>

using std::numeric_limits;

static_assert(std::round_indeterminate == -1 && std::round_toward_zero == 0 && std::round_to_nearest == 1);
static_assert(std::round_toward_infinity == 2 && std::round_toward_neg_infinity == 3);
static_assert(std::denorm_indeterminate == -1 && std::denorm_absent == 0 && std::denorm_present == 1);

// Every member exists with its exact type and is a noexcept constant expression
template <typename T> constexpr bool synopsis() {
    using L = numeric_limits<T>;
    constexpr bool flags[] = {
        L::is_specialized,  L::is_signed, L::is_integer, L::is_exact,  L::has_infinity, L::has_quiet_NaN,  L::has_signaling_NaN,
        L::has_denorm_loss, L::is_iec559, L::is_bounded, L::is_modulo, L::traps,        L::tinyness_before};
    constexpr int values[] = {L::digits,       L::digits10,       L::max_digits10, L::radix,
                              L::min_exponent, L::min_exponent10, L::max_exponent, L::max_exponent10};
    static_assert(__is_same(decltype(L::has_denorm), const std::float_denorm_style));
    static_assert(__is_same(decltype(L::round_style), const std::float_round_style));
    static_assert(__is_same(decltype(L::digits), const int) && __is_same(decltype(L::traps), const bool));
    static_assert(noexcept(L::min()) && noexcept(L::max()) && noexcept(L::lowest()) && noexcept(L::epsilon()));
    static_assert(noexcept(L::round_error()) && noexcept(L::infinity()) && noexcept(L::quiet_NaN()));
    static_assert(noexcept(L::signaling_NaN()) && noexcept(L::denorm_min()));
    static_assert(__is_same(decltype(L::max()), T) && __is_same(decltype(L::infinity()), T));
    [[maybe_unused]] constexpr T specials[] = {L::min(),       L::max(),           L::lowest(),
                                               L::epsilon(),   L::round_error(),   L::infinity(),
                                               L::quiet_NaN(), L::signaling_NaN(), L::denorm_min()};
    // Qualified types report the values of the unqualified type
    static_assert(numeric_limits<const T>::digits == L::digits && numeric_limits<volatile T>::digits == L::digits);
    static_assert(numeric_limits<const volatile T>::is_specialized == L::is_specialized);
    static_assert(numeric_limits<const T>::max() == L::max());
    return flags[0] && values[3] != 0;
}

template <typename T> constexpr bool integer(T min, T max) {
    using L = numeric_limits<T>;
    static_assert(synopsis<T>());
    static_assert(L::is_integer && L::is_exact && L::is_bounded && L::radix == 2 && L::max_digits10 == 0);
    static_assert(L::is_modulo == !L::is_signed && L::round_style == std::round_toward_zero);
    static_assert(!L::has_infinity && !L::is_iec559 && L::has_denorm == std::denorm_absent);
    static_assert(L::epsilon() == 0 && L::infinity() == 0 && L::denorm_min() == 0 && L::round_error() == 0);
    static_assert(L::digits == static_cast<int>(sizeof(T) * CHAR_BIT) - (L::is_signed ? 1 : 0));
    return L::min() == min && L::max() == max && L::lowest() == min;
}

static_assert(integer<char>(CHAR_MIN, CHAR_MAX));
static_assert(integer<signed char>(SCHAR_MIN, SCHAR_MAX));
static_assert(integer<unsigned char>(0, UCHAR_MAX));
static_assert(integer<char8_t>(0, UCHAR_MAX));
static_assert(integer<char16_t>(0, UINT_LEAST16_MAX));
static_assert(integer<char32_t>(0, UINT_LEAST32_MAX));
static_assert(integer<wchar_t>(WCHAR_MIN, WCHAR_MAX));
static_assert(integer<short>(SHRT_MIN, SHRT_MAX));
static_assert(integer<int>(INT_MIN, INT_MAX));
static_assert(integer<long>(LONG_MIN, LONG_MAX));
static_assert(integer<long long>(LLONG_MIN, LLONG_MAX));
static_assert(integer<unsigned short>(0, USHRT_MAX));
static_assert(integer<unsigned int>(0, UINT_MAX));
static_assert(integer<unsigned long>(0, ULONG_MAX));
static_assert(integer<unsigned long long>(0, ULLONG_MAX));
static_assert(numeric_limits<std::uint8_t>::digits10 == 2 && numeric_limits<std::int16_t>::digits10 == 4);
static_assert(numeric_limits<std::uint32_t>::digits10 == 9 && numeric_limits<std::uint64_t>::digits10 == 19);

static_assert(synopsis<bool>());
static_assert(numeric_limits<bool>::min() == false && numeric_limits<bool>::max() && numeric_limits<bool>::digits == 1);
static_assert(numeric_limits<bool>::digits10 == 0 && !numeric_limits<bool>::is_signed && !numeric_limits<bool>::is_modulo);
static_assert(numeric_limits<bool>::is_integer && numeric_limits<bool>::is_exact && !numeric_limits<bool>::traps);

#define ETL_FLOATING(T, P)                                                                                                     \
    static_assert(numeric_limits<T>::is_specialized && numeric_limits<T>::is_signed);                                          \
    static_assert(!numeric_limits<T>::is_integer && !numeric_limits<T>::is_exact && !numeric_limits<T>::is_modulo);            \
    static_assert(numeric_limits<T>::digits == P##_MANT_DIG && numeric_limits<T>::digits10 == P##_DIG);                        \
    static_assert(numeric_limits<T>::max_digits10 == P##_DECIMAL_DIG && numeric_limits<T>::radix == FLT_RADIX);                \
    static_assert(numeric_limits<T>::min() == P##_MIN && numeric_limits<T>::max() == P##_MAX);                                 \
    static_assert(numeric_limits<T>::lowest() == -P##_MAX && numeric_limits<T>::epsilon() == P##_EPSILON);                     \
    static_assert(numeric_limits<T>::min_exponent == P##_MIN_EXP && numeric_limits<T>::max_exponent == P##_MAX_EXP);           \
    static_assert(numeric_limits<T>::min_exponent10 == P##_MIN_10_EXP);                                                        \
    static_assert(numeric_limits<T>::max_exponent10 == P##_MAX_10_EXP);                                                        \
    static_assert(numeric_limits<T>::denorm_min() == P##_TRUE_MIN);                                                            \
    static_assert(numeric_limits<T>::has_infinity && numeric_limits<T>::has_quiet_NaN);                                        \
    static_assert(numeric_limits<T>::has_signaling_NaN && numeric_limits<T>::is_iec559);                                       \
    static_assert(numeric_limits<T>::has_denorm == std::denorm_present);                                                       \
    static_assert(numeric_limits<T>::infinity() > P##_MAX);                                                                    \
    static_assert(__builtin_isnan(numeric_limits<T>::quiet_NaN()));                                                            \
    static_assert(__builtin_isnan(numeric_limits<T>::signaling_NaN()));                                                        \
    static_assert(numeric_limits<T>::round_error() == static_cast<T>(0.5));                                                    \
    static_assert(numeric_limits<T>::round_style == std::round_to_nearest)

ETL_FLOATING(float, FLT);
ETL_FLOATING(double, DBL);
ETL_FLOATING(long double, LDBL);

// The other types are not specialized: all their members are zero
struct other {
    friend constexpr bool operator==(other, other) = default;
};
static_assert(synopsis<other>() == false);
static_assert(!numeric_limits<other>::is_specialized && numeric_limits<other>::digits == 0);
static_assert(numeric_limits<other>::radix == 0 && !numeric_limits<other>::is_bounded);
static_assert(numeric_limits<other>::max() == other{} && numeric_limits<other>::round_style == std::round_toward_zero);

TEST_CASE("limits are usable at run time", "[libstd][core]") {
    const int *digits = &numeric_limits<int>::digits; // the members have a definition
    CHECK_EQ(*digits, static_cast<int>(sizeof(int) * CHAR_BIT) - 1);
    volatile float huge = numeric_limits<float>::max();
    CHECK(huge < numeric_limits<float>::infinity());
}
