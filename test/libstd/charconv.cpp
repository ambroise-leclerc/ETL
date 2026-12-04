// Integer conversions of <charconv>, checked against the C library of the target.
#include "../libstd_harness/harness.h"

#include <charconv>
#include <climits>
#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include <type_traits>

using namespace std;

namespace {

/// Result of to_chars in a buffer, as a C string
template <typename T> struct Text {
    char text[sizeof(T) * CHAR_BIT + 2]{};
    constexpr Text(T value, int base = 10) { *to_chars(text, text + sizeof(text) - 1, value, base).ptr = '\0'; }
    bool is(const char *expected) const { return strcmp(text, expected) == 0; }
};

template <typename T> struct Parsed {
    T value;
    errc ec;
    long consumed;
};

template <typename T> Parsed<T> parse(const char *text, int base = 10) {
    T value = static_cast<T>(42);
    const auto result = from_chars(text, text + strlen(text), value, base);
    return {value, result.ec, static_cast<long>(result.ptr - text)};
}

template <typename T> constexpr T maximum() {
    if constexpr (static_cast<T>(-1) < static_cast<T>(0))
        return static_cast<T>((((T{1} << (sizeof(T) * CHAR_BIT - 2)) - 1) << 1) + 1);
    else
        return static_cast<T>(-1);
}

/// Extreme values go through every base and back, in an exactly sized buffer
template <typename T> void roundTrip() {
    const T lowest = static_cast<T>(-1) < static_cast<T>(0) ? static_cast<T>(-maximum<T>() - 1) : T{0};
    const T values[] = {T{0},
                        T{1},
                        T{9},
                        static_cast<T>(35),
                        static_cast<T>(36),
                        maximum<T>(),
                        lowest,
                        static_cast<T>(-1),
                        static_cast<T>(maximum<T>() - 1),
                        static_cast<T>(lowest + 1)};
    for (int base = 2; base <= 36; ++base) {
        for (const T value : values) {
            char buffer[sizeof(T) * CHAR_BIT + 1];
            const auto written = to_chars(buffer, buffer + sizeof(buffer), value, base);
            CHECK(written.ec == errc{});
            const auto length = written.ptr - buffer;

            char exact[sizeof(buffer)];
            CHECK(to_chars(exact, exact + length, value, base) == (to_chars_result{exact + length, errc{}}));
            CHECK(to_chars(exact, exact + length - 1, value, base) ==
                  (to_chars_result{exact + length - 1, errc::value_too_large}));

            T back = static_cast<T>(42);
            CHECK(from_chars(buffer, written.ptr, back, base) == (from_chars_result{written.ptr, errc{}}));
            CHECK(back == value);
        }
        // One digit more than the extreme values is out of range
        for (const T value : {maximum<T>(), lowest}) {
            if (value == T{0})
                continue;
            char buffer[sizeof(T) * CHAR_BIT + 3];
            char *end = to_chars(buffer, buffer + sizeof(buffer) - 1, value, base).ptr;
            *end++ = '0';
            T back = static_cast<T>(42);
            CHECK(from_chars(buffer, end, back, base) == (from_chars_result{end, errc::result_out_of_range}));
            CHECK(back == static_cast<T>(42));
        }
    }
}

template <typename T>
concept Convertible = requires(char *p, T value) { to_chars(p, p, value); };
template <typename T>
concept Parsable = requires(const char *p, T &value) { from_chars(p, p, value); };

static_assert(Convertible<char> && Convertible<signed char> && Convertible<unsigned long long>);
static_assert(!Convertible<bool> && !Convertible<float> && !Convertible<double>);
static_assert(!Convertible<char *>);
static_assert(Parsable<char> && Parsable<long long>);
static_assert(!Parsable<bool> && !Parsable<wchar_t> && !Parsable<const int>);

// Usable in constant expressions (P2291)
constexpr bool constexprConversions() {
    char buffer[8]{};
    const auto written = to_chars(buffer, buffer + 8, -1234);
    int value = 0;
    const auto read = from_chars(buffer, written.ptr, value);
    return written.ptr == buffer + 5 && written.ec == errc{} && read.ptr == written.ptr && value == -1234;
}
static_assert(constexprConversions());
static_assert(__cpp_lib_constexpr_charconv == 202207L);

static_assert(errc{} != errc::invalid_argument && errc{} != errc::result_out_of_range && errc{} != errc::value_too_large);
static_assert(errc::invalid_argument != errc::result_out_of_range && errc::invalid_argument != errc::value_too_large &&
              errc::result_out_of_range != errc::value_too_large);
static_assert(errc::result_out_of_range == errc{ERANGE});

} // namespace

TEST_CASE("to_chars formats integers") {
    CHECK(Text<int>(0).is("0"));
    CHECK(Text<int>(-1).is("-1"));
    CHECK(Text<unsigned>(255U, 16).is("ff"));
    CHECK(Text<int>(-255, 16).is("-ff"));
    CHECK(Text<int>(35, 36).is("z"));
    CHECK(Text<unsigned char>(5, 2).is("101"));
    CHECK(Text<signed char>(-128).is("-128"));
    CHECK(Text<char>('A').is("65"));
    CHECK(Text<long long>(LLONG_MIN).is("-9223372036854775808"));
    CHECK(Text<unsigned long long>(ULLONG_MAX).is("18446744073709551615"));
}

TEST_CASE("to_chars agrees with printf on 16 bits values") {
    for (long value = -32768; value <= 65535; ++value) {
        char expected[12];
        snprintf(expected, sizeof(expected), "%ld", value);
        CHECK(Text<long>(value).is(expected));
    }
}

TEST_CASE("to_chars reports an empty range") {
    char buffer[1];
    CHECK(to_chars(buffer, buffer, 0) == (to_chars_result{buffer, errc::value_too_large}));
    CHECK(to_chars(buffer, buffer + 1, -1) == (to_chars_result{buffer + 1, errc::value_too_large}));
}

TEST_CASE("every integer type round trips in every base") {
    roundTrip<char>();
    roundTrip<signed char>();
    roundTrip<unsigned char>();
    roundTrip<short>();
    roundTrip<unsigned short>();
    roundTrip<int>();
    roundTrip<unsigned int>();
    roundTrip<long>();
    roundTrip<unsigned long>();
    roundTrip<long long>();
    roundTrip<unsigned long long>();
}

TEST_CASE("from_chars stops at the first character which does not match") {
    const auto decimal = parse<int>("123abc");
    CHECK(decimal.ec == errc{});
    CHECK_EQ(decimal.value, 123);
    CHECK_EQ(decimal.consumed, 3);

    CHECK_EQ(parse<int>("Ff", 16).value, 255);
    CHECK_EQ(parse<int>("zZ", 36).value, 35 * 36 + 35);
    CHECK_EQ(parse<int>("12", 2).consumed, 1);
    CHECK_EQ(parse<int>("-007").value, -7);
    CHECK_EQ(parse<int>("-0").value, 0);

    // No prefix: only the 0 matches
    const auto prefixed = parse<int>("0x1f", 16);
    CHECK_EQ(prefixed.value, 0);
    CHECK_EQ(prefixed.consumed, 1);

    // The range is not NUL terminated
    int value = 0;
    const char digits[] = {'1', '2', '3'};
    CHECK(from_chars(digits, digits + 2, value).ptr == digits + 2);
    CHECK_EQ(value, 12);
}

TEST_CASE("from_chars rejects what does not match, leaving the value unmodified") {
    for (const char *text : {"", "-", "+1", " 1", "x", "--1", "-+1", "- 1"}) {
        const auto result = parse<int>(text);
        CHECK(result.ec == errc::invalid_argument);
        CHECK_EQ(result.consumed, 0);
        CHECK_EQ(result.value, 42);
    }
    const auto negative = parse<unsigned>("-1");
    CHECK(negative.ec == errc::invalid_argument);
    CHECK_EQ(negative.consumed, 0);
}

TEST_CASE("from_chars consumes the whole pattern of an out of range value") {
    const auto result = parse<unsigned char>("999999x");
    CHECK(result.ec == errc::result_out_of_range);
    CHECK_EQ(result.consumed, 6);
    CHECK_EQ(result.value, 42);
    CHECK(parse<unsigned char>("256").ec == errc::result_out_of_range);
    CHECK(parse<signed char>("128").ec == errc::result_out_of_range);
    CHECK(parse<signed char>("-129").ec == errc::result_out_of_range);
    CHECK_EQ(parse<signed char>("-128").value, -128);
}
