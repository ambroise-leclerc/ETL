// <bit> ([bit]), with the widths of the target
#include "../libstd_harness/harness.h"

#include <bit>
#include <climits>
#include <cstdint>

static_assert(__cpp_lib_bit_cast == 201806L && __cpp_lib_byteswap == 202110L && __cpp_lib_int_pow2 == 202002L);
static_assert(__cpp_lib_bitops == 201907L && __cpp_lib_endian == 201907L);

static_assert(std::endian::little != std::endian::big);
static_assert(std::endian::native == std::endian::little); // AVR and the tested hosts

struct pair16 {
    std::uint8_t low, high;
};
template <typename To, typename From>
concept castable = requires(From from) { std::bit_cast<To>(from); };
struct non_trivial {
    int value;
    non_trivial(const non_trivial &);
};
static_assert(castable<std::uint32_t, float> && !castable<std::uint16_t, float> && !castable<non_trivial, int>);
static_assert(std::bit_cast<std::uint32_t>(1.0F) == 0x3f800000UL);
static_assert(std::bit_cast<pair16>(std::uint16_t{0x1234}).low == 0x34);
static_assert(noexcept(std::bit_cast<std::uint32_t>(1.0F)));

static_assert(std::byteswap(std::uint8_t{0x12}) == 0x12);
static_assert(std::byteswap(std::uint16_t{0x1234}) == 0x3412);
static_assert(std::byteswap(std::uint32_t{0x12345678}) == 0x78563412UL);
static_assert(std::byteswap(std::uint64_t{0x0102030405060708}) == 0x0807060504030201ULL);
static_assert(std::byteswap(std::int16_t{0x00ff}) == static_cast<std::int16_t>(0xff00));
static_assert(std::byteswap(true) && std::byteswap('a') == 'a');
static_assert(noexcept(std::byteswap(1)));

template <typename T>
concept bit_operand = requires(T v) {
    std::popcount(v);
    std::countl_zero(v);
    std::countl_one(v);
    std::countr_zero(v);
    std::countr_one(v);
    std::rotl(v, 1);
    std::rotr(v, 1);
    std::has_single_bit(v);
    std::bit_ceil(v);
    std::bit_floor(v);
    std::bit_width(v);
};
static_assert(bit_operand<unsigned char> && bit_operand<unsigned short> && bit_operand<unsigned int>);
static_assert(bit_operand<unsigned long> && bit_operand<unsigned long long>);
static_assert(!bit_operand<bool> && !bit_operand<char> && !bit_operand<int> && !bit_operand<char8_t>);

template <typename T> constexpr bool exhaustive() {
    constexpr int width = sizeof(T) * CHAR_BIT;
    constexpr T all = static_cast<T>(~T(0));
    constexpr T top = static_cast<T>(T(1) << (width - 1));
    static_assert(noexcept(std::popcount(T(0))) && noexcept(std::rotl(T(0), 0)) && noexcept(std::bit_width(T(0))));
    static_assert(noexcept(std::countl_zero(T(0))) && noexcept(std::bit_floor(T(0))) && noexcept(std::has_single_bit(T(0))));
    static_assert(__is_same(decltype(std::bit_width(T(0))), int) && __is_same(decltype(std::bit_ceil(T(0))), T));
    static_assert(std::countl_zero(T(0)) == width && std::countr_zero(T(0)) == width && std::popcount(T(0)) == 0);
    static_assert(std::countl_one(all) == width && std::countr_one(all) == width && std::popcount(all) == width);
    static_assert(std::countl_zero(T(1)) == width - 1 && std::countr_zero(top) == width - 1);
    static_assert(std::countl_one(top) == 1 && std::countr_one(T(7)) == 3);
    static_assert(std::rotl(top, 1) == 1 && std::rotr(T(1), 1) == top && std::rotl(T(1), 0) == 1);
    static_assert(std::rotl(T(1), width) == 1 && std::rotl(T(1), -1) == top && std::rotr(T(1), -1) == 2);
    static_assert(std::rotl(T(1), INT_MIN) == 1 && std::rotr(T(1), INT_MIN) == 1);
    static_assert(!std::has_single_bit(T(0)) && std::has_single_bit(top) && !std::has_single_bit(T(3)));
    static_assert(std::bit_width(T(0)) == 0 && std::bit_width(T(5)) == 3 && std::bit_width(all) == width);
    static_assert(std::bit_floor(T(0)) == 0 && std::bit_floor(T(5)) == 4 && std::bit_floor(all) == top);
    static_assert(std::bit_ceil(T(0)) == 1 && std::bit_ceil(T(1)) == 1 && std::bit_ceil(T(5)) == 8);
    static_assert(std::bit_ceil(top) == top);
    return true;
}
static_assert(exhaustive<unsigned char>() && exhaustive<unsigned short>() && exhaustive<unsigned int>());
static_assert(exhaustive<unsigned long>() && exhaustive<unsigned long long>());

TEST_CASE("bit operations at run time", "[libstd][core]") {
    volatile unsigned int value = 40;
    CHECK_EQ(std::popcount(static_cast<unsigned int>(value)), 2);
    CHECK_EQ(std::bit_ceil(static_cast<unsigned int>(value)), 64U);
    CHECK_EQ(std::countr_zero(static_cast<unsigned int>(value)), 3);
    CHECK_EQ(std::rotl(static_cast<std::uint8_t>(value), 4), 0x82);
    CHECK_EQ(std::byteswap(static_cast<std::uint16_t>(value)), 0x2800);
}
