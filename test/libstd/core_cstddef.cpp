// <cstddef> byte operations, <cstdarg> and <initializer_list> ([support.types], [cstdarg.syn], [support.initlist])
#include "../libstd_harness/harness.h"

#include <cstdarg>
#include <cstddef>
#include <initializer_list>

static_assert(__cpp_lib_byte == 201603L);
static_assert(sizeof(std::byte) == 1);
static_assert(__is_enum(std::byte) && __is_same(__underlying_type(std::byte), unsigned char));

template <typename T>
concept shifts = requires(std::byte b, T n) {
    b << n;
    b >> n;
    b <<= n;
    b >>= n;
};
template <typename T>
concept converts = requires(std::byte b) { std::to_integer<T>(b); };
static_assert(shifts<int> && shifts<unsigned char> && shifts<long long> && shifts<bool>);
static_assert(!shifts<float> && !shifts<std::byte>);
static_assert(converts<int> && converts<char> && converts<const int> && !converts<float>);

constexpr std::byte a{0x5a};
constexpr std::byte b{0x0f};
static_assert(std::to_integer<int>(a | b) == 0x5f);
static_assert(std::to_integer<int>(a & b) == 0x0a);
static_assert(std::to_integer<int>(a ^ b) == 0x55);
static_assert(std::to_integer<int>(~a) == 0xa5);
static_assert(std::to_integer<int>(a << 4) == 0xa0);
static_assert(std::to_integer<int>(a >> 4) == 0x05);
static_assert(noexcept(a | b) && noexcept(~a) && noexcept(a << 1) && noexcept(std::to_integer<int>(a)));

constexpr unsigned compound() {
    std::byte v{1};
    std::byte &r = (v <<= 4);
    r >>= 1;
    v |= std::byte{1};
    v &= std::byte{0x0b};
    v ^= std::byte{0x80};
    return std::to_integer<unsigned>(v);
}
static_assert(compound() == 0x89);

static int sum(int count, ...) {
    std::va_list args;
    va_start(args, count);
    std::va_list copy;
    va_copy(copy, args);
    int total = 0;
    for (int i = 0; i < count; ++i)
        total += va_arg(args, int);
    for (int i = 0; i < count; ++i)
        total += va_arg(copy, int);
    va_end(copy);
    va_end(args);
    return total;
}

using list = std::initializer_list<int>;
static_assert(__is_same(list::value_type, int) && __is_same(list::reference, const int &));
static_assert(__is_same(list::const_reference, const int &) && __is_same(list::size_type, std::size_t));
static_assert(__is_same(list::iterator, const int *) && __is_same(list::const_iterator, const int *));
static_assert(noexcept(list{}) && noexcept(list{}.size()) && noexcept(list{}.begin()) && noexcept(list{}.end()));
static_assert(noexcept(std::begin(list{})) && noexcept(std::end(list{})));
static_assert(list{}.size() == 0 && list{}.begin() == list{}.end());

constexpr int total(list values) {
    int result = 0;
    for (auto it = std::begin(values); it != std::end(values); ++it)
        result += *it;
    return result * static_cast<int>(values.size());
}
static_assert(total({1, 2, 3}) == 18);

TEST_CASE("variable arguments are read and copied", "[libstd][core]") { CHECK_EQ(sum(3, 1, 2, 3), 12); }

TEST_CASE("an initializer list gives its elements at run time", "[libstd][core]") {
    volatile int one = 1;
    CHECK_EQ(total({one, 2}), 6);
}
