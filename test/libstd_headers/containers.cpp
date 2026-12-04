// <array>, <bitset>, <string> and <string_view> in constant evaluation, on every target
#include <array>
#include <bitset>
#include <string>
#include <string_view>

using namespace std;

constexpr bool strings() {
    string s = "avr";
    s += " string";
    s.insert(0, s);
    s.replace(0, 3, s, 4, 3);
    s.erase(3);
    const string t = s + '!';
    return t == "str!" && t.find('!') == 3 && string_view(t).starts_with("str");
}
static_assert(strings());
static_assert(string().max_size() == static_cast<size_t>(__PTRDIFF_MAX__) - 1);
static_assert(string_view().max_size() == static_cast<size_t>(-1) && u32string_view().max_size() == static_cast<size_t>(-1) / 4);

// unsigned long long is wider than size_t on AVR
static_assert(bitset<70>(~0ULL).count() == 64 && (bitset<70>(1) << 69).count() == 1 && bitset<70>(5).to_ullong() == 5);
static_assert(bitset<40>(0x1234567890ULL).to_ullong() == 0x1234567890ULL && bitset<32>(0x89abcdefULL).to_ulong() == 0x89abcdefUL);
static_assert(bitset<9>("100000001").to_string() == "100000001");

constexpr array<char, 3> letters = to_array("ab");
static_assert(string_view(letters.begin(), letters.end() - 1) == "ab" && letters < array<char, 3>{'b'});
