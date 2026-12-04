// <array>, <bitset>, <string>, <string_view> and <vector> in constant evaluation, on every target
#include <array>
#include <bitset>
#include <string>
#include <string_view>
#include <vector>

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

constexpr bool vectors() {
    vector<int> v{1, 2, 3};
    v.insert(v.begin() + 1, 2, v[2]);
    v.emplace(v.begin(), v.back());
    erase(v, 3);
    v.shrink_to_fit();
    return v == vector<int>{1, 2} && v.capacity() == 2 && v < vector<int>{2};
}
static_assert(vectors());
// Sizes in bytes fit in difference_type (32767 bytes on AVR)
static_assert(vector<char>().max_size() == static_cast<size_t>(__PTRDIFF_MAX__));
static_assert(vector<long>().max_size() == static_cast<size_t>(__PTRDIFF_MAX__) / sizeof(long));
