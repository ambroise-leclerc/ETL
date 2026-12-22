/// @brief basic_string on the target: the code which the other string suites check on the host and in constant
/// evaluation runs here on a simulated ATmega328P, with its 16-bit sizes and its 2 KiB of memory. The host runs it too.
#include "../libstd_harness/harness.h"

#include <stdint.h>
#include <string>
#include <string_view>
#include <utility>

using std::string;
using std::string_view;

namespace {

// The text expected, followed by its terminator, within the capacity
bool holds(const string &s, const char *expected) {
    return string_view(s.data(), s.size()) == string_view(expected) && s.c_str()[s.size()] == '\0' && s.size() <= s.capacity();
}

} // namespace

TEST_CASE("string construction and assignment") {
    const string none;
    CHECK(holds(none, ""));
    CHECK_EQ(none.capacity(), 0U);
    CHECK_EQ(none.max_size(), static_cast<size_t>(PTRDIFF_MAX) - 1);
    const string text("target");
    string copy(text);
    CHECK(holds(copy, "target"));
    CHECK(copy.data() != text.data());
    const char *buffer = copy.data();
    string moved(std::move(copy));
    CHECK(holds(moved, "target"));
    CHECK(moved.data() == buffer);
    CHECK(holds(string(3, 'x'), "xxx"));
    CHECK(holds(string("target", 3), "tar"));
    CHECK(holds(string(text, 2, 3), "rge"));
    CHECK(holds(string(string_view("a view")), "a view"));
    CHECK(holds(string(text.rbegin(), text.rend()), "tegrat"));
    CHECK(holds(string({'i', 'l'}), "il"));
    moved = "a longer value than before";
    CHECK(holds(moved, "a longer value than before"));
    moved = text;
    CHECK(holds(moved, "target"));
    moved = string("moved");
    CHECK(holds(moved, "moved"));
    moved = 'c';
    CHECK(holds(moved, "c"));
    moved.assign(text, 3).assign(moved.data() + 1, 2);
    CHECK(holds(moved, "et"));
}

TEST_CASE("string growth and capacity") {
    string s;
    for (uint8_t i = 0; i < 60; ++i) {
        s.push_back(static_cast<char>('a' + i % 26));
        CHECK(s.c_str()[i + 1] == '\0');
    }
    CHECK_EQ(s.size(), 60U);
    CHECK(s.capacity() >= 60);
    CHECK(s[0] == 'a' && s[25] == 'z' && s[59] == 'h');
    s.resize(4);
    CHECK(holds(s, "abcd"));
    s.shrink_to_fit();
    CHECK_EQ(s.capacity(), 4U);
    s.reserve(20);
    CHECK(s.capacity() >= 20);
    s.resize(6, '!');
    CHECK(holds(s, "abcd!!"));
    s.resize_and_overwrite(8, [](char *p, size_t n) {
        p[6] = '?';
        return n - 1;
    });
    CHECK(holds(s, "abcd!!?"));
    s.clear();
    CHECK(holds(s, ""));
    s.shrink_to_fit();
    CHECK_EQ(s.capacity(), 0U);
}

TEST_CASE("string append, insert, erase and replace") {
    string s("ad");
    s.insert(1, "bc").append("ef", 2).append(2, 'g');
    CHECK(holds(s, "abcdefgg"));
    s += string_view("hi");
    s += 'j';
    CHECK(holds(s, "abcdefgghij"));
    s.erase(6, 1).erase(s.begin());
    s.pop_back();
    CHECK(holds(s, "bcdefghi"));
    s.replace(1, 2, "CD").replace(0, 1, 3, '-').replace(s.end() - 1, s.end(), string("IJK"));
    CHECK(holds(s, "---CDefghIJK"));
    const auto inserted = s.insert(s.begin() + 3, {'<', '>'});
    CHECK(*inserted == '<');
    CHECK(holds(s, "---<>CDefghIJK"));
    // From its own characters, without and with room for them
    s.assign("abcdef");
    s.shrink_to_fit();
    s.insert(2, s.data() + 1, 3);
    CHECK(holds(s, "abbcdcdef"));
    s.reserve(40);
    s.replace(0, 3, s.data() + 5, 4);
    CHECK(holds(s, "cdefcdcdef"));
    s.append(s);
    CHECK(holds(s, "cdefcdcdefcdefcdcdef"));
    s.replace(2, 16, s.data(), 2);
    CHECK(holds(s, "cdcdef"));
    s.insert(0, s);
    CHECK(holds(s, "cdcdefcdcdef"));
}

TEST_CASE("string search, comparison and concatenation") {
    const string s("one two one");
    CHECK_EQ(s.find("one", 1), 8U);
    CHECK_EQ(s.rfind('o'), 8U);
    CHECK_EQ(s.find_first_of("tw"), 4U);
    CHECK_EQ(s.find_last_not_of("eno"), 7U);
    CHECK(s.find('z') == string::npos);
    CHECK_EQ(string::npos, static_cast<size_t>(-1));
    CHECK(s.starts_with("one") && s.ends_with('e') && s.contains("two") && !s.contains("six"));
    CHECK(s.compare(4, 3, "two") == 0 && s.compare("one") > 0 && s.compare(0, 3, s, 8, 3) == 0);
    const string one = s.substr(8);
    CHECK(holds(one, "one"));
    CHECK(one == "one" && one != s && one < s && s > "one" && (one <=> one) == 0);
    CHECK(holds(one + ' ' + s.substr(4, 3) + "!", "one two!"));
    CHECK(holds('<' + string("moved") + '>', "<moved>"));
    string left("left"), right("right");
    swap(left, right);
    CHECK(holds(left, "right") && holds(right, "left"));
    CHECK_EQ(erase(left, 'r'), 1U);
    CHECK_EQ(erase_if(right, [](char c) { return c < 'g'; }), 2U);
    CHECK(holds(left, "ight") && holds(right, "lt"));
    CHECK_EQ(std::hash<string>()(one), std::hash<string_view>()("one"));
    using namespace std::string_literals;
    CHECK_EQ("with\0null"s.size(), 9U);
}

TEST_CASE("string of 16-bit and 32-bit characters") {
    std::u16string wide(u"wide");
    wide.append(2, u'!').insert(0, u"16-bit ");
    CHECK(wide == u"16-bit wide!!");
    CHECK_EQ(wide.find(u'w'), 7U);
    std::u32string wider(U"32");
    wider += U"-bit";
    wider.replace(0, 2, 1, U'8');
    CHECK(wider == U"8-bit");
    CHECK_EQ(wider.size(), 5U);
}
