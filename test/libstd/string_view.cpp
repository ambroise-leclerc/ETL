/// @file test/libstd/string_view.cpp
/// @data 26/03/2018 18:47:10
/// @author Ambroise Leclerc
/// @brief BDD tests for <string_view>
//
// Copyright (c) 2018, Ambroise Leclerc
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#include "../libstd_harness/bdd.h"

#include <array>
#include <ranges>
#include <string_view>

using namespace std;

TEST_CASE("Test of std::string_view", "[libstd][string_view]") {
    const char *str = "std::string_view";
    string_view v = str;
    CHECK(v.size() == 16);
    CHECK(v.length() == 16);
    CHECK(v.length() == 16);
    for (size_t index = 0; index < v.size(); ++index)
        CHECK(v[index] == str[index]);
    CHECK(v.compare("std::string_view") == 0);

    CHECK(v.starts_with('s'));
    CHECK(v.starts_with("std::s"));

    string_view v2("std::string");
    CHECK(v.starts_with(v2));
}

TEST_CASE("std::string_view element access and copy", "[libstd][string_view]") {
    string_view v("string_view");

    CHECK(v.at(0) == 's');
    CHECK(v.at(v.size() - 1) == 'w');
    CHECK_THROWS_AS(v.at(v.size()), out_of_range);
    CHECK(v.back() == 'w');

    char copied[8] = {};
    CHECK(v.copy(copied, 6) == 6);
    CHECK(string_view(copied, 6) == "string"sv);
    CHECK(v.copy(copied, sizeof(copied), 7) == 4);
    CHECK(string_view(copied, 4) == "view"sv);
    CHECK_THROWS_AS(v.copy(copied, sizeof(copied), v.size() + 1), out_of_range);

    CHECK(v.substr(7) == "view"sv);
    CHECK_THROWS_AS(v.substr(v.size() + 1), out_of_range);
}

TEST_CASE("std::string_view reverse iteration", "[libstd][string_view]") {
    string_view v("abc");
    char reversed[4] = {};
    size_t index = 0;

    for (auto it = v.rbegin(); it != v.rend(); ++it)
        reversed[index++] = *it;

    CHECK(index == 3);
    CHECK(string_view(reversed, 3) == "cba"sv);
    CHECK(*v.rbegin() == 'c');

    string_view empty;
    CHECK(empty.rbegin() == empty.rend());
    CHECK(empty.crbegin() == empty.crend());
}

TEST_CASE("std::string_view empty boundary behavior", "[libstd][string_view]") {
    string_view empty;
    CHECK(empty.empty());
    CHECK(empty.size() == 0);
    CHECK(empty.begin() == empty.end());
    CHECK(empty.cbegin() == empty.cend());
    CHECK_THROWS_AS(empty.at(0), out_of_range);
    CHECK(empty.substr(0).empty());
    CHECK_THROWS_AS(empty.substr(1), out_of_range);

    char untouched[2] = {'x', 'y'};
    CHECK(empty.copy(untouched, 2) == 0);
    CHECK(untouched[0] == 'x');
    CHECK(untouched[1] == 'y');

    CHECK(empty.find(""sv) == 0);
    CHECK(empty.rfind(""sv) == 0);
    CHECK(empty.find('x') == string_view::npos);
    CHECK(empty.find("x") == string_view::npos);
    CHECK(empty.find_first_of("x") == string_view::npos);
    CHECK(empty.find_last_of("x") == string_view::npos);
    CHECK(empty.find_first_not_of("") == string_view::npos);
    CHECK(empty.find_last_not_of("") == string_view::npos);

    string_view v("abc");
    CHECK(v.find(""sv, v.size()) == v.size());
    CHECK(v.find(""sv, v.size() + 1) == string_view::npos);
    CHECK(v.rfind(""sv) == v.size());
    CHECK(v.rfind("bc"sv, 99) == 1);
    CHECK(v.find_first_not_of("") == 0);
    CHECK(v.find_last_not_of("") == v.size() - 1);
}

TEST_CASE("std::string_view find functions", "[libstd][string_view]") {
    string_view v("original string with five words.");

    CHECK(v.find("string") == 9);
    CHECK(v.find("words.") == 26);
    CHECK(v.find("banana") == string_view::npos);

    string_view with("with");
    CHECK(v.find(with) == 16);

    CHECK(v.find(with, 10) == 16);

    string_view v2("string with four words.");
    CHECK(v.find(v2.substr(7, 4)) == 16);
}

TEST_CASE("std::string_view rfind functions", "[libstd][string_view]") {
    string_view v("String with multiple 'with' words within.");

    CHECK(v.find("with") == 7);
    CHECK(v.rfind("with") == 34);
    CHECK(v.substr(0, 34).rfind("with") == 22);
    CHECK(v.substr(0, 22).rfind("with") == 7);
    CHECK(v.find("banana") == string_view::npos);
    CHECK(v.find("String") == 0);

    string_view with("'with'");
    CHECK(v.find(with) == 21);
}

TEST_CASE("std::string_view find_first_of functions", "[libstd][string_view]") {
    string_view v("String with multiple 'with' words within.");

    CHECK(v.find_first_of("mdkz") == 12);
    CHECK(v.find_first_of('.') == v.size() - 1);

    string_view tiple("tiple");
    CHECK(v.find_first_of(tiple, 2) == 3);
}

TEST_CASE("std::string_view find_last_of functions", "[libstd][string_view]") {
    string_view v("String with multiple 'with' words within.");

    CHECK(v.find_last_of("mdkz") == 31);
    CHECK(v.find_last_of('.') == v.size() - 1);

    string_view tiple("tiple");
    CHECK(v.find_last_of(tiple, 34) == 24);
}

TEST_CASE("std::string_view find_first_not_of functions", "[libstd][string_view]") {
    string_view v("String with multiple 'with' words within.");

    CHECK(v.find_first_not_of("String wh") == 12);
    CHECK(v.find_first_not_of("'String whmulpeordswn") == v.size() - 1);
    CHECK(v.find_first_not_of('S') == 1);
}

TEST_CASE("std::string_view find_last_not_of functions", "[libstd][string_view]") {
    string_view v("String with multiple 'with' words within.");

    CHECK(v.find_last_not_of(". withn") == 32);
    CHECK(v.find_last_not_of('.') == v.size() - 2);
}

TEST_CASE("std::string_view comparisons", "[libstd][string_view]") {
    auto s1{"String1"sv};
    auto s2 = "String2"sv;
    string_view s3("String1 longer");
    string_view s4("String1");

    CHECK(s1 == s4);
    CHECK(s2 > s1);
    CHECK(s2 > s4);
    CHECK(s1 != s3);
    CHECK(s2 >= s1);
    CHECK(s4 >= s1);
    CHECK(s1 <= s2);
    CHECK(s1 <= s4);
}

TEST_CASE("std::string trim functions", "[libstd][string_view]") {
    const char *str = "   trim me";
    string_view v = str;
    CHECK(v.compare("   trim me") == 0);
    v.remove_prefix(std::min(v.find_first_not_of(" "), v.size()));

    CHECK(v.compare("trim me") == 0);
}

namespace conformance {

constexpr std::string_view text("abcabc");
static_assert(text == "abcabc" && "abcabc" == text && text != "abc" && "abd" > text && text < "abd" && text >= "abcabc");
static_assert((text <=> "abcabc") == 0 && ("abb" <=> text) < 0 && std::is_same_v<decltype(text <=> text), std::strong_ordering>);
static_assert(text.starts_with("abc") && text.ends_with("abc") && text.ends_with('c') && !text.ends_with("ab"));
static_assert(text.contains("ca") && text.contains('b') && !text.contains("cc") && text.contains(""));
static_assert(!std::string_view().starts_with('a') && !std::string_view().ends_with('a'));
static_assert(std::string_view().data() == nullptr && std::string_view().max_size() == static_cast<size_t>(-1));
static_assert(!std::is_constructible_v<std::string_view, decltype(nullptr)>);
static_assert(text.rfind('a') == 3 && text.rfind('a', 2) == 0 && text.find_last_not_of("c", 99) == 4);

constexpr char letters[] = {'x', 'y', 'z'};
static_assert(std::string_view(letters, letters + 3) == "xyz");
static_assert(std::string_view(std::array<char, 2>{'h', 'i'}).size() == 2);
static_assert(std::is_constructible_v<std::string_view, std::array<char, 2> &>);
static_assert(!std::is_convertible_v<std::array<char, 2> &, std::string_view>);
static_assert(std::ranges::view<std::string_view> && std::ranges::borrowed_range<std::string_view>);
static_assert(std::ranges::contiguous_range<std::string_view>);

static_assert(u8"a"sv == u8"a" && u"b"sv < u"c" && U"d"sv != U"e" && L"f"sv == L"f");
static_assert(std::char_traits<char>::lt('a', static_cast<char>(0x80)));
static_assert(std::char_traits<char>::to_int_type(static_cast<char>(0xff)) != std::char_traits<char>::eof());

// [char.traits.specializations]: the member types of each specialization
template <typename CharT, typename IntType> constexpr bool traits_types() {
    using traits = std::char_traits<CharT>;
    return std::is_same_v<typename traits::char_type, CharT> && std::is_same_v<typename traits::int_type, IntType> &&
           std::is_same_v<typename traits::off_type, std::streamoff> &&
           std::is_same_v<typename traits::pos_type, std::fpos<std::mbstate_t>> &&
           std::is_same_v<typename traits::state_type, std::mbstate_t> &&
           std::is_same_v<typename traits::comparison_category, std::strong_ordering>;
}
static_assert(traits_types<char, int>() && traits_types<wchar_t, __WINT_TYPE__>());
static_assert(traits_types<char8_t, unsigned int>() && traits_types<char16_t, std::uint_least16_t>());
static_assert(traits_types<char32_t, std::uint_least32_t>());
static_assert(std::is_same_v<std::streampos, std::char_traits<char>::pos_type> &&
              std::is_same_v<std::wstreampos, std::char_traits<wchar_t>::pos_type> &&
              std::is_same_v<std::u8streampos, std::char_traits<char8_t>::pos_type> &&
              std::is_same_v<std::u16streampos, std::char_traits<char16_t>::pos_type> &&
              std::is_same_v<std::u32streampos, std::char_traits<char32_t>::pos_type>);
static_assert(std::is_signed_v<std::streamoff> && std::is_integral_v<std::streamoff>);

// No code unit has the value of eof(), up to the last one, and not_eof() only changes eof()
template <typename CharT> constexpr bool traits_eof(CharT last) {
    using traits = std::char_traits<CharT>;
    return !traits::eq_int_type(traits::to_int_type(last), traits::eof()) &&
           !traits::eq_int_type(traits::to_int_type(CharT()), traits::eof()) &&
           !traits::eq_int_type(traits::not_eof(traits::eof()), traits::eof()) &&
           traits::eq_int_type(traits::not_eof(traits::to_int_type(CharT('a'))), traits::to_int_type(CharT('a'))) &&
           traits::eq(traits::to_char_type(traits::to_int_type(CharT('a'))), CharT('a')) && noexcept(traits::eof());
}
static_assert(traits_eof(static_cast<char>(0xFF)) && traits_eof(static_cast<char8_t>(0xFF)));
static_assert(traits_eof(static_cast<char16_t>(0xFFFE)) && traits_eof(static_cast<char32_t>(0x10FFFF)));
// Every char16_t is a value of its int_type: eof() is the code unit 0xFFFF, a noncharacter, and the conversions lose
// no code unit
static_assert(std::char_traits<char16_t>::to_char_type(std::char_traits<char16_t>::to_int_type(u'\xFFFF')) == u'\xFFFF');
static_assert(std::char_traits<char16_t>::to_char_type(std::char_traits<char16_t>::to_int_type(u'\xFFFD')) == u'\xFFFD');
// A wchar_t of 16 bits, as on AVR, has no spare value for eof(): avr-libc defines no WEOF
static_assert(traits_eof(static_cast<wchar_t>(sizeof(wchar_t) > 2 ? 0x10FFFF : 0x7FFF)));

// [fpos.operations]
constexpr bool positions() {
    std::streampos p(5);
    std::streampos q = p + 3;
    bool ok = q - p == 3 && std::streamoff(q) == 8 && q != p && q - 3 == p && p == std::streampos(5);
    q -= 8;
    p += 2;
    ok = ok && q == std::streampos() && std::streamoff(p) == 7;
    const std::mbstate_t state = p.state();
    p.state(state);
    const std::streamoff offset = p; // a position converts to its offset, and back
    const std::streampos back = offset;
    return ok && back == p;
}
static_assert(positions());

constexpr bool modifies() {
    std::string_view a = "hello", b = "world";
    a.remove_prefix(1);
    b.remove_suffix(1);
    a.swap(b);
    char buffer[3]{};
    return a == "worl" && b == "ello" && a.copy(buffer, 3, 1) == 3 && buffer[0] == 'o' && a.substr(1, 2) == "or" &&
           a.compare(1, 2, "orange", 2) == 0;
}
static_assert(modifies());

} // namespace conformance

const auto string_view_access_scenario = bdd::scenario("std::string_view checked access and hash", "[libstd][string_view]", [] {
    const string_view v("abc");
    bdd::require_throws<out_of_range>([&] { static_cast<void>(v.at(3)); });
    bdd::require_throws<out_of_range>([&] { static_cast<void>(v.substr(4)); });
    bdd::require_throws<out_of_range>([&] { static_cast<void>(v.compare(4, 1, "a")); });
    const char other[] = "abc";
    bdd::require(hash<string_view>{}(v) == hash<string_view>{}(string_view(other)));
});

namespace conformance {
constexpr std::array<char16_t, 1> wide{u'w'};
static_assert(std::is_same_v<decltype(std::basic_string_view(letters, letters + 1)), std::string_view>);
static_assert(std::is_same_v<decltype(std::basic_string_view(wide)), std::u16string_view>);
} // namespace conformance
