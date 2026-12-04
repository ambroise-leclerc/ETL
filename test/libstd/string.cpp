/// @file test/libstd/string.cpp
/// @data 28/09/2016 22:23:53
/// @author Ambroise Leclerc
/// @brief BDD tests for <string>
//
// Copyright (c) 2016, Ambroise Leclerc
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

#define __Mock_Mock__
#include <memory>
#include <new>
#include <ranges>
#include <string>

using namespace std;

const auto std_string_subset_owns_null_terminated_storage_scenario =
    bdd::scenario("std::string owns null-terminated storage", "[libstd][string]", [] {
        string text("ETL");

        bdd::require(text.size() == 3);
        bdd::require(text.length() == 3);
        bdd::require_false(text.empty());
        bdd::require(text.front() == 'E');
        bdd::require(text.back() == 'L');
        bdd::require(text[1] == 'T');
        bdd::require(text.c_str()[3] == '\0');
        bdd::require(text == "ETL"sv);
    });

const auto std_string_subset_supports_embedded_friendly_growth_scenario =
    bdd::scenario("std::string supports embedded-friendly growth", "[libstd][string]", [] {
        string text("ET");

        text.reserve(8);
        bdd::require(text.capacity() >= 8);
        bdd::require(text == "ET"sv);

        text += 'L';
        text.append(" std");
        text.push_back('!');
        bdd::require(text == "ETL std!"sv);

        text.append(text.data(), 3);
        bdd::require(text == "ETL std!ETL"sv);

        text.resize(3);
        bdd::require(text == "ETL"sv);
        bdd::require(text.c_str()[3] == '\0');

        text.resize(5, '?');
        bdd::require(text == "ETL??"sv);

        text.clear();
        bdd::require(text.empty());
        bdd::require(text.size() == 0);
        bdd::require(text.c_str()[0] == '\0');
    });

const auto std_string_self_assign_scenario =
    bdd::scenario("std::string assigns and replaces from its own characters", "[libstd][string]", [] {
        string text("ABCDEFGH");
        text.assign(text.data() + 2, 4);
        bdd::require(text == "CDEF");
        text.insert(0, text);
        bdd::require(text == "CDEFCDEF");
        text.replace(1, 2, text.data() + 3, 4);
        bdd::require(text == "CFCDEFCDEF");
        text.replace(0, 6, text.data() + 4, 2);
        bdd::require(text == "EFCDEF");
        text.reserve(32);
        text.insert(2, text.data(), 6);
        bdd::require(text == "EFEFCDEFCDEF");
        text.replace(0, 2, text.data() + 4, 2);
        bdd::require(text == "CDEFCDEFCDEF");
        bdd::require(text.c_str()[text.size()] == '\0');
    });

const auto std_string_subset_handles_self_append_overlap_without_corrupting_data_scenario =
    bdd::scenario("std::string handles self-append overlap without corrupting data", "[libstd][string]", [] {
        string text("ABCDEFGH");
        text.reserve(13);
        bdd::require(text.capacity() >= 13);

        text.append(text.data() + 4, 5);

        bdd::require(text.size() == 13);
        bdd::require(text[8] == 'E');
        bdd::require(text[9] == 'F');
        bdd::require(text[10] == 'G');
        bdd::require(text[11] == 'H');
        bdd::require(text[12] == '\0');
    });

const auto std_string_subset_interoperates_with_string_view_and_move_semantics_scenario =
    bdd::scenario("std::string interoperates with string_view and move semantics", "[libstd][string]", [] {
        string source("embedded");
        string copy(source);
        string_view prefix("embed");

        bdd::require(copy == source);
        bdd::require(copy.starts_with(prefix));

        char buffer[5] = {};
        bdd::require(copy.copy(buffer, 4) == 4);
        bdd::require(string_view(buffer, 4) == "embe"sv);

        string tail = copy.substr(3, 5);
        bdd::require(tail == "edded"sv);

        string moved(std::move(copy));
        bdd::require(moved == "embedded"sv);
        // NOLINTNEXTLINE(bugprone-use-after-move): the moved-from state is checked
        bdd::require(copy.empty());
    });

namespace conformance {

struct Counters {
    int allocations = 0;
    int deallocations = 0;
    long outstanding = 0;
    int failAfter = -1; // number of allocations that still succeed, -1 for no failure
    int attempts = 0;
};

// Stateful allocator recording sizes, with failure injection and configurable propagation
template <typename T, bool Propagate> struct Tracking {
    using value_type = T;
    using propagate_on_container_copy_assignment = std::bool_constant<Propagate>;
    using propagate_on_container_move_assignment = std::bool_constant<Propagate>;
    using propagate_on_container_swap = std::bool_constant<Propagate>;
    template <typename U> struct rebind {
        using other = Tracking<U, Propagate>;
    };

    Counters *counters;
    explicit Tracking(Counters &c) noexcept : counters(&c) {}

    T *allocate(size_t n) {
        ++counters->attempts;
        if (counters->failAfter == 0)
            throw bad_alloc();
        if (counters->failAfter > 0)
            --counters->failAfter;
        ++counters->allocations;
        counters->outstanding += static_cast<long>(n);
        return allocator<T>{}.allocate(n);
    }
    void deallocate(T *p, size_t n) {
        ++counters->deallocations;
        counters->outstanding -= static_cast<long>(n);
        allocator<T>{}.deallocate(p, n);
    }
    friend bool operator==(const Tracking &x, const Tracking &y) noexcept { return x.counters == y.counters; }
};
template <bool Propagate> using Tracked = basic_string<char, char_traits<char>, Tracking<char, Propagate>>;

// A 16-bit size_type, as on AVR: length arithmetic must not wrap
template <typename T> struct Small {
    using value_type = T;
    using size_type = uint16_t;
    using difference_type = int16_t;
    Small() = default;
    T *allocate(size_type n) { return allocator<T>{}.allocate(n); }
    void deallocate(T *p, size_type n) { allocator<T>{}.deallocate(p, n); }
    friend bool operator==(const Small &, const Small &) noexcept { return true; }
};
using SmallString = basic_string<char, char_traits<char>, Small<char>>;

// The same size_type, counting the allocations
template <typename T> struct Narrow {
    using value_type = T;
    using size_type = uint16_t;
    using difference_type = int16_t;
    Counters *counters;
    T *allocate(size_type n) {
        ++counters->attempts;
        return allocator<T>{}.allocate(n);
    }
    void deallocate(T *p, size_type n) { allocator<T>{}.deallocate(p, n); }
    friend bool operator==(const Narrow &, const Narrow &) noexcept { return true; }
};

static_assert(!is_constructible_v<string, decltype(nullptr)> && !is_assignable_v<string &, decltype(nullptr)>);
static_assert(is_nothrow_move_constructible_v<string> && is_nothrow_move_assignable_v<string> && is_nothrow_swappable_v<string>);
static_assert(contiguous_iterator<string::iterator> && contiguous_iterator<string::const_iterator>);
static_assert(ranges::contiguous_range<string> && is_convertible_v<string::iterator, string::const_iterator>);
static_assert(!is_convertible_v<string::const_iterator, string::iterator>);

constexpr bool constant_evaluation() {
    string s = "hello";
    s += " world";
    s.insert(0, "[");
    s.push_back(']');
    s.erase(0, 1);
    s.pop_back();
    s.replace(0, 5, s, 6, 5);
    s.insert(s.begin(), s.size(), '.');
    s.erase(s.begin(), s.begin() + 11);
    string t = move(s) + '!';
    t.append(t.data(), 5);
    t.shrink_to_fit();
    return t == "world world!world" && t.size() == t.capacity();
}
static_assert(constant_evaluation());

// move, and the sources of splices, in constant evaluation: overlapping both ways, and from a literal
constexpr bool constant_moves() {
    char buffer[] = "abcdef";
    char_traits<char>::move(buffer + 2, buffer, 4);
    const bool right = string_view(buffer) == "ababcd";
    char_traits<char>::move(buffer, buffer + 2, 4);
    const bool left = string_view(buffer) == "abcdcd";
    char_traits<char>::move(buffer, "xy", 2);
    char_traits<char>::move(buffer, "", 0);
    string s = "abc";
    s.reserve(16);
    s.insert(1, s.data(), 3);
    s.replace(0, 1, s.data() + 3, 3);
    s.insert(0, "<");
    return right && left && string_view(buffer) == "xycdcd" && s == "<cbcabcbc";
}
static_assert(constant_moves());

// A contiguous range of "range" whose implicit conversion to a view reads "view"
struct RangeOrView {
    char text[5] = {'r', 'a', 'n', 'g', 'e'};
    constexpr const char *begin() const { return text; }
    constexpr const char *end() const { return text + 5; }
    operator string_view() = delete;
    constexpr operator string_view() const noexcept { return "view"; }
};

// An allocator which cannot provide anything, not even a terminator
template <typename T> struct Exhausted {
    using value_type = T;
    int *attempts;
    T *allocate(size_t n) {
        ++*attempts;
        return allocator<T>{}.allocate(n);
    }
    void deallocate(T *p, size_t n) { allocator<T>{}.deallocate(p, n); }
    size_t max_size() const noexcept { return 0; }
    friend bool operator==(const Exhausted &, const Exhausted &) noexcept { return true; }
};
static_assert(string().empty() && *string().c_str() == '\0');

} // namespace conformance

const auto std_string_construction_scenario = bdd::scenario("std::string construction and assignment", "[libstd][string]", [] {
    const string source("0123456789");
    const char *text = source.c_str();
    bdd::require(string(source, 7) == "789");
    bdd::require(string(source, 2, 3) == "234");
    bdd::require(string(string("abcdef"), 2) == "cdef");
    bdd::require(string(string("abcdef"), 2, 2) == "cd");
    bdd::require(string(string_view("view")) == "view");
    bdd::require(string(string_view("view"), 1, 2) == "ie");
    bdd::require(string(text, 3) == "012");
    bdd::require(string(3, 'x') == "xxx");
    bdd::require(string(text + 1, text + 4) == "123");
    bdd::require(string(source.rbegin(), source.rbegin() + 3) == "987");
    bdd::require(string(from_range, string_view("range")) == "range");
    bdd::require(string({'i', 'l'}) == "il");
    bdd::require("literal"s == "literal");
    const basic_string deduced(text, text + 2);
    const basic_string counted("abc", 2);
    const basic_string viewed(string_view("v"));
    bdd::require(deduced == "01" && counted == "ab" && viewed == "v");
    bdd::require_throws<out_of_range>([&] { static_cast<void>(string(source, 11)); });

    string s;
    s = "chars";
    bdd::require(s == "chars");
    s = 'c';
    bdd::require(s == "c");
    s = {'a', 'b'};
    bdd::require(s == "ab");
    s = string_view("view");
    bdd::require(s == "view");
    const string &self = s;
    s = self;
    bdd::require(s == "view");
    s.assign(source, 1, 2);
    bdd::require(s == "12");
    s.assign(string_view("abc"), 1);
    bdd::require(s == "bc");
    s.assign(source.begin(), source.begin() + 2);
    bdd::require(s == "01");
    s.assign_range(string_view("rg"));
    bdd::require(s == "rg");
});

const auto std_string_modifiers_scenario = bdd::scenario("std::string modifiers", "[libstd][string]", [] {
    string s("ad");
    s.insert(1, string("bc"));
    bdd::require(s == "abcd");
    s.insert(0, "__", 1);
    s.insert(s.size(), 2, '!');
    bdd::require(s == "_abcd!!");
    s.insert(1, string_view("xyz"), 1, 1);
    s.insert(2, s, 0, 2);
    bdd::require(s == "_y_yabcd!!");
    auto it = s.insert(s.begin(), '<');
    bdd::require(*it == '<');
    it = s.insert(s.end(), {'>', '>'});
    bdd::require(*it == '>' && s == "<_y_yabcd!!>>");
    it = s.insert_range(s.begin() + 1, string_view("r"));
    bdd::require(*it == 'r');
    it = s.erase(s.begin());
    bdd::require(*it == 'r');
    s.erase(0);
    bdd::require(s.empty());
    s.append("ab").append(string("cd"), 1).append(string_view("ef")).append(2, 'g').append({'h'});
    s.append_range(string_view("ij"));
    bdd::require(s == "abdefgghij");
    s += s;
    bdd::require(s == "abdefgghijabdefgghij");
    s.resize(5);
    s.replace(s.begin(), s.begin() + 2, "XYZ");
    bdd::require(s == "XYZdef");
    s.replace(s.begin(), s.end(), 2, 'q');
    bdd::require(s == "qq");
    const char *more = "123";
    s.replace(s.begin() + 1, s.begin() + 1, more, more + 3);
    bdd::require(s == "q123q");
    s.replace(s.begin(), s.begin() + 1, string_view("v"));
    s.replace_with_range(s.end() - 1, s.end(), string_view("end"));
    bdd::require(s == "v123end");
    s.replace(1, 3, s);
    bdd::require(s == "vv123endend");
    bdd::require(erase(s, 'v') == 2);
    bdd::require(erase_if(s, [](char c) { return c >= '0' && c <= '9'; }) == 3);
    bdd::require(s == "endend");
    bdd::require_throws<out_of_range>([&] { s.erase(7); });
    bdd::require_throws<out_of_range>([&] { s.insert(7, "a"); });
    bdd::require_throws<out_of_range>([&] { s.replace(7, 1, "a"); });
    bdd::require_throws<out_of_range>([&] { s.append(s, 7); });
    bdd::require_throws<out_of_range>([&] { static_cast<void>(s.at(6)); });
    bdd::require_throws<out_of_range>([&] { static_cast<void>(s.substr(7)); });
    char buffer[1];
    bdd::require_throws<out_of_range>([&] { static_cast<void>(s.copy(buffer, 1, 7)); });
    bdd::require(s == "endend" && s.substr(6).empty());
    s.resize_and_overwrite(8, [](char *p, size_t n) {
        p[6] = '?';
        p[7] = '?';
        return n - 1;
    });
    bdd::require(s == "endend?" && s.c_str()[7] == '\0');
});

const auto std_string_search_and_comparison_scenario =
    bdd::scenario("std::string search, comparison and concatenation", "[libstd][string]", [] {
        const string s("one two one");
        const string one("one");
        bdd::require(s.find(one) == 0 && s.find("one", 1) == 8 && s.find('w') == 5 && s.find(string_view("two")) == 4);
        bdd::require(s.rfind(one) == 8 && s.find_first_of("tw") == 4 && s.find_last_of('o') == 8);
        bdd::require(s.find_first_not_of("one") == 3 && s.find_last_not_of("eno") == 7 && s.find('z') == string::npos);
        bdd::require(s.compare(one) > 0 && s.compare(0, 3, one) == 0 && s.compare(8, 3, s, 0, 3) == 0);
        bdd::require(s.compare("one two one") == 0 && s.compare(4, 3, "twofold", 3) == 0);
        bdd::require(s.compare(string_view("p")) < 0);
        bdd::require(s.starts_with("one") && s.ends_with(one) && s.contains('t') && !s.contains("six"));

        bdd::require(one == "one" && "one" == one && one != "two" && one < "two" && "two" > one);
        bdd::require(one == string_view("one") && string_view("a") < one && (one <=> one) == 0 && one <= one);

        const string a("a"), b("b");
        bdd::require(a + b == "ab" && a + "c" == "ac" && "c" + a == "ca" && a + 'c' == "ac" && 'c' + a == "ca");
        bdd::require(string("x") + b == "xb" && a + string("x") == "ax" && string("x") + string("y") == "xy");
        bdd::require("c" + string("x") == "cx" && 'c' + string("x") == "cx" && string("x") + "c" == "xc");
        bdd::require(string("x") + 'c' == "xc");
        bdd::require(hash<string>{}(a) == hash<string_view>{}("a"));
    });

const auto std_string_allocator_scenario = bdd::scenario("std::string allocators, lifetime and failures", "[libstd][string]", [] {
    using namespace conformance;
    Counters first, second;
    {
        Tracked<false> a("allocator aware", Tracking<char, false>(first));
        Tracked<false> b(Tracking<char, false>{second});
        bdd::require(b.empty() && second.allocations == 0);
        b = a;
        bdd::require(b == "allocator aware" && b.get_allocator().counters == &second);
        b = move(a); // unequal allocators which do not propagate: the characters are copied
        bdd::require(b == "allocator aware" && b.get_allocator().counters == &second);
        Tracked<false> c(move(b), Tracking<char, false>(first));
        bdd::require(c == "allocator aware" && c.get_allocator().counters == &first);

        // A failed allocation leaves the string unchanged
        first.failAfter = 0;
        const char *before = c.data();
        bdd::require_throws<bad_alloc>([&] { c.append(100, 'x'); });
        bdd::require_throws<bad_alloc>([&] { c.insert(0, c); });
        bdd::require_throws<bad_alloc>([&] { c.replace(0, 1, c); });
        bdd::require_throws<bad_alloc>([&] { c.reserve(200); });
        bdd::require_throws<bad_alloc>([&] { c.push_back('x'); });
        bdd::require(c == "allocator aware" && c.data() == before);
        first.failAfter = -1;
        c.reserve(c.size() + 8); // so that shrink_to_fit has something to reallocate
        before = c.data();
        first.failAfter = 0;
        const int attempts = first.attempts;
        c.shrink_to_fit();
        bdd::require(first.attempts == attempts + 1, "shrink_to_fit tried to reallocate");
        bdd::require(c == "allocator aware" && c.data() == before);
        first.failAfter = -1;
    }
    bdd::require(first.outstanding == 0 && second.outstanding == 0);
    bdd::require(first.allocations == first.deallocations && second.allocations == second.deallocations);

    {
        Tracked<true> a("propagated", Tracking<char, true>(first));
        Tracked<true> b("other", Tracking<char, true>(second));
        a.swap(b);
        bdd::require(a == "other" && a.get_allocator().counters == &second && b.get_allocator().counters == &first);
        a = b;
        bdd::require(a == "propagated" && a.get_allocator().counters == &first);
        Tracked<true> c("third", Tracking<char, true>(second));
        a = move(c);
        bdd::require(a == "third" && a.get_allocator().counters == &second);
    }
    bdd::require(first.outstanding == 0 && second.outstanding == 0);
});

const auto std_string_size_boundaries_scenario = bdd::scenario("std::string 16-bit size boundaries", "[libstd][string]", [] {
    using conformance::SmallString;
    SmallString s;
    bdd::require(s.max_size() == 32766);
    bdd::require_throws<length_error>([&] { s.reserve(32767); });
    bdd::require_throws<length_error>([&] { s.resize(65535); });
    s.resize(32000, 'a');
    // 32000 + 767 exceeds max_size, 32000 + 65000 would wrap around 16 bits
    bdd::require_throws<length_error>([&] { s.append(767, 'b'); });
    bdd::require_throws<length_error>([&] { s.append(65000, 'b'); });
    bdd::require_throws<length_error>([&] { s.insert(0, s); });
    bdd::require_throws<length_error>([&] { static_cast<void>(s + s); });
    bdd::require_throws<length_error>([&] { s.replace(0, 1, 65535, 'b'); });
    bdd::require(s.size() == 32000);
    s.append(766, 'b');
    bdd::require(s.size() == 32766 && s.capacity() == 32766);
    bdd::require_throws<length_error>([&] { s.push_back('c'); });
});

const auto std_string_view_like_scenario =
    bdd::scenario("std::string converts view-like arguments implicitly", "[libstd][string]", [] {
        const conformance::RangeOrView t;
        bdd::require(string(t) == "view");
        string s;
        s = t;
        bdd::require(s == "view");
        bdd::require((s += t) == "viewview");
        bdd::require(s.assign(t, 1, 2) == "ie");
        bdd::require(s.append(t, 1, 2) == "ieie");
        bdd::require(s.assign(t).append(t) == "viewview");
        bdd::require(s.assign("..").insert(1, t, 0, 1) == ".v.");
        bdd::require(s.insert(0, t) == "view.v.");
        bdd::require(s.replace(0, 4, t, 2, 2) == "ew.v.");
        bdd::require(s.replace(0, 5, t) == "view");
        bdd::require(s.find(t) == 0 && s.rfind(t) == 0 && s.find_first_of(t) == 0 && s.find_last_of(t) == 3);
        bdd::require(s.find_first_not_of(t) == string::npos && s.find_last_not_of(t) == string::npos);
        bdd::require(s.compare(t) == 0 && s.compare(0, 4, t) == 0 && s.compare(0, 2, t, 0, 2) == 0);
    });

const auto std_string_oversized_range_scenario =
    bdd::scenario("std::string rejects a range longer than size_type before allocating", "[libstd][string]", [] {
        // 65537 is 1 once converted to a 16-bit size_type
        static char text[65537];
        conformance::Counters counters;
        using String = basic_string<char, char_traits<char>, conformance::Narrow<char>>;
        const conformance::Narrow<char> narrow{&counters};
        bdd::require_throws<length_error>(
            [&] { static_cast<void>(String(from_range, ranges::subrange(text, text + 65537), narrow)); });
        bdd::require_throws<length_error>([&] { static_cast<void>(String(text, text + 65537, narrow)); });
        String s("ab", narrow);
        const int attempts = counters.attempts;
        bdd::require_throws<length_error>([&] { s.append_range(ranges::subrange(text, text + 65537)); });
        bdd::require_throws<length_error>([&] { s.append(text, text + 65537); });
        bdd::require(s == "ab");
        bdd::require(counters.attempts == attempts, "nothing was allocated");
    });

const auto std_string_exhausted_allocator_scenario =
    bdd::scenario("std::string with an allocator which provides nothing", "[libstd][string]", [] {
        int attempts = 0;
        basic_string<char, char_traits<char>, conformance::Exhausted<char>> s(conformance::Exhausted<char>{&attempts});
        bdd::require(s.max_size() == 0 && s.empty());
        bdd::require_throws<length_error>([&] { s.reserve(1); });
        bdd::require_throws<length_error>([&] { s.push_back('a'); });
        bdd::require(attempts == 0);
    });
