/// @brief What basic_string guarantees when an operation cannot be done: positions out of range, lengths above
/// max_size() with the arithmetic of narrow sizes, allocations and sources which fail. The string is unchanged then.
/// Also the conversions of the arguments and the use of the traits.
#include "../libstd_harness/bdd.h"

#include "string_fixtures.h"

#include <cstddef>
#include <iterator>
#include <memory>
#include <new>
#include <ranges>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

using namespace std;
using namespace string_fixtures;

namespace {

// The value, the buffer and the capacity of a string of char
template <typename S> struct Snapshot {
    string text;
    const char *data;
    typename S::size_type capacity;
    explicit Snapshot(const S &s) : text(s.data(), s.size()), data(s.data()), capacity(s.capacity()) {}
    bool matches(const S &s) const {
        return string_view(s.data(), s.size()) == text && s.data() == data && s.capacity() == capacity &&
               s.c_str()[s.size()] == '\0';
    }
};

// The operation throws Exception and leaves s as it was
template <typename Exception, typename S, typename Operation>
void rejects(S &s, Operation operation, const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    const Snapshot<S> before(s);
    bool thrown = false;
    try {
        operation();
        // NOLINTNEXTLINE(bugprone-empty-catch): any other exception leaves thrown false
    } catch (const Exception &) { thrown = true; } catch (...) {
    }
    bdd::require(thrown, "the exception expected", file, line);
    bdd::require(before.matches(s), "the string is unchanged", file, line);
}

using FailingAllocator = Stateful<char, false, false, false>;
using Failing = basic_string<char, char_traits<char>, FailingAllocator>;

// Runs the operation on a new string of 12 characters with its n-th allocation failing, for n = 0, 1, ... until none
// fails. Every failure leaves the string unchanged and loses no memory. With room, the string has spare capacity.
template <typename Operation>
void survives(Operation operation, bool room = false, const char *file = __builtin_FILE(), int line = __builtin_LINE()) {
    const int live = stats.live;
    int failures = 0;
    for (int n = 0;; ++n) {
        bool failed = false;
        {
            Failing s("initial text", FailingAllocator(1));
            if (room)
                s.reserve(64);
            const Snapshot<Failing> before(s);
            stats.fuse = n;
            try {
                operation(s);
            } catch (const bad_alloc &) { failed = true; }
            stats.fuse = -1;
            if (failed)
                bdd::require(before.matches(s), "the string is unchanged by the failure", file, line);
        }
        bdd::require(stats.live == live && stats.foreign == 0, "no memory is lost", file, line);
        if (!failed)
            break;
        ++failures;
    }
    bdd::require(failures > 0, "the operation allocates", file, line);
}

struct Broken {};
// An input iterator whose reads fail once the countdown is over
struct Fragile {
    using iterator_category = input_iterator_tag;
    using value_type = char;
    using difference_type = ptrdiff_t;
    using pointer = const char *;
    using reference = char;
    const char *p = nullptr;
    int *countdown = nullptr;
    char operator*() const {
        if (*countdown == 0)
            throw Broken();
        --*countdown;
        return *p;
    }
    Fragile &operator++() {
        ++p;
        return *this;
    }
    Fragile operator++(int) {
        auto old = *this;
        ++p;
        return old;
    }
    friend bool operator==(const Fragile &a, const Fragile &b) { return a.p == b.p; }
};
struct FragileRange {
    const char *text;
    int *countdown;
    Fragile begin() const { return Fragile{text, countdown}; }
    Fragile end() const { return Fragile{text + 8, countdown}; }
};

} // namespace

const auto string_out_of_range_scenario =
    bdd::scenario("std::string rejects the positions after its end", "[libstd][string]", [] {
        string s("abcdef");
        const string &c = s;
        const string other("xyz");
        const string_view view("xyz");
        const ViewLike<char> like{"xyz"};
        const allocator<char> a;
        char buffer[2];

        bdd::when("a constructor takes a position", [&] {
            rejects<out_of_range>(s, [&] { static_cast<void>(string(c, 7)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(c, 7, a)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(c, 7, 1)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(c, 7, 1, a)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(string(c), 7)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(string(c), 7, a)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(string(c), 7, 1)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(string(c), 7, 1, a)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(view, 4, 1)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(string(like, 4, 1, a)); });
            // The source of a failed move keeps its value
            string source("source");
            rejects<out_of_range>(source, [&] { static_cast<void>(string(std::move(source), 7)); });
        });
        bdd::when("an element is accessed with at", [&] {
            rejects<out_of_range>(s, [&] { static_cast<void>(s.at(6)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.at(6)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(s.at(string::npos)); });
            string empty;
            rejects<out_of_range>(empty, [&] { static_cast<void>(empty.at(0)); });
        });
        bdd::when("append and assign take a position in their source", [&] {
            rejects<out_of_range>(s, [&] { s.append(other, 4); });
            rejects<out_of_range>(s, [&] { s.append(other, 4, 1); });
            rejects<out_of_range>(s, [&] { s.append(view, 4); });
            rejects<out_of_range>(s, [&] { s.append(like, 4, 1); });
            rejects<out_of_range>(s, [&] { s.append(s, 7); });
            rejects<out_of_range>(s, [&] { s.assign(other, 4); });
            rejects<out_of_range>(s, [&] { s.assign(other, 4, 1); });
            rejects<out_of_range>(s, [&] { s.assign(view, 4); });
            rejects<out_of_range>(s, [&] { s.assign(like, 4, 1); });
            rejects<out_of_range>(s, [&] { s.assign(s, 7); });
        });
        bdd::when("insert takes a position, in the string or in its source", [&] {
            rejects<out_of_range>(s, [&] { s.insert(7, other); });
            rejects<out_of_range>(s, [&] { s.insert(7, other, 0); });
            rejects<out_of_range>(s, [&] { s.insert(0, other, 4); });
            rejects<out_of_range>(s, [&] { s.insert(7, other, 0, 1); });
            rejects<out_of_range>(s, [&] { s.insert(0, other, 4, 1); });
            rejects<out_of_range>(s, [&] { s.insert(7, view); });
            rejects<out_of_range>(s, [&] { s.insert(7, like); });
            rejects<out_of_range>(s, [&] { s.insert(7, view, 0); });
            rejects<out_of_range>(s, [&] { s.insert(0, view, 4); });
            rejects<out_of_range>(s, [&] { s.insert(7, like, 0, 1); });
            rejects<out_of_range>(s, [&] { s.insert(0, like, 4, 1); });
            rejects<out_of_range>(s, [&] { s.insert(7, "p", 1); });
            rejects<out_of_range>(s, [&] { s.insert(7, "p"); });
            rejects<out_of_range>(s, [&] { s.insert(7, 1, 'c'); });
            rejects<out_of_range>(s, [&] { s.insert(7, s); });
            rejects<out_of_range>(s, [&] { s.insert(0, s, 7); });
        });
        bdd::when("erase and replace take a position", [&] {
            rejects<out_of_range>(s, [&] { s.erase(7); });
            rejects<out_of_range>(s, [&] { s.erase(7, 0); });
            rejects<out_of_range>(s, [&] { s.erase(string::npos); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, other); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, other, 0); });
            rejects<out_of_range>(s, [&] { s.replace(0, 1, other, 4); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, other, 0, 1); });
            rejects<out_of_range>(s, [&] { s.replace(0, 1, other, 4, 1); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, view); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, like); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, view, 0); });
            rejects<out_of_range>(s, [&] { s.replace(0, 1, view, 4); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, like, 0, 1); });
            rejects<out_of_range>(s, [&] { s.replace(0, 1, like, 4, 1); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, "p", 1); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, "p"); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, 1, 'c'); });
            rejects<out_of_range>(s, [&] { s.replace(7, 0, s); });
            rejects<out_of_range>(s, [&] { s.replace(0, 1, s, 7); });
        });
        bdd::when("copy, substr and compare take a position", [&] {
            rejects<out_of_range>(s, [&] { static_cast<void>(c.copy(buffer, 1, 7)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.substr(7)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.substr(7, 1)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(std::move(s).substr(7)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(7, 0, view)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(7, 0, like)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(7, 0, view, 0)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(0, 1, view, 4)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(0, 1, like, 4, 1)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(7, 0, other)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(7, 0, other, 0)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(0, 1, other, 4)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(0, 1, other, 4, 1)); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(7, 0, "p")); });
            rejects<out_of_range>(s, [&] { static_cast<void>(c.compare(7, 0, "p", 1)); });
        });
        bdd::then("the end itself is a position", [&] {
            bdd::require(string(c, 6).empty() && c.substr(6).empty() && c.compare(6, 0, "") == 0 && c.copy(buffer, 1, 6) == 0);
            bdd::require(s.insert(6, "g") == "abcdefg" && s.replace(7, 0, "h") == "abcdefgh" && s.erase(8) == "abcdefgh");
            bdd::require(s.append(other, 3) == "abcdefgh" && s.at(7) == 'h');
        });
    });

const auto string_narrow_length_scenario =
    bdd::scenario("std::string of 8-bit sizes rejects the lengths above 126", "[libstd][string]", [] {
        using T = basic_string<char, char_traits<char>, Tiny<char>>;
        static char big[300];
        for (char &character : big)
            character = 'b';
        big[299] = '\0';
        const string_view v27(big, 27), v28(big, 28), v255(big, 255), v256(big, 256);
        T s(100, 'a');
        const T b27(27, 'b'), b40(40, 'b');
        bdd::require(s.max_size() == 126 && s.size() == 100);

        bdd::when("the capacity or the size is set", [&] {
            rejects<length_error>(s, [&] { s.reserve(127); });
            rejects<length_error>(s, [&] { s.reserve(255); });
            rejects<length_error>(s, [&] { s.resize(127); });
            rejects<length_error>(s, [&] { s.resize(255, 'x'); });
            rejects<length_error>(s, [&] { s.resize_and_overwrite(127, [](char *, uint8_t n) { return n; }); });
        });
        bdd::when("characters are appended", [&] {
            rejects<length_error>(s, [&] { s.append(27, 'x'); });
            // 100 + 200 is 44 in 8 bits
            rejects<length_error>(s, [&] { s.append(200, 'x'); });
            rejects<length_error>(s, [&] { s.append(255, 'x'); });
            rejects<length_error>(s, [&] { s.append(b27); });
            rejects<length_error>(s, [&] { s.append(b40, 10); });
            rejects<length_error>(s, [&] { s.append(b40, 1, 27); });
            rejects<length_error>(s, [&] { s.append(v27); });
            // A view may be longer than the size type counts: 256 is 0 in 8 bits
            rejects<length_error>(s, [&] { s.append(v255); });
            rejects<length_error>(s, [&] { s.append(v256); });
            rejects<length_error>(s, [&] { s.append(v256, 229); });
            rejects<length_error>(s, [&] { s.append(v256, 1, 27); });
            rejects<length_error>(s, [&] { s.append(big, 27); });
            rejects<length_error>(s, [&] { s.append(big); });
            rejects<length_error>(s, [&] { s.append(big, big + 27); });
            rejects<length_error>(s, [&] { s.append(big, big + 256); });
            rejects<length_error>(s, [&] { s.append(InputChars<char>{big}, InputChars<char>{big + 27}); });
            rejects<length_error>(s, [&] { s.append_range(v27); });
            rejects<length_error>(s, [&] { s.append_range(v256); });
            rejects<length_error>(s, [&] { s.append_range(UntilNull<char>{big}); });
            rejects<length_error>(s, [&] { s += b27; });
            rejects<length_error>(s, [&] { s += v27; });
            rejects<length_error>(s, [&] { s += big; });
            rejects<length_error>(s, [&] { s.append(s); });
            rejects<length_error>(s, [&] { s += s; });
        });
        bdd::when("the value is assigned", [&] {
            rejects<length_error>(s, [&] { s.assign(127, 'x'); });
            rejects<length_error>(s, [&] { s.assign(v256); });
            rejects<length_error>(s, [&] { s.assign(v255, 0, 127); });
            rejects<length_error>(s, [&] { s.assign(big); });
            rejects<length_error>(s, [&] { s.assign(big, 127); });
            rejects<length_error>(s, [&] { s.assign(big, big + 127); });
            rejects<length_error>(s, [&] { s.assign(InputChars<char>{big}, InputChars<char>{big + 127}); });
            rejects<length_error>(s, [&] { s.assign_range(v255); });
            rejects<length_error>(s, [&] { s = v256; });
            rejects<length_error>(s, [&] { s = big; });
        });
        bdd::when("characters are inserted", [&] {
            rejects<length_error>(s, [&] { s.insert(0, 27, 'x'); });
            rejects<length_error>(s, [&] { s.insert(0, 200, 'x'); });
            rejects<length_error>(s, [&] { s.insert(50, b27); });
            rejects<length_error>(s, [&] { s.insert(50, b40, 13); });
            rejects<length_error>(s, [&] { s.insert(50, b40, 0, 27); });
            rejects<length_error>(s, [&] { s.insert(0, v27); });
            rejects<length_error>(s, [&] { s.insert(0, v256); });
            rejects<length_error>(s, [&] { s.insert(0, v256, 1, 27); });
            rejects<length_error>(s, [&] { s.insert(0, big, 27); });
            rejects<length_error>(s, [&] { s.insert(0, big); });
            rejects<length_error>(s, [&] { s.insert(s.begin(), 27, 'x'); });
            rejects<length_error>(s, [&] { s.insert(s.begin(), big, big + 27); });
            rejects<length_error>(s, [&] { s.insert(s.begin(), InputChars<char>{big}, InputChars<char>{big + 27}); });
            rejects<length_error>(s, [&] { s.insert_range(s.begin(), v27); });
            rejects<length_error>(s, [&] { s.insert_range(s.begin(), UntilNull<char>{big}); });
            rejects<length_error>(s, [&] { s.insert(0, s); });
            rejects<length_error>(s, [&] { s.insert(s.begin(), s.begin(), s.end()); });
        });
        bdd::when("characters are replaced", [&] {
            rejects<length_error>(s, [&] { s.replace(0, 1, 28, 'x'); });
            rejects<length_error>(s, [&] { s.replace(0, 1, 255, 'x'); });
            rejects<length_error>(s, [&] { s.replace(0, 13, b40); });
            rejects<length_error>(s, [&] { s.replace(0, 1, b40, 12); });
            rejects<length_error>(s, [&] { s.replace(0, 1, b40, 0, 28); });
            rejects<length_error>(s, [&] { s.replace(0, 1, v28); });
            rejects<length_error>(s, [&] { s.replace(0, 100, v256); });
            rejects<length_error>(s, [&] { s.replace(0, 1, v256, 1, 28); });
            rejects<length_error>(s, [&] { s.replace(0, 1, big, 28); });
            rejects<length_error>(s, [&] { s.replace(0, 1, big); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.begin() + 1, b40); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.begin() + 1, v28); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.begin() + 1, big, 28); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.begin() + 1, big); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.begin() + 1, 28, 'x'); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.begin() + 1, big, big + 28); });
            rejects<length_error>(s, [&] { s.replace_with_range(s.begin(), s.begin() + 1, v28); });
            rejects<length_error>(s, [&] { s.replace(0, 1, s); });
            // One character less fits
            bdd::require(s.replace(0, 1, 27, 'x').size() == 126);
        });
        bdd::when("the string is full", [&] {
            s.resize(126, 'z');
            bdd::require(s.size() == 126 && s.capacity() == 126);
            rejects<length_error>(s, [&] { s.push_back('c'); });
            rejects<length_error>(s, [&] { s += 'c'; });
            rejects<length_error>(s, [&] { s += {'c'}; });
            rejects<length_error>(s, [&] { s.append(1, 'c'); });
            rejects<length_error>(s, [&] { s.append({'c', 'd'}); });
            rejects<length_error>(s, [&] { s.insert(s.begin(), 'c'); });
            rejects<length_error>(s, [&] { s.insert(s.end(), {'c'}); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.begin(), {'c'}); });
            rejects<length_error>(s, [&] { s.resize(127); });
            rejects<length_error>(s, [&] { static_cast<void>(s + 'c'); });
            rejects<length_error>(s, [&] { static_cast<void>('c' + s); });
            rejects<length_error>(s, [&] { static_cast<void>(s + "c"); });
            rejects<length_error>(s, [&] { static_cast<void>("c" + s); });
            // What keeps the length is done
            bdd::require(s.replace(0, 2, 2, 'y').size() == 126 && s.insert(0, "").size() == 126 && s[0] == 'y');
            s.pop_back();
            s.push_back('w');
            bdd::require(s.size() == 126 && s.back() == 'w' && s.c_str()[126] == '\0');
        });
        bdd::when("strings are constructed or concatenated", [&] {
            const Tiny<char> a;
            rejects<length_error>(s, [&] { static_cast<void>(T(127, 'x')); });
            rejects<length_error>(s, [&] { static_cast<void>(T(255, 'x', a)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(big, 127)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(big)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(big, a)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(v256)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(v255, a)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(v256, 0, 200)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(big, big + 127)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(big, big + 256, a)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(InputChars<char>{big}, InputChars<char>{big + 127})); });
            rejects<length_error>(s, [&] { static_cast<void>(T(from_range, v256)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(from_range, UntilNull<char>{big}, a)); });
            rejects<length_error>(s, [&] { static_cast<void>(s + s); });
            rejects<length_error>(s, [&] { static_cast<void>(s + b27); });
            rejects<length_error>(s, [&] { static_cast<void>(T(s) + b27); });
            rejects<length_error>(s, [&] { static_cast<void>(b27 + T(s)); });
            rejects<length_error>(s, [&] { static_cast<void>(T(s) + T(b27)); });
            rejects<length_error>(s, [&] { static_cast<void>(s + big); });
            rejects<length_error>(s, [&] { static_cast<void>(big + s); });
            rejects<length_error>(s, [&] { static_cast<void>(T(s) + big); });
            rejects<length_error>(s, [&] { static_cast<void>(big + T(s)); });
            // The longest strings there are
            bdd::require(T(v256, 130, 255).size() == 126 && T(big, 126).size() == 126 && (s + T(26, 'c')).size() == 126);
        });
        bdd::then("searches and comparisons take arguments of any length", [&] {
            bdd::require(s.find(v256) == T::npos && s.rfind(v256) == T::npos && s.compare(v256) < 0 && !s.contains(v256));
            bdd::require(s.find('a', 255) == T::npos && s.rfind('a', 255) == 99 && s.compare(0, 255, s) == 0);
            bdd::require(T(v256, 0, 126).find_first_of(big) == 0 && s.find_first_not_of(v256) == 0 && s.substr(0, 255) == s);
            char characters[130];
            bdd::require(s.copy(characters, 255) == 100 && s.copy(characters, 255, 99) == 1);
        });
    });

const auto string_wrapping_length_scenario =
    bdd::scenario("std::string rejects the counts which wrap around its size type", "[libstd][string]", [] {
        bdd::given("sizes of 32 bits and an allocator of 60 characters", [] {
            using W = basic_string<char, char_traits<char>, Wrapping<char>>;
            int attempts = 0;
            const Wrapping<char> a(60, &attempts);
            W s("0123456789", a);
            const unsigned huge = W::npos;
            bdd::require(s.max_size() == 59 && attempts == 1);
            // 10 + (huge - 5) is 4, and 10 + (huge - 9) is 0
            rejects<length_error>(s, [&] { s.append(huge - 5, 'x'); });
            rejects<length_error>(s, [&] { s.append(huge, 'x'); });
            rejects<length_error>(s, [&] { s.append(50, 'x'); });
            rejects<length_error>(s, [&] { s.insert(0, huge - 9, 'x'); });
            rejects<length_error>(s, [&] { s.insert(s.begin(), huge, 'x'); });
            rejects<length_error>(s, [&] { s.replace(0, 1, huge, 'x'); });
            rejects<length_error>(s, [&] { s.replace(0, 10, huge, 'x'); });
            rejects<length_error>(s, [&] { s.replace(s.begin(), s.end(), huge - 3, 'x'); });
            rejects<length_error>(s, [&] { s.resize(huge); });
            rejects<length_error>(s, [&] { s.resize(huge - 1, 'x'); });
            rejects<length_error>(s, [&] { s.resize(60); });
            rejects<length_error>(s, [&] { s.reserve(huge); });
            rejects<length_error>(s, [&] { s.reserve(60); });
            rejects<length_error>(s, [&] { s.assign(huge, 'x'); });
            rejects<length_error>(s, [&] { s.assign(60, 'x'); });
            rejects<length_error>(s, [&] { s.resize_and_overwrite(huge, [](char *, unsigned n) { return n; }); });
            rejects<length_error>(s, [&] { static_cast<void>(W(huge, 'x', a)); });
            rejects<length_error>(s, [&] { static_cast<void>(W(60, 'x', a)); });
            bdd::require(attempts == 1, "nothing was allocated");
            s.reserve(59);
            s.append(49, 'x');
            bdd::require(s.size() == 59 && s.capacity() == 59 && attempts == 2);
        });
        bdd::given("the sizes of the default allocator", [] {
            string s("0123456789");
            const size_t huge = string::npos;
            const size_t most = s.max_size();
            bdd::require(most == static_cast<size_t>(PTRDIFF_MAX) - 1);
            rejects<length_error>(s, [&] { s.append(huge - 5, 'x'); });
            rejects<length_error>(s, [&] { s.append(huge, 'x'); });
            rejects<length_error>(s, [&] { s.append(most - 9, 'x'); });
            rejects<length_error>(s, [&] { s.insert(0, huge - 9, 'x'); });
            rejects<length_error>(s, [&] { s.insert(s.begin(), most, 'x'); });
            rejects<length_error>(s, [&] { s.replace(0, 1, huge, 'x'); });
            rejects<length_error>(s, [&] { s.replace(0, 10, most + 1, 'x'); });
            rejects<length_error>(s, [&] { s.resize(huge); });
            rejects<length_error>(s, [&] { s.resize(most + 1, 'x'); });
            rejects<length_error>(s, [&] { s.reserve(huge); });
            rejects<length_error>(s, [&] { s.reserve(most + 1); });
            rejects<length_error>(s, [&] { s.assign(huge, 'x'); });
            rejects<length_error>(s, [&] { s.resize_and_overwrite(most + 1, [](char *, size_t n) { return n; }); });
            rejects<length_error>(s, [&] { static_cast<void>(string(huge, 'x')); });
            rejects<length_error>(s, [&] { static_cast<void>(string(most + 1, 'x')); });
            rejects<length_error>(s, [&] { static_cast<void>(u32string(u32string().max_size() + 1, U'x')); });
            bdd::require(u32string().max_size() == static_cast<size_t>(-1) / sizeof(char32_t) - 1);
        });
    });

const auto string_allocation_failure_scenario =
    bdd::scenario("std::string is unchanged by an allocation which fails", "[libstd][string]", [] {
        const char *text = "a text of more than twenty characters";
        const string_view view(text);
        const Failing other(text, FailingAllocator(1));
        using I = InputChars<char>;

        bdd::when("the capacity or the size grows", [&] {
            survives([&](Failing &s) { s.reserve(100); });
            survives([&](Failing &s) { s.resize(100); });
            survives([&](Failing &s) { s.resize(100, 'x'); });
            survives([&](Failing &s) { s.resize_and_overwrite(100, [](char *, size_t) { return 0; }); });
        });
        bdd::when("characters are appended", [&] {
            survives([&](Failing &s) { s.append(other); });
            survives([&](Failing &s) { s.append(other, 1); });
            survives([&](Failing &s) { s.append(other, 1, 20); });
            survives([&](Failing &s) { s.append(view); });
            survives([&](Failing &s) { s.append(view, 1); });
            survives([&](Failing &s) { s.append(view, 1, 20); });
            survives([&](Failing &s) { s.append(text, 20); });
            survives([&](Failing &s) { s.append(text); });
            survives([&](Failing &s) { s.append(20, 'x'); });
            survives([&](Failing &s) { s.append(text, text + 20); });
            survives([&](Failing &s) { s.append(I{text}, I{text + 20}); });
            survives([&](Failing &s) { s.append_range(view); });
            survives([&](Failing &s) { s.append_range(UntilNull<char>{text}); });
            survives([&](Failing &s) { s.append({'a', 'b'}); });
            survives([&](Failing &s) { s.push_back('c'); });
            survives([&](Failing &s) { s += other; });
            survives([&](Failing &s) { s += view; });
            survives([&](Failing &s) { s += text; });
            survives([&](Failing &s) { s += 'c'; });
            survives([&](Failing &s) { s += {'a', 'b'}; });
            survives([&](Failing &s) { s.append(s); });
            survives([&](Failing &s) { s.append(s.data() + 1, 5); });
        });
        bdd::when("a longer value is assigned", [&] {
            survives([&](Failing &s) { s.assign(other); });
            survives([&](Failing &s) { s.assign(other, 1); });
            survives([&](Failing &s) { s.assign(other, 1, 20); });
            survives([&](Failing &s) { s.assign(view); });
            survives([&](Failing &s) { s.assign(view, 1); });
            survives([&](Failing &s) { s.assign(view, 1, 20); });
            survives([&](Failing &s) { s.assign(text, 20); });
            survives([&](Failing &s) { s.assign(text); });
            survives([&](Failing &s) { s.assign(40, 'x'); });
            survives([&](Failing &s) { s.assign(text, text + 20); });
            survives([&](Failing &s) { s.assign(I{text}, I{text + 20}); });
            survives([&](Failing &s) { s.assign_range(view); });
            survives([&](Failing &s) { s.assign_range(UntilNull<char>{text}); });
            survives([&](Failing &s) { s.assign({'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm'}); });
            survives([&](Failing &s) { s = other; });
            survives([&](Failing &s) { s = view; });
            survives([&](Failing &s) { s = text; });
            survives([&](Failing &s) { s = {'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm'}; });
            // Moving from a string whose allocator differs, and does not propagate, copies
            survives([&](Failing &s) { s = Failing(text, FailingAllocator(2)); });
            survives([&](Failing &s) { s.assign(Failing(text, FailingAllocator(2))); });
        });
        bdd::when("characters are inserted", [&] {
            survives([&](Failing &s) { s.insert(0, other); });
            survives([&](Failing &s) { s.insert(1, other, 1); });
            survives([&](Failing &s) { s.insert(1, other, 1, 20); });
            survives([&](Failing &s) { s.insert(1, view); });
            survives([&](Failing &s) { s.insert(1, view, 1); });
            survives([&](Failing &s) { s.insert(1, view, 1, 20); });
            survives([&](Failing &s) { s.insert(1, text, 20); });
            survives([&](Failing &s) { s.insert(1, text); });
            survives([&](Failing &s) { s.insert(1, 20, 'x'); });
            survives([&](Failing &s) { s.insert(s.begin(), 'c'); });
            survives([&](Failing &s) { s.insert(s.begin(), 20, 'x'); });
            survives([&](Failing &s) { s.insert(s.begin(), text, text + 20); });
            survives([&](Failing &s) { s.insert(s.begin(), I{text}, I{text + 20}); });
            survives([&](Failing &s) { s.insert_range(s.begin(), view); });
            survives([&](Failing &s) { s.insert_range(s.end(), UntilNull<char>{text}); });
            survives([&](Failing &s) { s.insert(s.begin(), {'a', 'b'}); });
            survives([&](Failing &s) { s.insert(0, s); });
            survives([&](Failing &s) { s.insert(1, s.data() + 2, 5); });
            survives([&](Failing &s) { s.insert(s.begin(), s.begin(), s.end()); });
        });
        bdd::when("characters are replaced by more of them", [&] {
            survives([&](Failing &s) { s.replace(1, 2, other); });
            survives([&](Failing &s) { s.replace(1, 2, other, 1); });
            survives([&](Failing &s) { s.replace(1, 2, other, 1, 20); });
            survives([&](Failing &s) { s.replace(1, 2, view); });
            survives([&](Failing &s) { s.replace(1, 2, view, 1); });
            survives([&](Failing &s) { s.replace(1, 2, view, 1, 20); });
            survives([&](Failing &s) { s.replace(1, 2, text, 20); });
            survives([&](Failing &s) { s.replace(1, 2, text); });
            survives([&](Failing &s) { s.replace(1, 2, 20, 'x'); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, other); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, view); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, text, 20); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, text); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, 20, 'x'); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, text, text + 20); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, I{text}, I{text + 20}); });
            survives([&](Failing &s) { s.replace_with_range(s.begin(), s.begin() + 2, view); });
            survives([&](Failing &s) { s.replace_with_range(s.begin(), s.begin() + 2, UntilNull<char>{text}); });
            survives([&](Failing &s) { s.replace(s.begin(), s.begin() + 2, {'a', 'b', 'c'}); });
            survives([&](Failing &s) { s.replace(1, 2, s); });
            survives([&](Failing &s) { s.replace(1, 2, s.data(), 6); });
        });
        bdd::when("the string has room, and the operation needs memory of its own", [&] {
            // Its own characters, moved by the operation, are read from a new buffer
            survives([&](Failing &s) { s.insert(1, s.data() + 2, 5); }, true);
            survives([&](Failing &s) { s.replace(1, 2, s.data(), 6); }, true);
            survives([&](Failing &s) { s.replace(4, 1, s, 0, 3); }, true);
            // Input iterators and ranges are read before the string changes
            survives([&](Failing &s) { s.append(I{text}, I{text + 20}); }, true);
            survives([&](Failing &s) { s.assign(I{text}, I{text + 20}); }, true);
            survives([&](Failing &s) { s.insert(s.begin(), I{text}, I{text + 20}); }, true);
            survives([&](Failing &s) { s.replace(s.begin(), s.end(), I{text}, I{text + 20}); }, true);
            survives([&](Failing &s) { s.append_range(UntilNull<char>{text}); }, true);
            survives([&](Failing &s) { s.assign_range(UntilNull<char>{text}); }, true);
            survives([&](Failing &s) { s.insert_range(s.begin(), UntilNull<char>{text}); }, true);
            survives([&](Failing &s) { s.replace_with_range(s.begin(), s.end(), UntilNull<char>{text}); }, true);
        });
        bdd::when("a string is constructed or concatenated", [&] {
            const FailingAllocator a(1);
            survives([&](Failing &s) { static_cast<void>(Failing(s)); });
            survives([&](Failing &s) { static_cast<void>(Failing(s, a)); });
            survives([&](Failing &s) { static_cast<void>(Failing(s, 1, a)); });
            survives([&](Failing &s) { static_cast<void>(Failing(s, 1, 5, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(Failing(text, FailingAllocator(2)), 1, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(Failing(text, FailingAllocator(2)), 1, 5, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(Failing(text, FailingAllocator(2)), a)); });
            survives([&](Failing &) { static_cast<void>(Failing(view, 1, 5, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(view, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(text, 20, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(text, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(20, 'x', a)); });
            survives([&](Failing &) { static_cast<void>(Failing(text, text + 20, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(I{text}, I{text + 20}, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(from_range, view, a)); });
            survives([&](Failing &) { static_cast<void>(Failing(from_range, UntilNull<char>{text}, a)); });
            survives([&](Failing &) { static_cast<void>(Failing({'a', 'b'}, a)); });
            survives([&](Failing &s) { static_cast<void>(s + other); });
            survives([&](Failing &s) { static_cast<void>(s + text); });
            survives([&](Failing &s) { static_cast<void>(text + s); });
            survives([&](Failing &s) { static_cast<void>(s + 'c'); });
            survives([&](Failing &s) { static_cast<void>('c' + s); });
            // An rvalue operand is the string which grows
            survives([&](Failing &s) { static_cast<void>(std::move(s) + other); });
            survives([&](Failing &s) { static_cast<void>(std::move(s) + text); });
            survives([&](Failing &s) { static_cast<void>(std::move(s) + 'c'); });
            survives([&](Failing &s) { static_cast<void>(other + std::move(s)); });
            survives([&](Failing &s) { static_cast<void>(text + std::move(s)); });
            survives([&](Failing &s) { static_cast<void>('c' + std::move(s)); });
            survives([&](Failing &s) { static_cast<void>(std::move(s) + Failing(text, FailingAllocator(1))); });
        });
        bdd::then("what fits in the capacity allocates nothing", [&] {
            Failing s("initial text", FailingAllocator(1));
            Failing same("of the same allocator", FailingAllocator(1));
            s.reserve(64);
            const int allocations = stats.allocations;
            stats.fuse = 0;
            s.append("+").append(2, '+').append(view, 0, 5).push_back('!');
            s.insert(0, "<<").insert(2, 1, '>').insert(s.begin(), '{');
            s.replace(0, 3, "abcdef").replace(1, 2, 4, '-').replace(s.begin(), s.begin() + 1, view.substr(0, 3));
            s.erase(1, 2).erase(s.begin());
            s.pop_back();
            s.resize(4);
            s.resize(30, '.');
            s.assign("shorter").assign(5, 'x').assign(view, 0, 30);
            s = "a pointer";
            s = 'c';
            s = {'i', 'l'};
            s = view.substr(0, 10);
            s.resize_and_overwrite(64, [](char *p, size_t n) {
                char_traits<char>::assign(p, n, 'o');
                return n;
            });
            s.clear();
            s.reserve(10);
            s.swap(same);
            swap(s, same);
            Failing moved(std::move(same));
            s = std::move(moved);
            s.assign(Failing(FailingAllocator(1)));
            const Failing empty(FailingAllocator(1));
            // NOLINTNEXTLINE(performance-unnecessary-copy-initialization): the copy is what is checked
            const Failing empty_copy(empty);
            Failing nothing(FailingAllocator(1));
            nothing = empty;
            nothing.append("").insert(0, "").replace(0, 0, "").erase();
            nothing.shrink_to_fit();
            nothing.reserve(0);
            nothing.resize(0);
            nothing.clear();
            static_cast<void>(s.find('x') + s.rfind("x") + s.find_first_of(view) + s.find_last_not_of('x'));
            stats.fuse = -1;
            bdd::require(stats.allocations == allocations, "nothing was allocated");
            bdd::require(holds(nothing, "") && nothing.capacity() == 0 && holds(empty_copy, "") && empty_copy.capacity() == 0);
        });
        bdd::then("shrink_to_fit keeps the buffer when it cannot have a smaller one", [&] {
            Failing s("initial text", FailingAllocator(1));
            s.reserve(64);
            const char *buffer = s.data();
            stats.fuse = 0;
            s.shrink_to_fit();
            stats.fuse = -1;
            bdd::require(holds(s, "initial text") && s.data() == buffer && s.capacity() == 64);
            s.shrink_to_fit();
            bdd::require(holds(s, "initial text") && s.data() != buffer && s.capacity() == 12);
        });
        bdd::require(stats.foreign == 0);
    });

const auto string_failing_source_scenario =
    bdd::scenario("std::string is unchanged by a source which fails", "[libstd][string]", [] {
        const char *text = "eight ch";
        for (int reads = 0; reads < 8; ++reads) {
            int countdown = reads;
            const auto first = [&] {
                countdown = reads;
                return Fragile{text, &countdown};
            };
            const Fragile last{text + 8, &countdown};
            const FragileRange range{text, &countdown};
            string s("abcdef");
            rejects<Broken>(s, [&] { s.append(first(), last); });
            rejects<Broken>(s, [&] { s.assign(first(), last); });
            rejects<Broken>(s, [&] { s.insert(s.begin() + 1, first(), last); });
            rejects<Broken>(s, [&] { s.replace(s.begin(), s.begin() + 2, first(), last); });
            rejects<Broken>(s, [&] { static_cast<void>(string(first(), last)); });
            countdown = reads;
            rejects<Broken>(s, [&] { s.append_range(range); });
            countdown = reads;
            rejects<Broken>(s, [&] { s.assign_range(range); });
            countdown = reads;
            rejects<Broken>(s, [&] { s.insert_range(s.begin(), range); });
            countdown = reads;
            rejects<Broken>(s, [&] { s.replace_with_range(s.begin(), s.end(), range); });
            countdown = reads;
            rejects<Broken>(s, [&] { static_cast<void>(string(from_range, range)); });
        }
        int countdown = 8;
        string s("abcdef");
        bdd::require(s.append(Fragile{text, &countdown}, Fragile{text + 8, &countdown}) == "abcdefeight ch");
        // The operation of resize_and_overwrite sees the buffer of the string, which keeps what it wrote
        s.resize_and_overwrite(20, [](char *p, size_t n) {
            p[14] = '!';
            return n - 5;
        });
        bdd::require(s == "abcdefeight ch!");
    });

const auto string_argument_conversion_scenario =
    bdd::scenario("std::string takes for a pointer what converts to one", "[libstd][string]", [] {
        // PointerLike converts to the view "view" and to its pointer: the pointer overloads are the ones called
        const PointerLike both{"pointer"};
        string s(both);
        bdd::require(s == "pointer");
        s = PointerLike{"assigned"};
        bdd::require(s == "assigned");
        bdd::require((s += PointerLike{"+"}) == "assigned+");
        bdd::require(s.append(PointerLike{"a"}) == "assigned+a" && s.assign(PointerLike{"b"}) == "b");
        bdd::require(s.insert(0, PointerLike{"c"}) == "cb" && s.replace(0, 1, PointerLike{"dd"}) == "ddb");
        bdd::require(s.replace(s.begin(), s.begin() + 2, PointerLike{"e"}) == "eb");
        bdd::require(s.find(PointerLike{"b"}) == 1 && s.rfind(PointerLike{"e"}) == 0 && s.find_first_of(PointerLike{"b"}) == 1);
        bdd::require(s.find_last_of(PointerLike{"e"}) == 0 && s.find_first_not_of(PointerLike{"e"}) == 1);
        bdd::require(s.find_last_not_of(PointerLike{"b"}) == 0 && s.compare(PointerLike{"eb"}) == 0);
        bdd::require(s.compare(0, 1, PointerLike{"e"}) == 0);

        // A view-like argument converts once, by its conversion function
        struct Counting {
            int *conversions;
            operator string_view() const {
                ++*conversions;
                return "count";
            }
        };
        int conversions = 0;
        const Counting counting{&conversions};
        string t(counting);
        t = counting;
        t += counting;
        t.append(counting).append(counting, 1, 2).assign(counting).assign(counting, 1).insert(0, counting);
        t.insert(0, counting, 1, 2).replace(0, 1, counting).replace(0, 1, counting, 1, 2);
        t.replace(t.begin(), t.begin() + 1, counting);
        bdd::require(conversions == 12);
        const size_t positions = t.find(counting) + t.rfind(counting) + t.find_first_of(counting) + t.find_last_of(counting) +
                                 t.find_first_not_of(counting) + t.find_last_not_of(counting);
        const int order = t.compare(counting) + t.compare(0, 1, counting) + t.compare(0, 1, counting, 1, 2);
        static_cast<void>(positions);
        static_cast<void>(order);
        bdd::require(conversions == 21);
        bdd::require(string(counting, 1, 3) == "oun" && conversions == 22);
    });

const auto string_traits_scenario = bdd::scenario("std::string compares and searches with its traits", "[libstd][string]", [] {
    using S = basic_string<char, Caseless>;
    using V = basic_string_view<char, Caseless>;
    //         01234567890
    const S s("Hello World");
    bdd::require(s == "hello world" && s == S("HELLO WORLD") && s != "hello" && "HELLO WORLD" == s);
    bdd::require(s < S("hellp") && s > "HELLN" && (s <=> S("HELLO WORLD")) == 0 && (s <=> "hello worle") < 0);
    bdd::require(s.compare("HELLO WORLD") == 0 && s.compare(V("hello")) > 0 && s.compare(6, 5, S("WORLD")) == 0);
    bdd::require(s.compare(0, 5, "HELLO!", 5) == 0 && s.compare(0, 5, S("xHELLO"), 1) == 0);
    bdd::require(s.find("WORLD") == 6 && s.find('w') == 6 && s.find(S("LO")) == 3 && s.find(V("L"), 4) == 9);
    bdd::require(s.rfind('O') == 7 && s.rfind("L") == 9 && s.rfind(S("hello")) == 0 && s.find("lw") == S::npos);
    bdd::require(s.find_first_of("XYZL") == 2 && s.find_last_of("h") == 0 && s.find_first_of('W') == 6);
    bdd::require(s.find_first_not_of("HEL") == 4 && s.find_last_not_of("DLROW") == 5 && s.find_last_not_of('D') == 9);
    bdd::require(s.starts_with("HELLO") && s.starts_with('h') && s.ends_with("world") && s.ends_with('D'));
    bdd::require(s.contains("O W") && s.contains('W') && !s.contains("xyz") && s.starts_with(V("hELLO")));
    // The characters themselves are kept
    S t(s);
    t.replace(0, 5, "BYE").insert(0, 1, '>').append(s, 5, 6);
    bdd::require(string_view(t.data(), t.size()) == ">BYE World World" && string_view(s.c_str()) == "Hello World");
    bdd::require((s + S("!")) == "HELLO WORLD!" && ("> " + s).size() == 13 && s.substr(6) == "WORLD");
    static_assert(is_same_v<S::traits_type, Caseless> && is_same_v<decltype(S() <=> S()), strong_ordering>);
});
