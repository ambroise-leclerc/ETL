/// @brief The failures of basic_string on the target: a position out of range, a length above max_size() with the
/// 16-bit arithmetic of the ATmega328P, an allocation which fails. The string is unchanged then. It needs a toolchain
/// whose exceptions work; the host runs it too.
#include "../libstd_harness/harness.h"

#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <string_view>

using std::string;
using std::string_view;

namespace {

template <typename Exception, typename Operation> bool throws(Operation operation) {
    try {
        operation();
        // NOLINTNEXTLINE(bugprone-empty-catch): any other exception is not the one expected
    } catch (const Exception &) { return true; } catch (...) {
    }
    return false;
}

// An allocator whose allocations fail on request
bool exhausted = false;
template <typename T> struct Switchable {
    using value_type = T;
    Switchable() = default;
    template <typename U> Switchable(const Switchable<U> &) {}
    T *allocate(size_t n) {
        if (exhausted)
            throw std::bad_alloc();
        return std::allocator<T>().allocate(n);
    }
    void deallocate(T *p, size_t n) { std::allocator<T>().deallocate(p, n); }
    friend bool operator==(const Switchable &, const Switchable &) { return true; }
};

} // namespace

TEST_CASE("string positions out of range") {
    string s("abcdef");
    const char *buffer = s.data();
    CHECK(throws<std::out_of_range>([&] { static_cast<void>(s.at(6)); }));
    CHECK(throws<std::out_of_range>([&] { s.insert(7, "x"); }));
    CHECK(throws<std::out_of_range>([&] { s.erase(7); }));
    CHECK(throws<std::out_of_range>([&] { s.replace(7, 0, "x"); }));
    CHECK(throws<std::out_of_range>([&] { s.append(s, 7); }));
    CHECK(throws<std::out_of_range>([&] { static_cast<void>(s.substr(7)); }));
    CHECK(throws<std::out_of_range>([&] { static_cast<void>(s.compare(7, 0, "x")); }));
    CHECK(throws<std::out_of_range>([&] { static_cast<void>(string(s, 7)); }));
    CHECK(s == "abcdef" && s.data() == buffer && s.c_str()[6] == '\0');
    CHECK(!throws<std::out_of_range>([&] { s.insert(6, "g").erase(7); }));
    CHECK(s == "abcdefg");
}

TEST_CASE("string lengths above max_size") {
    string s("abcdef");
    const char *buffer = s.data();
    const size_t most = s.max_size();
    CHECK(throws<std::length_error>([&] { s.reserve(most + 1); }));
    CHECK(throws<std::length_error>([&] { s.resize(most + 1); }));
    // The sum of the lengths wraps around size_t
    CHECK(throws<std::length_error>([&] { s.append(string::npos - 3, 'x'); }));
    CHECK(throws<std::length_error>([&] { s.append(most - 5, 'x'); }));
    CHECK(throws<std::length_error>([&] { s.insert(0, string::npos - 5, 'x'); }));
    CHECK(throws<std::length_error>([&] { s.replace(0, 1, string::npos, 'x'); }));
    CHECK(throws<std::length_error>([&] { s.replace(0, 6, most + 1, 'x'); }));
    CHECK(throws<std::length_error>([&] { s.assign(string::npos, 'x'); }));
    CHECK(throws<std::length_error>([&] { static_cast<void>(string(most + 1, 'x')); }));
    CHECK(s == "abcdef" && s.data() == buffer && s.c_str()[6] == '\0');
}

TEST_CASE("string allocation failure") {
    using Limited = std::basic_string<char, std::char_traits<char>, Switchable<char>>;
    Limited s("abcdef");
    s.reserve(12);
    const Limited other("another string, longer");
    const char *buffer = s.data();
    exhausted = true;
    CHECK(throws<std::bad_alloc>([&] { s.reserve(100); }));
    CHECK(throws<std::bad_alloc>([&] { s.resize(50); }));
    CHECK(throws<std::bad_alloc>([&] { s.append(10, 'x'); }));
    CHECK(throws<std::bad_alloc>([&] { s.append(other); }));
    CHECK(throws<std::bad_alloc>([&] { s.insert(0, other); }));
    CHECK(throws<std::bad_alloc>([&] { s.insert(1, s.data(), 3); }));
    CHECK(throws<std::bad_alloc>([&] { s.replace(1, 2, s.data(), 6); }));
    CHECK(throws<std::bad_alloc>([&] { s.assign(40, 'y'); }));
    CHECK(throws<std::bad_alloc>([&] { s = other; }));
    CHECK(throws<std::bad_alloc>([&] { static_cast<void>(Limited(s)); }));
    CHECK(throws<std::bad_alloc>([&] { static_cast<void>(s + other); }));
    CHECK(s == "abcdef" && s.data() == buffer && s.capacity() == 12 && s.c_str()[6] == '\0');
    // What fits in the capacity needs no memory, and shrink_to_fit keeps the buffer it cannot replace
    s.append("ghi").insert(0, 1, '>').replace(0, 1, "<").erase(9);
    s.shrink_to_fit();
    CHECK(s == "<abcdefgh" && s.data() == buffer && s.capacity() == 12);
    exhausted = false;
    s.shrink_to_fit();
    CHECK(s == "<abcdefgh" && s.capacity() == 9);
    s += other;
    CHECK(s == "<abcdefghanother string, longer");
}

#if defined(__AVR__)
TEST_CASE("string larger than the memory of the target") {
    string s("abcdef");
    const char *buffer = s.data();
    CHECK(throws<std::bad_alloc>([&] { s.reserve(8000); }));
    CHECK(throws<std::bad_alloc>([&] { s.resize(20000); }));
    CHECK(throws<std::bad_alloc>([&] { s.append(30000, 'x'); }));
    CHECK(throws<std::bad_alloc>([&] { static_cast<void>(string(4000, 'x')); }));
    CHECK(s == "abcdef" && s.data() == buffer && s.c_str()[6] == '\0');
    // The memory is still usable
    s.append(40, 'x');
    CHECK_EQ(s.size(), 46U);
    CHECK(s[45] == 'x' && s.c_str()[46] == '\0');
}
#endif
