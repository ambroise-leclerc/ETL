// <span> ([views.span]): construction and conversions, subviews, element access, iterators and byte views
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <array>
#include <cstddef>
#include <ranges>
#include <span>
#include <vector>

using namespace std;
namespace r = std::ranges;

namespace {

struct base {};
struct derived : base {};

// A contiguous sized range which is neither an array nor a span, borrowed on request
template <bool Borrowed> struct buffer {
    int v[3]{1, 2, 3};
    constexpr int *begin() noexcept { return v; }
    constexpr int *end() noexcept { return v + 3; }
    constexpr const int *begin() const noexcept { return v; }
    constexpr const int *end() const noexcept { return v + 3; }
};

} // namespace
template <> inline constexpr bool std::ranges::enable_borrowed_range<buffer<true>> = true;
namespace {

static_assert(dynamic_extent == numeric_limits<size_t>::max());
static_assert(span<int>::extent == dynamic_extent && span<int, 3>::extent == 3);
static_assert(is_same_v<span<const int>::element_type, const int> && is_same_v<span<const int>::value_type, int>);
static_assert(sizeof(span<int, 3>) == sizeof(int *) && sizeof(span<int>) == sizeof(int *) + sizeof(size_t));
static_assert(is_trivially_copyable_v<span<int>> && is_trivially_copyable_v<span<int, 3>>);

// Default construction: dynamic or empty extents only
static_assert(is_default_constructible_v<span<int>> && is_default_constructible_v<span<int, 0>> &&
              !is_default_constructible_v<span<int, 2>>);
// A static extent never comes from a run-time size implicitly
static_assert(is_constructible_v<span<int, 2>, int *, size_t> && is_constructible_v<span<int, 2>, int *, int *>);
static_assert(is_convertible_v<int (&)[2], span<int, 2>> && !is_constructible_v<span<int, 3>, int (&)[2]>);
static_assert(is_convertible_v<array<int, 2> &, span<int, 2>> && is_convertible_v<const array<int, 2> &, span<const int>>);
static_assert(!is_constructible_v<span<int>, const array<int, 2> &> && !is_constructible_v<span<int>, const int (&)[2]>);
static_assert(is_convertible_v<span<int, 2>, span<int>> && is_convertible_v<span<int>, span<const int>>);
static_assert(is_constructible_v<span<int, 2>, span<int>> && !is_convertible_v<span<int>, span<int, 2>>);
static_assert(!is_constructible_v<span<int, 3>, span<int, 2>> && !is_constructible_v<span<int>, span<const int>>);
// Neither a conversion to a base class nor between unrelated types
static_assert(!is_constructible_v<span<base>, derived *, size_t> && !is_constructible_v<span<base>, span<derived>>);
static_assert(!is_constructible_v<span<long>, int (&)[2]>);
// Ranges: contiguous and sized; an rvalue only if borrowed, or for constant elements
static_assert(is_convertible_v<buffer<false> &, span<int>> && !is_constructible_v<span<int>, buffer<false> &&>);
static_assert(is_constructible_v<span<const int>, buffer<false> &&> && is_constructible_v<span<int>, buffer<true> &&>);
static_assert(is_constructible_v<span<int, 3>, buffer<false> &> && !is_convertible_v<buffer<false> &, span<int, 3>>);
static_assert(!is_constructible_v<span<int>, fixtures::multipass &>);

static_assert(r::contiguous_range<span<int>> && r::common_range<span<int>> && r::sized_range<span<int>>);
static_assert(r::view<span<int>> && r::view<span<int, 2>> && r::borrowed_range<span<int>> && r::borrowed_range<span<int, 2>>);

constexpr bool construction() {
    int a[4] = {1, 2, 3, 4};
    array<int, 3> b{5, 6, 7};
    buffer<false> c;
    span deduced_array(a);
    span deduced_std_array(b);
    span deduced_const(static_cast<const array<int, 3> &>(b));
    span deduced_range(c);
    span deduced_pointers(a + 1, a + 3);
    span deduced_count(a + 1, 2);
    static_assert(is_same_v<decltype(deduced_array), span<int, 4>>);
    static_assert(is_same_v<decltype(deduced_std_array), span<int, 3>>);
    static_assert(is_same_v<decltype(deduced_const), span<const int, 3>>);
    static_assert(is_same_v<decltype(deduced_range), span<int>>);
    static_assert(is_same_v<decltype(deduced_pointers), span<int>> && is_same_v<decltype(deduced_count), span<int>>);
    span<int> empty;
    span<int, 3> fixed(c);
    span<const int> converted = deduced_array;
    span<int, 2> narrowed(deduced_count);
    span<int> assigned;
    assigned = deduced_array;
    return empty.empty() && empty.data() == nullptr && deduced_array.size() == 4 && deduced_std_array.data() == b.data() &&
           deduced_range.size() == 3 && deduced_pointers.size() == 2 && deduced_pointers.front() == 2 && fixed.back() == 3 &&
           converted.data() == a && narrowed[1] == 3 && assigned.size() == 4;
}
static_assert(construction());

constexpr bool subviews() {
    int a[5] = {1, 2, 3, 4, 5};
    span s(a);
    span<int> d(a);
    static_assert(is_same_v<decltype(s.first<2>()), span<int, 2>> && is_same_v<decltype(s.last<2>()), span<int, 2>>);
    static_assert(is_same_v<decltype(s.subspan<1>()), span<int, 4>> && is_same_v<decltype(s.subspan<1, 2>()), span<int, 2>>);
    static_assert(is_same_v<decltype(d.subspan<1>()), span<int>> && is_same_v<decltype(d.subspan<1, 2>()), span<int, 2>>);
    static_assert(is_same_v<decltype(s.first(2)), span<int>> && is_same_v<decltype(s.subspan(1)), span<int>>);
    return s.first<2>().back() == 2 && s.last<2>().front() == 4 && s.subspan<1>().size() == 4 &&
           s.subspan<1, 2>().back() == 3 && d.subspan<1>().size() == 4 && d.subspan<5>().empty() && d.first(0).empty() &&
           d.first(2).back() == 2 && d.last(2).front() == 4 && d.subspan(2).size() == 3 && d.subspan(1, 3).back() == 4 &&
           d.subspan(5).empty() && s.size_bytes() == 5 * sizeof(int);
}
static_assert(subviews());

constexpr bool iteration() {
    int a[3] = {1, 2, 3};
    span s(a);
    int forward = 0;
    for (int e : s)
        forward = forward * 10 + e;
    int backward = 0;
    for (auto it = s.rbegin(); it != s.rend(); ++it)
        backward = backward * 10 + *it;
    static_assert(is_same_v<decltype(*s.cbegin()), const int &> && is_same_v<decltype(*s.crbegin()), const int &>);
    static_assert(is_same_v<decltype(*s.begin()), int &>);
    s[0] = 7;
    // A span is a view: it composes without an adaptor
    int doubled = 0;
    for (int e : s | views::transform([](int i) { return 2 * i; }))
        doubled += e;
    return forward == 123 && backward == 321 && a[0] == 7 && doubled == 24 && s.cend() - s.cbegin() == 3 &&
           s.crend() - s.crbegin() == 3;
}
static_assert(iteration());

// The windows of slide over a contiguous range are spans
constexpr bool windows() {
    int a[4] = {1, 2, 3, 4};
    long sum = 0; // int has 16 bits on AVR
    for (auto window : a | views::slide(2)) {
        static_assert(is_same_v<decltype(window), span<int>>);
        sum = sum * 100 + window[0] * 10 + window[1];
    }
    return sum == 122334;
}
static_assert(windows());

} // namespace

TEST_CASE("span views the storage of its source", "[libstd][span]") {
    CHECK(construction());
    CHECK(subviews());
    CHECK(iteration());
    CHECK(windows());
    vector<int> values{1, 2, 3};
    span<int> view(values);
    view[1] = 9;
    CHECK_EQ(values[1], 9);
    CHECK_EQ(view.data(), values.data());
}

TEST_CASE("span byte views", "[libstd][span]") {
    unsigned a[2] = {0, 0};
    auto writable = as_writable_bytes(span(a));
    static_assert(is_same_v<decltype(writable), span<byte, 2 * sizeof(unsigned)>>);
    writable[0] = byte{1};
    auto read = as_bytes(span<unsigned>(a));
    static_assert(is_same_v<decltype(read), span<const byte>>);
    CHECK_EQ(read.size(), 2 * sizeof(unsigned));
    CHECK(read[0] == byte{1});
    CHECK(a[0] != 0);
}
