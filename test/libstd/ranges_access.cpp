// Range access, range concepts, view_interface, subrange and dangling
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <ranges>

using namespace std;
namespace r = std::ranges;

static_assert(__cpp_lib_ranges_as_const == 202207L);
static_assert(__cpp_lib_ranges_as_rvalue == 202207L);
static_assert(__cpp_lib_ranges_cartesian_product == 202207L);
static_assert(__cpp_lib_ranges_chunk == 202202L);
static_assert(__cpp_lib_ranges_chunk_by == 202202L);
static_assert(__cpp_lib_ranges_enumerate == 202302L);
static_assert(__cpp_lib_ranges_join_with == 202202L);
static_assert(__cpp_lib_ranges_repeat == 202207L);
static_assert(__cpp_lib_ranges_stride == 202207L);
static_assert(__cpp_lib_ranges_to_container == 202202L);
static_assert(__cpp_lib_ranges_zip == 202110L);
static_assert(__cpp_lib_ranges == 202302L);
static_assert(__cpp_lib_ranges_slide == 202202L);

namespace {

struct container {
    int v[3];
    constexpr int *begin() noexcept { return v; }
    constexpr int *end() noexcept { return v + 3; }
    constexpr const int *begin() const noexcept { return v; }
    constexpr const int *end() const noexcept { return v + 3; }
};
struct counted_view : r::view_interface<counted_view> {
    int *first = nullptr;
    int n = 0;
    constexpr int *begin() const { return first; }
    constexpr int *end() const { return first + n; }
};

static_assert(r::contiguous_range<container> && r::common_range<container> && r::sized_range<container>);
static_assert(r::contiguous_range<int[4]> && !r::view<container> && r::view<counted_view>);
static_assert(!r::borrowed_range<container> && r::borrowed_range<container &>);
static_assert(r::viewable_range<container &> && r::viewable_range<container> && r::viewable_range<counted_view>);
static_assert(!r::viewable_range<initializer_list<int>>);
static_assert(r::output_range<container &, int> && !r::output_range<const container &, int>);
static_assert(r::constant_range<const container> && !r::constant_range<container>);
static_assert(is_same_v<r::range_value_t<container>, int> && is_same_v<r::range_reference_t<container>, int &>);
static_assert(is_same_v<r::range_rvalue_reference_t<container>, int &&>);
static_assert(is_same_v<r::range_const_reference_t<container>, const int &>);
// [ranges.syn]: a wrapper of the iterator type, whatever cbegin returns for this range
static_assert(is_same_v<r::const_iterator_t<container>, const_iterator<int *>>);
static_assert(is_same_v<r::const_sentinel_t<container>, const_sentinel<int *>>);
static_assert(is_same_v<r::range_size_t<int[2]>, size_t> && is_same_v<r::range_common_reference_t<container>, int &>);
static_assert(is_same_v<r::borrowed_iterator_t<container>, r::dangling>);
static_assert(is_same_v<r::borrowed_iterator_t<container &>, int *>);
static_assert(is_same_v<r::borrowed_subrange_t<container>, r::dangling>);
static_assert(is_same_v<r::borrowed_subrange_t<container &>, r::subrange<int *>>);
static_assert(r::input_range<r::subrange<fixtures::input, fixtures::end_at>>);
static_assert(r::borrowed_range<r::subrange<int *>>);

template <typename T>
concept has_rbegin = requires { r::rbegin(declval<T>()); };
static_assert(has_rbegin<container &> && !has_rbegin<container>);

constexpr bool access() {
    container c{{1, 2, 3}};
    bool ok = r::begin(c) == c.v && r::end(c) == c.v + 3 && r::size(c) == 3 && r::ssize(c) == 3 && !r::empty(c);
    ok = ok && r::data(c) == c.v && r::cdata(c) == c.v && *r::cbegin(c) == 1 && r::cend(c) - r::cbegin(c) == 3;
    ok = ok && *r::rbegin(c) == 3 && r::rend(c).base() == c.v && *r::crbegin(c) == 3 && r::crend(c) - r::crbegin(c) == 3;
    ok = ok && is_same_v<decltype(r::cdata(c)), const int *> && is_same_v<decltype(r::ssize(c)), ptrdiff_t>;
    return ok;
}
static_assert(access());

constexpr bool interface() {
    int a[3] = {4, 5, 6};
    counted_view v;
    v.first = a;
    v.n = 3;
    const counted_view &k = v;
    bool ok = !v.empty() && !k.empty() && bool(v) && bool(k) && v.size() == 3 && k.size() == 3;
    ok = ok && v.front() == 4 && v.back() == 6 && k.front() == 4 && k.back() == 6 && v[1] == 5 && k[2] == 6;
    ok = ok && v.data() == a && k.data() == a && *v.cbegin() == 4 && v.cend() - v.cbegin() == 3 && *k.cbegin() == 4;
    return ok && k.cend() - k.cbegin() == 3;
}
static_assert(interface());

constexpr bool subranges() {
    int a[4] = {1, 2, 3, 4};
    r::subrange s(a, a + 4);
    static_assert(is_same_v<decltype(s), r::subrange<int *, int *, r::subrange_kind::sized>>);
    bool ok = s.size() == 4 && s.begin() == a && s.end() == a + 4 && !s.empty() && s[1] == 2;
    ok = ok && s.next().front() == 2 && s.next(2).size() == 2 && s.next(2).prev().size() == 3;
    auto t = s;
    t.advance(10);
    ok = ok && t.empty();
    auto [first, last] = s;
    ok = ok && first == a && last == a + 4 && r::get<0>(s) == a && get<1>(s) == a + 4;
    static_assert(tuple_size_v<decltype(s)> == 2);
    static_assert(is_same_v<tuple_element_t<1, const decltype(s)>, int *>);
    pair<int *, int *> p = s;
    ok = ok && p.first == a && p.second == a + 4;

    // A size stored next to a sentinel which cannot give it
    r::subrange<fixtures::multipass, fixtures::multipass, r::subrange_kind::sized> m(fixtures::multipass{a},
                                                                                     fixtures::multipass{a + 4}, 4u);
    ok = ok && m.size() == 4 && m.next().size() == 3 && m.next(9).size() == 0;
    r::subrange u(fixtures::input{a}, fixtures::end_at{a + 4});
    static_assert(is_same_v<decltype(u), r::subrange<fixtures::input, fixtures::end_at>>);
    u.advance(3);
    ok = ok && !u.empty();
    r::subrange from_range(a);
    ok = ok && from_range.size() == 4;
    r::dangling d(a, 1);
    static_cast<void>(d);
    return ok;
}
static_assert(subranges());

} // namespace

TEST_CASE("range access, view_interface and subrange") {
    CHECK(access());
    CHECK(interface());
    CHECK(subranges());
}

namespace {
// The member begin returns a reference to a move only iterator: auto(t.begin()) is not valid, ADL is tried
struct only_movable {
    using value_type = int;
    using difference_type = ptrdiff_t;
    int *p = nullptr;
    only_movable() = default;
    constexpr explicit only_movable(int *q) : p(q) {}
    only_movable(only_movable &&) = default;
    only_movable &operator=(only_movable &&) = default;
    constexpr int &operator*() const { return *p; }
    constexpr only_movable &operator++() {
        ++p;
        return *this;
    }
    constexpr void operator++(int) { ++p; }
};
struct hides_begin {
    only_movable member{};
    int v[2] = {4, 5};
    constexpr only_movable &begin() { return member; }
    friend constexpr int *begin(hides_begin &h) { return h.v; }
};
constexpr bool falls_back_to_adl() {
    hides_begin h;
    return *r::begin(h) == 4;
}
static_assert(falls_back_to_adl());

// A single pass range which only knows its size before begin()
struct size_before_begin {
    int *first = nullptr;
    int *last = nullptr;
    bool started = false;
    struct end_of {
        const int *p = nullptr;
        friend constexpr bool operator==(const only_movable &i, const end_of &s) { return i.p == s.p; }
    };
    constexpr only_movable begin() {
        started = true;
        return only_movable{first};
    }
    constexpr end_of end() const { return {last}; }
    constexpr unsigned size() const { return started ? 0u : static_cast<unsigned>(last - first); }
};
} // namespace
template <> inline constexpr bool std::ranges::enable_borrowed_range<size_before_begin> = true;
namespace {
constexpr bool reads_size_first() {
    int a[3] = {1, 2, 3};
    r::subrange<only_movable, size_before_begin::end_of, r::subrange_kind::sized> s(size_before_begin{a, a + 3});
    return s.size() == 3;
}
static_assert(reads_size_first());
} // namespace

// [ranges.syn]: the tuple interface of subrange, also const
namespace tuple_of_subrange {
using sub = std::ranges::subrange<int *, const int *>;
static_assert(std::tuple_size<sub>::value == 2 && std::tuple_size_v<const sub> == 2);
static_assert(std::is_same_v<std::tuple_element_t<0, sub>, int *> && std::is_same_v<std::tuple_element_t<1, sub>, const int *>);
static_assert(std::is_same_v<std::tuple_element<0, const sub>::type, int *> &&
              std::is_same_v<std::tuple_element<1, const sub>::type, const int *>);
} // namespace tuple_of_subrange
