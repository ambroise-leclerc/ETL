// advance, distance, next, prev and their ranges counterparts ([iterator.operations], [range.iter.ops])
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <initializer_list>
#include <iterator>
#include <type_traits>
#include <utility>

using fixtures::bidirectional;
using fixtures::end_at;
using fixtures::input;
using fixtures::multipass;
using std::is_same_v;
namespace ranges = std::ranges;

namespace {

struct sized_list {
    int v[3];
    constexpr int *begin() { return v; }
    constexpr int *end() { return v + 3; }
    constexpr unsigned char size() const { return 3; }
};
struct unsized_list {
    int v[4];
    constexpr multipass begin() { return {v}; }
    constexpr multipass end() { return {v + 4}; }
};

constexpr bool classic() {
    int v[5] = {0, 1, 2, 3, 4};
    multipass f{v};
    std::advance(f, 2);
    bool ok = *f == 2 && std::distance(multipass{v}, f) == 2 && *std::next(f) == 3 && *std::next(f, 2) == 4;
    bidirectional b{v + 4};
    std::advance(b, -2);
    ok = ok && *b == 2 && *std::prev(b) == 1 && *std::prev(b, 2) == 0 && *std::next(b, -1) == 1;
    int *p = v;
    std::advance(p, static_cast<char>(4));
    return ok && *p == 4 && std::distance(v, v + 5) == 5 && *std::prev(v + 5) == 4;
}

constexpr bool advancing() {
    int v[5] = {0, 1, 2, 3, 4};
    int *p = v;
    ranges::advance(p, 3);
    bool ok = *p == 3;
    ranges::advance(p, -2);
    ok = ok && *p == 1;
    ranges::advance(p, v + 4); // assignable sentinel
    ok = ok && *p == 4;

    // sized sentinel, bounded
    p = v;
    ok = ok && ranges::advance(p, 2, v + 5) == 0 && p == v + 2;
    ok = ok && ranges::advance(p, 7, v + 5) == 4 && p == v + 5;
    ok = ok && ranges::advance(p, -2, v) == 0 && p == v + 3;
    ok = ok && ranges::advance(p, -9, v) == -6 && p == v;
    ok = ok && ranges::advance(p, 0, v + 5) == 0 && p == v;
    ok = ok && ranges::advance(p, 0, v) == 0 && p == v;

    // unsized, bounded
    multipass f{v};
    ok = ok && ranges::advance(f, 2, multipass{v + 5}) == 0 && *f == 2;
    ok = ok && ranges::advance(f, 7, multipass{v + 5}) == 4 && f.p == v + 5;
    bidirectional b{v + 3};
    ok = ok && ranges::advance(b, -5, bidirectional{v}) == -2 && b.p == v;
    ranges::advance(b, 2);
    ranges::advance(b, -1);
    ok = ok && *b == 1;

    input i{v};
    ranges::advance(i, 2);
    ok = ok && *i == 2;
    ranges::advance(i, end_at{v + 5});
    return ok && i.p == v + 5;
}

constexpr bool measuring() {
    int v[4] = {0, 1, 2, 3};
    sized_list s{{1, 2, 3}};
    unsized_list u{{1, 2, 3, 4}};
    bool ok = ranges::distance(v, v + 4) == 4 && ranges::distance(v) == 4 && ranges::distance(s) == 3;
    ok = ok && ranges::distance(u) == 4 && ranges::distance(multipass{v}, multipass{v + 3}) == 3;
    ok = ok && ranges::distance(input{v}, end_at{v + 4}) == 4 && ranges::distance(v + 4, v) == -4;
    ok = ok && ranges::distance(std::initializer_list<int>{1, 2}) == 2;
    return ok;
}

constexpr bool stepping() {
    int v[5] = {0, 1, 2, 3, 4};
    bool ok = ranges::next(v + 0) == v + 1 && ranges::next(v + 0, 3) == v + 3 && ranges::next(v + 0, v + 5) == v + 5;
    ok = ok && ranges::next(v + 0, 9, v + 5) == v + 5;
    ok = ok && ranges::prev(v + 4) == v + 3 && ranges::prev(v + 4, 2) == v + 2 && ranges::prev(v + 4, 9, v + 0) == v;
    ok = ok && ranges::next(input{v}, 2).p == v + 2 && ranges::next(input{v}, end_at{v + 1}).p == v + 1;
    ok = ok && ranges::prev(bidirectional{v + 2}).p == v + 1;
    return ok;
}

static_assert(classic());
static_assert(advancing());
static_assert(measuring());
static_assert(stepping());
static_assert(is_same_v<decltype(ranges::distance(std::declval<sized_list &>())), std::ptrdiff_t>);
template <typename I>
concept can_prev = requires(I i) { ranges::prev(i); };
static_assert(can_prev<int *> && !can_prev<multipass>);

// Function objects: unqualified calls do not find them by argument-dependent lookup
static_assert(std::is_empty_v<decltype(ranges::next)> && std::is_empty_v<decltype(ranges::distance)>);

} // namespace

TEST_CASE("iterator operations") {
    CHECK(classic());
    CHECK(advancing());
    CHECK(measuring());
    CHECK(stepping());
}
