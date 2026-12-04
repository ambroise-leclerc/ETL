// counted_iterator, common_iterator and the sentinels ([default.sentinel], [iterators.counted], [iterators.common])
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <compare>
#include <concepts>
#include <iterator>
#include <type_traits>
#include <utility>

using namespace std;
using fixtures::bidirectional;
using fixtures::end_at;
using fixtures::input;
using fixtures::legacy_input;
using fixtures::multipass;

// The checks chain the operators under test in one expression, in the order && guarantees
// NOLINTBEGIN(bugprone-inc-dec-in-conditions)
namespace {

static_assert(is_empty_v<default_sentinel_t> && is_empty_v<unreachable_sentinel_t>);
static_assert(sentinel_for<unreachable_sentinel_t, int *> && !sized_sentinel_for<unreachable_sentinel_t, int *>);
static_assert(!(unreachable_sentinel == 0) && 3 != unreachable_sentinel);

// counted_iterator
using counted = counted_iterator<int *>;
static_assert(contiguous_iterator<counted> && sized_sentinel_for<default_sentinel_t, counted>);
static_assert(is_same_v<iterator_traits<counted>::pointer, int *>);
static_assert(is_same_v<counted::value_type, int> && is_same_v<counted::difference_type, ptrdiff_t>);
static_assert(input_iterator<counted_iterator<input>> && !forward_iterator<counted_iterator<input>>);
static_assert(forward_iterator<counted_iterator<multipass>>);
static_assert(is_same_v<counted_iterator<multipass>::iterator_concept, forward_iterator_tag>);
static_assert(is_convertible_v<counted, counted_iterator<const int *>>);
template <typename I>
concept has_arrow = requires(const I &i) { i.operator->(); };
static_assert(has_arrow<counted> && !has_arrow<counted_iterator<multipass>>);

constexpr bool counting() {
    int v[5] = {1, 2, 3, 4, 5};
    counted i(v, 4);
    bool ok = *i == 1 && i.count() == 4 && i.base() == v && i != default_sentinel;
    ok = ok && default_sentinel - i == 4 && i - default_sentinel == -4;
    counted j = i++;
    ok = ok && *j == 1 && *i == 2 && i.count() == 3 && j < i && i > j && j != i && j - i == -1 && i - j == 1;
    ++i;
    --i;
    j = i--;
    ok = ok && *i == 1 && *j == 2;
    j = i + 3;
    ok = ok && *j == 4 && j.count() == 1 && *(3 + i) == 4 && *(j - 1) == 3 && i[2] == 3;
    j -= 3;
    ok = ok && j == i;
    j += 4;
    ok = ok && j == default_sentinel && j.operator->() == v + 4 && i.operator->() == v;
    counted_iterator<const int *> c(i);
    c = j;
    ok = ok && c.count() == 0 && c.base() == v + 4 && counted().count() == 0;

    int moved = ranges::iter_move(i);
    ranges::iter_swap(i, i + 1);
    ok = ok && moved == 1 && v[0] == 2 && v[1] == 1 && std::move(i).base() == v;

    int n = 0;
    for (counted_iterator<input> k(input{v}, 3); k != default_sentinel; k++)
        n += *k;
    counted_iterator<multipass> f(multipass{v}, 2);
    ok = ok && n == 6 && (f++).count() == 2 && f.count() == 1;
    return ok && ranges::distance(counted(v, 5), default_sentinel) == 5;
}
static_assert(counting());

// common_iterator
using common = common_iterator<counted, default_sentinel_t>;
static_assert(forward_iterator<common> && sentinel_for<common, common> && sized_sentinel_for<common, common>);
static_assert(is_same_v<iterator_traits<common>::iterator_concept, forward_iterator_tag>);
static_assert(is_same_v<iterator_traits<common>::iterator_category, forward_iterator_tag>);
// operator-> returns the iterator itself when it has an operator->: the arrow chains
static_assert(is_same_v<iterator_traits<common>::pointer, counted>);
static_assert(is_same_v<iterator_traits<common>::reference, int &>);
static_assert(is_same_v<incrementable_traits<common>::difference_type, ptrdiff_t>);
using single = common_iterator<legacy_input, unreachable_sentinel_t>;
static_assert(is_same_v<iterator_traits<single>::iterator_concept, input_iterator_tag>);
static_assert(is_same_v<iterator_traits<single>::iterator_category, input_iterator_tag>);

struct stop_at {
    const int *p = nullptr;
    friend constexpr bool operator==(const multipass &i, const stop_at &s) { return i.p == s.p; }
};

// An input iterator returning values: the arrow and the post-increment go through proxies
struct item {
    int value;
};
struct producer {
    using value_type = item;
    using difference_type = ptrdiff_t;
    int n = 0;
    constexpr item operator*() const { return {n}; }
    constexpr producer &operator++() {
        ++n;
        return *this;
    }
    constexpr void operator++(int) { ++n; }
};

// An iterator with a non-trivial lifetime, to check the alternatives are constructed and destroyed
struct watched {
    using value_type = int;
    using difference_type = ptrdiff_t;
    using iterator_concept = forward_iterator_tag;
    int *p = nullptr;
    int *alive = nullptr;
    constexpr watched() = default;
    constexpr watched(int *q, int *count) : p(q), alive(count) { ++*alive; }
    constexpr watched(const watched &o) : p(o.p), alive(o.alive) {
        if (alive)
            ++*alive;
    }
    // NOLINTNEXTLINE(bugprone-unhandled-self-assignment): self-assignment is harmless here
    constexpr watched &operator=(const watched &o) {
        if (o.alive)
            ++*o.alive;
        if (alive)
            --*alive;
        p = o.p;
        alive = o.alive;
        return *this;
    }
    constexpr ~watched() {
        if (alive)
            --*alive;
    }
    constexpr int &operator*() const { return *p; }
    constexpr watched &operator++() {
        ++p;
        return *this;
    }
    constexpr watched operator++(int) {
        auto old = *this;
        ++p;
        return old;
    }
    friend constexpr bool operator==(const watched &a, const watched &b) { return a.p == b.p; }
};
struct watched_end {
    const int *p = nullptr;
    friend constexpr bool operator==(const watched &i, const watched_end &s) { return i.p == s.p; }
};

constexpr bool commonality() {
    int v[3] = {1, 2, 3};
    common first(counted(v, 3)), last{default_sentinel};
    bool ok = first != last && first == first && last == last && last - first == 3 && first - last == -3 && last - last == 0;
    int sum = 0;
    for (common i = first; i != last; i++)
        sum += *i;
    common i = first;
    ++i;
    ok = ok && sum == 6 && i - first == 1 && *i.operator->() == 2 && i != first;
    i = last;
    ok = ok && i == last;
    i = first;
    ok = ok && i == first && ranges::iter_move(i) == 1;
    common j = first;
    ++j;
    ranges::iter_swap(first, j);
    ok = ok && v[0] == 2 && v[1] == 1;

    common_iterator<counted_iterator<const int *>, default_sentinel_t> c(first);
    ok = ok && *c == 2;
    c = j;
    ok = ok && *c == 1;
    c = last;
    ok = ok && c == last;
    c = j;
    ok = ok && *c == 1;

    common_iterator<multipass, stop_at> f(multipass{v}), e(stop_at{v + 3});
    int count = 0;
    for (; f != e; ++f)
        ++count;
    ok = ok && count == 3;

    int numbers[2] = {7, 8};
    common_iterator<legacy_input, unreachable_sentinel_t> l(legacy_input{numbers});
    ok = ok && *l++ == 7 && *l == 8;

    common_iterator<counted_iterator<producer>, default_sentinel_t> p(counted_iterator<producer>(producer{4}, 3));
    ok = ok && p.operator->().operator->()->value == 4;
    auto kept = p++;
    return ok && (*kept).value == 4 && (*p).value == 5;
}
static_assert(commonality());

constexpr bool lifetimes() {
    int v[2] = {1, 2};
    int alive = 0;
    {
        using watching = common_iterator<watched, watched_end>;
        watching a(watched(v, &alive)), b(watched_end{v + 2}), c(a);
        c = b;
        c = a;
        watching &same = c;
        c = same;
        b = a;
        b = watching(watched_end{v + 2});
        watching moved(std::move(c));
        c = std::move(moved);
        common_iterator<watched, watched_end> d = b;
        d = a;
    }
    return alive == 0;
}
static_assert(lifetimes());
static_assert(is_trivially_copyable_v<common_iterator<multipass, stop_at>>);
static_assert(is_trivially_destructible_v<common_iterator<multipass, stop_at>>);
static_assert(!is_trivially_destructible_v<common_iterator<watched, watched_end>>);

} // namespace
// NOLINTEND(bugprone-inc-dec-in-conditions)

TEST_CASE("counted and common iterators") {
    CHECK(counting());
    CHECK(commonality());
    CHECK(lifetimes());
}
