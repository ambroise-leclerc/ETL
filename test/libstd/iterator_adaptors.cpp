// reverse_iterator, insert iterators, move_iterator and basic_const_iterator ([predef.iterators], [const.iterators])
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <compare>
#include <concepts>
#include <iterator>
#include <type_traits>
#include <utility>

using namespace std;
using fixtures::bidirectional;
using fixtures::input;
using fixtures::multipass;

// The checks chain the operators under test in one expression, in the order && guarantees
// NOLINTBEGIN(bugprone-inc-dec-in-conditions)
namespace {

struct pair_of {
    int first;
    int second;
};

// reverse_iterator
using reversed = reverse_iterator<int *>;
static_assert(is_same_v<reversed::iterator_concept, random_access_iterator_tag>);
static_assert(is_same_v<reversed::iterator_category, random_access_iterator_tag>);
static_assert(is_same_v<reverse_iterator<bidirectional>::iterator_concept, bidirectional_iterator_tag>);
static_assert(random_access_iterator<reversed> && !contiguous_iterator<reversed>);
static_assert(bidirectional_iterator<reverse_iterator<bidirectional>>);
static_assert(sized_sentinel_for<reversed, reversed>);
static_assert(!sized_sentinel_for<reverse_iterator<bidirectional>, reverse_iterator<bidirectional>>);
static_assert(disable_sized_sentinel_for<reverse_iterator<bidirectional>, reverse_iterator<bidirectional>>);
static_assert(is_convertible_v<reversed, reverse_iterator<const int *>>);
static_assert(!is_convertible_v<reverse_iterator<const int *>, reversed>);
static_assert(!is_convertible_v<int *, reversed>);
static_assert(is_assignable_v<reverse_iterator<const int *> &, reversed>);

constexpr bool reversing() {
    int v[4] = {1, 2, 3, 4};
    reversed first(v + 4), last = make_reverse_iterator(v + 0);
    bool ok = *first == 4 && first.base() == v + 4 && last - first == 4 && first[2] == 2;
    reversed i = first;
    ok = ok && *i++ == 4 && *i == 3 && *++i == 2 && *i-- == 2 && *--i == 4;
    ok = ok && *(i + 3) == 1 && *(3 + i) == 1 && *((i + 3) - 1) == 2;
    i += 2;
    i -= 1;
    ok = ok && *i == 3;
    ok = ok && first == first && first != last && first < last && last > first && first <= first && last >= first;
    ok = ok && (first <=> last) < 0 && (i <=> reverse_iterator<const int *>(i)) == 0;
    reverse_iterator<const int *> c;
    c = i;
    ok = ok && c == i && c.base() == i.base();

    pair_of pairs[2] = {{1, 2}, {3, 4}};
    reverse_iterator<pair_of *> r(pairs + 2);
    ok = ok && r->first == 3 && r.operator->() == pairs + 1;
    reverse_iterator<reverse_iterator<pair_of *>> twice(make_reverse_iterator(r));
    ok = ok && twice.base() == r;

    ranges::iter_swap(reversed(v + 4), reversed(v + 1));
    ok = ok && v[0] == 4 && v[3] == 1;
    return ok && ranges::iter_move(reversed(v + 1)) == 4;
}
static_assert(reversing());
static_assert(is_same_v<decltype(ranges::iter_move(declval<reversed &>())), int &&>);

// Insert iterators
struct stack_list {
    using value_type = int;
    int v[8] = {};
    int n = 0;
    constexpr int *begin() { return v; }
    constexpr int *end() { return v + n; }
    constexpr void push_back(int x) { v[n++] = x; }
    constexpr void push_front(int x) { insert(v, x); }
    constexpr int *insert(int *at, int x) {
        for (int *p = v + n; p != at; --p)
            *p = p[-1];
        *at = x;
        ++n;
        return at;
    }
};
static_assert(output_iterator<back_insert_iterator<stack_list>, int>);
static_assert(output_iterator<front_insert_iterator<stack_list>, int>);
static_assert(output_iterator<insert_iterator<stack_list>, int>);
static_assert(is_same_v<back_insert_iterator<stack_list>::iterator_category, output_iterator_tag>);
static_assert(is_same_v<back_insert_iterator<stack_list>::difference_type, ptrdiff_t>);
static_assert(is_same_v<insert_iterator<stack_list>::container_type, stack_list>);
static_assert(!is_convertible_v<stack_list &, back_insert_iterator<stack_list>>);

constexpr bool inserting() {
    stack_list list;
    auto back = back_inserter(list);
    *back = 1;
    const int two = 2;
    *back++ = two;
    auto front = front_inserter(list);
    *++front = 0;
    *front = two;
    // 2 0 1 2
    auto middle = inserter(list, list.begin() + 2);
    *middle = 7;
    *middle++ = two;
    // 2 0 7 2 1 2
    const int expected[] = {2, 0, 7, 2, 1, 2};
    bool ok = list.n == 6;
    for (int i = 0; ok && i < 6; ++i)
        ok = list.v[i] == expected[i];
    return ok;
}
static_assert(inserting());

// move_iterator
struct move_only {
    int value = 0;
    constexpr move_only() = default;
    constexpr move_only(int v) : value(v) {}
    constexpr move_only(move_only &&o) noexcept : value(exchange(o.value, -1)) {}
    constexpr move_only &operator=(move_only &&o) noexcept {
        value = exchange(o.value, -1);
        return *this;
    }
};
using moving = move_iterator<int *>;
static_assert(is_same_v<moving::reference, int &&> && is_same_v<moving::pointer, int *>);
static_assert(is_same_v<moving::iterator_concept, random_access_iterator_tag>);
static_assert(random_access_iterator<moving> && !contiguous_iterator<moving>);
static_assert(input_iterator<move_iterator<input>> && !forward_iterator<move_iterator<input>>);
template <typename I>
concept has_category = requires { typename I::iterator_category; };
static_assert(has_category<moving> && !has_category<move_iterator<input>>);
static_assert(is_void_v<decltype(declval<move_iterator<input> &>()++)>);
static_assert(is_same_v<decltype(declval<moving &>()++), moving>);
static_assert(is_convertible_v<moving, move_iterator<const int *>> && !is_convertible_v<int *, moving>);
static_assert(!sized_sentinel_for<move_iterator<bidirectional>, move_iterator<bidirectional>>);
static_assert(sentinel_for<move_sentinel<int *>, moving> && sized_sentinel_for<move_sentinel<int *>, moving>);
static_assert(is_convertible_v<move_sentinel<int *>, move_sentinel<const int *>>);

constexpr bool moved_through() {
    move_only a[3] = {1, 2, 3};
    move_iterator<move_only *> first(a), last = make_move_iterator(a + 3);
    move_only taken = *first;
    bool ok = taken.value == 1 && a[0].value == -1 && last - first == 3 && first.base() == a;
    move_only second = first[1];
    ok = ok && second.value == 2 && a[1].value == -1;
    auto i = first;
    ++i;
    i++;
    ok = ok && i == last - 1 && i-- == first + 2 && --i == first && 1 + i == i + 1;
    i += 2;
    i -= 1;
    ok = ok && i.base() == a + 1 && first < last && last > first && first <= i && i >= first && (first <=> last) < 0;
    ok = ok && first != last;

    const move_sentinel<move_only *> stop(a + 3);
    ok = ok && first != stop && last == stop && stop - first == 3 && first - stop == -3;
    move_sentinel<const move_only *> constant(stop);
    constant = stop;
    ok = ok && constant.base() == a + 3 && move_sentinel<move_only *>().base() == nullptr;

    move_iterator<const move_only *> c;
    c = first;
    ok = ok && c.base() == a && move_iterator<move_only *>(a).base() == a;

    a[0] = move_only(8);
    ranges::iter_swap(first, first + 2);
    ok = ok && a[0].value == 3 && a[2].value == 8;
    move_only other = ranges::iter_move(first);
    return ok && other.value == 3;
}
static_assert(moved_through());
static_assert(noexcept(ranges::iter_move(declval<moving &>())));

// basic_const_iterator
static_assert(is_same_v<iter_const_reference_t<int *>, const int &>);
static_assert(is_same_v<std::const_iterator<const int *>, const int *>);
static_assert(is_same_v<std::const_iterator<int *>, basic_const_iterator<int *>>);
static_assert(is_same_v<const_sentinel<int *>, basic_const_iterator<int *>>);
static_assert(is_same_v<const_sentinel<default_sentinel_t>, default_sentinel_t>);
using constant = basic_const_iterator<int *>;
static_assert(contiguous_iterator<constant>);
static_assert(is_same_v<constant::iterator_concept, contiguous_iterator_tag>);
static_assert(is_same_v<constant::iterator_category, random_access_iterator_tag>);
static_assert(forward_iterator<basic_const_iterator<multipass>> && !bidirectional_iterator<basic_const_iterator<multipass>>);
static_assert(input_iterator<basic_const_iterator<input>> && !has_category<basic_const_iterator<input>>);
static_assert(!indirectly_writable<constant, int>);
static_assert(is_convertible_v<constant, const int *> && !is_convertible_v<constant, int *>);
static_assert(is_same_v<common_type_t<constant, int *>, constant>);
static_assert(is_same_v<common_type_t<int *, constant>, constant>);
static_assert(is_same_v<common_type_t<constant, basic_const_iterator<const int *>>, basic_const_iterator<const int *>>);
static_assert(is_same_v<decltype(make_const_iterator(declval<int *>())), constant>);
static_assert(is_same_v<decltype(make_const_sentinel(declval<int *>())), constant>);
static_assert(is_same_v<decltype(ranges::iter_move(declval<constant &>())), const int &&>);

constexpr bool constants() {
    int v[4] = {1, 2, 3, 4};
    constant first(v), last = make_const_iterator(v + 4);
    bool ok = *first == 1 && first[2] == 3 && first.base() == v && last - first == 4;
    auto i = first;
    ok = ok && *i++ == 1 && *++i == 3 && *i-- == 3 && *--i == 1;
    i += 3;
    i -= 1;
    ok = ok && *i == 3 && *(i + 1) == 4 && *(1 + i) == 4 && *(i - 1) == 2 && i.operator->() == v + 2;
    ok = ok && first < i && i > first && first <= i && i >= first && (first <=> i) < 0 && first != i;
    // mixed with the underlying iterator, on both sides
    ok = ok && i == v + 2 && v + 2 == i && first < v + 1 && v + 1 > first && v + 0 <= first && first >= v + 0;
    ok = ok && first <= v + 0 && v + 1 >= first && v + 0 < i && i > v + 0 && (i <=> v + 2) == 0;
    ok = ok && i - (v + 0) == 2 && (v + 4) - i == 2;
    const int *raw = i;
    const int *raw2 = std::move(i);
    basic_const_iterator<const int *> widened = first;
    ok = ok && raw == v + 2 && raw2 == v + 2 && *widened == 1;

    bidirectional b{v};
    basic_const_iterator<bidirectional> cb(b);
    ++cb;
    ok = ok && *cb == 2 && cb.operator->() == v + 1 && std::move(cb).base().p == v + 1;
    input in{v};
    basic_const_iterator<input> ci(std::move(in));
    ci++;
    ok = ok && ranges::iter_move(constant(v + 1)) == 2;
    return ok && *ci == 2 && ci == fixtures::end_at{v + 1};
}
static_assert(constants());

} // namespace
// NOLINTEND(bugprone-inc-dec-in-conditions)

TEST_CASE("iterator adaptors") {
    CHECK(reversing());
    CHECK(inserting());
    CHECK(moved_through());
    CHECK(constants());
}
