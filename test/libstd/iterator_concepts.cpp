// Associated types, iterator_traits, customization points and concepts ([iterator.requirements])
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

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
using fixtures::proxy;

namespace {

// [incrementable.traits], [readable.traits]
struct by_subtraction {
    friend short operator-(const by_subtraction &, const by_subtraction &);
};
struct element {
    using element_type = const char;
};
struct both_agree {
    using value_type = int;
    using element_type = const int;
};
struct both_differ {
    using value_type = int;
    using element_type = char;
};
template <typename T>
concept has_value = requires { typename indirectly_readable_traits<T>::value_type; };
template <typename T>
concept has_difference = requires { typename incrementable_traits<T>::difference_type; };

static_assert(is_same_v<incrementable_traits<int *>::difference_type, ptrdiff_t>);
static_assert(is_same_v<incrementable_traits<const input>::difference_type, ptrdiff_t>);
static_assert(is_same_v<incrementable_traits<by_subtraction>::difference_type, make_signed_t<short>>);
static_assert(is_same_v<incrementable_traits<unsigned>::difference_type, int>);
static_assert(!has_difference<void *> && !has_difference<float>);
static_assert(is_same_v<indirectly_readable_traits<const int *>::value_type, int>);
static_assert(is_same_v<indirectly_readable_traits<int[3]>::value_type, int>);
static_assert(is_same_v<indirectly_readable_traits<element>::value_type, char>);
static_assert(is_same_v<indirectly_readable_traits<both_agree>::value_type, int>);
static_assert(!has_value<both_differ> && !has_value<void *> && !has_value<int>);
static_assert(is_same_v<iter_value_t<const int *const &>, int>);
static_assert(is_same_v<iter_difference_t<input &>, ptrdiff_t>);
static_assert(is_same_v<iter_reference_t<proxy>, int>);
static_assert(is_same_v<iter_rvalue_reference_t<int *>, int &&>);
static_assert(is_same_v<iter_rvalue_reference_t<proxy>, int>);
static_assert(is_same_v<iter_common_reference_t<int *>, int &>);

// [iterator.traits]
using pointer_traits_t = iterator_traits<const int *>;
static_assert(is_same_v<pointer_traits_t::iterator_concept, contiguous_iterator_tag>);
static_assert(is_same_v<pointer_traits_t::iterator_category, random_access_iterator_tag>);
static_assert(is_same_v<pointer_traits_t::value_type, int>);
static_assert(is_same_v<pointer_traits_t::pointer, const int *>);
static_assert(is_same_v<pointer_traits_t::reference, const int &>);
template <typename I>
concept has_category = requires { typename iterator_traits<I>::iterator_category; };
static_assert(!has_category<int> && !has_category<void *> && !has_category<input>);

// Without member types, the category follows the operations
struct deduced_forward {
    using difference_type = int;
    using value_type = int;
    int *p;
    int &operator*() const;
    deduced_forward &operator++();
    deduced_forward operator++(int);
    friend bool operator==(deduced_forward, deduced_forward) = default;
};
static_assert(is_same_v<iterator_traits<deduced_forward>::iterator_category, forward_iterator_tag>);
static_assert(is_same_v<iterator_traits<deduced_forward>::reference, int &>);
static_assert(is_same_v<iterator_traits<deduced_forward>::pointer, void>);
struct deduced_output {
    deduced_output &operator*();
    deduced_output &operator++();
    deduced_output operator++(int);
};
static_assert(is_same_v<iterator_traits<deduced_output>::iterator_category, output_iterator_tag>);
static_assert(is_same_v<iterator_traits<deduced_output>::difference_type, void>);
static_assert(is_same_v<iterator_traits<legacy_input>::pointer, int *>);

// Tags
static_assert(derived_from<contiguous_iterator_tag, random_access_iterator_tag>);
static_assert(derived_from<random_access_iterator_tag, bidirectional_iterator_tag>);
static_assert(derived_from<bidirectional_iterator_tag, forward_iterator_tag>);
static_assert(derived_from<forward_iterator_tag, input_iterator_tag>);
static_assert(!derived_from<output_iterator_tag, input_iterator_tag>);

// Concepts, one category after the other
static_assert(input_iterator<input> && !forward_iterator<input> && !copyable<input>);
static_assert(sentinel_for<end_at, input> && !sized_sentinel_for<end_at, input>);
static_assert(input_iterator<legacy_input> && !forward_iterator<legacy_input>);
static_assert(forward_iterator<multipass> && !bidirectional_iterator<multipass> && incrementable<multipass>);
static_assert(bidirectional_iterator<bidirectional> && !random_access_iterator<bidirectional>);
static_assert(random_access_iterator<int *> && contiguous_iterator<int *> && contiguous_iterator<const int *>);
static_assert(!input_iterator<int> && !input_or_output_iterator<void *> && weakly_incrementable<int>);
static_assert(incrementable<int> && !weakly_incrementable<bool> && !weakly_incrementable<float>);
static_assert(output_iterator<int *, int> && !output_iterator<const int *, int>);
static_assert(indirectly_readable<int *> && !indirectly_readable<int>);
static_assert(indirectly_writable<int *, long> && !indirectly_writable<const int *, int>);
static_assert(sized_sentinel_for<int *, int *> && !sized_sentinel_for<multipass, multipass>);

// disable_sized_sentinel_for can be specialized
struct unsized {
    int *p;
};
struct unsized_end {
    friend bool operator==(const multipass &, const unsized_end &);
    friend ptrdiff_t operator-(const multipass &, const unsized_end &);
    friend ptrdiff_t operator-(const unsized_end &, const multipass &);
};
} // namespace
template <> inline constexpr bool std::disable_sized_sentinel_for<unsized_end, multipass> = true;
namespace {
static_assert(sentinel_for<unsized_end, multipass> && !sized_sentinel_for<unsized_end, multipass>);

// Indirect callables, projections and algorithm requirements
struct member {
    int key;
    int other;
};
struct is_even {
    bool operator()(int v) const { return v % 2 == 0; }
};
static_assert(indirectly_unary_invocable<is_even, int *> && indirectly_regular_unary_invocable<is_even, int *>);
static_assert(indirect_unary_predicate<is_even, int *> && !indirect_unary_predicate<is_even, member *>);
static_assert(indirect_unary_predicate<is_even, projected<member *, int member::*>>);
static_assert(indirect_binary_predicate<ranges::less, int *, long *>);
static_assert(indirect_equivalence_relation<ranges::equal_to, int *>);
static_assert(indirect_strict_weak_order<ranges::less, int *>);
static_assert(is_same_v<indirect_result_t<is_even, int *>, bool>);
using by_key = projected<member *, int member::*>;
static_assert(is_same_v<by_key::value_type, int>);
static_assert(is_same_v<decltype(*declval<by_key &>()), int &>);
static_assert(is_same_v<iter_difference_t<by_key>, ptrdiff_t>);
static_assert(is_same_v<incrementable_traits<by_key>::difference_type, ptrdiff_t>);

struct move_only {
    move_only() = default;
    move_only(move_only &&) = default;
    move_only &operator=(move_only &&) = default;
    int value = 0;
};
static_assert(indirectly_movable<move_only *, move_only *> && indirectly_movable_storable<move_only *, move_only *>);
static_assert(!indirectly_copyable<move_only *, move_only *> && !indirectly_copyable_storable<move_only *, move_only *>);
static_assert(indirectly_copyable<int *, long *> && indirectly_copyable_storable<int *, long *>);
static_assert(indirectly_swappable<int *> && indirectly_swappable<move_only *> && !indirectly_swappable<const int *>);
static_assert(indirectly_comparable<int *, long *, ranges::equal_to>);
static_assert(permutable<int *> && !permutable<const int *> && !permutable<input>);
static_assert(mergeable<int *, int *, int *> && !mergeable<int *, int *, const int *>);
static_assert(sortable<int *> && !sortable<member *> && sortable<member *, ranges::less, int member::*>);

// Customization points: the poison pills, ADL, and the fallbacks
namespace poisoned {
struct handle {};
template <typename T> void iter_swap(T &, T &, int);
} // namespace poisoned
template <typename T>
concept movable_through = requires(T &&t) { ranges::iter_move(static_cast<T &&>(t)); };
template <typename T, typename U>
concept swappable_through = requires(T &&t, U &&u) { ranges::iter_swap(static_cast<T &&>(t), static_cast<U &&>(u)); };
static_assert(movable_through<int *> && movable_through<int (&)[2]>);
static_assert(!movable_through<int> && !movable_through<poisoned::handle>);
static_assert(swappable_through<int *, int *> && !swappable_through<int, int>);
static_assert(!swappable_through<const int *, const int *> && !swappable_through<poisoned::handle, poisoned::handle>);
static_assert(noexcept(ranges::iter_move(declval<int *&>())) &&
              noexcept(ranges::iter_swap(declval<int *&>(), declval<int *&>())));
static_assert(is_same_v<decltype(ranges::iter_move(declval<proxy &>())), int>);

constexpr bool evaluate() {
    int values[2] = {1, 2};
    int moves = 0;
    ranges::iter_swap(values + 0, values + 1);
    bool ok = values[0] == 2 && values[1] == 1;
    ranges::iter_swap(proxy{values, &moves}, proxy{values + 1, &moves});
    ok = ok && values[0] == 1 && ranges::iter_move(proxy{values, &moves}) == 1 && moves == 1;
    move_only a, b;
    a.value = 3;
    move_only *pa = &a, *pb = &b;
    ranges::iter_swap(pa, pb);
    return ok && a.value == 0 && b.value == 3;
}
static_assert(evaluate());

// Readable and writable but with references that cannot be swapped: the values are exchanged
struct cell {
    int *p;
    struct reference {
        int *p;
        constexpr operator int() const { return *p; }
        reference(const reference &) = default;
        constexpr explicit reference(int *q) : p(q) {}
        // Assigning a proxy writes through it, it does not rebind it
        // NOLINTNEXTLINE(bugprone-unhandled-self-assignment): self-assignment is harmless here
        constexpr reference &operator=(const reference &o) {
            *p = *o.p;
            return *this;
        }
        constexpr const reference &operator=(int v) const {
            *p = v;
            return *this;
        }
    };
    using value_type = int;
    constexpr reference operator*() const { return reference{p}; }
};

} // namespace
template <template <typename> class T, template <typename> class U>
struct std::basic_common_reference<cell::reference, int, T, U> {
    using type = int;
};
template <template <typename> class T, template <typename> class U>
struct std::basic_common_reference<int, cell::reference, T, U> {
    using type = int;
};

TEST_CASE("iterator customization points") {
    CHECK(evaluate());
    int values[2] = {4, 5};
    static_assert(swappable_through<cell, cell>);
    ranges::iter_swap(cell{values}, cell{values + 1});
    CHECK_EQ(values[0], 5);
    CHECK_EQ(values[1], 4);
    int moved = ranges::iter_move(values + 0);
    CHECK_EQ(moved, values[0]);
}
