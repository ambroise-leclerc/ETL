/// @brief basic_string and its allocator: which allocator a string has after each construction, assignment, swap and
/// concatenation, for every combination of the propagation traits; that memory goes back to the allocator it came
/// from, with the size it was asked with; fancy pointers; allocators with the fewest members.
#include "../libstd_harness/bdd.h"

#include "string_fixtures.h"

#include <cstddef>
#include <memory>
#include <new>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>

using namespace std;
using namespace string_fixtures;

namespace {

const char *const first = "the first string";
const char *const second = "a second string, which is longer";

template <bool Copy, bool Move, bool Swap> void propagation() {
    using A = Stateful<char, Copy, Move, Swap>;
    using S = basic_string<char, char_traits<char>, A>;
    static_assert(is_nothrow_move_assignable_v<S> == Move && is_nothrow_swappable_v<S> == Swap);
    static_assert(!is_default_constructible_v<A>);
    const int live = stats.live;
    {
        const S source(first, A(1));
        bdd::require(holds(source, first) && source.get_allocator().id == 1 && source.get_allocator() == A(1));

        // Copy construction asks the allocator which one the copy has; with an allocator, it has that one
        // NOLINTNEXTLINE(performance-unnecessary-copy-initialization): the copy is what is checked
        const S copy(source);
        const S extended(source, A(7));
        bdd::require(holds(copy, first) && copy.get_allocator().id == 101);
        bdd::require(holds(extended, first) && extended.get_allocator().id == 7);

        // Move construction takes the allocator and the buffer
        S victim(first, A(3));
        const char *buffer = victim.data();
        const S moved(std::move(victim));
        bdd::require(holds(moved, first) && moved.get_allocator().id == 3 && moved.data() == buffer);
        // NOLINTNEXTLINE(bugprone-use-after-move,clang-analyzer-cplusplus.Move): the moved-from state is checked
        bdd::require(holds(victim, "") && victim.capacity() == 0 && victim.get_allocator().id == 3);
        victim = second; // and is usable
        bdd::require(holds(victim, second));

        // With an allocator: the buffer when it is equal, a copy of the characters otherwise
        S equal(first, A(4));
        buffer = equal.data();
        const S stolen(std::move(equal), A(4));
        bdd::require(holds(stolen, first) && stolen.get_allocator().id == 4 && stolen.data() == buffer);
        S different(first, A(4));
        buffer = different.data();
        const S copied(std::move(different), A(5));
        bdd::require(holds(copied, first) && copied.get_allocator().id == 5 && copied.data() != buffer);

        // Copy assignment, from an allocator which differs and from an equal one, to and from an empty string
        S target(second, A(2));
        target = source;
        bdd::require(holds(target, first) && target.get_allocator().id == (Copy ? 1 : 2));
        S same(second, A(1));
        same = source;
        bdd::require(holds(same, first) && same.get_allocator().id == 1);
        const S longer(second, A(9));
        S small("x", A(2));
        small = longer;
        bdd::require(holds(small, second) && small.get_allocator().id == (Copy ? 9 : 2) && small.data() != longer.data());
        small.assign(source);
        bdd::require(holds(small, first) && small.get_allocator().id == (Copy ? 1 : 2));
        const S none(A(8));
        small = none;
        bdd::require(holds(small, "") && small.get_allocator().id == (Copy ? 8 : 2));
        small = longer;
        bdd::require(holds(small, second) && small.get_allocator().id == (Copy ? 9 : 2));

        // Move assignment: the buffer when the allocator propagates or is equal, a copy otherwise
        S from(first, A(1));
        buffer = from.data();
        S to(second, A(2));
        to = std::move(from);
        bdd::require(holds(to, first) && to.get_allocator().id == (Move ? 1 : 2) && (to.data() == buffer) == Move);
        S from_equal(first, A(2));
        buffer = from_equal.data();
        S to_equal(second, A(2));
        to_equal = std::move(from_equal);
        bdd::require(holds(to_equal, first) && to_equal.get_allocator().id == 2 && to_equal.data() == buffer);
        S assigned(second, A(2));
        S assigned_from(first, A(6));
        buffer = assigned_from.data();
        assigned.assign(std::move(assigned_from));
        bdd::require(holds(assigned, first) && assigned.get_allocator().id == (Move ? 6 : 2));
        bdd::require((assigned.data() == buffer) == Move);
        S from_empty(A(6));
        assigned = std::move(from_empty);
        bdd::require(holds(assigned, "") && assigned.get_allocator().id == (Move ? 6 : 2));

        // Swap: allocators which do not propagate must be equal
        S x(first, A(6)), y(second, A(6)), z(A(6));
        const char *px = x.data();
        const char *py = y.data();
        x.swap(y);
        bdd::require(holds(x, second) && holds(y, first) && x.data() == py && y.data() == px);
        swap(x, y);
        x.swap(z);
        bdd::require(holds(x, "") && holds(z, first) && z.data() == px && x.get_allocator().id == 6);
        if constexpr (Swap) {
            S left(first, A(1)), right(second, A(2));
            px = left.data();
            left.swap(right);
            bdd::require(holds(left, second) && left.get_allocator().id == 2 && right.get_allocator().id == 1);
            bdd::require(holds(right, first) && right.data() == px);
            swap(left, right);
            bdd::require(holds(left, first) && left.get_allocator().id == 1 && right.get_allocator().id == 2);
            // Each returns its buffer to the allocator it came with
            left.append(40, '+');
            right.shrink_to_fit();
        }

        // operator+: a copy of the allocator of the left string, or of the only one; the allocator of an rvalue
        bdd::require((source + source).get_allocator().id == 101 && (source + longer).get_allocator().id == 101);
        bdd::require((source + "x").get_allocator().id == 101 && ("x" + longer).get_allocator().id == 109);
        bdd::require((source + 'c').get_allocator().id == 101 && ('c' + longer).get_allocator().id == 109);
        bdd::require((S("r", A(3)) + source).get_allocator().id == 3 && (source + S("r", A(3))).get_allocator().id == 3);
        bdd::require((S("l", A(3)) + S("r", A(4))).get_allocator().id == 3 && holds(S("l", A(3)) + S("r", A(4)), "lr"));
        bdd::require(("p" + S("r", A(3))).get_allocator().id == 3 && ('c' + S("r", A(3))).get_allocator().id == 3);
        bdd::require((S("r", A(3)) + "p").get_allocator().id == 3 && (S("r", A(3)) + 'c').get_allocator().id == 3);
        bdd::require(holds(source + longer, "the first stringa second string, which is longer"));

        // The constructors which take an allocator have it
        const string_view view(second);
        bdd::require(S(A(8)).get_allocator().id == 8 && S(source, 4, A(8)).get_allocator().id == 8);
        bdd::require(holds(S(source, 4, 5, A(8)), "first") && S(source, 4, 5, A(8)).get_allocator().id == 8);
        bdd::require(S(view, 2, 6, A(8)).get_allocator().id == 8 && holds(S(view, 2, 6, A(8)), "second"));
        bdd::require(S(view, A(8)).get_allocator().id == 8 && S(second, 8, A(8)).get_allocator().id == 8);
        bdd::require(S(second, A(8)).get_allocator().id == 8 && S(3, 'c', A(8)).get_allocator().id == 8);
        bdd::require(S(second, second + 8, A(8)).get_allocator().id == 8 && holds(S(second, second + 8, A(8)), "a second"));
        bdd::require(S(InputChars<char>{second}, InputChars<char>{second + 8}, A(8)).get_allocator().id == 8);
        bdd::require(S(from_range, view, A(8)).get_allocator().id == 8 && S({'i', 'l'}, A(8)).get_allocator().id == 8);
        bdd::require(S(from_range, UntilNull<char>{second}, A(8)).get_allocator().id == 8);
        // The substring of an rvalue: its buffer when the allocators are equal
        S whole(second, A(8));
        buffer = whole.data();
        const S part(std::move(whole), 2, 6, A(8));
        bdd::require(holds(part, "second") && part.data() == buffer && part.get_allocator().id == 8);
        S elsewhere(second, A(1));
        buffer = elsewhere.data();
        const S apart(std::move(elsewhere), 2, A(8));
        bdd::require(holds(apart, second + 2) && apart.data() != buffer && apart.get_allocator().id == 8);

        // Growing, shrinking and the range operations keep the allocator
        S grown(first, A(5));
        grown.append(second).insert(0, 40, '-').replace(1, 2, view).erase(0, 3);
        grown.append_range(view);
        grown.insert_range(grown.begin(), view);
        grown.replace_with_range(grown.begin(), grown.begin() + 1, view);
        grown.assign_range(view);
        grown.append(InputChars<char>{second}, InputChars<char>{second + 8});
        grown.reserve(300);
        grown.shrink_to_fit();
        grown.resize(200, '.');
        grown.resize_and_overwrite(250, [](char *, size_t) { return 3; });
        bdd::require(holds(grown, "a s") && grown.get_allocator().id == 5);
        grown.clear();
        grown.shrink_to_fit();
        bdd::require(holds(grown, "") && grown.capacity() == 0 && grown.get_allocator().id == 5);
    }
    bdd::require(stats.live == live, "every buffer is given back");
    bdd::require(stats.foreign == 0, "to the allocator it came from, with its size");
}

// Nothing but what an allocator must have
template <typename T> struct Minimal {
    using value_type = T;
    Minimal() = default;
    template <typename U> Minimal(const Minimal<U> &) {}
    T *allocate(size_t n) { return static_cast<T *>(::operator new(n * sizeof(T))); }
    void deallocate(T *p, size_t) { ::operator delete(p); }
    template <typename U> bool operator==(const Minimal<U> &) const { return true; }
};

// Always equal, and with no propagation: a move assignment takes the buffer all the same
template <typename T> struct Stateless {
    using value_type = T;
    using is_always_equal = true_type;
    using propagate_on_container_move_assignment = false_type;
    using propagate_on_container_swap = false_type;
    Stateless() = default;
    template <typename U> Stateless(const Stateless<U> &) {}
    T *allocate(size_t n) { return allocator<T>().allocate(n); }
    void deallocate(T *p, size_t n) { allocator<T>().deallocate(p, n); }
    friend bool operator==(const Stateless &, const Stateless &) { return true; }
};

} // namespace

const auto string_allocator_propagation_scenario =
    bdd::scenario("std::string follows the propagation traits of its allocator", "[libstd][string][allocator]", [] {
        bdd::when("nothing propagates", [] { propagation<false, false, false>(); });
        bdd::when("copy assignment propagates", [] { propagation<true, false, false>(); });
        bdd::when("move assignment propagates", [] { propagation<false, true, false>(); });
        bdd::when("swap propagates", [] { propagation<false, false, true>(); });
        bdd::when("copy and move assignments propagate", [] { propagation<true, true, false>(); });
        bdd::when("copy assignment and swap propagate", [] { propagation<true, false, true>(); });
        bdd::when("move assignment and swap propagate", [] { propagation<false, true, true>(); });
        bdd::when("everything propagates", [] { propagation<true, true, true>(); });
    });

const auto string_allocator_accounting_scenario = bdd::scenario(
    "std::string allocates its characters and their terminator, and nothing when empty", "[libstd][string][allocator]", [] {
        using A = Stateful<char, true, true, true>;
        using S = basic_string<char, char_traits<char>, A>;
        const int allocations = stats.allocations;
        const int live = stats.live;
        {
            S empty(A(1));
            const S from_empty_literal("", A(1));
            const S copy(empty);
            S moved(std::move(empty));
            moved = copy;
            moved.clear();
            moved.shrink_to_fit();
            const S sum = copy + moved;
            bdd::require(stats.allocations == allocations && stats.live == live, "empty strings own nothing");
            bdd::require(holds(sum, "") && holds(from_empty_literal, "") && moved.capacity() == 0);

            S s("12345", A(1));
            bdd::require(stats.allocations == allocations + 1 && s.capacity() == 5);
            s.push_back('6'); // twice the capacity
            bdd::require(stats.allocations == allocations + 2 && s.capacity() == 10 && stats.live == live + 1);
            s.append(4, '7');
            bdd::require(stats.allocations == allocations + 2 && s.capacity() == 10);
            s.append(30, '8'); // more than twice: what is needed
            bdd::require(stats.allocations == allocations + 3 && s.capacity() == 40 && s.size() == 40);
            s.reserve(41);
            bdd::require(stats.allocations == allocations + 4 && s.capacity() == 41);
            s.erase(3);
            s.shrink_to_fit();
            bdd::require(stats.allocations == allocations + 5 && s.capacity() == 3 && holds(s, "123"));
            // The temporaries of a sum are released
            const S total = s + "4567" + s;
            bdd::require(holds(total, "1234567123") && stats.live == live + 2);
        }
        bdd::require(stats.live == live && stats.foreign == 0);
    });

const auto string_fancy_pointer_scenario =
    bdd::scenario("std::string keeps its buffer in the pointer type of its allocator", "[libstd][string][allocator]", [] {
        using A = FancyAllocator<char>;
        using S = basic_string<char, char_traits<char>, A>;
        static_assert(is_same_v<S::pointer, Fancy<char>> && is_same_v<S::const_pointer, Fancy<const char>>);
        static_assert(!is_convertible_v<Fancy<char>, char *> && !is_constructible_v<Fancy<char>, int>);
        static_assert(is_same_v<allocator_traits<A>::void_pointer, Fancy<void>>);
        const int live = fancyLive;
        {
            S s("fancy", A(1));
            const S other("another allocator", A(2));
            bdd::require(fancyLive == live + 2 && holds(s, "fancy") && s.get_allocator().id == 1);
            for (int i = 0; i < 100; ++i)
                s.push_back(static_cast<char>('a' + i % 26));
            bdd::require(s.size() == 105 && s[5] == 'a' && s[104] == 'v' && s.c_str()[105] == '\0');
            s.insert(5, s.data(), 5).replace(0, 5, other, 7).erase(10, 5);
            bdd::require(string_view(s.data(), 12) == " allocatorab");
            s.resize(10);
            s.shrink_to_fit();
            bdd::require(holds(s, " allocator") && s.capacity() == 10);
            const char *buffer = s.data();
            S moved(std::move(s));
            bdd::require(moved.data() == buffer && holds(moved, " allocator"));
            // The allocators differ and do not propagate: the characters are copied
            S target("t", A(2));
            target = std::move(moved);
            bdd::require(holds(target, " allocator") && target.data() != buffer && target.get_allocator().id == 2);
            target = other;
            S stolen(std::move(target), A(2));
            S copied(std::move(stolen), A(3));
            bdd::require(holds(copied, "another allocator") && copied.get_allocator().id == 3);
            S same("same allocator", A(3));
            same.swap(copied);
            bdd::require(holds(same, "another allocator") && holds(copied, "same allocator"));
            bdd::require(holds(same.substr(8), "allocator") && holds(std::move(same).substr(0, 7), "another"));
            bdd::require(holds(copied + other, "same allocatoranother allocator") && copied.find("alloc") == 5);
            bdd::require_throws<out_of_range>([&] { static_cast<void>(copied.at(14)); });
            bdd::require_throws<length_error>([&] { copied.reserve(copied.max_size() + 1); });
            bdd::require(holds(copied, "same allocator"));
        }
        bdd::require(fancyLive == live, "every buffer is given back");
    });

const auto string_minimal_allocator_scenario =
    bdd::scenario("std::string needs no more of an allocator than the standard asks", "[libstd][string][allocator]", [] {
        basic_string<char, char_traits<char>, Minimal<char>> s("minimal");
        auto copy = s;
        copy += s;
        s = std::move(copy);
        s.insert(0, "the ").replace(4, 7, "least").shrink_to_fit();
        decltype(s) other;
        swap(s, other);
        bdd::require(holds(other, "the leastminimal") && holds(s, "") &&
                     other.max_size() == static_cast<size_t>(PTRDIFF_MAX) - 1);
        static_assert(is_nothrow_move_assignable_v<decltype(s)> && is_nothrow_swappable_v<decltype(s)>);

        using S = basic_string<char16_t, char_traits<char16_t>, Stateless<char16_t>>;
        static_assert(is_nothrow_move_assignable_v<S> && is_nothrow_swappable_v<S>);
        S from(u"always equal");
        const char16_t *buffer = from.data();
        S to(u"a previous value");
        to = std::move(from);
        bdd::require(holds(to, "always equal") && to.data() == buffer);
        const S extended(std::move(to), Stateless<char16_t>());
        bdd::require(holds(extended, "always equal") && extended.data() == buffer);
    });
