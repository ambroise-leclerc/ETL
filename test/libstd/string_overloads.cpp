/// @brief Every overload of basic_string, for the five character types. Each function below is evaluated twice: in a
/// static assertion, on the host and for AVR (16-bit size_t), and at run time on the host, where the sources of the
/// operations are compared with the addresses of the string. A function returns the line of its first expectation
/// which does not hold, or 0.
#include "../libstd_harness/harness.h"

#include "string_fixtures.h"

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>

using namespace std;
using namespace string_fixtures;

namespace {

#define EXPECT(...)                                                                                                            \
    do {                                                                                                                       \
        const bool expectation = (__VA_ARGS__);                                                                                \
        if (!expectation)                                                                                                      \
            return __LINE__;                                                                                                   \
    } while (false)
#define X(literal) ETL_TEXT(C, literal)

// --- constructors, assignment and deduction guides ---

template <typename C> constexpr int constructors() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    using N = typename S::size_type;
    const allocator<C> a;
    const C *abc = X("abcdef");
    const S source(abc);

    // basic_string(), basic_string(const Allocator &)
    const S none;
    const S none_a(a);
    EXPECT(holds(none, "") && none.capacity() == 0 && holds(none_a, "") && none_a.capacity() == 0);

    // basic_string(const basic_string &), basic_string(basic_string &&)
    S copy(source);
    EXPECT(holds(copy, "abcdef") && copy.data() != source.data() && holds(source, "abcdef"));
    const C *buffer = copy.data();
    const S moved(std::move(copy));
    // NOLINTNEXTLINE(bugprone-use-after-move,clang-analyzer-cplusplus.Move): the moved-from state is checked
    EXPECT(holds(moved, "abcdef") && moved.data() == buffer && holds(copy, "") && copy.capacity() == 0);
    S empty_source;
    const S empty_copy(empty_source);
    const S empty_moved(std::move(empty_source));
    EXPECT(holds(empty_copy, "") && holds(empty_moved, "") && empty_copy.capacity() == 0);

    // basic_string(const basic_string &, pos [, a]), basic_string(const basic_string &, pos, n [, a])
    EXPECT(holds(S(source, 2), "cdef") && holds(S(source, 6), "") && holds(S(source, 0), "abcdef"));
    EXPECT(holds(S(source, 2, a), "cdef"));
    EXPECT(holds(S(source, 1, 3), "bcd") && holds(S(source, 4, 9), "ef") && holds(S(source, 6, 1), ""));
    EXPECT(holds(S(source, 0, S::npos), "abcdef") && holds(S(source, 3, 0), "") && holds(S(source, 1, 3, a), "bcd"));

    // basic_string(basic_string &&, pos [, a]), basic_string(basic_string &&, pos, n [, a]): the buffer is reused
    {
        S r1(abc), r2(abc), r3(abc), r4(abc), r5(abc);
        const C *p1 = r1.data();
        const S tail(std::move(r1), 2);
        EXPECT(holds(tail, "cdef") && tail.data() == p1);
        EXPECT(holds(S(std::move(r2), 6), "") && holds(S(std::move(r3), 4, a), "ef"));
        const C *p4 = r4.data();
        const S middle(std::move(r4), 1, 3);
        EXPECT(holds(middle, "bcd") && middle.data() == p4);
        EXPECT(holds(S(std::move(r5), 2, 9, a), "cdef"));
    }

    // basic_string(const T &, pos, n [, a]): anything which converts to a view, a pointer included
    EXPECT(holds(S(V(abc), 1, 3), "bcd") && holds(S(ViewLike<C>{abc}, 4, 7), "ef") && holds(S(abc, 1, 3), "bcd"));
    EXPECT(holds(S(V(abc), 6, 1, a), "") && holds(S(source, 2, 2, a), "cd"));

    // explicit basic_string(const T & [, a])
    EXPECT(holds(S(V(abc)), "abcdef") && holds(S(V(abc).substr(2, 2), a), "cd") && holds(S(ViewLike<C>{abc}), "abcdef"));
    EXPECT(holds(S(V()), "") && holds(S(ViewLike<C>{abc}, a), "abcdef"));

    // basic_string(const charT *, n [, a]), basic_string(const charT * [, a])
    EXPECT(holds(S(abc, 3), "abc") && holds(S(abc, N(0)), "") && holds(S(abc, 2, a), "ab"));
    const S embedded(X("a\0b"), 3);
    EXPECT(embedded.size() == 3 && embedded[1] == C() && embedded[2] == C('b') && embedded.c_str()[3] == C());
    EXPECT(holds(S(abc), "abcdef") && holds(S(X("")), "") && holds(S(abc, a), "abcdef") && S(X("a\0b")).size() == 1);
    const S converted = abc;
    EXPECT(holds(converted, "abcdef"));

    // basic_string(n, c [, a])
    EXPECT(holds(S(3, C('x')), "xxx") && holds(S(N(0), C('x')), "") && holds(S(2, C('y'), a), "yy"));
    EXPECT(S(2, C()).size() == 2);

    // basic_string(InputIterator, InputIterator [, a])
    EXPECT(holds(S(abc + 1, abc + 3), "bc") && holds(S(abc, abc), "") && holds(S(abc, abc + 6, a), "abcdef"));
    EXPECT(holds(S(InputChars<C>{abc}, InputChars<C>{abc + 6}), "abcdef"));
    EXPECT(holds(S(InputChars<C>{abc + 2}, InputChars<C>{abc + 4}, a), "cd"));
    EXPECT(holds(S(source.rbegin(), source.rend()), "fedcba") && holds(S(source.begin() + 4, source.end(), a), "ef"));

    // basic_string(from_range_t, R && [, a]): sized, neither sized nor common, and of another character type
    EXPECT(holds(S(from_range, V(abc)), "abcdef") && holds(S(from_range, source, a), "abcdef"));
    EXPECT(holds(S(from_range, UntilNull<C>{abc}), "abcdef") && holds(S(from_range, UntilNull<C>{abc + 4}, a), "ef"));
    EXPECT(holds(S(from_range, V()), "") && holds(S(from_range, string_view("narrow")), "narrow"));

    // basic_string(initializer_list<charT> [, a])
    const S braced = {C('i'), C('l')};
    EXPECT(holds(braced, "il") && holds(S({C('a')}, a), "a") && holds(S(initializer_list<C>()), ""));

    // basic_string(const basic_string &, a), basic_string(basic_string &&, a)
    S extended_source(abc);
    const S extended_copy(extended_source, a);
    EXPECT(holds(extended_copy, "abcdef") && extended_copy.data() != extended_source.data());
    const C *extended_buffer = extended_source.data();
    const S extended_move(std::move(extended_source), a);
    EXPECT(holds(extended_move, "abcdef") && extended_move.data() == extended_buffer);

    // Deduction guides
    const basic_string from_iterators(abc + 1, abc + 3);
    const basic_string from_input(InputChars<C>{abc}, InputChars<C>{abc + 1}, a);
    const basic_string from_a_range(from_range, UntilNull<C>{abc});
    const V whole = abc;
    const basic_string from_a_view(whole);
    const basic_string from_a_view_a(V(abc), a);
    const basic_string from_a_subview(V(abc), 1, 2);
    const basic_string from_a_subview_a(V(abc), 1, 2, a);
    EXPECT(is_same_v<decltype(from_iterators), const S> && is_same_v<decltype(from_input), const S>);
    EXPECT(is_same_v<decltype(from_a_range), const S> && is_same_v<decltype(from_a_view), const S>);
    EXPECT(is_same_v<decltype(from_a_view_a), const S> && is_same_v<decltype(from_a_subview), const S>);
    EXPECT(is_same_v<decltype(from_a_subview_a), const S>);
    EXPECT(holds(from_iterators, "bc") && holds(from_input, "a") && holds(from_a_range, "abcdef"));
    EXPECT(holds(from_a_view, "abcdef") && holds(from_a_view_a, "abcdef") && holds(from_a_subview, "bc"));
    EXPECT(holds(from_a_subview_a, "bc"));
    return 0;
}

template <typename C> constexpr int assignments() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    const C *abc = X("abcdef");
    const S source(abc);
    S s(X("a previous and longer value"));

    // operator=(const basic_string &), operator=(basic_string &&)
    EXPECT(&(s = source) == &s && holds(s, "abcdef") && s.data() != source.data());
    S other(X("xy"));
    const C *buffer = other.data();
    EXPECT(&(s = std::move(other)) == &s && holds(s, "xy") && s.data() == buffer);
    S &alias = s;
    s = alias;
    EXPECT(holds(s, "xy"));
    s = std::move(alias);
    EXPECT(holds(s, "xy"));
    s = S();
    EXPECT(holds(s, ""));
    s = source;
    EXPECT(holds(s, "abcdef"));

    // operator=(const T &), operator=(const charT *), operator=(charT), operator=(initializer_list<charT>)
    EXPECT(&(s = V(abc).substr(1, 2)) == &s && holds(s, "bc"));
    EXPECT(&(s = ViewLike<C>{abc}) == &s && holds(s, "abcdef"));
    EXPECT(&(s = X("pointer")) == &s && holds(s, "pointer"));
    EXPECT(&(s = C('c')) == &s && holds(s, "c"));
    EXPECT(&(s = {C('i'), C('l')}) == &s && holds(s, "il"));
    s = X("");
    EXPECT(holds(s, ""));

    // from its own characters
    s = abc;
    s = s.data() + 2;
    EXPECT(holds(s, "cdef"));
    s = V(s).substr(1, 2);
    EXPECT(holds(s, "de"));
    s = s[1];
    EXPECT(holds(s, "e"));
    return 0;
}

// --- iterators and capacity ---

template <typename C> struct Overwrite {
    constexpr size_t operator()(C *p, size_t n) && {
        p[0] = C('m');
        return n;
    }
};

template <typename C> constexpr int iterators_and_capacity() {
    using S = basic_string<C>;
    using N = typename S::size_type;
    S s(X("abcdef"));
    const S &c = s;
    S e;

    EXPECT(*s.begin() == C('a') && *(s.end() - 1) == C('f') && s.end() - s.begin() == 6);
    EXPECT(*c.begin() == C('a') && *(c.end() - 1) == C('f') && c.end() - c.begin() == 6);
    EXPECT(s.cbegin() == c.begin() && s.cend() == c.end() && s.begin() == s.cbegin() && s.begin() < s.cend());
    EXPECT(*s.rbegin() == C('f') && *(s.rend() - 1) == C('a') && s.rend() - s.rbegin() == 6);
    EXPECT(*c.rbegin() == C('f') && *(c.rend() - 1) == C('a') && c.rend() - c.rbegin() == 6);
    EXPECT(s.crbegin() == c.rbegin() && s.crend() == c.rend() && s.rbegin().base() == s.end());
    EXPECT(s.crend().base() == s.cbegin() && to_address(s.begin()) == s.data() && to_address(c.end()) == c.data() + 6);
    *s.begin() = C('A');
    *s.rbegin() = C('F');
    s.begin()[1] = C('B');
    EXPECT(holds(s, "ABcdeF") && holds(S(c.rbegin(), c.rend()), "FedcBA"));
    EXPECT(e.begin() == e.end() && e.cbegin() == e.cend() && e.rbegin() == e.rend() && e.crbegin() == e.crend());
    const typename S::const_iterator converted = s.begin() + 2;
    EXPECT(converted == s.begin() + 2 && *converted == C('c') && typename S::iterator() == typename S::iterator());
    N count = 0;
    for (const C &character : c)
        count += character == C('c') ? 1 : 0;
    EXPECT(count == 1);

    // size, length, max_size, capacity, empty
    EXPECT(s.size() == 6 && s.length() == 6 && !s.empty() && s.capacity() >= 6);
    EXPECT(e.size() == 0 && e.length() == 0 && e.empty() && e.capacity() == 0);
    const size_t allocatable = static_cast<size_t>(-1) / sizeof(C);
    const size_t addressable = static_cast<size_t>(PTRDIFF_MAX);
    EXPECT(s.max_size() == (allocatable < addressable ? allocatable : addressable) - 1 && e.max_size() == s.max_size());

    // resize(n, c), resize(n)
    s.resize(8, C('x'));
    EXPECT(holds(s, "ABcdeFxx"));
    s.resize(3, C('y'));
    EXPECT(holds(s, "ABc"));
    s.resize(3, C('z'));
    EXPECT(holds(s, "ABc"));
    s.resize(5);
    EXPECT(s.size() == 5 && s[2] == C('c') && s[3] == C() && s[4] == C() && s.c_str()[5] == C());
    const N kept = s.capacity();
    s.resize(0);
    EXPECT(holds(s, "") && s.capacity() == kept);
    e.resize(0);
    EXPECT(holds(e, "") && e.capacity() == 0);
    e.resize(2, C('q'));
    EXPECT(holds(e, "qq"));

    // reserve, shrink_to_fit, clear
    S r(X("abc"));
    r.reserve(20);
    EXPECT(holds(r, "abc") && r.capacity() >= 20);
    const C *buffer = r.data();
    const N capacity = r.capacity();
    r.reserve(5);
    r.reserve(0);
    r.reserve(capacity);
    EXPECT(holds(r, "abc") && r.data() == buffer && r.capacity() == capacity);
    r.shrink_to_fit();
    EXPECT(holds(r, "abc") && r.capacity() == 3);
    buffer = r.data();
    r.shrink_to_fit();
    EXPECT(r.data() == buffer && r.capacity() == 3);
    r.clear();
    EXPECT(holds(r, "") && r.capacity() == 3 && r.data() == buffer);
    r.clear();
    r.shrink_to_fit();
    EXPECT(holds(r, "") && r.capacity() == 0);
    S untouched;
    untouched.reserve(0);
    untouched.shrink_to_fit();
    untouched.clear();
    EXPECT(holds(untouched, "") && untouched.capacity() == 0);

    // resize_and_overwrite: the buffer holds the previous characters, and the result is the new size
    S o(X("abc"));
    o.resize_and_overwrite(6, [](C *p, N n) {
        const bool seen = n == 6 && p[0] == C('a') && p[1] == C('b') && p[2] == C('c');
        p[3] = C('d');
        p[4] = C('e');
        p[5] = C('?');
        return seen ? 5 : 0;
    });
    EXPECT(holds(o, "abcde"));
    o.resize_and_overwrite(2, [](C *p, N n) {
        p[0] = C('z');
        return n;
    });
    EXPECT(holds(o, "zb"));
    o.resize_and_overwrite(10, [](C *, N) { return static_cast<signed char>(0); });
    EXPECT(holds(o, "") && o.capacity() >= 10);
    o.resize_and_overwrite(1, Overwrite<C>());
    EXPECT(holds(o, "m"));
    S nothing;
    nothing.resize_and_overwrite(0, [](C *, N n) { return n; });
    EXPECT(holds(nothing, "") && nothing.capacity() == 0);
    return 0;
}

// --- element access ---

template <typename C> constexpr int element_access() {
    using S = basic_string<C>;
    S s(X("abc"));
    const S &c = s;
    EXPECT(s[0] == C('a') && c[2] == C('c') && c[3] == C() && s[3] == C() && &s[1] == s.data() + 1);
    EXPECT(s.at(1) == C('b') && c.at(2) == C('c') && &c.at(0) == c.data());
    EXPECT(s.front() == C('a') && c.front() == C('a') && s.back() == C('c') && c.back() == C('c'));
    s[0] = C('x');
    s.at(1) = C('y');
    s.back() = C('z');
    EXPECT(holds(s, "xyz"));
    s.front() = C('w');
    EXPECT(holds(s, "wyz") && S()[0] == C());
    return 0;
}

// --- append, assign and insert ---

template <typename C> constexpr int appending() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    using N = typename S::size_type;
    const S ab(X("ab"));
    const V cd = X("cd");
    const ViewLike<C> ef{X("ef")};
    const C *text = X("0123");

    // operator+=
    S s;
    EXPECT(&(s += ab) == &s && holds(s, "ab"));
    EXPECT(&(s += cd) == &s && holds(s, "abcd"));
    EXPECT(&(s += ef) == &s && holds(s, "abcdef"));
    EXPECT(&(s += X("gh")) == &s && holds(s, "abcdefgh"));
    EXPECT(&(s += C('i')) == &s && holds(s, "abcdefghi"));
    EXPECT(&(s += {C('j'), C('k')}) == &s && holds(s, "abcdefghijk"));

    // append(const basic_string &), append(const basic_string &, pos, n = npos)
    S a;
    EXPECT(&a.append(ab) == &a && holds(a, "ab"));
    EXPECT(&a.append(ab, 1) == &a && holds(a, "abb"));
    EXPECT(&a.append(ab, 0, 1) == &a && holds(a, "abba"));
    EXPECT(holds(a.append(ab, 2), "abba") && holds(a.append(ab, 1, 9), "abbab") && holds(a.append(S()), "abbab"));

    // append(const T &), append(const T &, pos, n = npos)
    a.clear();
    EXPECT(&a.append(cd) == &a && holds(a, "cd") && &a.append(ef) == &a && holds(a, "cdef"));
    EXPECT(&a.append(cd, 1) == &a && holds(a, "cdefd"));
    EXPECT(&a.append(ef, 0, 1) == &a && holds(a, "cdefde"));
    EXPECT(holds(a.append(V(X("xyz")), 1, 7), "cdefdeyz") && holds(a.append(V(X("xyz")), 3), "cdefdeyz"));

    // append(const charT *, n), append(const charT *), append(n, c)
    a.clear();
    EXPECT(&a.append(X("pqrs"), 2) == &a && holds(a, "pq") && holds(a.append(X("pqrs"), N(0)), "pq"));
    EXPECT(&a.append(X("tu")) == &a && holds(a, "pqtu") && holds(a.append(X("")), "pqtu"));
    EXPECT(&a.append(3, C('x')) == &a && holds(a, "pqtuxxx") && holds(a.append(N(0), C('y')), "pqtuxxx"));

    // append(InputIterator, InputIterator), append_range, append(initializer_list<charT>), push_back
    a.clear();
    EXPECT(&a.append(text, text + 2) == &a && holds(a, "01"));
    EXPECT(&a.append(InputChars<C>{text + 2}, InputChars<C>{text + 4}) == &a && holds(a, "0123"));
    EXPECT(holds(a.append(ab.rbegin(), ab.rend()), "0123ba") && holds(a.append(text, text), "0123ba"));
    EXPECT(&a.append_range(V(X("vw"))) == &a && holds(a, "0123bavw"));
    EXPECT(&a.append_range(UntilNull<C>{X("z")}) == &a && holds(a, "0123bavwz") && holds(a.append_range(V()), "0123bavwz"));
    EXPECT(&a.append({C('!'), C('?')}) == &a && holds(a, "0123bavwz!?"));
    a.push_back(C('.'));
    EXPECT(holds(a, "0123bavwz!?.") && holds(a.append(ab).append(1, C('c')), "0123bavwz!?.abc"));

    // Growth, one character at a time: the terminator follows
    S g;
    for (N i = 0; i < 40; ++i) {
        g.push_back(static_cast<C>('a' + i % 26));
        EXPECT(g.size() == i + 1 && g.capacity() >= g.size() && g.c_str()[i + 1] == C() &&
               g[i] == static_cast<C>('a' + i % 26));
    }
    EXPECT(g[0] == C('a') && g[25] == C('z') && g[26] == C('a') && g[39] == C('n'));

    // From its own characters, with and without room for them
    S t(X("abc"));
    EXPECT(holds(t.append(t), "abcabc") && holds(t += t, "abcabcabcabc"));
    t.assign(X("abc"));
    t.shrink_to_fit();
    EXPECT(holds(t.append(t, 1), "abcbc") && holds(t.append(t, 0, 2), "abcbcab"));
    t.assign(X("abc"));
    t.shrink_to_fit();
    EXPECT(holds(t.append(t.data() + 1, 2), "abcbc"));
    t.reserve(40);
    EXPECT(holds(t.append(t.data(), 3), "abcbcabc") && holds(t.append(t.c_str()), "abcbcabcabcbcabc"));
    t.assign(X("abc"));
    EXPECT(holds(t.append(V(t)), "abcabc") && holds(t.append(V(t), 4), "abcabcbc"));
    EXPECT(holds(t.append(t.begin(), t.begin() + 2), "abcabcbcab") && holds(t.append_range(t), "abcabcbcababcabcbcab"));
    t.assign(X("xy"));
    EXPECT(holds(t.append(t.rbegin(), t.rend()), "xyyx"));
    t.push_back(t[0]);
    t += t.back();
    EXPECT(holds(t, "xyyxxx") && holds(t.append(2, t[1]), "xyyxxxyy"));
    return 0;
}

template <typename C> constexpr int assigning() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    using N = typename S::size_type;
    const S abc(X("abc"));
    const C *text = X("0123");
    S s(X("a previous value"));

    // assign(const basic_string &), assign(basic_string &&), assign(const basic_string &, pos, n = npos)
    EXPECT(&s.assign(abc) == &s && holds(s, "abc") && s.data() != abc.data());
    S other(X("moved"));
    const C *buffer = other.data();
    EXPECT(&s.assign(std::move(other)) == &s && holds(s, "moved") && s.data() == buffer);
    EXPECT(&s.assign(abc, 1) == &s && holds(s, "bc"));
    EXPECT(&s.assign(abc, 0, 2) == &s && holds(s, "ab"));
    EXPECT(holds(s.assign(abc, 3), "") && holds(s.assign(abc, 1, 9), "bc"));

    // assign(const T &), assign(const T &, pos, n = npos)
    EXPECT(&s.assign(V(X("view"))) == &s && holds(s, "view") && holds(s.assign(ViewLike<C>{X("like")}), "like"));
    EXPECT(&s.assign(V(X("view")), 2) == &s && holds(s, "ew"));
    EXPECT(&s.assign(ViewLike<C>{X("like")}, 1, 2) == &s && holds(s, "ik"));
    EXPECT(holds(s.assign(V(X("view")), 1, 9), "iew") && holds(s.assign(V(X("view")), 4), ""));

    // assign(const charT *, n), assign(const charT *), assign(n, c)
    EXPECT(&s.assign(X("pointer"), 5) == &s && holds(s, "point") && holds(s.assign(X("pointer"), N(0)), ""));
    EXPECT(&s.assign(X("ptr")) == &s && holds(s, "ptr") && holds(s.assign(X("")), ""));
    EXPECT(&s.assign(4, C('z')) == &s && holds(s, "zzzz") && holds(s.assign(N(0), C('z')), ""));

    // assign(InputIterator, InputIterator), assign_range, assign(initializer_list<charT>)
    EXPECT(&s.assign(text + 1, text + 3) == &s && holds(s, "12"));
    EXPECT(&s.assign(InputChars<C>{text}, InputChars<C>{text + 4}) == &s && holds(s, "0123"));
    EXPECT(holds(s.assign(abc.rbegin(), abc.rend()), "cba") && holds(s.assign(text, text), ""));
    EXPECT(&s.assign_range(V(X("range"))) == &s && holds(s, "range"));
    EXPECT(&s.assign_range(UntilNull<C>{X("until")}) == &s && holds(s, "until") && holds(s.assign_range(V()), ""));
    EXPECT(&s.assign({C('i'), C('l')}) == &s && holds(s, "il"));

    // A longer value grows the buffer, a shorter one keeps it
    S g(X("ab"));
    g.shrink_to_fit();
    EXPECT(holds(g.assign(X("a much longer value than before")), "a much longer value than before"));
    buffer = g.data();
    EXPECT(holds(g.assign(X("short")), "short") && g.data() == buffer);

    // From its own characters
    S t(X("abcdef"));
    S &alias = t;
    EXPECT(holds(t.assign(alias), "abcdef") && holds(t.assign(std::move(alias)), "abcdef"));
    EXPECT(holds(t.assign(t, 2), "cdef") && holds(t.assign(t, 1, 2), "de"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.assign(t.data() + 2, 3), "cde") && holds(t.assign(t.c_str() + 1), "de"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.assign(V(t).substr(3)), "def") && holds(t.assign(V(t), 1, 1), "e"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.assign(t.begin() + 1, t.end() - 1), "bcde") && holds(t.assign(t.rbegin(), t.rend()), "edcb"));
    EXPECT(holds(t.assign_range(V(t).substr(2)), "cb") && holds(t.assign(3, t[1]), "bbb"));
    return 0;
}

template <typename C> constexpr int inserting() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    using N = typename S::size_type;
    const S bc(X("bc"));
    const C *text = X("0123");
    S s(X("ad"));

    // insert(pos, const basic_string &), insert(pos1, const basic_string &, pos2, n = npos)
    EXPECT(&s.insert(1, bc) == &s && holds(s, "abcd"));
    EXPECT(holds(s.insert(0, bc), "bcabcd") && holds(s.insert(6, bc), "bcabcdbc") && holds(s.insert(3, S()), "bcabcdbc"));
    s.assign(X("ad"));
    EXPECT(&s.insert(1, bc, 1) == &s && holds(s, "acd"));
    EXPECT(&s.insert(0, bc, 0, 1) == &s && holds(s, "bacd"));
    EXPECT(holds(s.insert(4, bc, 2), "bacd") && holds(s.insert(2, bc, 1, 9), "baccd"));

    // insert(pos, const T &), insert(pos1, const T &, pos2, n = npos)
    s.assign(X("ad"));
    EXPECT(&s.insert(1, V(X("xy"))) == &s && holds(s, "axyd") && holds(s.insert(0, ViewLike<C>{X("<")}), "<axyd"));
    EXPECT(&s.insert(5, V(X("xyz")), 1) == &s && holds(s, "<axydyz"));
    EXPECT(&s.insert(1, ViewLike<C>{X("xyz")}, 0, 1) == &s && holds(s, "<xaxydyz"));
    EXPECT(holds(s.insert(0, V(X("xyz")), 2, 9), "z<xaxydyz") && holds(s.insert(1, V(X("xyz")), 3), "z<xaxydyz"));

    // insert(pos, const charT *, n), insert(pos, const charT *), insert(pos, n, c)
    s.assign(X("ad"));
    EXPECT(&s.insert(1, X("bcXX"), 2) == &s && holds(s, "abcd") && holds(s.insert(0, X("__"), N(0)), "abcd"));
    EXPECT(&s.insert(4, X("e")) == &s && holds(s, "abcde") && holds(s.insert(0, X("")), "abcde"));
    EXPECT(&s.insert(2, 2, C('-')) == &s && holds(s, "ab--cde"));
    EXPECT(holds(s.insert(7, 1, C('!')), "ab--cde!") && holds(s.insert(N(0), N(0), C('?')), "ab--cde!"));

    // insert(const_iterator, c), insert(const_iterator, n, c): the result points to the first character inserted
    s.assign(X("ad"));
    auto it = s.insert(s.begin() + 1, C('b'));
    EXPECT(holds(s, "abd") && it == s.begin() + 1 && *it == C('b'));
    it = s.insert(s.cend(), C('e'));
    EXPECT(holds(s, "abde") && it == s.end() - 1);
    it = s.insert(s.begin() + 2, 2, C('c'));
    EXPECT(holds(s, "abccde") && it == s.begin() + 2);
    it = s.insert(s.begin() + 3, N(0), C('?'));
    EXPECT(holds(s, "abccde") && it == s.begin() + 3);

    // insert(const_iterator, InputIterator, InputIterator), insert_range, insert(const_iterator, initializer_list)
    it = s.insert(s.begin(), text, text + 2);
    EXPECT(holds(s, "01abccde") && it == s.begin());
    it = s.insert(s.end(), InputChars<C>{text + 2}, InputChars<C>{text + 4});
    EXPECT(holds(s, "01abccde23") && it == s.end() - 2);
    it = s.insert(s.begin() + 2, text, text);
    EXPECT(holds(s, "01abccde23") && it == s.begin() + 2);
    it = s.insert_range(s.begin() + 2, V(X("<>")));
    EXPECT(holds(s, "01<>abccde23") && it == s.begin() + 2);
    it = s.insert_range(s.end(), UntilNull<C>{X(".")});
    EXPECT(holds(s, "01<>abccde23.") && it == s.end() - 1);
    it = s.insert_range(s.begin() + 1, V());
    EXPECT(holds(s, "01<>abccde23.") && it == s.begin() + 1);
    it = s.insert(s.begin(), {C('{'), C('}')});
    EXPECT(holds(s, "{}01<>abccde23.") && it == s.begin());

    // From its own characters, with and without room for them
    S t(X("abc"));
    EXPECT(holds(t.insert(1, t), "aabcbc"));
    t.assign(X("abc"));
    EXPECT(holds(t.insert(3, t, 1), "abcbc") && holds(t.insert(0, t, 3, 1), "babcbc"));
    t.assign(X("abcdef"));
    t.shrink_to_fit();
    EXPECT(holds(t.insert(2, t.data() + 1, 3), "abbcdcdef"));
    t.assign(X("abcdef"));
    t.reserve(40);
    EXPECT(holds(t.insert(2, t.data() + 1, 3), "abbcdcdef") && holds(t.insert(0, t.data() + 7, 2), "efabbcdcdef"));
    EXPECT(holds(t.insert(11, t.c_str()), "efabbcdcdefefabbcdcdef"));
    t.assign(X("abc"));
    EXPECT(holds(t.insert(1, V(t)), "aabcbc") && holds(t.insert(0, V(t), 4), "bcaabcbc"));
    t.assign(X("abc"));
    it = t.insert(t.begin() + 1, t.begin(), t.end());
    EXPECT(holds(t, "aabcbc") && it == t.begin() + 1);
    it = t.insert_range(t.begin(), t);
    EXPECT(holds(t, "aabcbcaabcbc") && it == t.begin());
    t.assign(X("ab"));
    t.insert(t.begin(), 2, t[1]);
    t.insert(t.end(), t.front());
    EXPECT(holds(t, "bbabb"));
    return 0;
}

// --- erase and replace ---

template <typename C> constexpr int erasing() {
    using S = basic_string<C>;
    S s(X("abcdefgh"));
    const C *buffer = s.data();
    const auto capacity = s.capacity();

    // erase(pos = 0, n = npos)
    EXPECT(&s.erase(2, 3) == &s && holds(s, "abfgh"));
    EXPECT(holds(s.erase(3), "abf") && holds(s.erase(3), "abf") && holds(s.erase(1, 0), "abf"));
    EXPECT(holds(s.erase(1, 99), "a") && holds(s.erase(), "") && holds(s.erase(), ""));
    EXPECT(s.data() == buffer && s.capacity() == capacity);
    s.assign(X("abc"));
    EXPECT(holds(s.erase(0, S::npos), "") && holds(S().erase(), ""));

    // erase(const_iterator), erase(const_iterator, const_iterator): the result follows what was erased
    s.assign(X("abcdef"));
    auto it = s.erase(s.begin());
    EXPECT(holds(s, "bcdef") && it == s.begin());
    it = s.erase(s.cbegin() + 2);
    EXPECT(holds(s, "bcef") && it == s.begin() + 2 && *it == C('e'));
    it = s.erase(s.end() - 1);
    EXPECT(holds(s, "bce") && it == s.end());
    it = s.erase(s.begin() + 1, s.begin() + 2);
    EXPECT(holds(s, "be") && it == s.begin() + 1 && *it == C('e'));
    it = s.erase(s.begin() + 1, s.begin() + 1);
    EXPECT(holds(s, "be") && it == s.begin() + 1);
    it = s.erase(s.cbegin(), s.cend());
    EXPECT(holds(s, "") && it == s.end());

    // pop_back
    s.assign(X("xyz"));
    s.pop_back();
    EXPECT(holds(s, "xy"));
    s.pop_back();
    s.pop_back();
    EXPECT(holds(s, "") && s.data() == buffer && s.capacity() == capacity);
    return 0;
}

template <typename C> constexpr int replacing() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    using N = typename S::size_type;
    const C *digits = X("0123456789");
    const C *text = X("0123");
    const S abc(X("abc"));
    S s(digits);

    // replace(pos1, n1, const basic_string &): the same length, shorter, longer, at both ends
    EXPECT(&s.replace(2, 3, abc) == &s && holds(s, "01abc56789"));
    s = digits;
    EXPECT(holds(s.replace(2, 5, abc), "01abc789"));
    s = digits;
    EXPECT(holds(s.replace(2, 1, abc), "01abc3456789"));
    s = digits;
    EXPECT(holds(s.replace(8, 99, abc), "01234567abc") && holds(s.replace(11, 0, abc), "01234567abcabc"));
    EXPECT(holds(s.replace(0, 0, abc), "abc01234567abcabc") && holds(s.replace(3, 8, S()), "abcabcabc"));

    // replace(pos1, n1, const basic_string &, pos2, n2 = npos)
    s = digits;
    EXPECT(&s.replace(0, 9, abc, 1) == &s && holds(s, "bc9"));
    EXPECT(&s.replace(1, 1, abc, 0, 2) == &s && holds(s, "bab9"));
    EXPECT(holds(s.replace(0, 4, abc, 3), ""));
    s = digits;
    EXPECT(holds(s.replace(9, 1, abc, 2, 9), "012345678c"));

    // replace(pos1, n1, const T &), replace(pos1, n1, const T &, pos2, n2 = npos)
    s = digits;
    EXPECT(&s.replace(1, 8, V(X("--"))) == &s && holds(s, "0--9") && holds(s.replace(0, 1, ViewLike<C>{X("<")}), "<--9"));
    EXPECT(&s.replace(3, 1, V(X("xyz")), 1) == &s && holds(s, "<--yz"));
    EXPECT(&s.replace(1, 2, ViewLike<C>{X("xyz")}, 0, 1) == &s && holds(s, "<xyz"));
    EXPECT(holds(s.replace(0, 1, V(X("xyz")), 2, 9), "zxyz") && holds(s.replace(1, 3, V(X("xyz")), 3), "z"));

    // replace(pos, n1, const charT *, n2), replace(pos, n1, const charT *), replace(pos, n1, n2, c)
    s = digits;
    EXPECT(&s.replace(0, 5, X("abXX"), 2) == &s && holds(s, "ab56789"));
    EXPECT(&s.replace(2, 5, X("c")) == &s && holds(s, "abc") && holds(s.replace(3, 0, X("")), "abc"));
    EXPECT(holds(s.replace(0, 3, X("abc"), N(0)), ""));
    s = digits;
    EXPECT(&s.replace(1, 8, 2, C('-')) == &s && holds(s, "0--9"));
    EXPECT(holds(s.replace(1, 2, 4, C('+')), "0++++9") && holds(s.replace(0, 99, N(0), C('?')), ""));

    // replace(const_iterator, const_iterator, ...): a string, a view, a pointer and a count, a pointer, n characters
    s = digits;
    EXPECT(&s.replace(s.begin() + 1, s.end() - 1, abc) == &s && holds(s, "0abc9"));
    EXPECT(&s.replace(s.begin(), s.begin() + 1, V(X("<<"))) == &s && holds(s, "<<abc9"));
    EXPECT(holds(s.replace(s.end() - 1, s.end(), ViewLike<C>{X(">")}), "<<abc>"));
    EXPECT(&s.replace(s.begin(), s.begin() + 2, X("[]"), 1) == &s && holds(s, "[abc>"));
    EXPECT(&s.replace(s.end() - 1, s.end(), X("]")) == &s && holds(s, "[abc]"));
    EXPECT(&s.replace(s.begin() + 1, s.end() - 1, 2, C('.')) == &s && holds(s, "[..]"));

    // replace(const_iterator, const_iterator, InputIterator, InputIterator), replace_with_range, an initializer list
    EXPECT(&s.replace(s.begin() + 1, s.begin() + 2, text, text + 3) == &s && holds(s, "[012.]"));
    EXPECT(holds(s.replace(s.cbegin(), s.cbegin() + 1, InputChars<C>{text + 3}, InputChars<C>{text + 4}), "3012.]"));
    EXPECT(&s.replace_with_range(s.end() - 2, s.end(), V(X("!"))) == &s && holds(s, "3012!"));
    EXPECT(holds(s.replace_with_range(s.begin(), s.begin(), UntilNull<C>{X("ab")}), "ab3012!"));
    EXPECT(&s.replace(s.begin(), s.begin() + 3, {C('{'), C('}')}) == &s && holds(s, "{}012!"));
    EXPECT(holds(s.replace(s.begin(), s.end(), abc.rbegin(), abc.rend()), "cba"));
    EXPECT(holds(s.replace(s.begin(), s.end(), text, text), "") && holds(s.replace_with_range(s.begin(), s.end(), V()), ""));

    // From its own characters: the same length, longer with and without room, shorter, at the end
    S t(X("abcdef"));
    EXPECT(holds(t.replace(1, 2, t), "aabcdefdef"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.replace(0, 3, t, 3), "defdef") && holds(t.replace(3, 3, t, 0, 1), "defd"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.replace(0, 3, t.data() + 2, 3), "cdedef") && holds(t.replace(2, 3, t.data() + 1, 3), "cddedf"));
    t.assign(X("abcdef"));
    t.shrink_to_fit();
    EXPECT(holds(t.replace(1, 2, t.data() + 1, 4), "abcdedef"));
    t.assign(X("abcdef"));
    t.reserve(40);
    EXPECT(holds(t.replace(1, 2, t.data() + 1, 4), "abcdedef"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.replace(2, 3, t.data(), 1), "abaf"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.replace(4, 2, t.data(), 6), "abcdabcdef") && holds(t.replace(2, 99, t.data() + 3, 2), "abda"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.replace(0, 2, t.c_str() + 4), "efcdef"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.replace(1, 4, V(t).substr(2, 2)), "acdf") && holds(t.replace(0, 1, V(t), 3), "fcdf"));
    t.assign(X("abcdef"));
    EXPECT(holds(t.replace(t.begin(), t.begin() + 2, t.begin() + 3, t.end()), "defcdef"));
    EXPECT(holds(t.replace(t.begin(), t.end(), t.data() + 3, 2), "cd") &&
           holds(t.replace(t.begin(), t.begin(), t.c_str()), "cdcd"));
    t.assign(X("abc"));
    EXPECT(holds(t.replace_with_range(t.begin() + 1, t.begin() + 2, t), "aabcc") &&
           holds(t.replace(t.begin(), t.end(), t), "aabcc"));
    EXPECT(holds(t.replace(t.begin(), t.begin() + 1, 3, t[4]), "cccabcc") && holds(t.replace(1, 5, 1, t[3]), "cac"));
    return 0;
}

// --- search and comparison ---

template <typename C> constexpr int searching() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    const auto npos = S::npos;
    //           01234567890
    const S s(X("one two one"));
    const S one(X("one"));
    const V two = X("two");
    const ViewLike<C> like{X("one")};

    EXPECT(s.find(two) == 4 && s.find(two, 5) == npos && s.find(like) == 0 && s.find(like, 1) == 8);
    EXPECT(s.find(one) == 0 && s.find(one, 1) == 8 && s.find(one, 9) == npos);
    EXPECT(s.find(X("onX"), 0, 2) == 0 && s.find(X("onX"), 1, 2) == 8 && s.find(X("onX"), 0, 3) == npos);
    EXPECT(s.find(X("two")) == 4 && s.find(X("one"), 9) == npos);
    EXPECT(s.find(C('o')) == 0 && s.find(C('o'), 1) == 6 && s.find(C('z')) == npos && s.find(C('o'), 99) == npos);
    EXPECT(s.find(V()) == 0 && s.find(V(), 11) == 11 && s.find(V(), 12) == npos && S().find(S()) == 0);

    EXPECT(s.rfind(two) == 4 && s.rfind(two, 3) == npos && s.rfind(like) == 8 && s.rfind(like, 7) == 0);
    EXPECT(s.rfind(one) == 8 && s.rfind(one, 7) == 0 && s.rfind(S(X("six"))) == npos);
    EXPECT(s.rfind(X("onX"), npos, 2) == 8 && s.rfind(X("onX"), 7, 2) == 0 && s.rfind(X("onX"), npos, 3) == npos);
    EXPECT(s.rfind(X("one")) == 8 && s.rfind(X("two"), 3) == npos);
    EXPECT(s.rfind(C('o')) == 8 && s.rfind(C('o'), 7) == 6 && s.rfind(C('z')) == npos && s.rfind(C('o'), 0) == 0);
    EXPECT(s.rfind(V()) == 11 && s.rfind(V(), 2) == 2 && S().rfind(C('o')) == npos);

    EXPECT(s.find_first_of(V(X("tw"))) == 4 && s.find_first_of(V(X("tw")), 5) == 5 &&
           s.find_first_of(ViewLike<C>{X("xe")}) == 2);
    EXPECT(s.find_first_of(one) == 0 && s.find_first_of(one, 3) == 6 && s.find_first_of(S()) == npos);
    EXPECT(s.find_first_of(X("wtX"), 0, 2) == 4 && s.find_first_of(X("wtX"), 6, 2) == npos);
    EXPECT(s.find_first_of(X("xyz")) == npos && s.find_first_of(X("e"), 3) == 10);
    EXPECT(s.find_first_of(C('w')) == 5 && s.find_first_of(C('w'), 6) == npos && s.find_first_of(V()) == npos);

    EXPECT(s.find_last_of(V(X("tw"))) == 5 && s.find_last_of(V(X("tw")), 4) == 4 && s.find_last_of(like) == 10);
    EXPECT(s.find_last_of(one) == 10 && s.find_last_of(one, 7) == 6 && s.find_last_of(S()) == npos);
    EXPECT(s.find_last_of(X("wtX"), npos, 2) == 5 && s.find_last_of(X("wtX"), 3, 2) == npos);
    EXPECT(s.find_last_of(X("xyz")) == npos && s.find_last_of(X("t"), 3) == npos);
    EXPECT(s.find_last_of(C('w')) == 5 && s.find_last_of(C('w'), 4) == npos && s.find_last_of(V()) == npos);

    EXPECT(s.find_first_not_of(V(X("one"))) == 3 && s.find_first_not_of(V(X("one ")), 0) == 4 &&
           s.find_first_not_of(like) == 3);
    EXPECT(s.find_first_not_of(one) == 3 && s.find_first_not_of(one, 8) == npos && s.find_first_not_of(S()) == 0);
    EXPECT(s.find_first_not_of(X("on X"), 0, 2) == 2 && s.find_first_not_of(X("on X"), 8, 2) == 10);
    EXPECT(s.find_first_not_of(X("one tw")) == npos && s.find_first_not_of(X("one"), 4) == 4);
    EXPECT(s.find_first_not_of(C('o')) == 1 && s.find_first_not_of(C('e'), 10) == npos);
    EXPECT(s.find_first_not_of(V()) == 0 && s.find_first_not_of(V(), 11) == npos);

    EXPECT(s.find_last_not_of(V(X("one"))) == 7 && s.find_last_not_of(V(X("one ")), npos) == 5 &&
           s.find_last_not_of(like) == 7);
    EXPECT(s.find_last_not_of(one) == 7 && s.find_last_not_of(one, 2) == npos && s.find_last_not_of(S()) == 10);
    EXPECT(s.find_last_not_of(X("neX"), npos, 2) == 8 && s.find_last_not_of(X("neX"), 2, 2) == 0);
    EXPECT(s.find_last_not_of(X("one tw")) == npos && s.find_last_not_of(X("one"), 6) == 5);
    EXPECT(s.find_last_not_of(C('e')) == 9 && s.find_last_not_of(C('o'), 0) == npos);
    EXPECT(s.find_last_not_of(V()) == 10 && s.find_last_not_of(V(), 3) == 3);
    return 0;
}

template <typename C> constexpr int string_operations() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    const S s(X("one two one"));

    // substr() const &, substr() &&: the rvalue gives its buffer
    EXPECT(holds(s.substr(), "one two one") && holds(s.substr(4), "two one") && holds(s.substr(4, 3), "two"));
    EXPECT(holds(s.substr(11), "") && holds(s.substr(8, 99), "one") && holds(s.substr(0, 0), "") && holds(s, "one two one"));
    S r1(s), r2(s), r3(s);
    const C *buffer = r1.data();
    const S middle = std::move(r1).substr(4, 3);
    EXPECT(holds(middle, "two") && middle.data() == buffer);
    EXPECT(holds(std::move(r2).substr(), "one two one") && holds(std::move(r3).substr(8), "one"));
    EXPECT(holds(S(X("temporary")).substr(4), "orary"));

    // copy
    C characters[5] = {};
    EXPECT(s.copy(characters, 3) == 3 && V(characters, 3) == V(X("one")) && characters[3] == C());
    EXPECT(s.copy(characters, 4, 4) == 4 && V(characters, 4) == V(X("two ")));
    EXPECT(s.copy(characters, 5, 9) == 2 && V(characters, 4) == V(X("neo ")));
    EXPECT(s.copy(characters, 5, 11) == 0 && s.copy(characters, 0) == 0 && V(characters, 4) == V(X("neo ")));

    // c_str, data, the conversion to a view, get_allocator
    S w(X("ab"));
    w.data()[0] = C('x');
    const V view = w;
    EXPECT(holds(w, "xb") && s.c_str() == s.data() && s.c_str()[11] == C() && view.data() == w.data() && view.size() == 2);
    EXPECT(s.get_allocator() == allocator<C>() && *S().c_str() == C() && *S().data() == C() && V(S()).empty());
    return 0;
}

template <typename C> constexpr int comparing() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    const S s(X("one two one"));
    const S one(X("one"));
    const ViewLike<C> like{X("one")};

    // compare: a view, a string and a pointer, with the ranges of each
    EXPECT(s.compare(V(X("one two one"))) == 0 && s.compare(V(X("one"))) > 0 && s.compare(like) > 0);
    EXPECT(s.compare(V(X("p"))) < 0 && S().compare(V()) == 0 && one.compare(like) == 0);
    EXPECT(s.compare(0, 3, V(X("one"))) == 0 && s.compare(4, 3, like) > 0 && s.compare(8, 99, V(X("one"))) == 0);
    EXPECT(s.compare(11, 0, V()) == 0 && s.compare(0, 0, like) < 0);
    EXPECT(s.compare(4, 3, V(X("a two b")), 2) < 0 && s.compare(4, 3, V(X("a two b")), 2, 3) == 0);
    EXPECT(s.compare(0, 3, like, 1, 2) > 0 && s.compare(0, 3, like, 0) == 0 && s.compare(0, 3, like, 3) > 0);
    EXPECT(s.compare(s) == 0 && s.compare(one) > 0 && one.compare(s) < 0 && S().compare(S()) == 0);
    EXPECT(s.compare(8, 3, one) == 0 && s.compare(4, 3, one) > 0 && s.compare(0, 2, one) < 0);
    EXPECT(s.compare(0, 3, s, 8) == 0 && s.compare(0, 3, s, 8, 2) > 0 && s.compare(0, 2, s, 8, 3) < 0);
    EXPECT(s.compare(X("one two one")) == 0 && s.compare(X("one two")) > 0 && s.compare(X("one two one!")) < 0);
    EXPECT(s.compare(4, 3, X("two")) == 0 && s.compare(4, 3, X("twa")) > 0 && s.compare(4, 2, X("two")) < 0);
    EXPECT(s.compare(4, 3, X("twofold"), 3) == 0 && s.compare(4, 3, X("twofold"), 2) > 0 &&
           s.compare(4, 3, X("twofold"), 4) < 0);

    // starts_with, ends_with, contains: a view, a character, a pointer
    EXPECT(s.starts_with(V(X("one"))) && !s.starts_with(V(X("two"))) && s.starts_with(V()) && s.starts_with(one));
    EXPECT(s.starts_with(C('o')) && !s.starts_with(C('n')) && !S().starts_with(C('o')));
    EXPECT(s.starts_with(X("one t")) && !s.starts_with(X("one two one!")) && s.starts_with(X("")));
    EXPECT(s.ends_with(V(X("one"))) && !s.ends_with(V(X("two"))) && s.ends_with(V()) && s.ends_with(one));
    EXPECT(s.ends_with(C('e')) && !s.ends_with(C('o')) && !S().ends_with(C('e')));
    EXPECT(s.ends_with(X(" one")) && !s.ends_with(X("x one two one")) && s.ends_with(X("")));
    EXPECT(s.contains(V(X("two"))) && !s.contains(V(X("six"))) && s.contains(V()) && s.contains(one));
    EXPECT(s.contains(C('w')) && !s.contains(C('z')) && !S().contains(C('w')));
    EXPECT(s.contains(X("e t")) && !s.contains(X("eno")) && s.contains(X("")));

    // operator== and operator<=>, with a string, a pointer and a view, in both orders
    EXPECT(one == one && one == X("one") && X("one") == one && one == V(X("one")) && V(X("one")) == one);
    EXPECT(one != s && one != X("two") && X("two") != one && one != V(X("on")) && !(one == s) && !(one != one));
    EXPECT(one < s && one <= one && s > one && s >= s && !(s < one) && !(one > s));
    EXPECT(one < X("two") && X("two") > one && X("a") < one && one >= X("one") && one <= X("one") && X("one") >= one);
    EXPECT(V(X("a")) < one && one > V(X("a")) && one <= V(X("one")));
    EXPECT((one <=> one) == 0 && (one <=> s) < 0 && (s <=> one) > 0 && (s <=> X("one")) > 0 && (X("one") <=> s) < 0);
    EXPECT((one <=> V(X("one"))) == 0 && (V(X("z")) <=> one) > 0);
    // The length decides between a string and its prefix, and a null character is a character like another
    const S with_null(X("a\0b"), 3);
    EXPECT(with_null != S(X("a\0c"), 3) && with_null < S(X("a\0c"), 3) && with_null > X("a") && with_null != X("a"));
    EXPECT(S() == X("") && S() < one && S() == S() && (S() <=> S()) == 0);
    // Characters order as unsigned values
    EXPECT(S(1, static_cast<C>(0x80)) > S(1, static_cast<C>(0x7f)));
    return 0;
}

// --- concatenation, swap, erase and erase_if ---

template <typename C> constexpr int concatenating() {
    using S = basic_string<C>;
    const S a(X("ab")), b(X("cd"));

    // The twelve operator+
    EXPECT(holds(a + b, "abcd") && holds(S(X("x")) + b, "xcd") && holds(a + S(X("y")), "aby"));
    EXPECT(holds(S(X("x")) + S(X("y")), "xy"));
    EXPECT(holds(X("p") + a, "pab") && holds(X("p") + S(X("y")), "py"));
    EXPECT(holds(C('c') + a, "cab") && holds(C('c') + S(X("y")), "cy"));
    EXPECT(holds(a + X("q"), "abq") && holds(S(X("x")) + X("q"), "xq"));
    EXPECT(holds(a + C('r'), "abr") && holds(S(X("x")) + C('r'), "xr"));
    EXPECT(holds(a, "ab") && holds(b, "cd"));
    EXPECT(holds(S() + S(), "") && holds(a + X(""), "ab") && holds(X("") + a, "ab") && holds(S() + a, "ab"));
    // NOLINTNEXTLINE(performance-inefficient-string-concatenation): the concatenation is what is checked
    EXPECT(holds(a + S(), "ab") && holds(a + C('-') + b + X("!"), "ab-cd!"));

    // An rvalue operand keeps its buffer when the result fits
    S roomy(X("abc"));
    roomy.reserve(40);
    const C *buffer = roomy.data();
    const S sum = std::move(roomy) + X("def");
    EXPECT(holds(sum, "abcdef") && sum.data() == buffer);
    S left(X("abc")), right(X("def"));
    left.reserve(40);
    buffer = left.data();
    const S both = std::move(left) + std::move(right);
    EXPECT(holds(both, "abcdef") && both.data() == buffer);
    S t(X("ab"));
    t = t + t;
    EXPECT(holds(t, "abab"));
    t = t.data() + t;
    EXPECT(holds(t, "abababab"));
    t = t[1] + t + t[0];
    EXPECT(holds(t, "bababababa"));
    return 0;
}

template <typename C> constexpr int swapping_and_erasing() {
    using S = basic_string<C>;
    S x(X("left")), y(X("right side")), empty;
    const C *px = x.data();
    const C *py = y.data();

    // swap, member and not
    x.swap(y);
    EXPECT(holds(x, "right side") && holds(y, "left") && x.data() == py && y.data() == px);
    swap(x, y);
    EXPECT(holds(x, "left") && holds(y, "right side") && x.data() == px && y.data() == py);
    x.swap(empty);
    EXPECT(holds(x, "") && x.capacity() == 0 && holds(empty, "left") && empty.data() == px);
    x.swap(empty);
    S &alias = x;
    x.swap(alias);
    EXPECT(holds(x, "left") && holds(empty, ""));
    ranges::swap(x, y);
    EXPECT(holds(x, "right side") && holds(y, "left"));

    // erase, erase_if: the number of characters erased
    S e(X("a-b-c--"));
    EXPECT(erase(e, C('-')) == 4 && holds(e, "abc") && erase(e, C('z')) == 0 && holds(e, "abc"));
    EXPECT(erase(e, 0x62) == 1 && holds(e, "ac") && erase(empty, C('a')) == 0);
    S f(X("a1b22c"));
    EXPECT(erase_if(f, [](C c) { return c >= C('0') && c <= C('9'); }) == 3 && holds(f, "abc"));
    EXPECT(erase_if(f, [](C) { return false; }) == 0 && holds(f, "abc"));
    EXPECT(erase_if(f, [](const C &) { return true; }) == 3 && holds(f, "") && erase_if(f, [](C) { return true; }) == 0);
    return 0;
}

// --- literals ---

constexpr int literal_operators() {
    using namespace std::literals::string_literals;
    EXPECT(holds("narrow"s, "narrow") && holds(L"wide"s, "wide") && holds(u8"utf-8"s, "utf-8"));
    EXPECT(holds(u"utf-16"s, "utf-16") && holds(U"utf-32"s, "utf-32") && holds(""s, "") && ""s.capacity() == 0);
    EXPECT("a\0b"s.size() == 3 && L"a\0b"s.size() == 3 && u8"a\0b"s.size() == 3 && u"a\0b"s.size() == 3 &&
           U"a\0b"s.size() == 3);
    EXPECT("a\0b"s[2] == 'b' && "ab"s + "cd"s == "abcd" && u8"\u00e9"s.size() == 2 && U"\U0001f600"s.size() == 1);
    return 0;
}

// --- allocators in constant evaluation: propagation, a fancy pointer, narrow sizes ---

constexpr int tagged_allocators() {
    using Propagating = Tagged<char, true>;
    using Keeping = Tagged<char, false>;
    using P = basic_string<char, char_traits<char>, Propagating>;
    using K = basic_string<char, char_traits<char>, Keeping>;

    P a("first", Propagating(1)), b("second value", Propagating(2));
    const P copy(a);
    EXPECT(holds(copy, "first") && copy.get_allocator().id == 1);
    a = b;
    EXPECT(holds(a, "second value") && a.get_allocator().id == 2);
    P c("third", Propagating(3));
    a = std::move(c);
    EXPECT(holds(a, "third") && a.get_allocator().id == 3);
    a.swap(b);
    EXPECT(holds(a, "second value") && a.get_allocator().id == 2 && holds(b, "third") && b.get_allocator().id == 3);
    EXPECT((a + b).get_allocator().id == 2 && ("x" + b).get_allocator().id == 3);

    K x("first", Keeping(1)), y("second value", Keeping(2));
    x = y;
    EXPECT(holds(x, "second value") && x.get_allocator().id == 1);
    x = "first";
    x = std::move(y);
    EXPECT(holds(x, "second value") && x.get_allocator().id == 1);
    const K z(std::move(x), Keeping(5));
    EXPECT(holds(z, "second value") && z.get_allocator().id == 5);
    K same("same", Keeping(5)), other("other one", Keeping(5));
    same.swap(other);
    EXPECT(holds(same, "other one") && holds(other, "same") && same.get_allocator().id == 5);
    const K sub(std::move(other), 1, 2, Keeping(7));
    EXPECT(holds(sub, "am") && sub.get_allocator().id == 7);
    return 0;
}

template <typename C> constexpr int fancy_pointers() {
    using S = basic_string<C, char_traits<C>, FancyAllocator<C>>;
    using V = basic_string_view<C>;
    S s(X("fancy"));
    s.append(X(" pointer")).insert(0, X("a "));
    EXPECT(holds(s, "a fancy pointer"));
    s.replace(2, 5, s.data() + 8, 7);
    EXPECT(holds(s, "a pointer pointer"));
    s.erase(1, 8);
    s.push_back(C('s'));
    s.resize(12, C('!'));
    EXPECT(holds(s, "a pointers!!"));
    S copy(s);
    S moved(std::move(copy));
    S assigned;
    assigned = moved;
    assigned += C('?');
    moved = std::move(assigned);
    EXPECT(holds(moved, "a pointers!!?") && V(moved).substr(2, 7) == V(X("pointer")));
    S other(X("x"));
    other.swap(moved);
    other.shrink_to_fit();
    EXPECT(holds(other, "a pointers!!?") && other.capacity() == 13 && holds(moved, "x"));
    // NOLINTNEXTLINE(performance-inefficient-string-concatenation): the concatenation is what is checked
    EXPECT(holds(std::move(other).substr(2, 7), "pointer") && holds(moved + X("y") + moved, "xyx"));
    EXPECT(moved.find(C('x')) == 0 && moved == X("x") && moved < X("y") && holds(S(from_range, V(X("range"))), "range"));
    moved.resize_and_overwrite(3, [](C *p, size_t n) {
        p[1] = C('y');
        p[2] = C('z');
        return n;
    });
    EXPECT(holds(moved, "xyz") && erase(moved, C('y')) == 1 && holds(moved, "xz"));
    const S different(X("another allocator"), FancyAllocator<C>(1));
    S target(X("t"));
    target = different;
    EXPECT(holds(target, "another allocator") && target.get_allocator().id == 0);
    const S extended(std::move(target), FancyAllocator<C>(2));
    EXPECT(holds(extended, "another allocator") && extended.get_allocator().id == 2);
    return 0;
}

// Sizes of 8 bits, where 126 characters is the most: the string reaches max_size() exactly
template <typename C> constexpr int narrow_sizes() {
    using S = basic_string<C, char_traits<C>, Tiny<C>>;
    S s;
    EXPECT(s.max_size() == 126 && S::npos == 255);
    s.assign(70, C('a'));
    s.shrink_to_fit();
    s.push_back(C('b'));
    // Twice 70 characters is more than the string may hold
    EXPECT(s.size() == 71 && s.capacity() == 126 && s.c_str()[71] == C());
    s.append(55, C('c'));
    EXPECT(s.size() == 126 && s.capacity() == 126 && s[125] == C('c') && s.c_str()[126] == C());
    EXPECT(s.find(C('b')) == 70 && s.rfind(C('a')) == 69 && s.find(C('z')) == S::npos && s.find_last_not_of(C('c')) == 70);
    s.replace(0, 70, 70, C('d'));
    s.erase(100);
    s.insert(0, 26, C('e'));
    EXPECT(s.size() == 126 && s[0] == C('e') && s[26] == C('d') && s[96] == C('b') && s[125] == C('c'));
    S t;
    t.reserve(126);
    t.resize(126, C('f'));
    EXPECT(t.capacity() == 126 && t.size() == 126 && t.compare(0, 255, s) > 0);
    const S r(126, C('g'));
    const S whole = r.substr(0, 255);
    EXPECT(whole.size() == 126 && S(r, 100, 255).size() == 26);
    S u;
    u.resize_and_overwrite(126, [](C *, uint8_t n) { return n; });
    EXPECT(u.size() == 126);

    // The same with sizes which no promotion widens, and an allocator limited to 60 elements
    using W = basic_string<C, char_traits<C>, Wrapping<C>>;
    W w(X("0123456789"));
    EXPECT(w.max_size() == 59 && W::npos == static_cast<unsigned>(-1));
    w.shrink_to_fit();
    for (int i = 0; i < 4; ++i)
        w.append(w.data(), 10);
    EXPECT(w.size() == 50 && w.capacity() <= 59);
    w.append(9, C('x'));
    EXPECT(w.size() == 59 && w.capacity() == 59 && w.rfind(C('9')) == 49 && w.find(C('x'), 50) == 50);
    w.replace(0, W::npos, 59, C('y'));
    EXPECT(w.size() == 59 && w.find_first_not_of(C('y')) == W::npos);
    return 0;
}

#if __SIZEOF_SIZE_T__ == 2
// On AVR, in constant evaluation: the 16-bit lengths up to max_size()
constexpr int avr_sizes() {
    string s(20000, 'a');
    EXPECT(s.max_size() == 32766 && string::npos == 65535U);
    s.shrink_to_fit();
    s.push_back('b');
    // Twice 20000 does not fit in 15 bits, and wraps in 16
    EXPECT(s.size() == 20001 && s.capacity() == 32766);
    s.append(12765, 'c');
    EXPECT(s.size() == 32766 && s.capacity() == 32766 && s[32765] == 'c' && s.c_str()[32766] == '\0');
    EXPECT(s.find('b') == 20000 && s.rfind('a') == 19999 && s.find('z') == string::npos);
    s.erase(1, 32000);
    EXPECT(s.size() == 766 && s[0] == 'a' && s[1] == 'c');
    return 0;
}
static_assert(avr_sizes() == 0);
#endif

// Calls through a pointer which the compiler does not follow: a direct call may be folded into its constant result
int at_run_time(int (*function)()) {
    int (*volatile opaque)() = function;
    return opaque();
}

// NOLINTBEGIN(bugprone-macro-parentheses): the argument names a function template
#define FIVE(function)                                                                                                         \
    static_assert(function<char>() == 0);                                                                                      \
    static_assert(function<wchar_t>() == 0);                                                                                   \
    static_assert(function<char8_t>() == 0);                                                                                   \
    static_assert(function<char16_t>() == 0);                                                                                  \
    static_assert(function<char32_t>() == 0)
#define RUN_FIVE(function)                                                                                                     \
    CHECK_EQ(at_run_time(function<char>), 0);                                                                                  \
    CHECK_EQ(at_run_time(function<wchar_t>), 0);                                                                               \
    CHECK_EQ(at_run_time(function<char8_t>), 0);                                                                               \
    CHECK_EQ(at_run_time(function<char16_t>), 0);                                                                              \
    CHECK_EQ(at_run_time(function<char32_t>), 0)
// NOLINTEND(bugprone-macro-parentheses)

FIVE(constructors);
FIVE(assignments);
FIVE(iterators_and_capacity);
FIVE(element_access);
FIVE(appending);
FIVE(assigning);
FIVE(inserting);
FIVE(erasing);
FIVE(replacing);
FIVE(searching);
FIVE(string_operations);
FIVE(comparing);
FIVE(concatenating);
FIVE(swapping_and_erasing);
FIVE(fancy_pointers);
FIVE(narrow_sizes);
static_assert(literal_operators() == 0);
static_assert(tagged_allocators() == 0);

// [basic.string.hash]: the hash of a string is the one of its view, whatever its allocator
template <typename C> int hashing() {
    using S = basic_string<C>;
    using V = basic_string_view<C>;
    using T = basic_string<C, char_traits<C>, Tiny<C>>;
    using F = basic_string<C, char_traits<C>, FancyAllocator<C>>;
    const S a(X("hash")), b(X("hash")), c(X("hasi")), with_null(X("a\0b"), 3);
    EXPECT(hash<S>()(a) == hash<S>()(b) && hash<S>()(a) == hash<V>()(V(a)) && hash<S>()(a) == hash<V>()(X("hash")));
    EXPECT(hash<S>()(a) != hash<S>()(c) && hash<S>()(S()) == hash<V>()(V()));
    EXPECT(hash<S>()(with_null) == hash<V>()(V(X("a\0b"), 3)) && hash<S>()(with_null) != hash<S>()(S(X("a"))));
    EXPECT(hash<T>()(T(X("hash"))) == hash<S>()(a) && hash<F>()(F(X("hash"))) == hash<V>()(V(a)));
    return 0;
}

#undef X
#undef EXPECT

} // namespace

TEST_CASE("string constructors, assignment and deduction guides", "[libstd][string]") {
    RUN_FIVE(constructors);
    RUN_FIVE(assignments);
}

TEST_CASE("string iterators and capacity", "[libstd][string]") { RUN_FIVE(iterators_and_capacity); }

TEST_CASE("string element access", "[libstd][string]") { RUN_FIVE(element_access); }

TEST_CASE("string append, assign and insert", "[libstd][string]") {
    RUN_FIVE(appending);
    RUN_FIVE(assigning);
    RUN_FIVE(inserting);
}

TEST_CASE("string erase and replace", "[libstd][string]") {
    RUN_FIVE(erasing);
    RUN_FIVE(replacing);
}

TEST_CASE("string search and comparison", "[libstd][string]") {
    RUN_FIVE(searching);
    RUN_FIVE(string_operations);
    RUN_FIVE(comparing);
}

TEST_CASE("string concatenation, swap, erase and erase_if", "[libstd][string]") {
    RUN_FIVE(concatenating);
    RUN_FIVE(swapping_and_erasing);
}

TEST_CASE("string literals and hash", "[libstd][string]") {
    CHECK_EQ(at_run_time(literal_operators), 0);
    RUN_FIVE(hashing);
}

TEST_CASE("string allocators: propagation, a fancy pointer and narrow sizes", "[libstd][string]") {
    CHECK_EQ(at_run_time(tagged_allocators), 0);
    RUN_FIVE(fancy_pointers);
    RUN_FIVE(narrow_sizes);
    CHECK_EQ(fancyLive, 0);
}
