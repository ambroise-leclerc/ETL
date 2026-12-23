/// @brief The synopsis of <string>, [basic.string] to [basic.string.hash] of N4950: types, signatures, noexcept,
/// constraints and deduction guides. Everything is checked during compilation, on the host and for AVR.
#include "../libstd_harness/harness.h"

#include "string_fixtures.h"

#include <concepts>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <ranges>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <version>

using namespace std;
using namespace string_fixtures;

namespace {

static_assert(__cpp_lib_constexpr_string == 201907L && __cpp_lib_string_resize_and_overwrite == 202110L);
static_assert(__cpp_lib_string_udls == 201304L && __cpp_lib_string_contains == 202011L);
static_assert(__cpp_lib_starts_ends_with == 201711L);

static_assert(is_same_v<string, basic_string<char, char_traits<char>, allocator<char>>>);
static_assert(is_same_v<wstring, basic_string<wchar_t>> && is_same_v<u8string, basic_string<char8_t>>);
static_assert(is_same_v<u16string, basic_string<char16_t>> && is_same_v<u32string, basic_string<char32_t>>);

#define SAME(type, expression) static_assert(is_same_v<type, decltype(expression)>)
#define NOEXCEPT(expression) static_assert(noexcept(expression))

template <typename S> struct Synopsis {
    using C = typename S::value_type;
    using Tr = typename S::traits_type;
    using A = typename S::allocator_type;
    using V = basic_string_view<C, Tr>;
    using N = typename S::size_type;
    using I = typename S::iterator;
    using CI = typename S::const_iterator;
    using IL = initializer_list<C>;
    using P = const C *;

    // [basic.string.general]: the member types
    static_assert(is_same_v<typename S::traits_type, Tr> && is_same_v<C, typename Tr::char_type>);
    static_assert(is_same_v<N, typename allocator_traits<A>::size_type>);
    static_assert(is_same_v<typename S::difference_type, typename allocator_traits<A>::difference_type>);
    static_assert(is_same_v<typename S::pointer, typename allocator_traits<A>::pointer>);
    static_assert(is_same_v<typename S::const_pointer, typename allocator_traits<A>::const_pointer>);
    static_assert(is_same_v<typename S::reference, C &> && is_same_v<typename S::const_reference, const C &>);
    static_assert(is_same_v<typename S::reverse_iterator, std::reverse_iterator<I>>);
    static_assert(is_same_v<typename S::const_reverse_iterator, std::reverse_iterator<CI>>);
    static_assert(contiguous_iterator<I> && contiguous_iterator<CI> && is_same_v<iter_value_t<I>, C>);
    static_assert(is_same_v<iter_reference_t<I>, C &> && is_same_v<iter_reference_t<CI>, const C &>);
    static_assert(is_convertible_v<I, CI> && !is_convertible_v<CI, I>);
    static_assert(ranges::contiguous_range<S> && ranges::sized_range<S> && ranges::common_range<S>);
    static_assert(is_same_v<decltype(S::npos), const N> && S::npos == static_cast<N>(-1));

    // [string.cons]
    // Without an allocator argument, the allocator is default constructed
    static constexpr bool defaulted = is_default_constructible_v<A>;
    static_assert(conditional_t<defaulted, is_nothrow_default_constructible<S>, true_type>::value);
    static_assert(conditional_t<defaulted, is_convertible<P, S>, true_type>::value);
    static_assert(is_nothrow_constructible_v<S, const A &> && !is_convertible_v<const A &, S>);
    static_assert(is_copy_constructible_v<S> && is_nothrow_move_constructible_v<S> && is_nothrow_destructible_v<S>);
    static_assert(is_constructible_v<S, const S &, N, const A &> && is_constructible_v<S, const S &, N, N, const A &>);
    static_assert(is_constructible_v<S, S, N, const A &> && is_constructible_v<S, S, N, N, const A &>);
    static_assert(is_constructible_v<S, const V &, N, N, const A &> &&
                  is_constructible_v<S, const ViewLike<C, Tr> &, N, N, const A &>);
    static_assert(is_constructible_v<S, V, const A &> && is_constructible_v<S, ViewLike<C, Tr>, const A &>);
    static_assert(is_constructible_v<S, P, N, const A &> && is_constructible_v<S, P, const A &>);
    static_assert(is_constructible_v<S, N, C, const A &>);
    static_assert(is_constructible_v<S, P, P, const A &> && is_constructible_v<S, InputChars<C>, InputChars<C>, const A &>);
    static_assert(is_constructible_v<S, from_range_t, V, const A &> &&
                  is_constructible_v<S, from_range_t, UntilNull<C>, const A &>);
    static_assert(is_constructible_v<S, IL, const A &>);
    static_assert(is_constructible_v<S, const S &, const A &> && is_constructible_v<S, S, const A &>);
    // The view constructor is explicit, and a null pointer constant is rejected
    static_assert(!is_convertible_v<V, S> && !is_convertible_v<ViewLike<C, Tr>, S> && !is_constructible_v<S, nullptr_t>);
    // No constructor takes a view and a position only, nor iterators of different types
    static_assert(!is_constructible_v<S, V, N, const A &> && !is_constructible_v<S, P, InputChars<C>, const A &>);

    static_assert(is_copy_assignable_v<S> && is_move_assignable_v<S>);
    static_assert(is_nothrow_move_assignable_v<S> == (allocator_traits<A>::propagate_on_container_move_assignment::value ||
                                                      allocator_traits<A>::is_always_equal::value));
    static_assert(is_nothrow_swappable_v<S> ==
                  (allocator_traits<A>::propagate_on_container_swap::value || allocator_traits<A>::is_always_equal::value));
    static_assert(is_assignable_v<S &, V> && is_assignable_v<S &, ViewLike<C, Tr>> && is_assignable_v<S &, P>);
    static_assert(is_assignable_v<S &, C> && is_assignable_v<S &, IL> && !is_assignable_v<S &, nullptr_t>);

    static void members(S &s, const S &c, S &&r, V v, const ViewLike<C, Tr> &t, P p, C ch, N n, CI i, IL il, InputChars<C> in,
                        UntilNull<C> rg, C *out) {
        SAME(S &, s = c);
        SAME(S &, s = std::move(r));
        SAME(S &, s = v);
        SAME(S &, s = t);
        SAME(S &, s = p);
        SAME(S &, s = ch);
        SAME(S &, s = il);

        // [string.iterators]
        SAME(I, s.begin());
        SAME(CI, c.begin());
        SAME(I, s.end());
        SAME(CI, c.end());
        SAME(typename S::reverse_iterator, s.rbegin());
        SAME(typename S::const_reverse_iterator, c.rbegin());
        SAME(typename S::reverse_iterator, s.rend());
        SAME(typename S::const_reverse_iterator, c.rend());
        SAME(CI, s.cbegin());
        SAME(CI, s.cend());
        SAME(typename S::const_reverse_iterator, s.crbegin());
        SAME(typename S::const_reverse_iterator, s.crend());
        NOEXCEPT(s.begin());
        NOEXCEPT(c.begin());
        NOEXCEPT(s.end());
        NOEXCEPT(c.end());
        NOEXCEPT(s.rbegin());
        NOEXCEPT(c.rbegin());
        NOEXCEPT(s.rend());
        NOEXCEPT(c.rend());
        NOEXCEPT(c.cbegin());
        NOEXCEPT(c.cend());
        NOEXCEPT(c.crbegin());
        NOEXCEPT(c.crend());

        // [string.capacity]
        SAME(N, c.size());
        SAME(N, c.length());
        SAME(N, c.max_size());
        SAME(N, c.capacity());
        SAME(bool, c.empty());
        NOEXCEPT(c.size());
        NOEXCEPT(c.length());
        NOEXCEPT(c.max_size());
        NOEXCEPT(c.capacity());
        NOEXCEPT(c.empty());
        NOEXCEPT(s.clear());
        SAME(void, s.resize(n, ch));
        SAME(void, s.resize(n));
        SAME(void, s.resize_and_overwrite(n, [](C *, N count) { return count; }));
        SAME(void, s.reserve(n));
        SAME(void, s.shrink_to_fit());
        SAME(void, s.clear());

        // [string.access]
        SAME(const C &, c[n]);
        SAME(C &, s[n]);
        SAME(const C &, c.at(n));
        SAME(C &, s.at(n));
        SAME(const C &, c.front());
        SAME(C &, s.front());
        SAME(const C &, c.back());
        SAME(C &, s.back());

        // [string.op.append], [string.append]
        SAME(S &, s += c);
        SAME(S &, s += v);
        SAME(S &, s += t);
        SAME(S &, s += p);
        SAME(S &, s += ch);
        SAME(S &, s += il);
        SAME(S &, s.append(c));
        SAME(S &, s.append(c, n));
        SAME(S &, s.append(c, n, n));
        SAME(S &, s.append(v));
        SAME(S &, s.append(t));
        SAME(S &, s.append(v, n));
        SAME(S &, s.append(t, n, n));
        SAME(S &, s.append(p, n));
        SAME(S &, s.append(p));
        SAME(S &, s.append(n, ch));
        SAME(S &, s.append(in, in));
        SAME(S &, s.append(p, p));
        SAME(S &, s.append_range(rg));
        SAME(S &, s.append_range(v));
        SAME(S &, s.append(il));
        SAME(void, s.push_back(ch));

        // [string.assign]
        SAME(S &, s.assign(c));
        SAME(S &, s.assign(std::move(r)));
        static_assert(noexcept(s.assign(std::move(r))) == is_nothrow_move_assignable_v<S>);
        SAME(S &, s.assign(c, n));
        SAME(S &, s.assign(c, n, n));
        SAME(S &, s.assign(v));
        SAME(S &, s.assign(t));
        SAME(S &, s.assign(v, n));
        SAME(S &, s.assign(t, n, n));
        SAME(S &, s.assign(p, n));
        SAME(S &, s.assign(p));
        SAME(S &, s.assign(n, ch));
        SAME(S &, s.assign(in, in));
        SAME(S &, s.assign(p, p));
        SAME(S &, s.assign_range(rg));
        SAME(S &, s.assign_range(v));
        SAME(S &, s.assign(il));

        // [string.insert]
        SAME(S &, s.insert(n, c));
        SAME(S &, s.insert(n, c, n));
        SAME(S &, s.insert(n, c, n, n));
        SAME(S &, s.insert(n, v));
        SAME(S &, s.insert(n, t));
        SAME(S &, s.insert(n, v, n));
        SAME(S &, s.insert(n, t, n, n));
        SAME(S &, s.insert(n, p, n));
        SAME(S &, s.insert(n, p));
        SAME(S &, s.insert(n, n, ch));
        SAME(I, s.insert(i, ch));
        SAME(I, s.insert(i, n, ch));
        SAME(I, s.insert(i, in, in));
        SAME(I, s.insert(i, p, p));
        SAME(I, s.insert_range(i, rg));
        SAME(I, s.insert_range(i, v));
        SAME(I, s.insert(i, il));

        // [string.erase]
        SAME(S &, s.erase());
        SAME(S &, s.erase(n));
        SAME(S &, s.erase(n, n));
        SAME(I, s.erase(i));
        SAME(I, s.erase(i, i));
        SAME(void, s.pop_back());

        // [string.replace]
        SAME(S &, s.replace(n, n, c));
        SAME(S &, s.replace(n, n, c, n));
        SAME(S &, s.replace(n, n, c, n, n));
        SAME(S &, s.replace(n, n, v));
        SAME(S &, s.replace(n, n, t));
        SAME(S &, s.replace(n, n, v, n));
        SAME(S &, s.replace(n, n, t, n, n));
        SAME(S &, s.replace(n, n, p, n));
        SAME(S &, s.replace(n, n, p));
        SAME(S &, s.replace(n, n, n, ch));
        SAME(S &, s.replace(i, i, c));
        SAME(S &, s.replace(i, i, v));
        SAME(S &, s.replace(i, i, t));
        SAME(S &, s.replace(i, i, p, n));
        SAME(S &, s.replace(i, i, p));
        SAME(S &, s.replace(i, i, n, ch));
        SAME(S &, s.replace(i, i, in, in));
        SAME(S &, s.replace(i, i, p, p));
        SAME(S &, s.replace_with_range(i, i, rg));
        SAME(S &, s.replace_with_range(i, i, v));
        SAME(S &, s.replace(i, i, il));

        // [string.copy], [string.swap], [string.accessors]
        SAME(N, c.copy(out, n));
        SAME(N, c.copy(out, n, n));
        SAME(void, s.swap(s));
        static_assert(noexcept(s.swap(s)) == is_nothrow_swappable_v<S>);
        SAME(void, swap(s, s));
        static_assert(noexcept(swap(s, s)) == is_nothrow_swappable_v<S>);
        SAME(const C *, c.c_str());
        SAME(const C *, c.data());
        SAME(C *, s.data());
        SAME(A, c.get_allocator());
        NOEXCEPT(c.c_str());
        NOEXCEPT(c.data());
        NOEXCEPT(s.data());
        NOEXCEPT(c.get_allocator());
        static_assert(is_nothrow_convertible_v<const S &, V> && !is_convertible_v<const S &, P>);

        // [string.find]: five overloads of each of the six searches
#define SEARCH(name)                                                                                                           \
    SAME(N, c.name(v));                                                                                                        \
    SAME(N, c.name(t, n));                                                                                                     \
    SAME(N, c.name(c));                                                                                                        \
    SAME(N, c.name(c, n));                                                                                                     \
    SAME(N, c.name(p, n, n));                                                                                                  \
    SAME(N, c.name(p));                                                                                                        \
    SAME(N, c.name(p, n));                                                                                                     \
    SAME(N, c.name(ch));                                                                                                       \
    SAME(N, c.name(ch, n));                                                                                                    \
    NOEXCEPT(c.name(v, n));                                                                                                    \
    NOEXCEPT(c.name(t));                                                                                                       \
    NOEXCEPT(c.name(c, n));                                                                                                    \
    NOEXCEPT(c.name(ch, n))
        SEARCH(find);
        SEARCH(rfind);
        SEARCH(find_first_of);
        SEARCH(find_last_of);
        SEARCH(find_first_not_of);
        SEARCH(find_last_not_of);
#undef SEARCH

        // [string.substr], [string.compare], [string.starts.with], [string.ends.with], [string.contains]
        SAME(S, c.substr());
        SAME(S, c.substr(n));
        SAME(S, c.substr(n, n));
        SAME(S, std::move(r).substr());
        SAME(S, std::move(r).substr(n, n));
        SAME(int, c.compare(v));
        SAME(int, c.compare(t));
        SAME(int, c.compare(n, n, v));
        SAME(int, c.compare(n, n, t));
        SAME(int, c.compare(n, n, v, n));
        SAME(int, c.compare(n, n, t, n, n));
        SAME(int, c.compare(c));
        SAME(int, c.compare(n, n, c));
        SAME(int, c.compare(n, n, c, n));
        SAME(int, c.compare(n, n, c, n, n));
        SAME(int, c.compare(p));
        SAME(int, c.compare(n, n, p));
        SAME(int, c.compare(n, n, p, n));
        NOEXCEPT(c.compare(v));
        NOEXCEPT(c.compare(t));
        NOEXCEPT(c.compare(c));
        SAME(bool, c.starts_with(v));
        SAME(bool, c.starts_with(ch));
        SAME(bool, c.starts_with(p));
        SAME(bool, c.ends_with(v));
        SAME(bool, c.ends_with(ch));
        SAME(bool, c.ends_with(p));
        SAME(bool, c.contains(v));
        SAME(bool, c.contains(ch));
        SAME(bool, c.contains(p));
        NOEXCEPT(c.starts_with(v));
        NOEXCEPT(c.starts_with(ch));
        NOEXCEPT(c.ends_with(v));
        NOEXCEPT(c.ends_with(ch));
        NOEXCEPT(c.contains(v));
        NOEXCEPT(c.contains(ch));

        // [string.op.plus]: the twelve overloads
        SAME(S, c + c);
        SAME(S, std::move(r) + c);
        SAME(S, c + std::move(r));
        SAME(S, std::move(r) + std::move(r));
        SAME(S, p + c);
        SAME(S, p + std::move(r));
        SAME(S, ch + c);
        SAME(S, ch + std::move(r));
        SAME(S, c + p);
        SAME(S, std::move(r) + p);
        SAME(S, c + ch);
        SAME(S, std::move(r) + ch);

        // [string.cmp]
        using Ordering = decltype(v <=> v);
        SAME(bool, c == c);
        SAME(bool, c == p);
        SAME(bool, p == c);
        SAME(bool, c != c);
        SAME(bool, c == v);
        SAME(bool, v == c);
        SAME(Ordering, c <=> c);
        SAME(Ordering, c <=> p);
        SAME(Ordering, p <=> c);
        SAME(Ordering, c <=> v);
        SAME(bool, c < c);
        SAME(bool, p >= c);
        NOEXCEPT(c == c);
        NOEXCEPT(c <=> c);

        // [string.erasure]
        SAME(N, erase(s, ch));
        SAME(N, erase_if(s, [](C) { return true; }));
    }
};

template struct Synopsis<string>;
template struct Synopsis<wstring>;
template struct Synopsis<u8string>;
template struct Synopsis<u16string>;
template struct Synopsis<u32string>;
template struct Synopsis<basic_string<char, Caseless, Tiny<char>>>;
template struct Synopsis<basic_string<char16_t, char_traits<char16_t>, FancyAllocator<char16_t>>>;
template struct Synopsis<basic_string<char, char_traits<char>, Stateful<char, false, false, false>>>;
template struct Synopsis<basic_string<char, char_traits<char>, Stateful<char, true, true, true>>>;
template struct Synopsis<basic_string<wchar_t, char_traits<wchar_t>, Wrapping<wchar_t>>>;

// The orderings follow the traits: the standard ones are strong, traits which say nothing are weak
static_assert(is_same_v<decltype(string() <=> string()), strong_ordering>);
static_assert(is_same_v<decltype(u32string() <=> U""), strong_ordering>);
struct Plain : char_traits<char> {
    using comparison_category = weak_ordering;
};
static_assert(is_same_v<decltype(basic_string<char, Plain>() <=> basic_string<char, Plain>()), weak_ordering>);

// An empty string owns no memory: it is a constant, and a variable of static storage needs no dynamic initialization
constexpr string constant_string;
constinit string initialized_string;
static_assert(constant_string.empty() && *constant_string.c_str() == '\0' && constant_string.capacity() == 0);
static_assert(constant_string == "" && constant_string.find('a') == string::npos &&
              constant_string.begin() == constant_string.end());

// Sizes and pointers come from the allocator
static_assert(is_same_v<basic_string<char, char_traits<char>, Tiny<char>>::size_type, uint8_t>);
static_assert(is_same_v<basic_string<char, char_traits<char>, Tiny<char>>::difference_type, int8_t>);
static_assert(is_same_v<basic_string<char, char_traits<char>, FancyAllocator<char>>::pointer, Fancy<char>>);
static_assert(is_same_v<basic_string<char, char_traits<char>, FancyAllocator<char>>::const_pointer, Fancy<const char>>);
static_assert(contiguous_iterator<Fancy<char>> && is_same_v<pointer_traits<Fancy<char>>::element_type, char>);
static_assert(is_same_v<string::size_type, size_t> && is_same_v<string::difference_type, ptrdiff_t>);
static_assert(is_same_v<string::pointer, char *> && is_same_v<string::const_pointer, const char *>);

// A search or a comparison is noexcept when the conversion of its argument to a view is
static_assert(noexcept(string().find(ViewLike<char>{""})) && !noexcept(string().find(ThrowingViewLike())));
static_assert(noexcept(string().rfind(ViewLike<char>{""})) && !noexcept(string().rfind(ThrowingViewLike())));
static_assert(!noexcept(string().find_first_of(ThrowingViewLike())) && !noexcept(string().find_last_of(ThrowingViewLike())));
static_assert(!noexcept(string().find_first_not_of(ThrowingViewLike())));
static_assert(!noexcept(string().find_last_not_of(ThrowingViewLike())));
static_assert(noexcept(string().compare(ViewLike<char>{""})) && !noexcept(string().compare(ThrowingViewLike())));

// What converts to a pointer is not taken for a view: these overloads do not exist for it
template <typename T>
concept view_overloads = requires(string s, const T &t, size_t n) {
    s.append(t, n, n);
    s.assign(t, n, n);
    s.insert(n, t, n, n);
    s.replace(n, n, t, n, n);
    s.compare(n, n, t, n, n);
};
static_assert(view_overloads<string_view> && view_overloads<ViewLike<char>> && view_overloads<ThrowingViewLike>);
// With a pointer, these calls convert it to a string, which a class with a conversion of its own cannot do
static_assert(!view_overloads<PointerLike>);
static_assert(!is_constructible_v<string, ViewLike<wchar_t>> && !is_assignable_v<string &, ViewLike<wchar_t>>);
static_assert(!is_constructible_v<string, wstring_view> && !is_constructible_v<wstring, const char *>);

// The iterator overloads take input iterators only: integers go to the count overloads
template <typename S>
concept integer_pairs = requires(S s, typename S::const_iterator i) {
    S(65, 66);
    s.append(2, 66);
    s.assign(2, 66);
    s.insert(i, 2, 66);
    s.replace(i, i, 2, 66);
};
static_assert(integer_pairs<string> && integer_pairs<u32string>);
template <typename S, typename It>
concept iterator_overloads = requires(S s, typename S::const_iterator i, It first) {
    S(first, first);
    s.append(first, first);
    s.assign(first, first);
    s.insert(i, first, first);
    s.replace(i, i, first, first);
};
static_assert(iterator_overloads<string, InputChars<char>> && iterator_overloads<string, const char *>);
static_assert(iterator_overloads<string, string::iterator> && iterator_overloads<string, string::const_reverse_iterator>);
static_assert(iterator_overloads<string, const wchar_t *>); // converted character by character

// The range members take input ranges whose references convert to the character type
template <typename S, typename R>
concept range_overloads = requires(S s, typename S::const_iterator i, R &&rg) {
    S(from_range, std::forward<R>(rg));
    s.append_range(std::forward<R>(rg));
    s.assign_range(std::forward<R>(rg));
    s.insert_range(i, std::forward<R>(rg));
    s.replace_with_range(i, i, std::forward<R>(rg));
};
static_assert(range_overloads<string, string_view> && range_overloads<string, UntilNull<char>>);
static_assert(range_overloads<string, const string &> && range_overloads<string, const char (&)[3]>);
static_assert(!range_overloads<string, int> && !range_overloads<string, const char *>);
struct NotAChar {};
static_assert(!range_overloads<string, NotAChar (&)[2]>);

// resize_and_overwrite accepts any integer-like result
static_assert(requires(string s) {
    s.resize_and_overwrite(3, [](char *, size_t) { return 2; });
    s.resize_and_overwrite(3, [](char *, size_t) { return static_cast<unsigned char>(2); });
    s.resize_and_overwrite(3, [](char *const, const size_t) { return 2LL; });
});

// [string.cons]: the deduction guides
static_assert(
    is_same_v<decltype(basic_string(declval<const char *>(), declval<const char *>())), string>);
static_assert(is_same_v<decltype(basic_string(InputChars<char16_t>(), InputChars<char16_t>())), u16string>);
static_assert(is_same_v<decltype(basic_string(InputChars<char>(), InputChars<char>(), Tiny<char>())),
                        basic_string<char, char_traits<char>, Tiny<char>>>);
static_assert(is_same_v<decltype(basic_string(from_range, wstring_view())), wstring>);
static_assert(is_same_v<decltype(basic_string(from_range, UntilNull<char8_t>{u8""})), u8string>);
static_assert(is_same_v<decltype(basic_string(from_range, u32string_view(), Tiny<char32_t>())),
                        basic_string<char32_t, char_traits<char32_t>, Tiny<char32_t>>>);
static_assert(is_same_v<decltype(basic_string(string_view())), string>);
static_assert(is_same_v<decltype(basic_string(basic_string_view<char, Caseless>())), basic_string<char, Caseless>>);
static_assert(is_same_v<decltype(basic_string(basic_string_view<char, Caseless>(), Tiny<char>())),
                        basic_string<char, Caseless, Tiny<char>>>);
static_assert(is_same_v<decltype(basic_string(u8string_view(), 0, 0)), u8string>);
static_assert(
    is_same_v<decltype(basic_string(string_view(), 0, 0, Tiny<char>())), basic_string<char, char_traits<char>, Tiny<char>>>);
// and the deduction from the constructors
static_assert(is_same_v<decltype(basic_string("text")), string> && is_same_v<decltype(basic_string(L"text", 2)), wstring>);
static_assert(is_same_v<decltype(basic_string("text", Tiny<char>())), basic_string<char, char_traits<char>, Tiny<char>>>);
static_assert(is_same_v<decltype(basic_string(3, u'c')), u16string> && is_same_v<decltype(basic_string({'a', 'b'})), string>);
static_assert(is_same_v<decltype(basic_string(3, 'c', Tiny<char>())), basic_string<char, char_traits<char>, Tiny<char>>>);
static_assert(is_same_v<decltype(basic_string(u32string(), 0)), u32string> &&
              is_same_v<decltype(basic_string(string(), 0, 1)), string>);

// [basic.string.literals]
namespace literal_names {
using namespace std::string_literals;
SAME(string, "narrow"s);
SAME(wstring, L"wide"s);
SAME(u8string, u8"utf-8"s);
SAME(u16string, u"utf-16"s);
SAME(u32string, U"utf-32"s);
static_assert(""s.empty() && "a\0b"s.size() == 3 && u"a\0b"s[2] == u'b' && U"\0"s.size() == 1 && L"ab"s == L"ab");
static_assert(u8"\0\0"s.size() == 2);
} // namespace literal_names
namespace literals_namespace {
using namespace std::literals;
static_assert("both"s == "both"sv);
} // namespace literals_namespace

// [basic.string.hash]: enabled for the five character types with their standard traits and any allocator
template <typename S>
concept hashed = is_default_constructible_v<hash<S>> && is_copy_constructible_v<hash<S>> && requires(const S &s) {
    { hash<S>()(s) } -> same_as<size_t>;
};
static_assert(hashed<string> && hashed<wstring> && hashed<u8string> && hashed<u16string> && hashed<u32string>);
static_assert(hashed<basic_string<char, char_traits<char>, Tiny<char>>>);
static_assert(hashed<basic_string<char32_t, char_traits<char32_t>, FancyAllocator<char32_t>>>);
static_assert(noexcept(hash<string>()(string())));
static_assert(!is_default_constructible_v<hash<basic_string<char, Caseless>>>);

#undef SAME
#undef NOEXCEPT

} // namespace

TEST_CASE("string synopsis", "[libstd][string]") {
    CHECK(string::npos == static_cast<size_t>(-1));
    CHECK(initialized_string.empty() && *initialized_string.c_str() == '\0');
}
