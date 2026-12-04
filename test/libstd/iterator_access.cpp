// Range access ([iterator.range]) and the feature-test macros of <iterator>
#include "../libstd_harness/harness.h"

#include <initializer_list>
#include <iterator>
#include <type_traits>

using namespace std;

static_assert(__cpp_lib_constexpr_iterator == 201811L && __cpp_lib_make_reverse_iterator == 201402L);
static_assert(__cpp_lib_move_iterator_concept == 202207L && __cpp_lib_nonmember_container_access == 201411L);
static_assert(__cpp_lib_null_iterators == 201304L && __cpp_lib_ssize == 201902L);
static_assert(__cpp_lib_ranges_as_const == 202207L);

namespace {

struct container {
    int v[3];
    constexpr int *begin() noexcept { return v; }
    constexpr const int *begin() const noexcept { return v; }
    constexpr int *end() noexcept { return v + 3; }
    constexpr const int *end() const noexcept { return v + 3; }
    constexpr reverse_iterator<int *> rbegin() { return reverse_iterator<int *>(end()); }
    constexpr reverse_iterator<const int *> rbegin() const { return reverse_iterator<const int *>(end()); }
    constexpr reverse_iterator<int *> rend() { return reverse_iterator<int *>(begin()); }
    constexpr reverse_iterator<const int *> rend() const { return reverse_iterator<const int *>(begin()); }
    constexpr unsigned size() const { return 3; }
    constexpr bool empty() const { return false; }
};
struct throwing {
    int *begin() const;
};
template <typename T>
concept has_begin = requires(T &t) { std::begin(t); };

static_assert(has_begin<container> && has_begin<int[2]> && !has_begin<int> && !has_begin<int[]>);
static_assert(noexcept(std::cbegin(declval<int (&)[2]>())) && !noexcept(std::cbegin(declval<const throwing &>())));
static_assert(is_same_v<decltype(std::ssize(declval<container &>())), common_type_t<ptrdiff_t, make_signed_t<unsigned>>>);
static_assert(is_same_v<decltype(std::ssize(declval<int (&)[4]>())), ptrdiff_t>);
static_assert(is_same_v<decltype(std::rbegin(declval<int (&)[4]>())), reverse_iterator<int *>>);

constexpr bool access() {
    container c{{1, 2, 3}};
    const container &k = c;
    int a[2] = {4, 5};
    bool ok = std::begin(c) == c.v && std::end(c) == c.v + 3 && std::begin(k) == c.v && std::end(k) == c.v + 3;
    ok = ok && std::cbegin(c) == c.v && std::cend(c) == c.v + 3 && std::begin(a) == a && std::end(a) == a + 2;
    ok = ok && std::cbegin(a) == a && std::cend(a) == a + 2;
    ok = ok && *std::rbegin(c) == 3 && std::rend(c).base() == c.v && *std::rbegin(k) == 3 && std::rend(k).base() == c.v;
    ok = ok && *std::crbegin(c) == 3 && std::crend(c).base() == c.v;
    ok = ok && *std::rbegin(a) == 5 && std::rend(a).base() == a && *std::crbegin(a) == 5 && std::crend(a).base() == a;
    initializer_list<int> list = {6, 7};
    ok = ok && *std::begin(list) == 6 && std::end(list) == list.begin() + 2;
    ok = ok && *std::rbegin(list) == 7 && std::rend(list).base() == list.begin();
    ok = ok && std::ssize(c) == 3 && std::ssize(a) == 2 && std::ssize(list) == 2;
    ok = ok && !std::empty(c) && !std::empty(a) && !std::empty(list) && std::empty(initializer_list<int>{});
    return ok && std::size(a) == 2 && std::data(a) == a;
}
static_assert(access());

} // namespace

TEST_CASE("range access") { CHECK(access()); }
