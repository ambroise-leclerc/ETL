// <concepts> ([concepts]), common_type and common_reference ([meta.trans.other])
#include "../libstd_harness/harness.h"

#include <concepts>
#include <functional>
#include <type_traits>

static_assert(__cpp_lib_concepts == 202207L);

struct base {};
struct derived : base {};
struct hidden : private base {};
struct immovable {
    immovable() = default;
    immovable(const immovable &) = delete;
};
struct move_only {
    move_only() = default;
    move_only(move_only &&) = default;
    move_only &operator=(move_only &&) = default;
    friend bool operator==(const move_only &, const move_only &) = default;
};
struct explicit_from_int {
    explicit explicit_from_int(int) {}
};
struct throwing_destructor {
    ~throwing_destructor() noexcept(false) {} // NOLINT(bugprone-unsafe-to-allow-exceptions): the case under test
};
class private_destructor {
    ~private_destructor() = default;
};
struct abstract {
    virtual void f() = 0;
};
struct aggregate_with_reference {
    int &r;
};

static_assert(std::same_as<int, int> && !std::same_as<int, const int> && !std::same_as<int, int &>);
static_assert(std::derived_from<derived, base> && std::derived_from<base, base> && !std::derived_from<hidden, base>);
static_assert(!std::derived_from<int, int> && !std::derived_from<base, derived>);

static_assert(std::convertible_to<int, long> && std::convertible_to<derived *, base *> && std::convertible_to<void, void>);
static_assert(!std::convertible_to<int, explicit_from_int> && !std::convertible_to<base *, derived *>);
static_assert(!std::convertible_to<void, int> && !std::convertible_to<int, void> && !std::convertible_to<int, int[1]>);
static_assert(!std::convertible_to<immovable, immovable>);

static_assert(std::integral<int> && std::integral<const char8_t> && std::integral<bool> && !std::integral<int &>);
static_assert(std::signed_integral<int> && !std::signed_integral<unsigned> && std::unsigned_integral<unsigned long>);
static_assert(std::unsigned_integral<bool> && !std::unsigned_integral<float>);
static_assert(std::floating_point<float> && std::floating_point<const long double> && !std::floating_point<int>);

static_assert(std::assignable_from<int &, int> && std::assignable_from<int &, long &> && !std::assignable_from<int, int>);
static_assert(!std::assignable_from<const int &, int> && !std::assignable_from<int &, immovable>);

static_assert(std::destructible<int> && std::destructible<int &> && std::destructible<int[2]> && std::destructible<abstract>);
static_assert(!std::destructible<int[]> && !std::destructible<void> && !std::destructible<int()>);
static_assert(!std::destructible<throwing_destructor> && !std::destructible<private_destructor>);

static_assert(std::constructible_from<explicit_from_int, int> && !std::constructible_from<explicit_from_int>);
static_assert(std::default_initializable<int> && std::default_initializable<int[3]> && !std::default_initializable<int[]>);
static_assert(!std::default_initializable<const int> && !std::default_initializable<int &>);
static_assert(!std::default_initializable<aggregate_with_reference> && !std::default_initializable<abstract>);

static_assert(std::move_constructible<move_only> && std::move_constructible<int &&> && !std::move_constructible<immovable>);
static_assert(std::copy_constructible<int> && std::copy_constructible<int &> && !std::copy_constructible<int &&>);
static_assert(!std::copy_constructible<move_only>);

static_assert(std::movable<int> && std::movable<move_only> && !std::movable<int &> && !std::movable<immovable>);
static_assert(std::copyable<int> && !std::copyable<move_only>);
static_assert(std::semiregular<int> && !std::semiregular<explicit_from_int>);
static_assert(std::regular<int> && !std::regular<base>);

// ranges::swap
namespace user {
struct item {
    int value;
    int swapped = 0;
};
constexpr void swap(item &a, item &b) noexcept {
    const int tmp = a.value;
    a.value = b.value;
    b.value = tmp;
    ++a.swapped;
}
enum class color { red, green };
constexpr void swap(color &a, color &b) noexcept { a = b = color::green; }
// Same signature as std::swap: ambiguous with the poison pill, so the values are exchanged
struct greedy {
    int value;
};
template <typename T> void swap(T &, T &) = delete;
} // namespace user

constexpr bool swaps() {
    int a = 1, b = 2;
    std::ranges::swap(a, b);
    bool ok = a == 2 && b == 1;
    user::item x{1}, y{2};
    std::ranges::swap(x, y);
    ok = ok && x.value == 2 && y.value == 1 && x.swapped == 1;
    user::item left[2][2] = {{{1}, {2}}, {{3}, {4}}};
    user::item right[2][2] = {{{5}, {6}}, {{7}, {8}}};
    std::ranges::swap(left, right);
    ok = ok && left[1][1].value == 8 && right[0][0].value == 1 && left[1][1].swapped == 1;
    user::color first = user::color::red, second = user::color::red;
    std::ranges::swap(first, second);
    ok = ok && first == user::color::green;
    user::greedy g{1}, h{2};
    std::ranges::swap(g, h);
    move_only m, n;
    std::ranges::swap(m, n);
    return ok && g.value == 2 && h.value == 1;
}
static_assert(swaps());
static_assert(std::swappable<int> && std::swappable<int[2]> && std::swappable<move_only> && !std::swappable<immovable>);
static_assert(!std::swappable<const int> && std::swappable<user::item>);
static_assert(std::swappable_with<int &, int &> && !std::swappable_with<int, int> && !std::swappable_with<int &, long &>);
static_assert(noexcept(std::ranges::swap(*static_cast<int *>(nullptr), *static_cast<int *>(nullptr))));
static_assert(noexcept(std::ranges::swap(*static_cast<int (*)[2]>(nullptr), *static_cast<int (*)[2]>(nullptr))));
struct throwing_move {
    throwing_move(throwing_move &&) noexcept(false);
    throwing_move &operator=(throwing_move &&) noexcept(false);
};
static_assert(!noexcept(std::ranges::swap(*static_cast<throwing_move *>(nullptr), *static_cast<throwing_move *>(nullptr))));

// Comparisons
struct only_equal {
    friend bool operator==(only_equal, only_equal);
};
struct meters {
    int value;
    friend bool operator==(meters, meters) = default;
};
static_assert(std::equality_comparable<int> && std::equality_comparable<only_equal> && !std::equality_comparable<base>);
static_assert(std::equality_comparable_with<int, long> && !std::equality_comparable_with<int, meters>);
static_assert(std::totally_ordered<int> && std::totally_ordered<int *> && !std::totally_ordered<only_equal>);
static_assert(std::totally_ordered_with<int, long> && !std::totally_ordered_with<int, int *>);

// Callables
struct object {
    int member;
    int twice(int v) const { return 2 * v; }
};
struct wrapper_target : object {};
[[maybe_unused]] auto lambda = [](int v) { return v > 0; };
static_assert(std::invocable<decltype(lambda), int> && !std::invocable<decltype(lambda)> && !std::invocable<int>);
static_assert(std::invocable<void (&)(int), int> && std::invocable<int object::*, object &>);
static_assert(std::invocable<int object::*, object *> && std::invocable<int object::*, wrapper_target>);
static_assert(std::invocable<int (object::*)(int) const, const object &, int>);
static_assert(std::invocable<int (object::*)(int) const, object *, int> && !std::invocable<int object::*, int>);
static_assert(!std::invocable<int (object::*)(int) const, object> && std::regular_invocable<decltype(lambda), int>);
static_assert(std::invocable<int object::*, std::reference_wrapper<object>>);
static_assert(std::invocable<int (object::*)(int) const, std::reference_wrapper<const object>, int>);
static_assert(std::predicate<decltype(lambda), int> && !std::predicate<void (*)()> && !std::predicate<object (*)()>);
using compare_ints = bool (*)(int, int);
static_assert(std::relation<compare_ints, int, long> && std::equivalence_relation<compare_ints, int, int>);
static_assert(std::strict_weak_order<compare_ints, int, short> && !std::relation<compare_ints, int, object>);

// common_type and common_reference
template <typename... T>
concept has_common_type = requires { typename std::common_type<T...>::type; };
template <typename... T>
concept has_common_reference = requires { typename std::common_reference<T...>::type; };
static_assert(!has_common_type<> && !has_common_type<int, object> && !has_common_type<int, int, object>);
static_assert(std::same_as<std::common_type_t<const int &>, int> && std::same_as<std::common_type_t<int[2]>, int *>);
static_assert(std::same_as<std::common_type_t<int, long>, long> && std::same_as<std::common_type_t<char, short>, int>);
static_assert(std::same_as<std::common_type_t<const int &, volatile int &>, int>);
static_assert(std::same_as<std::common_type_t<derived *, base *>, base *>);
static_assert(std::same_as<std::common_type_t<char, int, long>, long>);

static_assert(!has_common_reference<> && !has_common_reference<int, object>);
static_assert(std::same_as<std::common_reference_t<int &&>, int &&>);
static_assert(std::same_as<std::common_reference_t<int &, int &>, int &>);
static_assert(std::same_as<std::common_reference_t<int &, const int &>, const int &>);
static_assert(std::same_as<std::common_reference_t<int &, volatile int &>, volatile int &>);
static_assert(std::same_as<std::common_reference_t<int &&, int &&>, int &&>);
static_assert(std::same_as<std::common_reference_t<int &&, int &>, const int &>);
static_assert(std::same_as<std::common_reference_t<int &, int &&>, const int &>);
static_assert(std::same_as<std::common_reference_t<derived &, base &>, base &>);
static_assert(std::same_as<std::common_reference_t<int, long>, long>);
static_assert(std::same_as<std::common_reference_t<int &, long &>, long>);
static_assert(std::same_as<std::common_reference_t<int &, int &, const int &>, const int &>);

struct handle {};
struct view {
    view(handle);
};
struct proxy {
    proxy(handle);
    proxy(view);
};
template <template <typename> class TQual, template <typename> class UQual>
struct std::basic_common_reference<handle, view, TQual, UQual> {
    using type = proxy;
};
template <template <typename> class TQual, template <typename> class UQual>
struct std::basic_common_reference<view, handle, TQual, UQual> {
    using type = proxy;
};
static_assert(std::same_as<std::common_reference_t<handle, view>, proxy>);
static_assert(std::same_as<std::common_reference_t<view, handle>, proxy>);
static_assert(std::same_as<std::common_reference_t<handle &, const view &>, proxy>);

// A reference found by COMMON-REF is only retained if the pointers convert too: not through a conversion function
struct int_proxy {
    operator int &() const;
};
template <template <typename> class TQual, template <typename> class UQual>
struct std::basic_common_reference<int_proxy, int, TQual, UQual> {
    using type = int;
};
template <template <typename> class TQual, template <typename> class UQual>
struct std::basic_common_reference<int, int_proxy, TQual, UQual> {
    using type = int;
};
static_assert(std::same_as<std::common_reference_t<int_proxy &, int &>, int>);
static_assert(std::same_as<std::common_reference_t<int &, int_proxy &>, int>);

// A program-defined specialization, also reached through references; types with no common type
struct left {};
struct right {};
struct both {
    explicit both(left);
    explicit both(right);
};
template <> struct std::common_type<left, right> {
    using type = both;
};
template <> struct std::common_type<right, left> {
    using type = both;
};
static_assert(std::same_as<std::common_type_t<left, right>, both> && std::same_as<std::common_type_t<right, left>, both>);
static_assert(std::same_as<std::common_type_t<const left &, right &&>, both>);
static_assert(std::same_as<std::common_type_t<right &, const left>, both>);
static_assert(!has_common_type<left, object> && !has_common_type<object, left> && !has_common_reference<left, object>);
static_assert(std::same_as<std::common_reference_t<left &, right &>, both>);
static_assert(std::same_as<std::common_type_t<void, void>, void> && !has_common_type<void, int>);

static_assert(std::common_reference_with<int &, const int &> && !std::common_reference_with<int, object>);
static_assert(std::common_with<int, long> && !std::common_with<int, object>);
static_assert(std::common_with<void, void> && std::common_with<const void, void> && !std::common_with<void, int>);
static_assert(std::common_with<int &, const long &> && std::common_with<int &&, int>);

TEST_CASE("ranges::swap exchanges at run time", "[libstd][core]") {
    CHECK(swaps());
    int a[2] = {1, 2};
    int b[2] = {3, 4};
    std::ranges::swap(a, b);
    CHECK(a[0] == 3 && b[1] == 2);
}

// noexcept member functions are invocable like the others
struct NoexceptMember {
    void call() noexcept;
    int constant() const noexcept;
};
static_assert(std::invocable<decltype(&NoexceptMember::call), NoexceptMember &>);
static_assert(std::invocable<decltype(&NoexceptMember::constant), const NoexceptMember *>);
static_assert(!std::invocable<decltype(&NoexceptMember::call), const NoexceptMember &>);
static_assert(std::is_function<void() noexcept>::value && std::is_function<int(int) const & noexcept>::value);
static_assert(!std::is_function<int>::value && !std::is_function<void>::value && !std::is_function<void (&)()>::value);
