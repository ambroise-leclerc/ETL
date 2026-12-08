// Regressions of the audit of <ranges> and <iterator> against N4950
#include "../libstd_harness/harness.h"
#include "iterator_fixtures.h"

#include <iterator>
#include <ranges>
#include <span>
#include <tuple>

using namespace std;
namespace r = std::ranges;
namespace v = std::views;

namespace {

// [range.iota.view]: narrow types have a size, the two argument constructors are explicit
static_assert(v::iota(short(1), short(4)).size() == 3);
static_assert(v::iota(char(-2), char(3)).size() == 5);
static_assert(v::iota(static_cast<unsigned char>(1), static_cast<unsigned char>(250)).size() == 249);
static_assert(is_constructible_v<r::iota_view<int, int>, int, int>);
template <typename T> void take_by_value(T);
template <typename T, typename... Args>
concept list_convertible = requires(Args... args) { take_by_value<T>({args...}); };

// [range.take.overview], [range.drop.overview], [range.as.const.overview]: a span stays a span
constexpr bool spans() {
    int a[4] = {1, 2, 3, 4};
    span<int, 4> s(a);
    static_assert(is_same_v<decltype(s | v::take(2)), span<int>>);
    static_assert(is_same_v<decltype(s | v::drop(1)), span<int>>);
    static_assert(is_same_v<decltype(s | v::as_const), span<const int, 4>>);
    return (s | v::take(9)).size() == 4 && (s | v::drop(1)).front() == 2 && (s | v::drop(9)).empty();
}
static_assert(spans());

// An input range which knows its length from its sentinel but not from size()
struct counting_sentinel;
struct counting_iterator {
    using value_type = int;
    using difference_type = int;
    int value = 0;
    constexpr int operator*() const { return value; }
    constexpr counting_iterator &operator++() {
        ++value;
        return *this;
    }
    constexpr void operator++(int) { ++value; }
};
struct counting_sentinel {
    int last = 0;
    friend constexpr bool operator==(const counting_iterator &i, const counting_sentinel &s) { return i.value == s.last; }
    friend constexpr int operator-(const counting_sentinel &s, const counting_iterator &i) { return s.last - i.value; }
    friend constexpr int operator-(const counting_iterator &i, const counting_sentinel &s) { return i.value - s.last; }
};
struct counting_view : r::view_interface<counting_view> {
    constexpr counting_iterator begin() { return {}; }
    constexpr counting_sentinel end() { return {2}; }
};
// [range.take.view]: the count is bounded by the sentinel
constexpr bool take_of_sized_sentinel() {
    auto taken = counting_view{} | v::take(5);
    static_assert(is_same_v<decltype(taken.end()), default_sentinel_t>);
    return taken.begin().count() == 2;
}
static_assert(take_of_sized_sentinel());

// [range.prim.ssize]: at least as wide as ptrdiff_t, otherwise the signed size type itself
struct long_sized {
    unsigned long long size() const;
};
static_assert(is_same_v<decltype(r::ssize(declval<long_sized &>())), long long>);

// [ranges.syn]: const_iterator_t is a property of the iterator type
static_assert(is_same_v<r::const_iterator_t<int[3]>, const_iterator<int *>>);
static_assert(is_same_v<r::const_sentinel_t<int[3]>, const_sentinel<int *>>);

// [range.join.with.iterator]: value initialized iterators compare equal
constexpr bool join_with_default() {
    using Inner = r::subrange<int *>;
    using View = r::join_with_view<r::ref_view<Inner[2]>, r::single_view<int>>;
    static_assert(!list_convertible<View, r::ref_view<Inner[2]>, r::single_view<int>>);
    r::iterator_t<View> a{}, b{};
    return a == b;
}
static_assert(join_with_default());

// [range.elements.view]: std::get, whatever the argument dependent lookup finds
namespace hostile {
struct tag {};
template <size_t N> void get(const std::pair<tag, int> &) = delete;
} // namespace hostile
constexpr bool elements_use_std_get() {
    pair<hostile::tag, int> pairs[2] = {{{}, 1}, {{}, 2}};
    int sum = 0;
    for (int value : pairs | v::values)
        sum += value;
    return sum == 3;
}
static_assert(elements_use_std_get());

// [range.adaptor.object]: a closure is a perfect forwarding call wrapper, const rvalues included
constexpr bool const_rvalue_closure() {
    int a[3] = {1, 2, 3};
    const auto closure = v::take(2) | v::drop(1);
    return std::move(closure)(a).front() == 2;
}
static_assert(const_rvalue_closure());

// [range.stride.iterator]: a difference type narrower than int
constexpr bool stride_narrow_difference() {
    struct narrow {
        using value_type = int;
        using difference_type = short;
        int *p = nullptr;
        constexpr int &operator*() const { return *p; }
        constexpr narrow &operator++() {
            ++p;
            return *this;
        }
        constexpr void operator++(int) { ++p; }
        constexpr short operator-(const narrow &o) const { return static_cast<short>(p - o.p); }
        constexpr bool operator==(const narrow &) const = default;
    };
    int a[6] = {};
    r::stride_view view(r::subrange(narrow{a}, unreachable_sentinel), short(2));
    auto i = view.begin();
    auto j = view.begin();
    ++j;
    return j - i == 1 && i - j == -1;
}
static_assert(stride_narrow_difference());

// [range.zip.transform.iterator], [range.cartesian.iterator]: exception specifications
constexpr auto nothrow_sum = [](int a, int b) noexcept { return a + b; };
constexpr auto throwing_sum = [](int a, int b) { return a + b; };
template <typename R> constexpr bool nothrow_dereference = noexcept(*declval<const r::iterator_t<R> &>());
using nothrow_zip = decltype(v::zip_transform(nothrow_sum, declval<int (&)[2]>(), declval<int (&)[2]>()));
using throwing_zip = decltype(v::zip_transform(throwing_sum, declval<int (&)[2]>(), declval<int (&)[2]>()));
static_assert(nothrow_dereference<nothrow_zip> && !nothrow_dereference<throwing_zip>);
using nothrow_adjacent = decltype(declval<int (&)[3]>() | v::adjacent_transform<2>(nothrow_sum));
using throwing_adjacent = decltype(declval<int (&)[3]>() | v::adjacent_transform<2>(throwing_sum));
static_assert(nothrow_dereference<nothrow_adjacent> && !nothrow_dereference<throwing_adjacent>);
using product = decltype(v::cartesian_product(declval<int (&)[2]>(), declval<int (&)[2]>()));
static_assert(noexcept(r::iter_move(declval<r::iterator_t<product> &>())));
static_assert(noexcept(r::iter_swap(declval<r::iterator_t<product> &>(), declval<r::iterator_t<product> &>())));

// A dereference which may throw makes the dereference of the transform iterators throwing too
struct throwing_deref {
    using value_type = int;
    using difference_type = int;
    int *p;
    int &operator*() const noexcept(false);
    throwing_deref &operator++();
    throwing_deref operator++(int);
    bool operator==(const throwing_deref &) const = default;
};
using throwing_range = r::subrange<throwing_deref>;
static_assert(
    !nothrow_dereference<decltype(v::zip_transform(nothrow_sum, declval<throwing_range>(), declval<throwing_range>()))>);
static_assert(!nothrow_dereference<decltype(declval<throwing_range>() | v::adjacent_transform<2>(nothrow_sum))>);

// [indirectcallable.indirectinvocable]: the callable also accepts iter_common_reference_t. Here the reference is a
// proxy whose common reference with the value type is a third type
struct common_of_proxy {};
struct proxy_of_value {
    operator common_of_proxy() const;
};
struct stored {
    operator common_of_proxy() const;
};
} // namespace
template <template <class> class TQual, template <class> class UQual>
struct std::basic_common_reference<proxy_of_value, stored, TQual, UQual> {
    using type = common_of_proxy;
};
template <template <class> class TQual, template <class> class UQual>
struct std::basic_common_reference<stored, proxy_of_value, TQual, UQual> {
    using type = common_of_proxy;
};
namespace {
struct proxy_readable {
    using value_type = stored;
    proxy_of_value operator*() const;
};
static_assert(is_same_v<iter_common_reference_t<proxy_readable>, common_of_proxy>);

template <bool Common> struct accepts {
    bool operator()(const stored &) const;
    bool operator()(proxy_of_value) const;
    bool operator()(common_of_proxy) const
        requires Common;
    bool operator()(const stored &, const stored &) const;
    bool operator()(const stored &, proxy_of_value) const;
    bool operator()(proxy_of_value, const stored &) const;
    bool operator()(proxy_of_value, proxy_of_value) const;
    bool operator()(common_of_proxy, common_of_proxy) const
        requires Common;
};
static_assert(indirectly_unary_invocable<accepts<true>, proxy_readable>);
static_assert(!indirectly_unary_invocable<accepts<false>, proxy_readable>);
static_assert(indirectly_regular_unary_invocable<accepts<true>, proxy_readable>);
static_assert(!indirectly_regular_unary_invocable<accepts<false>, proxy_readable>);
static_assert(indirect_unary_predicate<accepts<true>, proxy_readable>);
static_assert(!indirect_unary_predicate<accepts<false>, proxy_readable>);
static_assert(indirect_binary_predicate<accepts<true>, proxy_readable, proxy_readable>);
static_assert(!indirect_binary_predicate<accepts<false>, proxy_readable, proxy_readable>);
static_assert(indirect_equivalence_relation<accepts<true>, proxy_readable>);
static_assert(!indirect_equivalence_relation<accepts<false>, proxy_readable>);
static_assert(indirect_strict_weak_order<accepts<true>, proxy_readable>);
static_assert(!indirect_strict_weak_order<accepts<false>, proxy_readable>);

// [iterator.synopsis]: iter_common_reference_t is built on indirect-value-t, which follows the projections
struct from_lvalue {
    operator long() const;
};
struct from_prvalue {
    operator long() const;
};
} // namespace
template <> struct std::common_type<from_lvalue, from_prvalue> {
    using type = long;
};
template <> struct std::common_type<from_prvalue, from_lvalue> {
    using type = long;
};
namespace {
struct projection {
    from_lvalue operator()(int &) const;
    from_prvalue operator()(int &&) const;
};
struct prvalue_iterator {
    using value_type = int;
    using difference_type = int;
    int operator*() const;
    prvalue_iterator &operator++();
    void operator++(int);
};
static_assert(is_same_v<iter_common_reference_t<projected<prvalue_iterator, projection>>, long>);

// [iterator.cust.swap]: the last branch assigns through the iterator with its value category
struct move_only_value {
    int value = 0;
    move_only_value() = default;
    constexpr explicit move_only_value(int i) : value(i) {}
    move_only_value(move_only_value &&) = default;
    move_only_value &operator=(move_only_value &&) = default;
};
struct writer {
    move_only_value *p;
    constexpr const writer &operator=(move_only_value &&source) const {
        *p = std::move(source);
        return *this;
    }
};
struct value_category_iterator {
    using value_type = move_only_value;
    move_only_value *p;
    int *rvalue_uses;
    constexpr move_only_value &operator*() const & { return *p; }
    constexpr move_only_value &operator*() && {
        ++*rvalue_uses;
        return *p;
    }
};
constexpr bool swap_keeps_the_value_category() {
    move_only_value a(1), b(2);
    int uses = 0;
    r::iter_swap(value_category_iterator{&a, &uses}, value_category_iterator{&b, &uses});
    return a.value == 2 && b.value == 1;
}
static_assert(swap_keeps_the_value_category());

static_assert(!list_convertible<r::iota_view<int, int>, int, int>);

// [range.iota.view]: no empty member of its own
struct incrementable_only {
    using difference_type = int;
    int v;
    incrementable_only &operator++();
    void operator++(int);
    bool operator==(const incrementable_only &) const = default;
};
template <typename T> constexpr bool has_empty = requires(T t) { t.empty(); };
static_assert(!has_empty<r::iota_view<incrementable_only>>);

// [view.interface]: cbegin needs an input range
struct sink_sentinel {};
struct sink_iterator {
    using difference_type = int;
    int *p;
    int &operator*() const;
    sink_iterator &operator++();
    sink_iterator operator++(int);
    friend bool operator==(const sink_iterator &, const sink_sentinel &) { return true; }
};
struct output_view : r::view_interface<output_view> {
    sink_iterator begin();
    sink_sentinel end();
};
template <typename T> constexpr bool has_cbegin = requires(T t) { t.cbegin(); };
static_assert(r::view<output_view> && !r::input_range<output_view> && !has_cbegin<output_view>);

// [range.lazy.split.outer.value]
using lazy = r::lazy_split_view<r::subrange<int *>, r::single_view<int>>;
static_assert(default_initializable<iter_value_t<r::iterator_t<lazy>>>);

// [range.common.view]: the non-const members serve simple views too
struct until {
    int *e;
    friend bool operator==(int *p, until s) { return p == s.e; }
};
struct sized_when_mutable : r::view_base {
    int *begin() const;
    until end() const;
    unsigned size();
};
static_assert(is_same_v<decltype(declval<r::common_view<sized_when_mutable> &>().begin()), int *>);

// [range.utility.helpers]: has-arrow takes a non-const iterator
struct point {
    int x;
};
struct arrow_iterator {
    using difference_type = int;
    using value_type = point;
    point *p;
    point &operator*() const;
    point *operator->();
    arrow_iterator &operator++();
    arrow_iterator operator++(int);
    bool operator==(const arrow_iterator &) const = default;
};
struct any_point {
    bool operator()(const point &) const;
};
template <typename T> constexpr bool has_arrow = requires(const T t) { t.operator->(); };
static_assert(has_arrow<r::iterator_t<r::filter_view<r::subrange<arrow_iterator>, any_point>>>);

// [range.adjacent.view]: N - 1 does not have to fit the size type
inline int storage[8];
struct byte_sized : r::view_base {
    constexpr int *begin() const { return storage; }
    constexpr int *end() const { return storage + 8; }
    constexpr unsigned char size() const { return 8; }
};
static_assert(r::adjacent_view<byte_sized, 258>(byte_sized{}).size() == 0);

// [range.cartesian.view]: end() returning default_sentinel does not throw
using unbounded = r::cartesian_product_view<r::subrange<int *, unreachable_sentinel_t>, r::subrange<int *>>;
static_assert(noexcept(declval<const unbounded &>().end()));

} // namespace

TEST_CASE("ranges audit regressions", "[libstd][ranges]") {
    CHECK(spans());
    CHECK(take_of_sized_sentinel());
    CHECK(elements_use_std_get());
    CHECK(stride_narrow_difference());
}
