// invoke, invoke_r, reference_wrapper and the call wrappers of <functional>
#include "../libstd_harness/harness.h"

#include <functional>
#include <type_traits>
#include <utility>

namespace {

using namespace std::placeholders;

static_assert(__cpp_lib_invoke == 201411L && __cpp_lib_invoke_r == 202106L && __cpp_lib_not_fn == 201603L);
static_assert(__cpp_lib_bind_front == 201907L && __cpp_lib_bind_back == 202202L && __cpp_lib_constexpr_functional == 201907L);

constexpr int subtract(int a, int b) noexcept { return a - b; }
struct object {
    int bias;
    constexpr int add(int v) const noexcept { return bias + v; }
};

static_assert(std::invoke(subtract, 5, 2) == 3 && noexcept(std::invoke(subtract, 5, 2)));
static_assert(std::invoke(&object::add, object{1}, 2) == 3 && std::invoke(&object::bias, object{4}) == 4);
static_assert(std::invoke_r<long>(subtract, 5, 2) == 3L);
static_assert(std::is_same_v<decltype(std::invoke_r<void>(subtract, 1, 1)), void>);
template <typename R, typename F> constexpr bool invocable_r = requires(F f) { std::invoke_r<R>(f); };
static_assert(invocable_r<long, int (*)()> && !invocable_r<int *, int (*)()>);
static_assert(!invocable_r<const int &, int (*)()> && invocable_r<const int &, int &(*)()>);

// reference_wrapper
struct incomplete;
static_assert(std::is_trivially_copyable_v<std::reference_wrapper<int>>);
static_assert(std::is_constructible_v<std::reference_wrapper<int>, int &>);
static_assert(!std::is_constructible_v<std::reference_wrapper<int>, int>);
static_assert(!std::is_constructible_v<std::reference_wrapper<const int>, int>);
static_assert(std::is_copy_constructible_v<std::reference_wrapper<incomplete>>);
template <typename T> constexpr bool can_ref = requires { std::ref(std::declval<T>()); };
static_assert(can_ref<int &> && !can_ref<int>);

constexpr bool references() {
    int a = 1;
    int b = 2;
    std::reference_wrapper w(a);
    static_assert(std::is_same_v<decltype(w), std::reference_wrapper<int>>);
    w.get() = 3;
    w = std::ref(b);
    int &r = w;
    r = 4;
    auto c = std::cref(w);
    static_assert(std::is_same_v<decltype(c), std::reference_wrapper<const int>>);
    return a == 3 && b == 4 && c.get() == 4 && std::ref(w).get() == 4 && std::ref(subtract)(3, 1) == 2;
}
static_assert(references());

// The value category and constness of the wrapper reach the target and the bound arguments
struct category {
    constexpr int operator()() & { return 1; }
    constexpr int operator()() const & { return 2; }
    constexpr int operator()() && { return 3; }
    constexpr int operator()() const && { return 4; }
};
struct non_const_only {
    constexpr int operator()() { return 1; }
};
struct deleted_const {
    bool operator()() & { return true; }
    bool operator()() const & = delete;
};

template <typename Make> constexpr bool forwards(Make make) {
    auto w = make(category{});
    return w() == 1 && std::as_const(w)() == 2 && std::move(w)() == 3 && std::move(std::as_const(w))() == 4;
}
static_assert(forwards([](auto f) { return std::bind_front(f); }));
static_assert(forwards([](auto f) { return std::bind_back(f); }));
static_assert(std::is_invocable_v<decltype(std::bind_front(non_const_only{})) &>);
static_assert(!std::is_invocable_v<const decltype(std::bind_front(non_const_only{})) &>);
static_assert(!std::is_invocable_v<const decltype(std::not_fn(deleted_const{})) &>);
static_assert(!std::is_invocable_v<decltype(std::bind_front(subtract, 1))>);

constexpr bool wrappers() {
    int n = 10;
    auto front = std::bind_front(subtract, 10);
    auto back = std::bind_back(subtract, 10);
    auto member = std::bind_front(&object::add, object{5});
    auto by_ref = std::bind_front(subtract, std::ref(n));
    auto negated = std::not_fn([](int v) { return v > 0; });
    auto add = std::mem_fn(&object::add);
    auto bias = std::mem_fn(&object::bias);
    const object o{7};
    n = 20; // NOLINT(clang-analyzer-deadcode.DeadStores): read through the bound reference
    return front(3) == 7 && back(3) == -7 && member(1) == 6 && by_ref(1) == 19 && negated(-1) && !negated(1) &&
           add(o, 1) == 8 && add(&o, 2) == 9 && bias(o) == 7;
}
static_assert(wrappers());

// bind
static_assert(std::is_placeholder_v<std::remove_cv_t<decltype(_1)>> == 1 &&
              std::is_placeholder<std::remove_cv_t<decltype(_10)>>::value == 10 && std::is_placeholder_v<int> == 0);
static_assert(std::is_trivially_copy_constructible_v<std::remove_cv_t<decltype(_1)>>);
static_assert(std::is_bind_expression_v<decltype(std::bind(subtract, _1, _2))> && !std::is_bind_expression_v<int>);
static_assert(!std::is_invocable_v<decltype(std::bind(subtract, _1, _2)) &, int>);

constexpr bool binding() {
    int n = 100;
    auto swapped = std::bind(subtract, _2, _1);
    auto fixed = std::bind(subtract, _1, 1);
    auto nested = std::bind(subtract, std::bind(subtract, _1, _2), _2);
    auto by_ref = std::bind(subtract, std::cref(n), _1);
    auto wide = std::bind<long>(subtract, _1, _1);
    auto discard = std::bind<void>(subtract, 1, 1);
    auto member = std::bind(&object::add, object{3}, _1);
    n = 50; // NOLINT(clang-analyzer-deadcode.DeadStores): read through the bound reference
    discard();
    static_assert(std::is_same_v<decltype(wide(1)), long>);
    return swapped(1, 5) == 4 && fixed(5, 99) == 4 && nested(10, 3) == 4 && by_ref(1) == 49 && wide(7) == 0 && member(4) == 7 &&
           std::as_const(fixed)(2) == 1;
}
static_assert(binding());

} // namespace

TEST_CASE("call wrappers at run time") {
    CHECK(references());
    CHECK(wrappers());
    CHECK(binding());
    CHECK(forwards([](auto f) { return std::bind_front(f); }));
}
