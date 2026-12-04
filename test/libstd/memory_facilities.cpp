// pointer_traits, allocator_traits, alignment, lifetimes and uses-allocator construction of <memory>
#include "../libstd_harness/harness.h"

#include <memory>
#include <tuple>
#include <type_traits>
#include <utility>

namespace {

static_assert(__cpp_lib_to_address == 201711L && __cpp_lib_assume_aligned == 201811L);
static_assert(__cpp_lib_addressof_constexpr == 201603L && __cpp_lib_start_lifetime_as == 202207L);
static_assert(__cpp_lib_constexpr_memory == 202202L && __cpp_lib_constexpr_dynamic_alloc == 201907L);
static_assert(__cpp_lib_allocate_at_least == 202302L);

// pointer_traits
template <typename T> struct fancy {
    T *p;
    static constexpr fancy pointer_to(std::conditional_t<std::is_void_v<T>, int, T> &r) { return fancy{&r}; }
    constexpr T *operator->() const { return p; }
};
struct explicit_pointer {
    using element_type = int;
    using difference_type = short;
    template <typename U> using rebind = fancy<U>;
    int *p;
};
struct not_a_pointer {};
template <typename P> constexpr bool has_element = requires { typename std::pointer_traits<P>::element_type; };
static_assert(has_element<fancy<int>> && has_element<int *> && !has_element<not_a_pointer>);
static_assert(std::is_same_v<std::pointer_traits<fancy<int>>::element_type, int>);
static_assert(std::is_same_v<std::pointer_traits<fancy<int>>::difference_type, std::ptrdiff_t>);
static_assert(std::is_same_v<std::pointer_traits<fancy<int>>::rebind<char>, fancy<char>>);
static_assert(std::is_same_v<std::pointer_traits<explicit_pointer>::difference_type, short>);
static_assert(std::is_same_v<std::pointer_traits<explicit_pointer>::rebind<long>, fancy<long>>);
static_assert(std::is_same_v<std::pointer_traits<int *>::rebind<const char>, const char *>);
static_assert(std::is_same_v<std::pointer_traits<void *>::element_type, void>);

constexpr bool addresses() {
    int n = 1;
    return std::addressof(n) == &n && std::pointer_traits<int *>::pointer_to(n) == &n &&
           std::pointer_traits<fancy<int>>::pointer_to(n).p == &n && std::to_address(&n) == &n &&
           std::to_address(fancy<int>{&n}) == &n && std::to_address(fancy<fancy<int>>{nullptr}.p) == nullptr &&
           std::assume_aligned<alignof(int)>(&n) == &n;
}
static_assert(addresses());
struct hidden_address {
    void operator&() const = delete;
};
static_assert([] {
    hidden_address h;
    return std::addressof(h) != nullptr;
}());
template <typename T> constexpr bool addressable = requires { std::addressof(std::declval<T>()); };
static_assert(addressable<int &> && !addressable<const int>);

// An explicit member wins over the replacement of the first template argument
template <typename Tag> struct tagged_pointer {
    using element_type = int;
    static constexpr tagged_pointer pointer_to(int &r) { return {&r}; }
    int *p;
};
template <typename T> struct tag {};
template <typename T, typename Tag> struct rebinding_pointer {
    template <typename U> using rebind = rebinding_pointer<U, tag<U>>;
};
static_assert(std::is_same_v<std::pointer_traits<tagged_pointer<char>>::element_type, int>);
inline int pointee = 0;
static_assert(std::pointer_traits<tagged_pointer<char>>::pointer_to(pointee).p == &pointee);
static_assert(
    std::is_same_v<std::pointer_traits<rebinding_pointer<int, tag<int>>>::rebind<char>, rebinding_pointer<char, tag<char>>>);

// allocator_traits
template <typename T> struct minimal_allocator {
    using value_type = T;
    T *storage;
    constexpr T *allocate(std::size_t) { return storage; }
    constexpr void deallocate(T *, std::size_t) {}
};
struct rich_allocator {
    using value_type = int;
    using pointer = fancy<int>;
    using size_type = unsigned char;
    using propagate_on_container_swap = std::true_type;
    template <typename U> struct rebind {
        using other = minimal_allocator<U>;
    };
    int constructed = 0;
    constexpr pointer allocate(size_type) { return {nullptr}; }
    constexpr pointer allocate(size_type, std::allocator_traits<minimal_allocator<int>>::const_void_pointer) {
        return {nullptr};
    }
    constexpr void deallocate(pointer, size_type) {}
    constexpr void construct(int *p, int v) {
        ++constructed;
        *p = v + 1;
    }
    constexpr void destroy(int *) { --constructed; }
    constexpr size_type max_size() const { return 3; }
    constexpr rich_allocator select_on_container_copy_construction() const { return {7}; }
};
using plain = std::allocator_traits<minimal_allocator<int>>;
static_assert(std::is_same_v<plain::pointer, int *> && std::is_same_v<plain::const_pointer, const int *>);
static_assert(std::is_same_v<plain::void_pointer, void *> && std::is_same_v<plain::const_void_pointer, const void *>);
static_assert(std::is_same_v<plain::difference_type, std::ptrdiff_t>);
static_assert(std::is_same_v<plain::size_type, std::make_unsigned_t<std::ptrdiff_t>>);
static_assert(std::is_same_v<plain::rebind_alloc<char>, minimal_allocator<char>>);
static_assert(std::is_same_v<plain::rebind_traits<char>::value_type, char>);
static_assert(!plain::propagate_on_container_swap::value && !plain::is_always_equal::value);
static_assert(std::allocator_traits<rich_allocator>::propagate_on_container_swap::value);
static_assert(std::is_same_v<std::allocator_traits<rich_allocator>::size_type, unsigned char>);
static_assert(std::is_same_v<std::allocator_traits<rich_allocator>::const_pointer, fancy<const int>>);
static_assert(std::is_same_v<std::allocator_traits<rich_allocator>::rebind_alloc<char>, minimal_allocator<char>>);

template <typename T> struct pool_allocator {
    using value_type = T;
};
template <typename T> struct delegating_allocator {
    using value_type = T;
    template <typename U> struct rebind {
        using other = pool_allocator<U>;
    };
};
static_assert(std::is_same_v<std::allocator_traits<delegating_allocator<int>>::rebind_alloc<char>, pool_allocator<char>>);

constexpr bool allocator_members() {
    rich_allocator rich{};
    using traits = std::allocator_traits<rich_allocator>;
    int value = 0;
    traits::construct(rich, &value, 4);
    bool ok = value == 5 && rich.constructed == 1;
    traits::destroy(rich, &value);
    ok = ok && rich.constructed == 0 && traits::max_size(rich) == 3;
    ok = ok && traits::select_on_container_copy_construction(rich).constructed == 7;
    ok = ok && traits::allocate_at_least(rich, 2).count == 2 && traits::allocate(rich, 1, {}).p == nullptr;
    int storage[2] = {};
    minimal_allocator<int> simple{storage};
    int *p = plain::allocate(simple, 2, nullptr);
    plain::construct(simple, p, 9);
    ok = ok && p == storage && *p == 9 && plain::max_size(simple) == static_cast<plain::size_type>(-1) / sizeof(int);
    ok = ok && plain::select_on_container_copy_construction(simple).storage == storage;
    plain::destroy(simple, p);
    plain::construct(simple, p, 0); // the array element must be alive when the array dies
    plain::deallocate(simple, p, 2);
    return ok;
}
static_assert(allocator_members());

constexpr bool default_allocator() {
    std::allocator<int> a;
    auto result = std::allocator_traits<std::allocator<int>>::allocate_at_least(a, 3);
    std::construct_at(result.ptr, 4);
    std::ranges::construct_at(result.ptr + 1, 5);
    const bool ok = result.count >= 3 && result.ptr[0] + result.ptr[1] == 9 && a == std::allocator<char>();
    std::destroy_at(result.ptr);
    std::ranges::destroy_at(result.ptr + 1);
    a.deallocate(result.ptr, result.count);
    return ok;
}
static_assert(default_allocator());

// Uses-allocator construction
struct leading {
    using allocator_type = int;
    int alloc = 0;
    int value = 0;
    constexpr leading() = default;
    constexpr leading(int v) : value(v) {}
    constexpr leading(std::allocator_arg_t, int a) : alloc(a) {}
    constexpr leading(std::allocator_arg_t, int a, int v) : alloc(a), value(v) {}
    constexpr leading(std::allocator_arg_t, int a, const leading &o) : alloc(a), value(o.value) {}
};
struct trailing {
    using allocator_type = int;
    int value;
    int alloc;
    constexpr trailing(int v, int a) : value(v), alloc(a) {}
    constexpr trailing(int v) : value(v), alloc(0) {}
};
struct converts_to_pair {
    constexpr operator std::pair<leading, leading>() const { return {leading(1), leading(2)}; }
};
static_assert(std::uses_allocator_v<leading, int> && !std::uses_allocator_v<int, int>);
static_assert(std::uses_allocator<trailing, short>::value);
static_assert(std::is_same_v<decltype(std::allocator_arg), const std::allocator_arg_t>);

constexpr bool uses_allocator() {
    bool ok = std::make_obj_using_allocator<int>(7, 3) == 3;
    ok = ok && std::make_obj_using_allocator<leading>(7, 3).alloc == 7;
    ok = ok && std::make_obj_using_allocator<trailing>(7, 3).alloc == 7;
    static_assert(std::tuple_size_v<decltype(std::uses_allocator_construction_args<leading>(7, 3))> == 3);
    using two = std::pair<leading, trailing>;
    const two piecewise =
        std::make_obj_using_allocator<two>(8, std::piecewise_construct, std::tuple<int>(1), std::tuple<int>(2));
    ok = ok && piecewise.first.alloc == 8 && piecewise.second.alloc == 8 && piecewise.second.value == 2;
    const two values = std::make_obj_using_allocator<two>(9, 3, 4);
    ok = ok && values.first.alloc == 9 && values.second.value == 4;
    std::pair<int, int> source(5, 6);
    ok = ok && std::make_obj_using_allocator<two>(10, source).second.value == 6;
    ok = ok && std::make_obj_using_allocator<two>(11, std::as_const(source)).first.alloc == 11;
    ok = ok && std::make_obj_using_allocator<two>(12, std::move(source)).second.alloc == 12;
    // NOLINTNEXTLINE(bugprone-use-after-move): the pair of int is copied by every form
    ok = ok && std::make_obj_using_allocator<two>(13, static_cast<const std::pair<int, int> &&>(source)).first.value == 5;
    ok = ok && std::make_obj_using_allocator<two>(14, std::tuple<int, int>(7, 8)).second.value == 8;
    using both = std::pair<leading, leading>;
    ok = ok && std::make_obj_using_allocator<both>(15).second.alloc == 15;
    const both converted = std::make_obj_using_allocator<both>(16, converts_to_pair());
    ok = ok && converted.first.alloc == 16 && converted.second.value == 2;
    std::allocator<leading> storage;
    leading *p = storage.allocate(1);
    std::uninitialized_construct_using_allocator(p, 17, 4);
    ok = ok && p->alloc == 17 && p->value == 4;
    std::destroy_at(p);
    storage.deallocate(p, 1);
    return ok;
}
static_assert(uses_allocator());

static_assert(sizeof(std::atomic<int> *) != 0);

struct plain_data {
    int a;
    int b;
};

} // namespace

TEST_CASE("alignment and explicit lifetimes") {
    alignas(8) unsigned char buffer[32] = {};
    void *p = buffer + 1;
    std::size_t space = sizeof(buffer) - 1;
    CHECK(std::align(8, 8, p, space) == buffer + 8);
    CHECK(p == buffer + 8 && space == sizeof(buffer) - 8);
    CHECK(std::align(8, 64, p, space) == nullptr);
    CHECK(p == buffer + 8 && space == sizeof(buffer) - 8);

    plain_data *data = std::start_lifetime_as<plain_data>(static_cast<void *>(buffer));
    CHECK(data->a == 0 && data->b == 0);
    const void *constant = buffer;
    CHECK(std::start_lifetime_as<plain_data>(constant)->a == 0);
    int *array = std::start_lifetime_as_array<int>(static_cast<void *>(buffer), 4);
    CHECK(array[3] == 0);
    CHECK(std::start_lifetime_as_array<int>(static_cast<void *>(buffer), 0) == static_cast<void *>(buffer));

    CHECK(addresses());
    CHECK(allocator_members());
    CHECK(default_allocator());
    CHECK(uses_allocator());
}
