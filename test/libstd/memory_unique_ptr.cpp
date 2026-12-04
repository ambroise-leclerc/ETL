// default_delete and unique_ptr ([unique.ptr])
#include "../libstd_harness/harness.h"

#include <compare>
#include <memory>
#include <type_traits>
#include <utility>

namespace {

struct base {
    virtual constexpr ~base() {}
};
struct derived : base {
    constexpr ~derived() override {} // defined here: GCC 13 rejects the implicit one in constant expressions
};
struct counting_deleter {
    int *count = nullptr;
    constexpr void operator()(int *p) {
        ++*count;
        delete p;
    }
};
struct handle_deleter {
    struct pointer {
        int value = 0;
        constexpr pointer() = default;
        constexpr pointer(std::nullptr_t) {}
        constexpr explicit pointer(int v) : value(v) {}
        friend constexpr bool operator==(pointer, pointer) = default;
    };
    void operator()(pointer) const {}
};
struct immovable_deleter {
    immovable_deleter() = default;
    immovable_deleter(immovable_deleter &&) = delete;
    void operator()(int *) const {}
};

using std::unique_ptr;

// void and incomplete element types
struct incomplete;
struct ignoring_deleter {
    void operator()(void *) const {}
};
static_assert(std::is_move_constructible_v<unique_ptr<void, ignoring_deleter>>);
static_assert(sizeof(unique_ptr<void, ignoring_deleter>) == sizeof(void *));
static_assert(sizeof(unique_ptr<incomplete, ignoring_deleter> *) != 0);

static_assert(sizeof(unique_ptr<int>) == sizeof(int *) && sizeof(unique_ptr<int[]>) == sizeof(int *));
static_assert(!std::is_copy_constructible_v<unique_ptr<int>> && std::is_nothrow_move_constructible_v<unique_ptr<int>>);
static_assert(!std::is_convertible_v<int *, unique_ptr<int>>);
static_assert(std::is_constructible_v<unique_ptr<base>, unique_ptr<derived>>);
static_assert(!std::is_constructible_v<unique_ptr<derived>, unique_ptr<base>>);
static_assert(!std::is_constructible_v<unique_ptr<base>, unique_ptr<derived[]>>);
static_assert(!std::is_constructible_v<unique_ptr<base[]>, derived *>);
static_assert(!std::is_constructible_v<unique_ptr<base[]>, unique_ptr<derived[]>>);
static_assert(std::is_constructible_v<unique_ptr<const int[]>, unique_ptr<int[]>>);
static_assert(std::is_constructible_v<unique_ptr<const int[]>, int *>);
static_assert(!std::is_default_constructible_v<unique_ptr<int, void (*)(int *)>>);
static_assert(std::is_constructible_v<unique_ptr<int, void (*)(int *)>, int *, void (*)(int *)>);
static_assert(std::is_constructible_v<unique_ptr<int, counting_deleter &>, int *, counting_deleter &>);
static_assert(!std::is_constructible_v<unique_ptr<int, counting_deleter &>, int *, counting_deleter>);
static_assert(!std::is_constructible_v<unique_ptr<int, const counting_deleter &>, int *, counting_deleter>);
static_assert(!std::is_move_constructible_v<unique_ptr<int, immovable_deleter>>);
static_assert(std::is_same_v<unique_ptr<int, handle_deleter>::pointer, handle_deleter::pointer>);
static_assert(std::is_same_v<decltype(*std::declval<unique_ptr<int> &>()), int &>);
static_assert(std::is_same_v<decltype(std::declval<unique_ptr<int[]> &>()[0]), int &>);
static_assert(std::is_constructible_v<std::default_delete<base>, std::default_delete<derived>>);
static_assert(!std::is_constructible_v<std::default_delete<base[]>, std::default_delete<derived[]>>);
static_assert(!std::is_invocable_v<std::default_delete<base[]>, derived *>);

constexpr bool scalar() {
    auto a = std::make_unique<int>(1);
    *a = 2;
    unique_ptr<int> b(std::move(a));
    bool ok = !a && b && *b == 2 && a == nullptr && nullptr != b && b.get() != nullptr;
    a = std::move(b);
    ok = ok && !b && *a == 2;
    a.reset(new int(3));
    ok = ok && *a == 3;
    int *raw = a.release();
    ok = ok && !a && *raw == 3;
    b.reset(raw);
    swap(a, b);
    ok = ok && *a == 3 && !b;
    a = nullptr;
    unique_ptr<base> poly = std::make_unique<derived>();
    poly = std::make_unique<derived>();
    unique_ptr<base> empty(nullptr);
    return ok && !a && poly && !empty;
}
static_assert(scalar());

constexpr bool arrays() {
    auto a = std::make_unique<int[]>(3);
    a[1] = 4;
    bool ok = a[0] == 0 && a[1] == 4;
    unique_ptr<const int[]> c(std::move(a));
    ok = ok && c[1] == 4;
    c.reset(new int[2]{5, 6});
    ok = ok && c[1] == 6;
    c.reset(nullptr);
    c.reset();
    unique_ptr<int[]> other(new int[1]{7});
    c = std::move(other);
    return ok && c[0] == 7 && !other;
}
static_assert(arrays());

constexpr bool deleters() {
    int count = 0;
    counting_deleter shared{&count};
    {
        unique_ptr<int, counting_deleter> a(new int(1), counting_deleter{&count});
        unique_ptr<int, counting_deleter &> b(new int(2), shared);
        unique_ptr<int, counting_deleter> c(std::move(b));
        a = std::move(c);
        if (count != 1)
            return false;
    }
    { unique_ptr<int[], counting_deleter> d(nullptr, shared); }
    unique_ptr<int, handle_deleter> h(handle_deleter::pointer(1));
    return count == 2 && h && h.get().value == 1 && h.release().value == 1 && !h;
}
static_assert(deleters());

} // namespace

TEST_CASE("unique_ptr of void") {
    int object = 0;
    unique_ptr<void, ignoring_deleter> erased(&object);
    CHECK(erased.get() == &object);
    erased.reset();
    CHECK(!erased);
}

TEST_CASE("unique_ptr comparisons and hash") {
    int values[2] = {};
    struct keep {
        void operator()(int *) const {}
    };
    const unique_ptr<int, keep> first(values);
    const unique_ptr<int, keep> second(values + 1);
    const unique_ptr<int, keep> none;
    CHECK(first == first && first != second);
    CHECK(first < second && second > first && first <= second && second >= first);
    CHECK((first <=> second) < 0);
    CHECK(none == nullptr && nullptr == none && first != nullptr);
    CHECK(!(none < nullptr) && none <= nullptr && none >= nullptr && nullptr <= none && nullptr >= none);
    CHECK(nullptr < first || first < nullptr);
    CHECK(first > nullptr || nullptr > first);
    CHECK((none <=> nullptr) == 0);
    CHECK((std::hash<unique_ptr<int, keep>>()(first) == std::hash<int *>()(values)));
    static_assert(!std::is_default_constructible_v<std::hash<unique_ptr<int, handle_deleter>>>);
    CHECK(scalar());
    CHECK(arrays());
    CHECK(deleters());
}
