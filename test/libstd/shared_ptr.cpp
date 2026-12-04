// shared_ptr: ownership, creation functions, casts, deleters and failures ([util.smartptr.shared])
#include "../libstd_harness/harness.h"

#include "ownership_fixtures.h"

#include <memory>
#include <setjmp.h>
#include <stdint.h>
#include <utility>

using fixtures::allocations;
using fixtures::Allocator;
using fixtures::fuse;
using fixtures::Item;
using fixtures::live;

namespace {

struct Base {
    int base = 1;
    virtual ~Base() = default;
};
struct Derived : Base {
    int derived = 2;
    static inline int destroyed = 0;
    ~Derived() override { ++destroyed; }
};
struct Other : Base {};
// Without a virtual destructor: shared_ptr remembers the type it was given
struct Plain {
    static inline int destroyed = 0;
};
struct Sub : Plain {
    ~Sub() { ++destroyed; }
};

struct Deleter {
    int *calls;
    void operator()(Item *p) const {
        ++*calls;
        delete p;
    }
    void operator()(decltype(nullptr)) const { ++*calls; }
};

// Order of destruction of the elements of an array
int order[8];
int destroyed = 0;
struct Ordered {
    static inline int next = 0;
    int id = next++;
    ~Ordered() { order[destroyed++] = id; }
};

struct alignas(32) Aligned {
    char c = 'a';
};

template <typename T, typename... A>
concept constructible = std::is_constructible_v<std::shared_ptr<T>, A...>;
static_assert(constructible<Base, Derived *> && !constructible<Derived, Base *>);
static_assert(!constructible<Base[], Derived *>);
static_assert(constructible<const int[], std::shared_ptr<int[3]>> && !constructible<int[], std::shared_ptr<int>>);
static_assert(!std::is_convertible_v<int *, std::shared_ptr<int>>);
static_assert(!std::is_convertible_v<std::weak_ptr<int>, std::shared_ptr<int>>);
static_assert(std::is_convertible_v<std::unique_ptr<int>, std::shared_ptr<int>>);
static_assert(!std::is_convertible_v<std::shared_ptr<int>, bool>);
static_assert(std::is_same_v<std::shared_ptr<int[4]>::element_type, int>);

// Runs operation with its n-th step failing, for every n: nothing may stay allocated nor alive
template <typename Operation> void fail_everywhere(Operation operation) {
    for (int n = 0;; ++n) {
        bool failed = false;
        fuse = n;
        try {
            operation();
        } catch (const fixtures::failure &) { failed = true; }
        fuse = -1;
        CHECK_EQ(live, 0);
        CHECK_EQ(allocations, 0);
        if (!failed)
            break;
    }
}

jmp_buf terminated;
void on_terminate() { longjmp(terminated, 1); }

constexpr bool unique_creation() {
    auto one = std::make_unique<int>(2);
    auto many = std::make_unique<int[]>(2);
    auto raw = std::make_unique_for_overwrite<int>();
    auto raws = std::make_unique_for_overwrite<int[]>(2);
    *raw = *one;
    raws[1] = 1;
    many[1] = 3;
    return *raw == 2 && raws[1] == 1 && many[1] == 3;
}
static_assert(unique_creation());
template <typename T>
concept creatable = requires { std::make_unique<T>(); } || requires { std::make_unique_for_overwrite<T>(); };
static_assert(creatable<int> && creatable<Base> && !creatable<int[2]>);

} // namespace

TEST_CASE("shared_ptr reset with a deleter and an allocator", "[libstd][shared]") {
    int calls = 0;
    {
        std::shared_ptr<Item> p;
        p.reset(new Item(1), Deleter{&calls}, Allocator<Item, false>(3));
        CHECK(p->value == 1 && (*p).value == 1 && p.get() != nullptr && static_cast<bool>(p));
        CHECK_EQ(allocations, 1);
        std::weak_ptr<Item> weak = p;
        p.reset();
        // The control block outlives the object while it is observed
        CHECK(calls == 1 && allocations == 1);
        weak.reset();
        CHECK_EQ(allocations, 0);
        std::shared_ptr<Base> base;
        base = std::make_shared<Derived>();
        std::shared_ptr<Base> other;
        other = std::shared_ptr<Derived>(new Derived);
        CHECK(base && other && base != other);
    }
    CHECK_EQ(live, 0);
}

TEST_CASE("shared_ptr counts, converts and moves", "[libstd][shared]") {
    Derived::destroyed = 0;
    Sub::destroyed = 0;
    {
        auto d = std::make_shared<Derived>();
        std::shared_ptr<Base> b = d;
        CHECK_EQ(d.use_count(), 2);
        std::shared_ptr<const void> v = std::move(b);
        CHECK(!b && b.use_count() == 0 && d.use_count() == 2);
        b = d;
        b = std::move(d);
        CHECK(!d);
        CHECK_EQ(b.use_count(), 2);
        b = b;
        b = std::move(b); // NOLINT(clang-diagnostic-self-move)
        CHECK_EQ(b.use_count(), 2);
        std::shared_ptr<int> member(b, &b->base);
        CHECK(*member == 1 && b.use_count() == 3);
        std::shared_ptr<int> taken(std::move(b), member.get());
        CHECK(!b && taken.use_count() == 3);
        std::shared_ptr<int> empty_with_pointer(std::shared_ptr<int>(), member.get());
        CHECK(empty_with_pointer && empty_with_pointer.use_count() == 0);
    }
    CHECK_EQ(Derived::destroyed, 1);
    {
        std::shared_ptr<Plain> p(new Sub);
        p.reset(new Sub);
        CHECK_EQ(Sub::destroyed, 1);
    }
    CHECK_EQ(Sub::destroyed, 2);
}

TEST_CASE("shared_ptr casts, comparisons, owners and hash", "[libstd][shared]") {
    std::shared_ptr<Base> b = std::make_shared<Derived>();
    auto d = std::static_pointer_cast<Derived>(b);
    CHECK(d->derived == 2 && b.use_count() == 2);
    CHECK(std::dynamic_pointer_cast<Derived>(b) == d);
    CHECK(!std::dynamic_pointer_cast<Other>(b));
    std::shared_ptr<const Base> c = b;
    CHECK(std::const_pointer_cast<Base>(c) == b);
    CHECK(static_cast<void *>(std::reinterpret_pointer_cast<char>(b).get()) == b.get());
    auto moved = std::dynamic_pointer_cast<Other>(std::move(b));
    CHECK(!moved && b);
    auto cast = std::static_pointer_cast<Derived>(std::move(b));
    CHECK(cast == d && !b && d.use_count() == 3);

    std::shared_ptr<int> empty;
    auto one = std::make_shared<int>(1);
    CHECK(empty == nullptr && nullptr != one && one > nullptr && empty <= nullptr);
    CHECK(one == one && (one <=> one) == 0 && (empty < one) != (empty > one));
    std::shared_ptr<int> alias(d, one.get());
    CHECK(alias == one && alias.owner_before(one) != one.owner_before(alias));
    CHECK(!alias.owner_before(d) && !d.owner_before(alias));
    const std::owner_less<> less;
    CHECK(!less(alias, d) && !less(d, std::weak_ptr<Derived>(d)));
    CHECK(!std::owner_less<std::shared_ptr<int>>()(alias, alias));
    CHECK_EQ(std::hash<std::shared_ptr<int>>()(one), std::hash<int *>()(one.get()));
    swap(empty, one);
    CHECK(!one && *empty == 1);
}

TEST_CASE("shared_ptr deleters and unique_ptr", "[libstd][shared]") {
    int calls = 0;
    {
        std::shared_ptr<Item> p(new Item(1), Deleter{&calls});
        CHECK(std::get_deleter<Deleter>(p) != nullptr && std::get_deleter<Deleter>(p)->calls == &calls);
        CHECK(std::get_deleter<const Deleter>(p) != nullptr);
        CHECK(std::get_deleter<int>(p) == nullptr);
        CHECK(std::get_deleter<std::default_delete<Item>>(std::shared_ptr<Item>(new Item)) == nullptr);
        std::shared_ptr<Item> null(nullptr, Deleter{&calls});
        CHECK(!null && null.use_count() == 1);
        p.reset(new Item(2), Deleter{&calls});
        CHECK_EQ(calls, 1);
    }
    CHECK_EQ(calls, 3);
    {
        std::unique_ptr<Item, Deleter> u(new Item(3), Deleter{&calls});
        std::shared_ptr<Item> s = std::move(u);
        CHECK(!u && s->value == 3 && std::get_deleter<Deleter>(s) != nullptr);
        std::unique_ptr<Item> none;
        s = std::move(none);
        CHECK(!s && s.use_count() == 0);
        CHECK_EQ(calls, 4);
        Deleter deleter{&calls};
        std::unique_ptr<Item, Deleter &> referenced(new Item(4), deleter);
        std::shared_ptr r = std::move(referenced);
        static_assert(std::is_same_v<decltype(r), std::shared_ptr<Item>>);
        CHECK(std::get_deleter<Deleter>(r) == nullptr);
    }
    CHECK_EQ(calls, 5);
    std::shared_ptr<Item[]> array = std::make_unique<Item[]>(3);
    array.reset();
    CHECK_EQ(live, 0);
}

TEST_CASE("shared_ptr arrays and for_overwrite", "[libstd][shared]") {
    {
        auto a = std::make_shared<int[]>(3);
        auto b = std::make_shared<int[]>(3, 7);
        auto c = std::make_shared<int[2]>(8);
        auto d = std::make_shared<int[2][3]>();
        const int row[2] = {1, 2};
        auto e = std::make_shared<int[][2]>(3, row);
        const int four = 4;
        auto f = std::make_shared<const volatile int[]>(2, four);
        CHECK(a[2] == 0 && b[2] == 7 && c[1] == 8 && d[1][2] == 0 && e[2][1] == 2 && f[1] == 4);
        CHECK(std::allocate_shared<int[]>(std::allocator<int>(), 2)[1] == 0);
        CHECK(std::allocate_shared<int[2]>(std::allocator<int>())[1] == 0);
        CHECK(std::allocate_shared<int[2]>(std::allocator<int>(), 5)[1] == 5);
        CHECK(std::make_shared<int[2]>()[0] == 0);
        auto g = std::make_shared_for_overwrite<int>();
        auto h = std::make_shared_for_overwrite<int[]>(2);
        auto i = std::make_shared_for_overwrite<Item[2]>();
        CHECK_EQ(live, 2);
        *g = 1;
        h[1] = 2;
        CHECK(std::make_shared<Item[]>(0).get() != nullptr);
        auto j = std::allocate_shared_for_overwrite<int>(std::allocator<int>());
        auto k = std::allocate_shared_for_overwrite<int[]>(std::allocator<int>(), 2);
        std::shared_ptr<int[]> raw(new int[2]{1, 2});
        CHECK_EQ(raw[1], 2);
        auto aligned = std::make_shared<Aligned[]>(3);
        auto single = std::make_shared<Aligned>();
        CHECK_EQ(reinterpret_cast<uintptr_t>(aligned.get()) % 32, 0U);
        CHECK_EQ(reinterpret_cast<uintptr_t>(single.get()) % 32, 0U);
        auto unique = std::make_unique_for_overwrite<int>();
        auto uniques = std::make_unique_for_overwrite<int[]>(2);
        *unique = 1;
        uniques[1] = 1;
    }
    CHECK_EQ(live, 0);
    Ordered::next = 0;
    destroyed = 0;
    std::make_shared<Ordered[]>(3);
    CHECK(destroyed == 3 && order[0] == 2 && order[1] == 1 && order[2] == 0);
}

TEST_CASE("shared_ptr rejects array sizes which do not fit", "[libstd][shared]") {
    CHECK_THROWS_AS(std::make_shared<int[]>(static_cast<size_t>(-1)), std::bad_array_new_length);
    CHECK_THROWS_AS(std::make_shared<char[]>(static_cast<size_t>(-1)), std::bad_array_new_length);
    CHECK_THROWS_AS((std::make_shared<int[][4]>(static_cast<size_t>(-1) / 4)), std::bad_array_new_length);
    CHECK_THROWS_AS(std::make_shared_for_overwrite<int[]>(static_cast<size_t>(-1)), std::bad_array_new_length);
}

TEST_CASE("shared_ptr loses nothing when a step fails", "[libstd][shared]") {
    const Allocator<Item, false> alloc(1);
    int calls = 0;
    fail_everywhere([&] { std::allocate_shared<Item>(alloc, 1); });
    fail_everywhere([&] { std::allocate_shared<Item[]>(alloc, 3); });
    fail_everywhere([&] { std::allocate_shared<Item[2][2]>(alloc); });
    fail_everywhere([&] { std::allocate_shared_for_overwrite<Item[]>(alloc, 3); });
    fail_everywhere([&] { std::make_shared<Item>(1); });
    fail_everywhere([&] { std::make_shared<Item[]>(3); });
    // The deleter receives the pointer when the control block cannot be allocated
    fail_everywhere([&] { std::shared_ptr<Item> p(new Item(1), Deleter{&calls}, alloc); });
    CHECK_EQ(calls, 2); // the failure of the allocation, then the success
    // A unique_ptr keeps its object when the conversion fails
    auto unique = std::make_unique<Item>(5);
    std::shared_ptr<Item> shared = std::move(unique);
    CHECK_EQ(shared->value, 5);
}

TEST_CASE("shared_ptr terminates instead of wrapping a reference count", "[libstd][shared]") {
    long count = __LONG_MAX__ - 1;
    CHECK(std::__etl::add_reference(count, false));
    CHECK_EQ(count, __LONG_MAX__);
    const auto previous = std::set_terminate(on_terminate);
    volatile bool reached = false;
    if (setjmp(terminated) == 0)
        static_cast<void>(std::__etl::add_reference(count, false));
    else
        reached = true;
    std::set_terminate(previous);
    CHECK(reached);
    CHECK_EQ(count, __LONG_MAX__);
    long expired = 0;
    CHECK(!std::__etl::add_reference(expired, true));
}

namespace {
struct default_only {
    default_only() = default;
    default_only(const default_only &) = delete;
};
struct copy_only {
    int value;
    explicit copy_only(int v) : value(v) {}
    copy_only(const copy_only &) = default;
};
} // namespace
TEST_CASE("shared array factories require only the construction they perform", "[libstd][shared_ptr]") {
    CHECK(std::make_shared<default_only[]>(3).use_count() == 1);
    CHECK(std::make_shared<default_only[2]>().use_count() == 1);
    CHECK(std::make_shared<copy_only[]>(3, copy_only(7))[2].value == 7);
    CHECK(std::make_shared<copy_only[2]>(copy_only(5))[1].value == 5);
}
