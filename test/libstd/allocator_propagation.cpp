// Allocator propagation on copy, move, swap and reallocation, and fancy pointers, for the allocating classes
#include "../libstd_harness/harness.h"

#include "ownership_fixtures.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

using fixtures::allocations;
using fixtures::Allocator;
using fixtures::fuse;
using fixtures::Item;
using fixtures::live;

namespace {

template <bool Propagate> void propagation() {
    using alloc = Allocator<Item, Propagate>;
    using vec = std::vector<Item, alloc>;
    {
        vec a({1, 2, 3}, alloc(1));
        vec b({4, 5}, alloc(2));
        vec copy(a); // NOLINT(performance-unnecessary-copy-initialization): the copy is what is checked
        CHECK_EQ(copy.get_allocator().id, 1);
        vec extended(a, alloc(7));
        CHECK_EQ(extended.get_allocator().id, 7);
        b = a;
        CHECK_EQ(b.get_allocator().id, Propagate ? 1 : 2);
        CHECK(b == a);
        vec c({9}, alloc(3));
        c = std::move(b);
        CHECK_EQ(c.get_allocator().id, Propagate ? 1 : 3);
        CHECK(c == a);
        vec moved(std::move(c));
        CHECK_EQ(moved.get_allocator().id, Propagate ? 1 : 3);
        vec other(std::move(moved), alloc(4));
        CHECK_EQ(other.get_allocator().id, 4);
        CHECK(other == a);
        if constexpr (Propagate) {
            vec d({8}, alloc(5));
            swap(d, a);
            CHECK_EQ(a.get_allocator().id, 5);
            CHECK_EQ(d.get_allocator().id, 1);
            CHECK_EQ(d.size(), 3U);
        }
        for (int i = 0; i < 20; ++i)
            other.push_back(i);
        CHECK_EQ(other.get_allocator().id, 4);
    }
    CHECK_EQ(allocations, 0);
    CHECK_EQ(live, 0);
}

// A failure of an element or of an allocation during an assignment loses nothing
template <bool Propagate, typename Operation> void fail_assignment(Operation operation) {
    using alloc = Allocator<Item, Propagate>;
    using vec = std::vector<Item, alloc>;
    for (int n = 0;; ++n) {
        bool failed = false;
        {
            vec source({1, 2, 3, 4}, alloc(1));
            vec target({5}, alloc(2));
            fuse = n;
            try {
                operation(target, source);
            } catch (const fixtures::failure &) { failed = true; }
            fuse = -1;
        }
        CHECK_EQ(allocations, 0);
        CHECK_EQ(live, 0);
        if (!failed)
            break;
    }
}

} // namespace

TEST_CASE("allocator propagation of vector", "[libstd][allocator]") {
    propagation<true>();
    propagation<false>();
}

TEST_CASE("allocator failures during assignment", "[libstd][allocator]") {
    auto copy = [](auto &to, auto &from) { to = from; };
    auto move = [](auto &to, auto &from) { to = std::move(from); };
    fail_assignment<true>(copy);
    fail_assignment<false>(copy);
    fail_assignment<true>(move);
    fail_assignment<false>(move);
}

TEST_CASE("allocator with a fancy pointer", "[libstd][allocator]") {
    {
        std::vector<int, fixtures::FancyAllocator<int>> v{1, 2, 3};
        static_assert(std::is_same_v<decltype(v)::pointer, fixtures::Fancy<int>>);
        v.insert(v.begin(), 0);
        v.erase(v.begin() + 1);
        auto w = v;
        auto x = std::move(w);
        x.swap(v);
        CHECK(x == v && v.size() == 3 && *v.data() == 0 && v[2] == 3);
        auto one = std::allocate_shared<int>(fixtures::FancyAllocator<int>(), 4);
        auto many = std::allocate_shared<int[]>(fixtures::FancyAllocator<int>(), 3, 5);
        std::shared_ptr<int> owned(new int(6), std::default_delete<int>(), fixtures::FancyAllocator<int>());
        CHECK(*one == 4 && many[2] == 5 && *owned == 6);
    }
    CHECK_EQ(allocations, 0);
}
