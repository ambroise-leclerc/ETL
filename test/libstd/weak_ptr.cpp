// weak_ptr and enable_shared_from_this ([util.smartptr.weak], [util.smartptr.enab])
#include "../libstd_harness/harness.h"

#include <memory>
#include <utility>

namespace {

struct Node : std::enable_shared_from_this<Node> {
    static inline int live = 0;
    int value = 3;
    Node() { ++live; }
    Node(const Node &other) : enable_shared_from_this(other), value(other.value) { ++live; }
    Node &operator=(const Node &) = default;
    ~Node() { --live; }
};
struct Leaf : Node {};

struct Root {
    int root = 7;
};
struct Virtual : virtual Root {};

// NOLINTNEXTLINE(bugprone-incorrect-enable-shared-from-this): an inaccessible base is what is tested
struct Hidden : private std::enable_shared_from_this<Hidden> {
    using enable_shared_from_this::weak_from_this;
};
struct Left : std::enable_shared_from_this<Left> {};
struct Right : std::enable_shared_from_this<Right> {};
struct Both : Left, Right {};

struct Link {
    std::shared_ptr<Link> next;
    std::weak_ptr<Link> previous;
};

} // namespace

TEST_CASE("weak_ptr observes without owning", "[libstd][weak]") {
    std::weak_ptr<int> empty;
    CHECK(empty.expired() && empty.use_count() == 0 && !empty.lock());
    CHECK_THROWS_AS(std::shared_ptr<int>{empty}, std::bad_weak_ptr);
    std::weak_ptr<int> weak;
    {
        auto strong = std::make_shared<int>(4);
        weak = strong;
        std::weak_ptr deduced(strong);
        static_assert(std::is_same_v<decltype(deduced), std::weak_ptr<int>>);
        std::shared_ptr from(deduced);
        CHECK(*from == 4 && weak.use_count() == 2);
        CHECK(*weak.lock() == 4);
        std::weak_ptr<int> copy(weak);
        std::weak_ptr<const int> converted(copy);
        std::weak_ptr<const int> moved(std::move(copy));
        CHECK(copy.use_count() == 0 && moved.use_count() == 2 && converted.lock() == strong);
        converted = weak;
        converted = std::move(moved);
        converted = strong;
        weak = weak;
        weak = std::move(weak); // NOLINT(clang-diagnostic-self-move)
        swap(weak, empty);
        CHECK(weak.expired() && !empty.expired());
        weak.swap(empty);
        CHECK(!weak.owner_before(strong) && !strong.owner_before(weak) && !weak.owner_before(deduced));
        CHECK(!std::owner_less<std::weak_ptr<int>>()(weak, deduced));
    }
    CHECK(weak.expired() && !weak.lock());
    CHECK_THROWS_AS(std::shared_ptr<int>{weak}, std::bad_weak_ptr);
    // Converting an expired pointer to a virtual base must not read the destroyed object
    std::weak_ptr<Virtual> derived;
    {
        auto v = std::make_shared<Virtual>();
        derived = v;
        std::weak_ptr<Root> root(derived);
        CHECK_EQ(root.lock()->root, 7);
    }
    std::weak_ptr<Root> gone(derived);
    CHECK(gone.expired());
    std::weak_ptr<Root> also_gone(std::move(derived));
    CHECK(also_gone.expired() && derived.use_count() == 0);
    gone.reset();
}

TEST_CASE("weak_ptr breaks cycles", "[libstd][weak]") {
    std::weak_ptr<Link> observer;
    {
        auto first = std::make_shared<Link>();
        first->next = std::make_shared<Link>();
        first->next->previous = first;
        observer = first->next;
    }
    CHECK(observer.expired());
}

TEST_CASE("enable_shared_from_this is initialized once", "[libstd][weak]") {
    {
        Node standalone;
        CHECK_THROWS_AS(standalone.shared_from_this(), std::bad_weak_ptr);
        CHECK(standalone.weak_from_this().expired());

        auto made = std::make_shared<Node>();
        CHECK(made->shared_from_this() == made);
        CHECK_EQ(made.use_count(), 1);
        std::shared_ptr<const Node> constant = std::as_const(*made).shared_from_this();
        CHECK(constant == made && std::as_const(*made).weak_from_this().lock() == made);

        // A copy of the object is not owned by the owner of the original
        Node copy(*made);
        CHECK(copy.weak_from_this().expired());
        auto second = std::make_shared<Node>();
        *second = *made;
        CHECK(second->shared_from_this() == second);

        Node *raw = new Node;
        std::shared_ptr<Node> owner(raw);
        std::shared_ptr<Node> intruder(raw, [](Node *) {}); // does not take over weak_this
        CHECK(!owner.owner_before(raw->shared_from_this()) && !raw->shared_from_this().owner_before(owner));

        std::shared_ptr<Node> leaf = std::make_shared<Leaf>();
        CHECK(leaf->shared_from_this() == leaf);
        std::shared_ptr<const Leaf> constant_leaf = std::make_shared<const Leaf>();
        CHECK(constant_leaf->shared_from_this() == constant_leaf);
        std::shared_ptr<Node> from_unique = std::make_unique<Node>();
        CHECK(from_unique->shared_from_this() == from_unique);
        std::shared_ptr<Node> allocated = std::allocate_shared<Node>(std::allocator<Node>());
        CHECK(allocated->shared_from_this() == allocated);

        // An aliasing pointer does not initialize the object it points to
        std::shared_ptr<Node> alias(made, &standalone);
        CHECK(standalone.weak_from_this().expired());

        // Reusing an object whose owners are gone initializes it again
        {
            std::shared_ptr<Node> temporary(&standalone, [](Node *) {});
        }
        std::shared_ptr<Node> again(&standalone, [](Node *) {});
        CHECK(standalone.shared_from_this() == again);

        // Inaccessible or ambiguous bases are ignored
        auto hidden = std::make_shared<Hidden>();
        CHECK(hidden->weak_from_this().expired());
        auto both = std::make_shared<Both>();
        CHECK(static_cast<Left &>(*both).weak_from_this().expired());
    }
    CHECK_EQ(Node::live, 0);
}
