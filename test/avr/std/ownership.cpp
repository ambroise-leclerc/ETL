/// @brief vector and shared ownership on the target: contents, reference counts and destruction
#include "../../libstd_harness/harness.h"

#include <memory>
#include <vector>

static unsigned char alive;

struct Counted {
    unsigned char id;
    explicit Counted(unsigned char value) : id(value) { ++alive; }
    Counted(const Counted &other) : id(other.id) { ++alive; }
    Counted &operator=(const Counted &) = default;
    ~Counted() { --alive; }
};

TEST_CASE("vector") {
    {
        std::vector<Counted> values;
        values.reserve(4);
        for (unsigned char i = 0; i < 4; ++i)
            values.emplace_back(i);
        values.erase(values.begin() + 1);
        values.insert(values.begin(), Counted(9));
        CHECK_EQ(values.size(), 4U);
        CHECK_EQ(values[0].id, 9);
        CHECK_EQ(values[2].id, 2);
        CHECK_EQ(alive, 4);
    }
    CHECK_EQ(alive, 0);
}

TEST_CASE("shared ownership") {
    auto first = std::make_shared<Counted>(static_cast<unsigned char>(5));
    std::weak_ptr<Counted> weak = first;
    {
        const std::shared_ptr<Counted> second = first;
        CHECK_EQ(first.use_count(), 2);
        CHECK_EQ(second->id, 5);
    }
    CHECK_EQ(weak.use_count(), 1);
    first.reset();
    CHECK_EQ(alive, 0);
    CHECK(weak.expired());
    CHECK(weak.lock() == nullptr);
}

TEST_CASE("a vector which grows keeps its elements") {
    {
        std::vector<Counted> values;
        for (unsigned char i = 0; i < 9; ++i)
            values.push_back(Counted(i)); // several reallocations
        CHECK_EQ(values.size(), 9U);
        CHECK(values.capacity() >= 9U);
        unsigned char sum = 0;
        for (const Counted &value : values)
            sum = static_cast<unsigned char>(sum + value.id);
        CHECK_EQ(sum, 36);
        CHECK_EQ(alive, 9);

        std::vector<Counted> copy(values);
        copy.pop_back();
        values = copy;
        CHECK_EQ(values.size(), 8U);
        CHECK_EQ(alive, 16);
        values.clear();
        values.shrink_to_fit();
        CHECK_EQ(values.capacity(), 0U);
        CHECK_EQ(alive, 8);
    }
    CHECK_EQ(alive, 0);
}

namespace {

struct Node : std::enable_shared_from_this<Node> {
    Counted counted{1};
    unsigned char payload = 7;
};

unsigned char deleted;
void countingDelete(Counted *object) {
    ++deleted;
    delete object;
}

} // namespace

TEST_CASE("the forms of shared ownership") {
    {
        // A custom deleter runs once, when the last owner goes
        std::shared_ptr<Counted> owner(new Counted(3), countingDelete);
        std::shared_ptr<Counted> other = owner;
        owner.reset();
        CHECK_EQ(deleted, 0);
        other.reset();
        CHECK_EQ(deleted, 1);
        CHECK_EQ(alive, 0);

        // An aliasing pointer shares the ownership of the whole object
        auto node = std::make_shared<Node>();
        std::shared_ptr<unsigned char> payload(node, &node->payload);
        CHECK_EQ(node.use_count(), 2);
        CHECK(!payload.owner_before(node) && !node.owner_before(payload));
        std::shared_ptr<Node> self = node->shared_from_this();
        CHECK(self == node);
        CHECK_EQ(node.use_count(), 3);
        std::weak_ptr<Node> weak = node->weak_from_this();
        node.reset();
        self.reset();
        CHECK_EQ(*payload, 7);
        CHECK_EQ(alive, 1); // kept alive by the alias alone
        CHECK(!weak.expired());
        payload.reset();
        CHECK(weak.expired());
        CHECK_EQ(alive, 0);

        // unique_ptr gives its object, and its deleter, to a shared_ptr
        std::unique_ptr<Counted> unique = std::make_unique<Counted>(static_cast<unsigned char>(4));
        std::shared_ptr<const Counted> fromUnique = std::move(unique);
        CHECK(unique == nullptr);
        CHECK_EQ(fromUnique->id, 4);
        CHECK_EQ(std::const_pointer_cast<Counted>(fromUnique).use_count(), 2);
    }
    CHECK_EQ(alive, 0);
}

// The failures, where the program can throw: the containers and the control blocks are left as they were
#if defined(ETL_SIM_EXCEPTIONS) || (defined(__cpp_exceptions) && !defined(__AVR__))
#include <new>
#include <stdexcept>

namespace {

bool throwing; // the third copy from now on throws
unsigned char copies;
struct Fragile {
    Counted counted;
    explicit Fragile(unsigned char id) : counted(id) {}
    Fragile(const Fragile &other) : counted(other.counted) {
        if (throwing && ++copies == 3)
            throw std::runtime_error("copy");
    }
    Fragile &operator=(const Fragile &) = default;
};

} // namespace

TEST_CASE("a failed growth leaves the vector unchanged") {
    {
        std::vector<Fragile> values;
        values.reserve(4);
        for (unsigned char i = 0; i < 4; ++i)
            values.emplace_back(i);
        CHECK_EQ(values.capacity(), 4U);
        CHECK_EQ(alive, 4);
        throwing = true;
        copies = 0;
        bool caught = false;
        try {
            values.emplace_back(static_cast<unsigned char>(9)); // reallocates: its elements are copied, and one throws
        } catch (const std::runtime_error &error) { caught = error.what()[0] == 'c'; }
        throwing = false;
        CHECK(caught);
        CHECK_EQ(values.size(), 4U);
        CHECK_EQ(values.capacity(), 4U);
        CHECK_EQ(values[3].counted.id, 3);
        CHECK_EQ(alive, 4);
    }
    CHECK_EQ(alive, 0);
}

TEST_CASE("the errors of vector and of shared ownership") {
    std::vector<unsigned char> bytes(3);
    CHECK_THROWS_AS(bytes.at(3), std::out_of_range);
    CHECK_THROWS_AS(bytes.reserve(bytes.max_size() + 1), std::length_error);
    CHECK_THROWS_AS(bytes.reserve(bytes.max_size()), std::bad_alloc); // more than the device has
    CHECK_EQ(bytes.size(), 3U);
    CHECK_EQ(bytes.capacity(), 3U);

    std::weak_ptr<Counted> expired;
    {
        const auto object = std::make_shared<Counted>(static_cast<unsigned char>(2));
        expired = object;
    }
    CHECK_THROWS_AS(std::shared_ptr<Counted>(expired), std::bad_weak_ptr);
    Node unowned;
    CHECK_THROWS_AS(unowned.shared_from_this(), std::bad_weak_ptr);
    CHECK(unowned.weak_from_this().expired());

    // An object which cannot be allocated leaves nothing behind
    struct Huge {
        unsigned char bytes[4096];
    };
    CHECK_THROWS_AS(std::make_shared<Huge>(), std::bad_alloc);
    CHECK_EQ(alive, 1); // unowned
}
#endif
