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
