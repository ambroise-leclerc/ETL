// Algorithms on uninitialized storage, with their rollback ([specialized.algorithms])
#include "../libstd_harness/harness.h"

#include <iterator>
#include <memory> // placement new comes with it: <new> is not included
#include <type_traits>
#include <utility>

namespace {

int alive = 0;
int constructions = 0;
int throw_at = 0; // the construction that throws, none when 0

void count_construction() {
#if defined(__cpp_exceptions)
    if (++constructions == throw_at)
        throw 1;
#else
    ++constructions;
#endif
    ++alive;
}

struct tracked {
    int value;
    tracked() : value(7) { count_construction(); }
    tracked(int v) : value(v) { count_construction(); }
    tracked(const tracked &o) : value(o.value) { count_construction(); }
    // NOLINTNEXTLINE(performance-noexcept-move-constructor,bugprone-exception-escape): the rollback under test
    tracked(tracked &&o) : value(o.value) {
        count_construction();
        o.value = -1;
    }
    ~tracked() { --alive; }
};
struct move_only {
    int value = 0;
    move_only() = default;
    move_only(move_only &&o) noexcept : value(o.value) { o.value = -1; }
};
struct empty {};

template <typename T> struct buffer {
    alignas(T) unsigned char bytes[4 * sizeof(T)];
    T *data() { return reinterpret_cast<T *>(bytes); }
};

void reset(int failing = 0) {
    alive = 0;
    constructions = 0;
    throw_at = failing;
}

// Each algorithm, over four elements of raw storage
template <typename Run> void succeeds(Run run, int expected) {
    reset();
    buffer<tracked> storage;
    tracked *first = storage.data();
    run(first);
    CHECK_EQ(constructions, expected);
    CHECK_EQ(alive, expected);
    std::destroy(first, first + expected);
    CHECK_EQ(alive, 0);
}

#if defined(__cpp_exceptions)
template <typename Run> void rolls_back(Run run) {
    for (int failing = 1; failing <= 3; ++failing) {
        reset(failing);
        buffer<tracked> storage;
        bool thrown = false;
        try {
            run(storage.data());
        } catch (int) { thrown = true; }
        CHECK(thrown);
        CHECK_EQ(alive, 0);
    }
}
#endif

int sources_alive = 0;

template <typename Check> void each_algorithm(Check check) {
    reset();
    tracked source[3] = {1, 2, 3};
    sources_alive = 3;
    check([](tracked *p) { std::uninitialized_default_construct(p, p + 3); });
    check([](tracked *p) { CHECK(std::uninitialized_default_construct_n(p, 3) == p + 3); });
    check([](tracked *p) { std::uninitialized_value_construct(p, p + 3); });
    check([](tracked *p) { CHECK(std::uninitialized_value_construct_n(p, 3) == p + 3); });
    check([&](tracked *p) { CHECK(std::uninitialized_copy(source, source + 3, p) == p + 3); });
    check([&](tracked *p) { CHECK(std::uninitialized_copy_n(source, 3, p) == p + 3); });
    check([&](tracked *p) { CHECK(std::uninitialized_move(source, source + 3, p) == p + 3); });
    check([&](tracked *p) {
        auto result = std::uninitialized_move_n(source, 3, p);
        CHECK(result.first == source + 3 && result.second == p + 3);
    });
    check([&](tracked *p) { std::uninitialized_fill(p, p + 3, source[0]); });
    check([&](tracked *p) { CHECK(std::uninitialized_fill_n(p, 3, source[0]) == p + 3); });
}

} // namespace

TEST_CASE("uninitialized algorithms construct the whole range") {
    each_algorithm([](auto run) {
        // The source objects stay alive next to the constructed ones
        constructions = 0;
        buffer<tracked> storage;
        tracked *first = storage.data();
        const int before = alive;
        run(first);
        CHECK_EQ(constructions, 3);
        CHECK_EQ(alive, before + 3);
        std::destroy_n(first, 3);
        CHECK_EQ(alive, before);
    });
    succeeds([](tracked *p) { std::uninitialized_fill_n(p, 2, 5); }, 2);
    succeeds([](tracked *p) { std::uninitialized_fill_n(p, 0, 5); }, 0);
}

#if defined(__cpp_exceptions)
TEST_CASE("a throwing construction destroys the elements already built") {
    each_algorithm([](auto run) {
        for (int failing = 1; failing <= 3; ++failing) {
            constructions = 0;
            throw_at = failing;
            buffer<tracked> storage;
            const int before = alive;
            bool thrown = false;
            try {
                run(storage.data());
            } catch (int) { thrown = true; }
            throw_at = 0;
            CHECK(thrown);
            CHECK_EQ(alive, before);
        }
    });
    rolls_back([](tracked *p) { std::uninitialized_value_construct_n(p, 4); });
}
#endif

TEST_CASE("trivial, move-only and empty elements; arrays are destroyed element-wise") {
    buffer<int> numbers;
    std::uninitialized_value_construct_n(numbers.data(), 4);
    CHECK_EQ(numbers.data()[3], 0);
    std::uninitialized_default_construct_n(numbers.data(), 4);
    std::uninitialized_fill_n(numbers.data(), 4, 9);
    CHECK_EQ(numbers.data()[2], 9);

    move_only source[2];
    source[1].value = 4;
    buffer<move_only> moved;
    std::uninitialized_move(source, source + 2, moved.data());
    CHECK_EQ(moved.data()[1].value, 4);
    CHECK_EQ(source[1].value, -1);
    std::destroy(moved.data(), moved.data() + 2);

    buffer<empty> nothing;
    std::uninitialized_value_construct(nothing.data(), nothing.data() + 4);
    std::destroy(nothing.data(), nothing.data() + 4);

    reset();
    buffer<tracked[2]> arrays;
    tracked(*array)[2] = arrays.data();
    ::new (static_cast<void *>(&(*array)[0])) tracked(1);
    ::new (static_cast<void *>(&(*array)[1])) tracked(2);
    std::destroy_at(array);
    CHECK_EQ(alive, 0);
}

#if defined(__cpp_exceptions)
namespace {
/// Input iterator whose increment throws once it has reached the second element
struct failing_increment {
    const tracked *current;
    const tracked *origin;
    const tracked &operator*() const { return *current; }
    failing_increment &operator++() {
        if (current != origin)
            throw 1;
        ++current;
        return *this;
    }
    bool operator!=(const failing_increment &other) const { return current != other.current; }
};
} // namespace

TEST_CASE("a throwing input increment destroys the elements already built, the last one included") {
    const tracked source[3]{};
    const int before = alive;
    constructions = 0;
    buffer<tracked> storage;
    bool thrown = false;
    try {
        std::uninitialized_copy(failing_increment{source, source}, failing_increment{source + 3, source}, storage.data());
    } catch (int) { thrown = true; }
    CHECK(thrown);
    CHECK_EQ(alive, before);
}
#endif

namespace {
/// Forward iterator without a pointer alias; its copies throw once the budget is spent
struct fragile_iterator {
    using value_type = tracked;
    using reference = tracked &;
    using difference_type = int;
    using iterator_category = std::forward_iterator_tag;
    static inline int copies_left = -1; // unlimited when negative
    tracked *current;

    explicit fragile_iterator(tracked *p) : current(p) {}
    fragile_iterator(const fragile_iterator &other) : current(other.current) { spend(); }
    fragile_iterator &operator=(const fragile_iterator &) = default;
    static void spend() {
#if defined(__cpp_exceptions)
        if (copies_left == 0)
            throw 2;
#endif
        if (copies_left > 0)
            --copies_left;
    }
    tracked &operator*() const { return *current; }
    fragile_iterator &operator++() {
        ++current;
        return *this;
    }
    bool operator!=(const fragile_iterator &other) const { return current != other.current; }
};
static_assert(std::is_same_v<std::iterator_traits<fragile_iterator>::pointer, void>);
static_assert(std::is_same_v<std::iterator_traits<int *>::pointer, int *>);
} // namespace

TEST_CASE("a destination iterator needs no pointer alias") {
    reset();
    buffer<tracked> storage;
    fragile_iterator::copies_left = -1;
    CHECK(std::uninitialized_value_construct_n(fragile_iterator(storage.data()), 2).current == storage.data() + 2);
    CHECK_EQ(alive, 2);
    std::destroy_n(storage.data(), 2);
}

#if defined(__cpp_exceptions)
TEST_CASE("a throwing iterator copy leaves no element, during the rollback and when returning") {
    // Each possible failing copy, with and without a construction that throws as well
    for (int failing = 0; failing <= 3; ++failing) {
        for (int budget = 0; budget < 8; ++budget) {
            reset(failing);
            buffer<tracked> storage;
            fragile_iterator first(storage.data());
            fragile_iterator::copies_left = budget;
            bool thrown = false;
            try {
                static_cast<void>(std::uninitialized_value_construct_n(first, 3));
            } catch (int) { thrown = true; }
            fragile_iterator::copies_left = -1;
            throw_at = 0;
            if (!thrown)
                std::destroy_n(storage.data(), 3);
            CHECK_EQ(alive, 0);
        }
    }
}

namespace {
/// Input iterator whose copy throws once armed
struct fragile_source {
    const tracked *current;
    static inline bool armed = false;
    explicit fragile_source(const tracked *p) : current(p) {}
    fragile_source(const fragile_source &other) : current(other.current) {
        if (armed)
            throw 2;
    }
    const tracked &operator*() const { return *current; }
    fragile_source &operator++() {
        ++current;
        return *this;
    }
};
} // namespace

TEST_CASE("uninitialized_move_n destroys its elements when the returned pair cannot be built") {
    reset();
    const tracked source[3]{};
    const int before = alive;
    buffer<tracked> storage;
    fragile_source first(source);
    fragile_source::armed = true; // the first copy is the one into the pair
    bool thrown = false;
    try {
        static_cast<void>(std::uninitialized_move_n(first, 0, storage.data()));
    } catch (int) { thrown = true; }
    fragile_source::armed = false;
    CHECK(thrown);
    CHECK_EQ(alive, before);
}
#endif

TEST_CASE("construct_at value-initializes an array and returns it") {
    int values[3]{1, 2, 3};
    int(*constructed)[3] = std::construct_at(&values);
    CHECK(constructed == &values);
    CHECK_EQ(values[2], 0);
}
