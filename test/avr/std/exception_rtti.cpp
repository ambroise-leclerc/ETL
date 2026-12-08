/// @brief Full profile: exceptions with unwinding, and RTTI
#include "../../libstd_harness/harness.h"

#include <exception>
#include <stdexcept>
#include <typeinfo>

static unsigned char destroyed;

struct Guard {
    ~Guard() { ++destroyed; }
};

struct Shape {
    virtual ~Shape() = default;
};
struct Triangle : Shape {};
struct Square : Shape {};

[[gnu::noinline]] static void fail(volatile int &input) {
    const Guard guard;
    if (input != 0)
        throw std::out_of_range("range");
}

TEST_CASE("exceptions unwind the stack") {
    volatile int input = 1;
    bool caught = false;
    try {
        fail(input);
    } catch (const std::logic_error &error) { caught = error.what()[0] == 'r'; }
    CHECK(caught);
    CHECK_EQ(destroyed, 1);
    CHECK_EQ(std::uncaught_exceptions(), 0);
}

TEST_CASE("rethrow") {
    volatile int input = 1;
    unsigned char caught = 0;
    destroyed = 0;
    try {
        try {
            fail(input);
        } catch (const std::out_of_range &) {
            ++caught;
            throw;
        }
    } catch (const std::exception &) { ++caught; }
    CHECK_EQ(caught, 2);
    CHECK_EQ(destroyed, 1);
}

TEST_CASE("RTTI") {
    Triangle triangle;
    Shape *volatile shape = &triangle;
    CHECK(dynamic_cast<Triangle *>(static_cast<Shape *>(shape)) == &triangle);
    CHECK(dynamic_cast<Square *>(static_cast<Shape *>(shape)) == nullptr);
    CHECK(typeid(*shape) == typeid(Triangle));
}
