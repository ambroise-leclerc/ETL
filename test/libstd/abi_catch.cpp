/// @brief Exceptions of class types. The host runs it against its own C++ ABI, which checks the expectations; the AVR
/// target runs it against the ETLStd one.
#include "../libstd_harness/harness.h"
#include "abi_fixtures.h"

#include <stdexcept>
#include <typeinfo>

namespace {

unsigned char order;
unsigned char trace[4];
struct Step {
    unsigned char number;
    // Only the first case looks at the trace: the later ones overflow it
    ~Step() {
        if (order < sizeof(trace)) {
            trace[order++] = number;
        }
    }
};

unsigned char alive;
unsigned char copies;
struct Tracked {
    int value;
    explicit Tracked(int v) : value(v) { ++alive; }
    Tracked(const Tracked &other) : value(other.value) {
        ++alive;
        ++copies;
    }
    ~Tracked() { --alive; }
};

struct Left {
    int left = 1;
};
struct Right {
    int right = 2;
};
struct Both : Left, Right {};
struct Top {
    int top = 3;
};
struct West : virtual Top {};
struct East : virtual Top {};
struct Diamond : West, East {};
struct First : Top {};
struct Second : Top {};
struct Twice : First, Second {};
struct Secret : private Left {};

template <typename Thrown, typename Handler> bool taken() {
    try {
        throw Thrown();
    } catch (const Handler &) { return true; } catch (...) {
        return false;
    }
}

[[gnu::noinline]] void thrower(int value) {
    Step inner{1};
    if (*opaque(&value) != 0) {
        throw Tracked(value);
    }
}

[[gnu::noinline]] void middle() {
    Step outer{2};
    thrower(42);
}

} // namespace

TEST_CASE("unwinding destroys the locals, from the innermost") {
    order = 0;
    int caught = 0;
    try {
        middle();
    } catch (const Tracked &error) {
        caught = error.value;
        CHECK_EQ(alive, 1);
    }
    CHECK_EQ(caught, 42);
    CHECK_EQ(order, 2);
    CHECK_EQ(trace[0], 1);
    CHECK_EQ(trace[1], 2);
    CHECK_EQ(alive, 0);
}

TEST_CASE("catch by value copies the exception object") {
    copies = 0;
    try {
        thrower(7);
    } catch (Tracked error) {
        CHECK_EQ(error.value, 7);
        CHECK_EQ(alive, 2);
    }
    CHECK_EQ(copies, 1);
    CHECK_EQ(alive, 0);
}

TEST_CASE("base class handlers") {
    int right = 0;
    try {
        throw Both();
    } catch (const Right &error) { right = error.right; }
    CHECK_EQ(right, 2);
    int top = 0;
    try {
        throw Diamond();
    } catch (const Top &error) { top = error.top; }
    CHECK_EQ(top, 3);
    CHECK((taken<Diamond, East>()));
    CHECK((!taken<Twice, Top>()));
    CHECK((taken<Twice, Second>()));
    CHECK((!taken<Secret, Left>()));
    CHECK((!taken<Left, Both>()));
}

TEST_CASE("rethrow and nested handlers") {
    unsigned char caught = 0;
    try {
        try {
            thrower(5);
        } catch (const Tracked &) {
            try {
                throw 1;
            } catch (int) { ++caught; }
            ++caught;
            throw;
        }
    } catch (const Tracked &error) { caught += error.value; }
    CHECK_EQ(caught, 7);
    CHECK_EQ(alive, 0);
    // A handler left by another exception destroys its own
    try {
        try {
            thrower(1);
        } catch (const Tracked &) { throw 2; }
    } catch (int value) {
        CHECK_EQ(value, 2);
        CHECK_EQ(alive, 0);
    }
}

TEST_CASE("a local static whose initialization throws is initialized again") {
    static unsigned char attempts;
    struct Once {
        static int value() {
            static const int result = (++attempts == 1 ? throw 1 : 9);
            return result;
        }
    };
    bool failed = false;
    try {
        Once::value();
    } catch (int) { failed = true; }
    CHECK(failed);
    CHECK_EQ(Once::value(), 9);
    CHECK_EQ(attempts, 2);
}

TEST_CASE("exceptions of the language") {
    struct Base {
        virtual ~Base() = default;
    };
    struct Derived : Base {};
    Base base;
    bool failed_cast = false;
    try {
        static_cast<void>(dynamic_cast<Derived &>(*opaque(&base)));
    } catch (const std::bad_cast &) { failed_cast = true; }
    CHECK(failed_cast);
    bool null_typeid = false;
    try {
        static_cast<void>(typeid(*opaque<Base>(nullptr)).name());
    } catch (const std::bad_typeid &) { null_typeid = true; }
    CHECK(null_typeid);
    bool standard = false;
    try {
        throw std::out_of_range("range");
    } catch (const std::logic_error &error) { standard = error.what()[0] == 'r'; }
    CHECK(standard);
}
