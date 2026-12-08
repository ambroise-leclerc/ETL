/// @brief std::exception_ptr, nested exceptions and std::uncaught_exceptions. Run on the host and on the AVR target,
/// as abi_catch.cpp.
#include "../libstd_harness/harness.h"

#include <exception>
#include <stdexcept>

namespace {

unsigned char alive;
struct Tracked {
    int value;
    explicit Tracked(int v) : value(v) { ++alive; }
    Tracked(const Tracked &other) : value(other.value) { ++alive; }
    ~Tracked() { --alive; }
};

int in_destructor[2];
struct Observer {
    int index;
    ~Observer() { in_destructor[index] = std::uncaught_exceptions(); }
};

} // namespace

TEST_CASE("an exception_ptr keeps the exception alive") {
    CHECK(!std::current_exception());
    std::exception_ptr kept;
    try {
        throw Tracked(3);
    } catch (...) { kept = std::current_exception(); }
    CHECK(static_cast<bool>(kept));
    CHECK_EQ(alive, 1);
    unsigned char caught = 0;
    for (unsigned char i = 0; i < 2; ++i) {
        try {
            std::rethrow_exception(kept);
        } catch (const Tracked &error) { caught += error.value; }
    }
    CHECK_EQ(caught, 6);
    CHECK_EQ(alive, 1);
    kept = nullptr;
    CHECK_EQ(alive, 0);
}

TEST_CASE("rethrow_exception while the exception is handled") {
    try {
        throw Tracked(4);
    } catch (const Tracked &) {
        try {
            std::rethrow_exception(std::current_exception());
        } catch (const Tracked &again) { CHECK_EQ(again.value, 4); }
        CHECK(static_cast<bool>(std::current_exception()));
        CHECK_EQ(alive, 1);
    }
    CHECK(!std::current_exception());
    CHECK_EQ(alive, 0);
}

TEST_CASE("the current exception is that of the innermost handler") {
    try {
        throw 1;
    } catch (int) {
        const std::exception_ptr outer = std::current_exception();
        try {
            throw 2;
        } catch (int) { CHECK(std::current_exception() != outer); }
        CHECK(std::current_exception() == outer);
    }
    int value = 0;
    try {
        std::rethrow_exception(std::make_exception_ptr(8));
    } catch (int received) { value = received; }
    CHECK_EQ(value, 8);
}

TEST_CASE("nested exceptions") {
    char outer = 0;
    char inner = 0;
    try {
        try {
            throw std::runtime_error("in");
        } catch (...) { std::throw_with_nested(std::logic_error("out")); }
    } catch (const std::logic_error &error) {
        outer = error.what()[0];
        try {
            std::rethrow_if_nested(error);
        } catch (const std::runtime_error &nested) { inner = nested.what()[0]; }
    }
    CHECK_EQ(outer, 'o');
    CHECK_EQ(inner, 'i');
}

TEST_CASE("uncaught_exceptions counts the exceptions in flight") {
    CHECK_EQ(std::uncaught_exceptions(), 0);
    try {
        const Observer first{0};
        throw 1;
    } catch (int) { CHECK_EQ(std::uncaught_exceptions(), 0); }
    CHECK_EQ(in_destructor[0], 1);
    static int swallowed;
    struct Thrower {
        ~Thrower() {
            try {
                const Observer second{1};
                throw 2;
            } catch (int value) { swallowed = value; }
        }
    };
    try {
        const Thrower thrower;
        throw 1;
    } catch (int value) { CHECK_EQ(value, 1); }
    CHECK_EQ(swallowed, 2);
    CHECK_EQ(in_destructor[1], 2);
}
